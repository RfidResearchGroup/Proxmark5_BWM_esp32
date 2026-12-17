#include <string.h>
#include <errno.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "app_ws_server.h"

#if CONFIG_HTTPD_WS_SUPPORT

#include "esp_http_server.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "lwip/sockets.h"
#include "mbedtls/build_info.h"
#if MBEDTLS_VERSION_MAJOR >= 4
#include "psa/crypto.h"     // IDF 6.x: mbedTLS 4 has HMAC only through PSA (initialised at boot)
#else
#include "mbedtls/md.h"
#endif
#include "app_nvs_rw.h"

/*
 * Design, matching app_tcp_server:
 * 1. Settings live in NVS and are loaded by init. Port and path apply at the next
 *    start; login on/off applies to the next client
 * 2. start/stop are driven by WiFi got-IP / disconnect and do not block for long
 * 3. One client at a time; a second one is refused with close code 1013
 * 4. Data moves only once the client has logged in (see app_ws_server.h)
 *
 * esp_http_server does the HTTP upgrade and WebSocket framing. Its task runs the
 * handler; app_ws_server_send() runs in the UART task. Both write frames to the same
 * socket, and a frame is two send() calls (header, payload), so every frame goes out
 * under tx_lock. That includes PONG and CLOSE replies: the handler takes the control
 * frames (handle_ws_control_frames) because the server would send its replies
 * without the lock, splicing them into a data frame.
 */

#define TAG                         "ws_server"

#define NAMESPACE_WS_SERVER         "app_ws_server"
#define KEY_WS_PORT                 "ws_port"
#define KEY_WS_PATH                 "ws_path"
#define KEY_WS_AUTH_ENABLE          "ws_auth_en"
#define KEY_WS_AUTH_KEY             "ws_auth_key"

#define DEFAULT_SERVER_PORT         81      // 80 stays free for a page served later
#define DEFAULT_PATH                "/pm5"
#define DEFAULT_AUTH_ENABLE         1

#define HTTPD_STACK_SIZE            3584
#define HTTPD_SEND_TIMEOUT_S        3       // send() runs in the UART task: never block it for long
#define HTTPD_RECV_TIMEOUT_S        5

// TCP keep-alive drops a client that vanished without closing (phone out of range),
// which would otherwise hold the single client slot. Same values as the TCP server.
#define KEEPALIVE_IDLE_S            60
#define KEEPALIVE_INTERVAL_S        1
#define KEEPALIVE_COUNT             3

#define AUTH_MAGIC_CHALLENGE        "PM5A"
#define AUTH_MAGIC_OK               "PM5K"
#define AUTH_MAC_LEN                32      // HMAC-SHA256

// WebSocket close codes (RFC 6455 7.4.1)
#define WS_CLOSE_UNSUPPORTED        1003
#define WS_CLOSE_POLICY             1008
#define WS_CLOSE_TOO_BIG            1009
#define WS_CLOSE_TRY_LATER          1013

#define WS_DRAIN_MAX                (64 * 1024)   // larger oversized frames are closed without draining
#define WS_RX_STATIC_LEN            512           // fits pm3 commands; heap use peaks while sending
#define WS_CLOSE_INTERNAL           1011

typedef struct {
    httpd_handle_t hd;
    esp_timer_handle_t auth_timer;
    SemaphoreHandle_t tx_lock;      // one frame on the wire at a time
    volatile int client_fd;         // -1: no client
    volatile int auth_fd;           // client the running auth timer belongs to
    volatile bool authed;
    volatile uint8_t ctrl_waiting;  // server task wants tx_lock; data frames step aside
    app_ws_server_rx_callback_t rx_callback;
    app_ws_server_link_callback_t link_callback;
    uint16_t port;
    uint16_t run_port;
    uint8_t auth_enable;
    uint8_t key_len;
    char path[APP_WS_SERVER_PATH_MAX_LEN + 1];
    char run_path[APP_WS_SERVER_PATH_MAX_LEN + 1];
    uint8_t key[APP_WS_SERVER_KEY_MAX_LEN];
    uint8_t nonce[APP_WS_SERVER_NONCE_LEN];
    uint8_t rx_buffer[WS_RX_STATIC_LEN];  // larger frames get a heap buffer
} app_ws_server_ctx_t;

static app_ws_server_ctx_t *s_ctx = NULL;


/**
 * @brief Constant-time compare, so a wrong MAC takes as long as a nearly right one
 */
static bool ct_equal(const uint8_t *a, const uint8_t *b, size_t len) {
    uint8_t diff = 0;
    for (size_t i = 0; i < len; i++) {
        diff |= a[i] ^ b[i];
    }
    return diff == 0;
}

/**
 * @brief HMAC-SHA256 on either mbedTLS generation
 * @return 0 on success
 */
static int hmac_sha256(const uint8_t *key, size_t key_len, const uint8_t *msg, size_t msg_len,
                       uint8_t out[AUTH_MAC_LEN]) {
#if MBEDTLS_VERSION_MAJOR >= 4
    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_HMAC);
    psa_set_key_algorithm(&attr, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_key_id_t id = 0;
    if (psa_import_key(&attr, key, key_len, &id) != PSA_SUCCESS) {
        return -1;
    }
    size_t out_len = 0;
    psa_status_t st = psa_mac_compute(id, PSA_ALG_HMAC(PSA_ALG_SHA_256), msg, msg_len,
                                      out, AUTH_MAC_LEN, &out_len);
    psa_destroy_key(id);
    return (st == PSA_SUCCESS && out_len == AUTH_MAC_LEN) ? 0 : -1;
#else
    return mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), key, key_len, msg, msg_len, out);
#endif
}

static void link_report(bool connected) {
    if (s_ctx != NULL && s_ctx->link_callback) {
        s_ctx->link_callback(connected);
    }
}

/**
 * @brief Forget the current client; reports link down if it had logged in
 */
static void client_clear(void) {
    bool was_authed = s_ctx->authed;
    s_ctx->authed = false;
    s_ctx->client_fd = -1;
    s_ctx->auth_fd = -1;
    esp_timer_stop(s_ctx->auth_timer); // ESP_ERR_INVALID_STATE when not running: fine
    if (was_authed) {
        link_report(false);
    }
}

/**
 * @brief Send one frame from the handler (server task), under tx_lock
 */
static esp_err_t ws_send_frame_locked(httpd_req_t *req, httpd_ws_frame_t *frame) {
    s_ctx->ctrl_waiting++;
    xSemaphoreTake(s_ctx->tx_lock, portMAX_DELAY);
    s_ctx->ctrl_waiting--;
    esp_err_t err = httpd_ws_send_frame(req, frame);
    xSemaphoreGive(s_ctx->tx_lock);
    return err;
}

/**
 * @brief Send a CLOSE frame with a status code. The caller returns ESP_FAIL from the
 * handler afterwards, which makes the server drop the session.
 */
static esp_err_t ws_close(httpd_req_t *req, uint16_t code) {
    uint8_t payload[2] = { (uint8_t)(code >> 8), (uint8_t)(code & 0xFF) };
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_CLOSE,
        .payload = payload,
        .len = sizeof(payload),
    };
    ws_send_frame_locked(req, &frame); // best effort: the session is going away anyway
    return ESP_FAIL;
}

static esp_err_t ws_send_binary(httpd_req_t *req, const uint8_t *data, size_t len) {
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_BINARY,
        .payload = (uint8_t *)data,
        .len = len,
    };
    return ws_send_frame_locked(req, &frame);
}

/**
 * @brief Auth deadline passed: close the client if it still has not logged in.
 * Runs in the esp_timer task; httpd_sess_trigger_close only queues work for the server.
 * Reads hd under tx_lock, since esp_timer_stop() does not wait for a running callback.
 */
static void auth_timeout_cb(void *arg) {
    (void)arg;
    if (s_ctx == NULL) {
        return;
    }
    if (xSemaphoreTake(s_ctx->tx_lock, pdMS_TO_TICKS(20)) != pdTRUE) {
        esp_timer_start_once(s_ctx->auth_timer, 100 * 1000);
        return;
    }
    int fd = s_ctx->auth_fd;
    if (s_ctx->hd != NULL && fd >= 0 && fd == s_ctx->client_fd && !s_ctx->authed) {
        ESP_LOGW(TAG, "Client did not log in within %d ms", APP_WS_SERVER_AUTH_TIMEOUT_MS);
        httpd_sess_trigger_close(s_ctx->hd, fd);
    }
    xSemaphoreGive(s_ctx->tx_lock);
}

static esp_err_t send_challenge(httpd_req_t *req) {
    // magic(4) | version(1) | nonce(16) | max frame length(2, LE)
    uint8_t msg[4 + 1 + APP_WS_SERVER_NONCE_LEN + 2];
    esp_fill_random(s_ctx->nonce, sizeof(s_ctx->nonce));
    memcpy(msg, AUTH_MAGIC_CHALLENGE, 4);
    msg[4] = APP_WS_SERVER_AUTH_VERSION;
    memcpy(&msg[5], s_ctx->nonce, APP_WS_SERVER_NONCE_LEN);
    uint16_t max_len = CONFIG_CMD_PAYLOAD_SIZE;
    msg[5 + APP_WS_SERVER_NONCE_LEN] = (uint8_t)(max_len & 0xFF);
    msg[6 + APP_WS_SERVER_NONCE_LEN] = (uint8_t)(max_len >> 8);
    return ws_send_binary(req, msg, sizeof(msg));
}

/**
 * @brief Check the client's answer to the challenge
 */
static esp_err_t check_auth_response(httpd_req_t *req, const uint8_t *data, size_t len) {
    uint8_t expected[AUTH_MAC_LEN];
    int ret = hmac_sha256(s_ctx->key, s_ctx->key_len, s_ctx->nonce, sizeof(s_ctx->nonce), expected);
    // One answer per challenge: a fresh nonce is drawn for the next client
    esp_fill_random(s_ctx->nonce, sizeof(s_ctx->nonce));
    if (ret != 0 || len != AUTH_MAC_LEN || !ct_equal(expected, data, AUTH_MAC_LEN)) {
        ESP_LOGW(TAG, "Client failed to log in");
        return ws_close(req, WS_CLOSE_POLICY);
    }

    esp_timer_stop(s_ctx->auth_timer);
    esp_err_t err = ws_send_binary(req, (const uint8_t *)AUTH_MAGIC_OK, 4);
    if (err != ESP_OK) {
        return err;
    }
    s_ctx->authed = true;
    ESP_LOGI(TAG, "Client logged in");
    link_report(true);
    return ESP_OK;
}

/**
 * @brief Handshake done: take the client, or refuse it when one is already on
 */
static esp_err_t on_handshake(httpd_req_t *req) {
    int fd = httpd_req_to_sockfd(req);
    if (httpd_ws_get_fd_info(req->handle, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "WebSocket only");
        return ESP_FAIL;
    }
    if (s_ctx->client_fd >= 0) {
        ESP_LOGW(TAG, "Refusing a second client");
        return ws_close(req, WS_CLOSE_TRY_LATER);
    }

    if (s_ctx->auth_enable && s_ctx->key_len == 0) {
        ESP_LOGE(TAG, "Authentication is on but no key is set; refusing client");
        return ws_close(req, WS_CLOSE_POLICY);
    }

    s_ctx->client_fd = fd;
    s_ctx->authed = false;
    ESP_LOGI(TAG, "Client connected (fd %d)", fd);

    if (!s_ctx->auth_enable) {
        s_ctx->authed = true;
        link_report(true);
        return ESP_OK;
    }

    s_ctx->auth_fd = fd;
    esp_timer_stop(s_ctx->auth_timer);
    esp_timer_start_once(s_ctx->auth_timer, (uint64_t)APP_WS_SERVER_AUTH_TIMEOUT_MS * 1000);
    return send_challenge(req);
}

static esp_err_t handle_frame(httpd_req_t *req, httpd_ws_frame_t *frame) {
    switch (frame->type) {
        case HTTPD_WS_TYPE_BINARY:
        case HTTPD_WS_TYPE_CONTINUE: // a fragmented message is still just bytes of the stream
            if (!s_ctx->authed) {
                return check_auth_response(req, frame->payload, frame->len);
            }
            if (frame->len > 0 && s_ctx->rx_callback) {
                s_ctx->rx_callback(frame->payload, (uint16_t)frame->len);
            }
            return ESP_OK;
        case HTTPD_WS_TYPE_TEXT:
            return ws_close(req, WS_CLOSE_UNSUPPORTED);
        case HTTPD_WS_TYPE_PING: {
            // Answer with the same payload (RFC 6455 5.5.2)
            httpd_ws_frame_t pong = {
                .final = true,
                .type = HTTPD_WS_TYPE_PONG,
                .payload = frame->payload,
                .len = frame->len,
            };
            return ws_send_frame_locked(req, &pong);
        }
        case HTTPD_WS_TYPE_CLOSE: {
            // Echo the close and drop the session (RFC 6455 5.5.1)
            httpd_ws_frame_t close_frame = { .final = true, .type = HTTPD_WS_TYPE_CLOSE };
            ws_send_frame_locked(req, &close_frame);
            return ESP_FAIL;
        }
        default: // PONG: nothing to do
            return ESP_OK;
    }
}

static esp_err_t ws_handler(httpd_req_t *req) {
    if (s_ctx == NULL) {
        return ESP_FAIL;
    }
    if (req->method == HTTP_GET) {
        return on_handshake(req);
    }

    // Only the current client may move data; anything else is a leftover
    if (httpd_req_to_sockfd(req) != s_ctx->client_fd) {
        return ESP_FAIL;
    }

    httpd_ws_frame_t frame = { 0 };
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0); // length only
    if (err != ESP_OK) {
        return err;
    }
    if (frame.len > CONFIG_CMD_PAYLOAD_SIZE) {
        ESP_LOGW(TAG, "Frame of %u bytes over the %d limit", (unsigned)frame.len, CONFIG_CMD_PAYLOAD_SIZE);
        // Closing with the payload unread sends a TCP reset, which can discard the CLOSE frame
        size_t left = frame.len <= WS_DRAIN_MAX ? frame.len : 0;
        while (left > 0) {
            int n = httpd_socket_recv(req->handle, httpd_req_to_sockfd(req), (char *)s_ctx->rx_buffer,
                                      left < sizeof(s_ctx->rx_buffer) ? left : sizeof(s_ctx->rx_buffer), 0);
            if (n <= 0) {
                break;
            }
            left -= n;
        }
        return ws_close(req, WS_CLOSE_TOO_BIG);
    }

    uint8_t *heap_buf = NULL;
    if (frame.len > sizeof(s_ctx->rx_buffer)) {
        heap_buf = malloc(frame.len);
        if (heap_buf == NULL) {
            ESP_LOGE(TAG, "No memory for a %u byte frame", (unsigned)frame.len);
            return ws_close(req, WS_CLOSE_INTERNAL);
        }
    }
    if (frame.len > 0) {
        frame.payload = heap_buf ? heap_buf : s_ctx->rx_buffer;
        err = httpd_ws_recv_frame(req, &frame, frame.len);
    }
    if (err == ESP_OK) {
        err = handle_frame(req, &frame);
    }
    free(heap_buf);
    return err;
}

/**
 * @brief Send the whole buffer: the stock send function issues a single send() and
 * a short write would corrupt the framing. Same rule as the TCP server.
 */
static int ws_send_all(httpd_handle_t hd, int sockfd, const char *buf, size_t buf_len, int flags) {
    (void)hd;
    if (buf == NULL) {
        return HTTPD_SOCK_ERR_INVALID;
    }
    size_t done = 0;
    while (done < buf_len) {
        int n = send(sockfd, buf + done, buf_len - done, flags);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return HTTPD_SOCK_ERR_TIMEOUT;
            }
            return HTTPD_SOCK_ERR_FAIL;
        }
        done += n;
    }
    return (int)done;
}

static esp_err_t on_sess_open(httpd_handle_t hd, int sockfd) {
    int on = 1;
    int idle = KEEPALIVE_IDLE_S, intvl = KEEPALIVE_INTERVAL_S, cnt = KEEPALIVE_COUNT;
    setsockopt(sockfd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
    setsockopt(sockfd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(sockfd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    setsockopt(sockfd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
    return httpd_sess_set_send_override(hd, sockfd, ws_send_all);
}

/**
 * @brief Called by the server for every session it closes. With close_fn set the
 * server leaves closing the socket to us.
 */
static void on_sess_close(httpd_handle_t hd, int sockfd) {
    (void)hd;
    if (s_ctx != NULL) {
        // app_ws_server_send() may hold this fd; lwIP reuses the number after close()
        xSemaphoreTake(s_ctx->tx_lock, portMAX_DELAY);
        if (sockfd == s_ctx->client_fd) {
            ESP_LOGI(TAG, "Client disconnected (fd %d)", sockfd);
            client_clear();
        }
        xSemaphoreGive(s_ctx->tx_lock);
    }
    close(sockfd);
}

esp_err_t app_ws_server_init(void) {
    if (s_ctx != NULL) {
        return ESP_OK;
    }
    s_ctx = calloc(1, sizeof(app_ws_server_ctx_t));
    if (s_ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_ctx->client_fd = -1;
    s_ctx->auth_fd = -1;

    char *path = NULL;
    uint8_t *key = NULL;
    app_nvs_rw_read_item_t items[] = {
        { .key = KEY_WS_PORT, .type = APP_NVS_RW_TYPE_U16, .data = &s_ctx->port, .default_value = DEFAULT_SERVER_PORT },
        { .key = KEY_WS_AUTH_ENABLE, .type = APP_NVS_RW_TYPE_U8, .data = &s_ctx->auth_enable, .default_value = DEFAULT_AUTH_ENABLE },
        { .key = KEY_WS_PATH, .type = APP_NVS_RW_TYPE_STR, .data = &path },
        { .key = KEY_WS_AUTH_KEY, .type = APP_NVS_RW_TYPE_BLOB, .data = &key },
    };
    esp_err_t err = APP_NVS_RW_READ(NAMESPACE_WS_SERVER, items);
    if (err != ESP_OK) {
        free(s_ctx);
        s_ctx = NULL;
        return err;
    }

    if (path != NULL && path[0] == '/' && strlen(path) <= APP_WS_SERVER_PATH_MAX_LEN) {
        strcpy(s_ctx->path, path);
    } else {
        strcpy(s_ctx->path, DEFAULT_PATH);
    }
    size_t key_len = items[3].out_len;
    if (key != NULL && key_len >= APP_WS_SERVER_KEY_MIN_LEN && key_len <= APP_WS_SERVER_KEY_MAX_LEN) {
        memcpy(s_ctx->key, key, key_len);
        s_ctx->key_len = (uint8_t)key_len;
    }
    free(path);
    if (key != NULL) {
        memset(key, 0, key_len);
        free(key);
    }

    s_ctx->tx_lock = xSemaphoreCreateMutex();
    if (s_ctx->tx_lock == NULL) {
        free(s_ctx);
        s_ctx = NULL;
        return ESP_ERR_NO_MEM;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = auth_timeout_cb,
        .name = "ws_auth",
    };
    err = esp_timer_create(&timer_args, &s_ctx->auth_timer);
    if (err != ESP_OK) {
        vSemaphoreDelete(s_ctx->tx_lock);
        free(s_ctx);
        s_ctx = NULL;
        return err;
    }

    ESP_LOGI(TAG, "WS Server Config - Port: %u, Path: %s, Auth: %s, Key: %s",
             s_ctx->port, s_ctx->path, s_ctx->auth_enable ? "on" : "off",
             s_ctx->key_len ? "set" : "not set");
    return ESP_OK;
}

esp_err_t app_ws_server_deinit(void) {
    if (s_ctx == NULL) {
        return ESP_OK;
    }
    app_ws_server_stop();
    esp_timer_stop(s_ctx->auth_timer);
    esp_timer_delete(s_ctx->auth_timer);
    vSemaphoreDelete(s_ctx->tx_lock);
    memset(s_ctx->key, 0, sizeof(s_ctx->key));
    free(s_ctx);
    s_ctx = NULL;
    return ESP_OK;
}

esp_err_t app_ws_server_start(void) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_ctx->hd != NULL) {
        return ESP_OK;
    }
    if (s_ctx->auth_enable && s_ctx->key_len == 0) {
        // Fail closed: never serve without the login the settings ask for
        ESP_LOGE(TAG, "Authentication is on but no key is set; not starting");
        return ESP_ERR_INVALID_STATE;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = s_ctx->port;
    config.ctrl_port = s_ctx->port + 32768; // the server's internal UDP control socket; keep it off the default
    config.stack_size = HTTPD_STACK_SIZE;
    config.max_open_sockets = 3;  // client, a refused second, an idle browser preconnect
    config.max_uri_handlers = 1;
    config.max_resp_headers = 2;
    config.backlog_conn = 1;
    config.lru_purge_enable = false; // a newcomer must never push out the logged-in client
    config.send_wait_timeout = HTTPD_SEND_TIMEOUT_S;
    config.recv_wait_timeout = HTTPD_RECV_TIMEOUT_S;
    config.open_fn = on_sess_open;
    config.close_fn = on_sess_close;

    s_ctx->run_port = s_ctx->port;
    strcpy(s_ctx->run_path, s_ctx->path);

    esp_err_t err = httpd_start(&s_ctx->hd, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        s_ctx->hd = NULL;
        return err;
    }

    const httpd_uri_t uri = {
        .uri = s_ctx->run_path,
        .method = HTTP_GET,
        .handler = ws_handler,
        .is_websocket = true,
        .handle_ws_control_frames = true, // replies must go out under tx_lock, see top of file
    };
    err = httpd_register_uri_handler(s_ctx->hd, &uri);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register %s failed: %s", s_ctx->run_path, esp_err_to_name(err));
        httpd_stop(s_ctx->hd);
        s_ctx->hd = NULL;
        return err;
    }

    ESP_LOGI(TAG, "Listening on port %u, path %s", s_ctx->run_port, s_ctx->run_path);
    return ESP_OK;
}

esp_err_t app_ws_server_stop(void) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_ctx->hd == NULL) {
        return ESP_OK;
    }
    // Forget the client first, so a send racing with the stop finds none. Holding
    // tx_lock waits out a send already under way.
    xSemaphoreTake(s_ctx->tx_lock, portMAX_DELAY);
    bool had_client = s_ctx->client_fd >= 0;
    if (had_client) {
        client_clear(); // reports link down if it had logged in
    }
    httpd_handle_t hd = s_ctx->hd;
    s_ctx->hd = NULL;
    xSemaphoreGive(s_ctx->tx_lock);
    // Blocks until the server task has closed every session and exited
    return httpd_stop(hd);
}

esp_err_t app_ws_server_send(uint8_t *data, size_t length) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    // The UART task outranks the server task and would retake the lock before it ever
    // runs, holding back PONG and CLOSE replies for a whole transfer
    while (s_ctx->ctrl_waiting) {
        vTaskDelay(1);
    }
    xSemaphoreTake(s_ctx->tx_lock, portMAX_DELAY);
    httpd_handle_t hd = s_ctx->hd;
    int fd = s_ctx->client_fd;
    if (hd == NULL || fd < 0 || !s_ctx->authed) {
        xSemaphoreGive(s_ctx->tx_lock);
        return ESP_ERR_INVALID_STATE;
    }
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_BINARY,
        .payload = data,
        .len = length,
    };
    esp_err_t err = httpd_ws_send_frame_async(hd, fd, &frame);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Send failed: %s", esp_err_to_name(err));
        // A partial frame leaves the stream out of step: drop the client
        httpd_sess_trigger_close(hd, fd);
    }
    xSemaphoreGive(s_ctx->tx_lock);
    return err == ESP_OK ? ESP_OK : ESP_FAIL;
}

esp_err_t app_ws_server_set_rx_callback(app_ws_server_rx_callback_t callback) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_ctx->rx_callback = callback;
    return ESP_OK;
}

esp_err_t app_ws_server_set_link_callback(app_ws_server_link_callback_t callback) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_ctx->link_callback = callback;
    return ESP_OK;
}

esp_err_t app_ws_server_get_state(uint8_t *state) {
    if (s_ctx == NULL || state == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_ctx->hd == NULL) {
        *state = 0;
    } else if (s_ctx->client_fd < 0) {
        *state = 1;
    } else {
        *state = s_ctx->authed ? 3 : 2;
    }
    return ESP_OK;
}

esp_err_t app_ws_server_get_endpoint(uint16_t *port, char *path, size_t size) {
    if (s_ctx == NULL || port == NULL || path == NULL || size == 0 || s_ctx->hd == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    *port = s_ctx->run_port;
    strlcpy(path, s_ctx->run_path, size);
    return ESP_OK;
}

esp_err_t app_ws_server_set_port(uint16_t port) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (port == 0 || port >= 32768) { // ctrl_port is port + 32768
        return ESP_ERR_INVALID_ARG;
    }
    s_ctx->port = port;
    return app_nvs_rw_write(NAMESPACE_WS_SERVER, (app_nvs_rw_write_item_t[]) {
        { .key = KEY_WS_PORT, .type = APP_NVS_RW_TYPE_U16, .data = &port, .length = sizeof(port) }
    }, 1);
}

esp_err_t app_ws_server_get_port(uint16_t *port) {
    if (s_ctx == NULL || port == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    *port = s_ctx->port;
    return ESP_OK;
}

esp_err_t app_ws_server_set_path(const char *path, size_t length) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (path == NULL || length == 0 || length > APP_WS_SERVER_PATH_MAX_LEN || path[0] != '/') {
        return ESP_ERR_INVALID_ARG;
    }
    char buf[APP_WS_SERVER_PATH_MAX_LEN + 1];
    for (size_t i = 0; i < length; i++) {
        // Printable ASCII without spaces, as a URI path needs
        if (path[i] <= ' ' || path[i] > '~') {
            return ESP_ERR_INVALID_ARG;
        }
        buf[i] = path[i];
    }
    buf[length] = '\0';
    esp_err_t err = app_nvs_rw_write(NAMESPACE_WS_SERVER, (app_nvs_rw_write_item_t[]) {
        { .key = KEY_WS_PATH, .type = APP_NVS_RW_TYPE_STR, .data = buf, .length = length + 1 }
    }, 1);
    if (err == ESP_OK) {
        strcpy(s_ctx->path, buf);
    }
    return err;
}

esp_err_t app_ws_server_get_path(char *path, size_t size) {
    if (s_ctx == NULL || path == NULL || size == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    strlcpy(path, s_ctx->path, size);
    return ESP_OK;
}

esp_err_t app_ws_server_set_auth_enable(uint8_t enable) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (enable > 1) {
        return ESP_ERR_INVALID_ARG;
    }
    if (enable && s_ctx->key_len == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    s_ctx->auth_enable = enable;
    return app_nvs_rw_write(NAMESPACE_WS_SERVER, (app_nvs_rw_write_item_t[]) {
        { .key = KEY_WS_AUTH_ENABLE, .type = APP_NVS_RW_TYPE_U8, .data = &enable, .length = sizeof(enable) }
    }, 1);
}

esp_err_t app_ws_server_get_auth_enable(uint8_t *enable) {
    if (s_ctx == NULL || enable == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    *enable = s_ctx->auth_enable;
    return ESP_OK;
}

esp_err_t app_ws_server_set_auth_key(const uint8_t *key, size_t length) {
    if (s_ctx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (key == NULL || length < APP_WS_SERVER_KEY_MIN_LEN || length > APP_WS_SERVER_KEY_MAX_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = app_nvs_rw_write(NAMESPACE_WS_SERVER, (app_nvs_rw_write_item_t[]) {
        { .key = KEY_WS_AUTH_KEY, .type = APP_NVS_RW_TYPE_BLOB, .data = key, .length = length }
    }, 1);
    if (err == ESP_OK) {
        memcpy(s_ctx->key, key, length);
        s_ctx->key_len = (uint8_t)length;
    }
    return err;
}

esp_err_t app_ws_server_get_auth_key_set(uint8_t *is_set) {
    if (s_ctx == NULL || is_set == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    *is_set = s_ctx->key_len > 0 ? 1 : 0;
    return ESP_OK;
}

#else // !CONFIG_HTTPD_WS_SUPPORT: builds without WebSocket support (e.g. no WiFi) link against stubs

esp_err_t app_ws_server_init(void) { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_deinit(void) { return ESP_OK; }
esp_err_t app_ws_server_start(void) { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_stop(void) { return ESP_OK; }
esp_err_t app_ws_server_send(uint8_t *data, size_t length) { (void)data; (void)length; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_set_rx_callback(app_ws_server_rx_callback_t cb) { (void)cb; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_set_link_callback(app_ws_server_link_callback_t cb) { (void)cb; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_get_state(uint8_t *state) { (void)state; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_get_endpoint(uint16_t *port, char *path, size_t size) { (void)port; (void)path; (void)size; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_set_port(uint16_t port) { (void)port; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_get_port(uint16_t *port) { (void)port; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_set_path(const char *path, size_t length) { (void)path; (void)length; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_get_path(char *path, size_t size) { (void)path; (void)size; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_set_auth_enable(uint8_t enable) { (void)enable; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_get_auth_enable(uint8_t *enable) { (void)enable; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_set_auth_key(const uint8_t *key, size_t length) { (void)key; (void)length; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_ws_server_get_auth_key_set(uint8_t *is_set) { (void)is_set; return ESP_ERR_NOT_SUPPORTED; }

#endif
