#ifndef APP_WS_SERVER_H_
#define APP_WS_SERVER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/*
 * WebSocket forwarding server: the same byte stream as the TCP server, carried in
 * binary WebSocket frames, for browser and app clients.
 *
 * One client at a time. With authentication on (the default) a client must answer
 * a challenge before any data moves:
 *
 *   server -> client  "PM5A" | version (1) | nonce (16) | max frame length (uint16 LE)
 *   client -> server  HMAC-SHA256(key, nonce)                       (32 bytes)
 *   server -> client  "PM5K"                                         on success
 *
 * A wrong answer, a text frame, a frame over the max length or no answer within
 * APP_WS_SERVER_AUTH_TIMEOUT_MS closes the connection. The server refuses to start
 * while authentication is on and no key is set.
 */

#define APP_WS_SERVER_AUTH_VERSION       1
#define APP_WS_SERVER_AUTH_TIMEOUT_MS    5000
#define APP_WS_SERVER_NONCE_LEN          16
#define APP_WS_SERVER_KEY_MIN_LEN        16
#define APP_WS_SERVER_KEY_MAX_LEN        64
#define APP_WS_SERVER_PATH_MAX_LEN       32

// Data receive callback; runs in the HTTP server task
typedef void (*app_ws_server_rx_callback_t)(uint8_t *data, uint16_t length);
// A client is ready for data (true: logged in) or went away (false); runs in the HTTP server task
typedef void (*app_ws_server_link_callback_t)(bool connected);

esp_err_t app_ws_server_init(void);
esp_err_t app_ws_server_deinit(void);
esp_err_t app_ws_server_start(void);
esp_err_t app_ws_server_stop(void);

esp_err_t app_ws_server_send(uint8_t *data, size_t length);
esp_err_t app_ws_server_set_rx_callback(app_ws_server_rx_callback_t callback);
esp_err_t app_ws_server_set_link_callback(app_ws_server_link_callback_t callback);
/**
 * @param state 0: stopped, 1: listening, 2: client connected, not logged in,
 *              3: client logged in (data flows)
 */
esp_err_t app_ws_server_get_state(uint8_t *state);

// Port and path in use by the running server
esp_err_t app_ws_server_get_endpoint(uint16_t *port, char *path, size_t size);

// Settings are saved to NVS; port and path apply at the next start
esp_err_t app_ws_server_set_port(uint16_t port);
esp_err_t app_ws_server_get_port(uint16_t *port);
// Must start with '/', at most APP_WS_SERVER_PATH_MAX_LEN characters
esp_err_t app_ws_server_set_path(const char *path, size_t length);
esp_err_t app_ws_server_get_path(char *path, size_t size);
// ESP_ERR_INVALID_STATE when enabling without a key
esp_err_t app_ws_server_set_auth_enable(uint8_t enable);
esp_err_t app_ws_server_get_auth_enable(uint8_t *enable);
// Write-only: there is deliberately no getter for the key
esp_err_t app_ws_server_set_auth_key(const uint8_t *key, size_t length);
// Whether a key is set (the key itself is never returned)
esp_err_t app_ws_server_get_auth_key_set(uint8_t *is_set);

#endif
