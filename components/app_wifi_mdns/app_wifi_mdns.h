#ifndef APP_WIFI_MDNS_H_
#define APP_WIFI_MDNS_H_

#include <stdint.h>
#include "esp_err.h"

// Needs the default event loop and STA netif; call after app_wifi_connect_init()
esp_err_t app_wifi_mdns_start(const char *hostname);
// Call before app_wifi_connect_deinit()
void app_wifi_mdns_stop(void);
// Rename host; no-op if not started
esp_err_t app_wifi_mdns_set_hostname(const char *hostname);
// Advertise a service with TXT records path=<path> and auth=<auth>; replaces an
// earlier one of the same type. No-op if not started.
esp_err_t app_wifi_mdns_service_add(const char *type, const char *proto, uint16_t port,
                                    const char *path, const char *auth);
// Withdraw a service; no-op if not started or not advertised
void app_wifi_mdns_service_remove(const char *type, const char *proto);

#endif
