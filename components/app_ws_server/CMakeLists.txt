# Register component
idf_component_register(SRCS "app_ws_server.c" INCLUDE_DIRS "." REQUIRES app_nvs_rw esp_http_server esp_timer mbedtls lwip)
