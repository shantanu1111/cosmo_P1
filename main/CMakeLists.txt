idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver nvs_flash esp_http_server esp_http_client esp_wifi esp_netif esp_event esp_timer mbedtls mqtt
)
