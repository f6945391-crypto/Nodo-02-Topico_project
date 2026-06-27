idf_component_register(
    SRCS "espnow_manager.c"
    INCLUDE_DIRS "."
    REQUIRES nodo2_common
    PRIV_REQUIRES espressif__esp-now esp_wifi nvs_flash esp_timer freertos
)