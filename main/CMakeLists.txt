idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES
        nodo2_common
        sensor_manager
        espnow_manager
        alert_engine
        oled_manager
)