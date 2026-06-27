idf_component_register(
    SRCS "oled_manager.c"
    INCLUDE_DIRS "."
    REQUIRES driver nodo2_common esp-idf-lib__i2cdev
    PRIV_REQUIRES freertos
)