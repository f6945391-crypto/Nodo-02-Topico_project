idf_component_register(
    SRCS "sensor_manager.c"
    INCLUDE_DIRS "."
    REQUIRES
        freertos          # ← para freertos/FreeRTOS.h, task.h, queue.h, etc.
        log               # ← para esp_log.h
        driver            # I2C, GPIO, etc.
        driver                 # ← Esto es obligatorio y cubre todo el I2C en v5.2.5
        esp-idf-lib__scd4x
        nodo2_common
        esp-idf-lib__i2cdev
        esp-idf-lib__ina219
        esp-idf-lib__bme680
        oled_manager           # ← OledManager_Probe() para el diagnostico del OLED
)
