#pragma once


#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* 2. FreeRTOS */
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

/* 3. ESP-IDF drivers */
#include "driver/i2c.h"

/* 4. Librerías de sensores (dependen de i2c.h y stdint.h ya incluidos) */
#include "scd4x.h"
#include "ina219.h"
#include "bme680.h"

/* 5. Tipos propios del proyecto */
#include "nodo2_types.h"

typedef struct {
    bool initialized;
    uint8_t i2c_error_count;
    SemaphoreHandle_t i2c_mutex;
    i2c_port_t i2c_port;

    i2c_dev_t scd41_dev;
    ina219_t  ina219_dev;
    bme680_t  bme680_dev;
} SensorManager_t;

SensorManager_t *SensorManager_GetInstance(void);
esp_err_t SensorManager_Init(SensorManager_t *self);
esp_err_t SensorManager_ReadAll(SensorManager_t *self);
esp_err_t SensorManager_Diagnose(SensorManager_t *self);