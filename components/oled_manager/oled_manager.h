/* ====================================================================
 * oled_manager.h — Facade del subsistema OLED SSD1306 128x32
 *
 * Patron Facade (analogo a LedController):
 *   Encapsula formato de pantalla, renderizado y mensajes de error.
 *   Rol de OBSERVER: espera EVT_SAMPLE_READY.
 *
 * Driver: SSD1306 nativo sobre i2cdev (esp-idf-lib), comparte el bus I2C
 *          con los sensores sin instalar un segundo driver.
 * ==================================================================== */
#pragma once
#include "nodo2_types.h"

esp_err_t OledManager_Init(void);
void      OledManager_Render(const Nodo2Packet_t *pkt);
void      OledManager_ShowError(const char *msg);

/* Probe I2C real (ACK en OLED_I2C_ADDR). Devuelve ESP_OK si el panel
 * responde en el bus. Usado por SensorManager_Diagnose. */
esp_err_t OledManager_Probe(void);
