/* ====================================================================
 * sensor_manager.c — Implementacion del Singleton de sensores
 * ==================================================================== */
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "sensor_manager.h"
#include "esp_log.h"
#include <string.h>
#include "scd4x.h"    /* UncleRus/esp-idf-lib — compatible FreeRTOS nativo */
#include "ina219.h"   /* Nore5515/i2c_ina219  — ESP-IDF nativo             */
#include "bme680.h"   /* UncleRus/esp-idf-lib — temp/hum/presion/gas (VOC) */
#include "oled_manager.h" /* probe I2C real del OLED (OledManager_Probe)     */

static const char *TAG = "SensorMgr";

/* Instancia unica */
static SensorManager_t s_sensor_mgr = {
    .initialized = false,
    .i2c_error_count = 0,
    .i2c_mutex = NULL,
    .i2c_port = I2C_PORT,
};

static i2c_dev_t s_scd41  = {0};
static ina219_t  s_ina219 = {0};
static bme680_t  s_bme680 = {0};

/* Variables globales (declaradas extern en nodo2_types.h) */
EventGroupHandle_t      g_node_events    = NULL;
Nodo2Packet_t           g_current_packet = {0};
volatile NodeFSMState_t g_fsm_state      = FSM_INIT;

/* FSM helpers */
static const char *s_fsm_names[] = {
    "INIT","IDLE","SAMPLING","EVALUATING","TRANSMITTING","ERROR","RESET"
};
void FSM_SetState(NodeFSMState_t s) {
    if (s < FSM_STATE_MAX) {
        ESP_LOGI("FSM", "%s -> %s", s_fsm_names[g_fsm_state], s_fsm_names[s]);
        g_fsm_state = s;
    }
}
NodeFSMState_t FSM_GetState(void) { return g_fsm_state; }
const char *FSM_StateName(NodeFSMState_t s) {
    return (s < FSM_STATE_MAX) ? s_fsm_names[s] : "UNKNOWN";
}

/* Getter Singleton */
SensorManager_t *SensorManager_GetInstance(void) { return &s_sensor_mgr; }

/* NOTA: el bus I2C lo gestiona la libreria i2cdev (i2c_param_config +
 * i2c_driver_install se hacen internamente). NO se instala el driver legacy
 * a mano para evitar el doble init y el conflicto de drivers en IDF v5.3.
 * i2cdev_init() se llama una sola vez en SensorManager_Init(), antes de
 * registrar cualquier dispositivo (crea los locks de puerto). */

/* Init SCD41 */
static esp_err_t _scd41_init(void) {
#if ENABLE_SCD41
    memset(&s_scd41, 0, sizeof(s_scd41));

    esp_err_t r = scd4x_init_desc(&s_scd41, I2C_PORT, I2C_SDA_PIN, I2C_SCL_PIN);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "scd4x_init_desc: %s", esp_err_to_name(r));
        return r;
    }

    scd4x_stop_periodic_measurement(&s_scd41);
    vTaskDelay(pdMS_TO_TICKS(500));

    r = scd4x_wake_up(&s_scd41);
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "scd4x_wake_up: %s", esp_err_to_name(r));
    }

    r = scd4x_reinit(&s_scd41);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "scd4x_reinit: %s", esp_err_to_name(r));
        return r;
    }

    r = scd4x_start_periodic_measurement(&s_scd41);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "scd4x_start_periodic_measurement: %s", esp_err_to_name(r));
        return r;
    }

    ESP_LOGI(TAG, "SCD41 iniciado");
    return ESP_OK;
#else
    return ESP_OK;
#endif
}

/* Init INA219 */
static esp_err_t _ina219_init(void) {
#if ENABLE_INA219
    memset(&s_ina219, 0, sizeof(s_ina219));

    esp_err_t r = ina219_init_desc(&s_ina219, INA219_I2C_ADDR, I2C_PORT, I2C_SDA_PIN, I2C_SCL_PIN);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "ina219_init_desc: %s", esp_err_to_name(r));
        return r;
    }

    r = ina219_init(&s_ina219);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "ina219_init: %s", esp_err_to_name(r));
        return r;
    }

    ESP_LOGI(TAG, "INA219 iniciado");
    return ESP_OK;
#else
    return ESP_OK;
#endif
}

/* Init BME680 — temp/humedad/presion/gas (VOC). Mismo stack i2cdev. */
static esp_err_t _bme680_init(void) {
#if ENABLE_BME680
    memset(&s_bme680, 0, sizeof(s_bme680));

    esp_err_t r = bme680_init_desc(&s_bme680, BME680_I2C_ADDR, I2C_PORT, I2C_SDA_PIN, I2C_SCL_PIN);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "bme680_init_desc: %s", esp_err_to_name(r));
        return r;
    }

    r = bme680_init_sensor(&s_bme680);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "bme680_init_sensor: %s", esp_err_to_name(r));
        return r;
    }

    /* Oversampling (T x4, H x2, P x2), filtro IIR y perfil de calentador
     * para el canal de gas: 320 C durante 150 ms. */
    bme680_set_oversampling_rates(&s_bme680, BME680_OSR_4X, BME680_OSR_2X, BME680_OSR_2X);
    bme680_set_filter_size(&s_bme680, BME680_IIR_SIZE_3);
    bme680_set_heater_profile(&s_bme680, 0, 320, 150);
    bme680_use_heater_profile(&s_bme680, 0);

    ESP_LOGI(TAG, "BME680 iniciado");
    return ESP_OK;
#else
    return ESP_OK;
#endif
}

/* SensorManager_Init */
esp_err_t SensorManager_Init(SensorManager_t *self) {
    if (self->initialized) { ESP_LOGW(TAG, "Ya inicializado"); return ESP_OK; }
    self->i2c_mutex = xSemaphoreCreateMutex();
    configASSERT(self->i2c_mutex);
    self->i2c_port = I2C_PORT;
    ESP_ERROR_CHECK(i2cdev_init());     /* crea los locks de puerto ANTES de los *_init_desc */
    ESP_ERROR_CHECK(_scd41_init());
    ESP_ERROR_CHECK(_ina219_init());
    /* BME680 no aborta si falla: el nodo sigue operando sin el. */
    if (_bme680_init() != ESP_OK)
        ESP_LOGW(TAG, "BME680 no disponible, continuo sin el");
    g_current_packet.node_id = 2;
    self->initialized = true;
    ESP_LOGI(TAG, "SensorManager OK — SDA=%d SCL=%d", I2C_SDA_PIN, I2C_SCL_PIN);
    return ESP_OK;
}

/* SensorManager_ReadAll — Subject: publica EVT_SAMPLE_READY */
esp_err_t SensorManager_ReadAll(SensorManager_t *self) {
    if (!self->initialized) return ESP_ERR_INVALID_STATE;
    Nodo2Packet_t pkt;
    memcpy(&pkt, &g_current_packet, sizeof(pkt));
    bool ok = true;

    if (xSemaphoreTake(self->i2c_mutex, pdMS_TO_TICKS(400)) != pdTRUE)
        return ESP_ERR_TIMEOUT;

#if ENABLE_SCD41
    { uint16_t co2 = 0; float t = 0, h = 0;
      esp_err_t r = scd4x_read_measurement(&s_scd41, &co2, &t, &h);
      if (r == ESP_OK && co2 != 0) { pkt.co2_ppm = co2; pkt.temperature_c = t; pkt.humidity_rh = h; }
      else { self->i2c_error_count++; ok = false; ESP_LOGW(TAG, "SCD41 invalida"); } }
#endif

#if ENABLE_INA219
    {
        float v = 0.0f,i = 0.0f, p = 0.0f;

        esp_err_t r1 = ina219_get_bus_voltage(&s_ina219, &v);
        esp_err_t r2 = ina219_get_current(&s_ina219, &i);
        esp_err_t r3 = ina219_get_power(&s_ina219, &p);

        if (r1 == ESP_OK && r2 == ESP_OK && r3 == ESP_OK) {
            pkt.bus_voltage_v = v;
            pkt.current_ma = i * 1000.0f;
            pkt.power_mw    = p * 1000.0f;
        } else {
            self->i2c_error_count++;
            ok = false;
            ESP_LOGW(TAG, "INA219 invalida");
        }
    }
#endif

#if ENABLE_BME680
    /* BME680 OPCIONAL: si falla, solo se avisa; NO marca ok=false ni cuenta
     * como error critico, para no bloquear la lectura del resto de sensores
     * ni forzar el estado ERROR de la FSM. */
    {
        if (bme680_force_measurement(&s_bme680) == ESP_OK) {
            uint32_t dur = 0;
            bme680_get_measurement_duration(&s_bme680, &dur);
            vTaskDelay(dur == 0 ? pdMS_TO_TICKS(50) : dur);

            bme680_values_float_t v = {0};
            if (bme680_get_results_float(&s_bme680, &v) == ESP_OK) {
                pkt.pressure_hpa   = v.pressure;            /* hPa */
                pkt.gas_resistance = (uint32_t)v.gas_resistance;
                /* Si no hay SCD41, el BME680 aporta temp/humedad */
                if (!ENABLE_SCD41) { pkt.temperature_c = v.temperature; pkt.humidity_rh = v.humidity; }
            } else {
                ESP_LOGW(TAG, "BME680 lectura invalida (opcional)");
            }
        } else {
            ESP_LOGW(TAG, "BME680 no responde (opcional)");
        }
    }
#endif

    pkt.diag_i2c_errors = self->i2c_error_count;
    xSemaphoreGive(self->i2c_mutex);
    memcpy(&g_current_packet, &pkt, sizeof(pkt));

    /* Publica evento al EventGroup (rol Subject) */
    xEventGroupSetBits(g_node_events, ok ? EVT_SAMPLE_READY : EVT_SENSOR_ERROR);
    if (ok) ESP_LOGI(TAG, "CO2=%dppm T=%.1f H=%.1f I=%.2fmA P=%.1fhPa Gas=%luOhm",
                     pkt.co2_ppm, pkt.temperature_c, pkt.humidity_rh, pkt.current_ma,
                     pkt.pressure_hpa, (unsigned long)pkt.gas_resistance);
    return ok ? ESP_OK : ESP_FAIL;
}

/* SensorManager_Diagnose — Microservicio de diagnostico I2C */
esp_err_t SensorManager_Diagnose(SensorManager_t *self) {
    if (!self->initialized) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(self->i2c_mutex, pdMS_TO_TICKS(200)) != pdTRUE)
        return ESP_ERR_TIMEOUT;

#if ENABLE_SCD41
    {
        uint16_t co2 = 0;
        float t = 0.0f, h = 0.0f;
        esp_err_t r = scd4x_read_measurement(&s_scd41, &co2, &t, &h);
        if (r != ESP_OK) {
            self->i2c_error_count++;
            ESP_LOGE(TAG, "DIAG: SCD41 no responde");
        }
    }
#endif

#if ENABLE_INA219
    {
        float bus_v = 0.0f;
        float current_a = 0.0f;
        float power_w = 0.0f;

        esp_err_t r1 = ina219_get_bus_voltage(&s_ina219, &bus_v);
        esp_err_t r2 = ina219_get_current(&s_ina219, &current_a);
        esp_err_t r3 = ina219_get_power(&s_ina219, &power_w);

        if (r1 != ESP_OK || r2 != ESP_OK || r3 != ESP_OK) {
            self->i2c_error_count++;
            ESP_LOGE(TAG, "DIAG: INA219 no responde");
        }
    }
#endif

#if ENABLE_BME680
    /* El BME680 NO se sondea aqui: arrancar una medicion forzada en el
     * diagnostico choca con la de ReadAll ("Measurement is already running")
     * y deja el sensor ocupado, congelando las lecturas. Su salud se evalua
     * en SensorManager_ReadAll, que SI consume el resultado. */
#endif

#if ENABLE_OLED
    {
        /* Probe I2C real: el OLED hace ACK en su direccion? El SSD1306 es
         * write-only, asi que NO se lee ningun registro — solo se comprueba
         * la presencia en el bus (i2c_dev_check_present, no intrusivo). */
        esp_err_t ro = OledManager_Probe();
        if (ro == ESP_OK) {
            ESP_LOGI(TAG, "DIAG: OLED OK (ACK en bus I2C)");
        } else {
            self->i2c_error_count++;
            ESP_LOGW(TAG, "DIAG: OLED no responde en bus I2C (%s)",
                     esp_err_to_name(ro));
        }
    }
#endif

    xSemaphoreGive(self->i2c_mutex);
    ESP_LOGI(TAG, "DIAG — errores_acum=%d", self->i2c_error_count);
    return ESP_OK;
}
