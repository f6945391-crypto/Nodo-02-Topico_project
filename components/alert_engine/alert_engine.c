/* ====================================================================
 * alert_engine.c — Implementacion de la tabla de alertas
 * ==================================================================== */
#include "alert_engine.h"
#include "esp_log.h"

static const char *TAG = "AlertEng";

/* Predicados puros */
static bool _co2_crit(const Nodo2Packet_t *p) { return p->co2_ppm >= CO2_CRITICAL_PPM; }
static bool _co2_warn(const Nodo2Packet_t *p)  { return p->co2_ppm >= CO2_WARN_PPM && p->co2_ppm < CO2_CRITICAL_PPM; }
static bool _temp_hi (const Nodo2Packet_t *p)  { return p->temperature_c > TEMP_MAX_C; }
static bool _hum_hi  (const Nodo2Packet_t *p)  { return p->humidity_rh > HUM_MAX_RH; }
static bool _i2c_err (const Nodo2Packet_t *p)  { return p->diag_i2c_errors > 5; }
static bool _press_low(const Nodo2Packet_t *p) { return p->pressure_hpa > 0.0f && p->pressure_hpa < PRESS_MIN_HPA; }
static bool _gas_bad  (const Nodo2Packet_t *p) { return p->gas_resistance > 0 && p->gas_resistance < GAS_RES_MIN_OHM; }

/* ================================================================
 * TABLA DE ALERTAS — Data-Driven Design
 * Agregar nueva regla: anadir una fila aqui. No tocar Evaluate().
 * ================================================================ */
static const AlertRule_t s_table[] = {
    { "CO2_CRITICAL", _co2_crit, EVT_ALERT_CRITICAL, 2 },
    { "CO2_WARN",     _co2_warn, EVT_ALERT_WARN,     1 },
    { "TEMP_HIGH",    _temp_hi,  EVT_ALERT_WARN,     1 },
    { "HUM_HIGH",     _hum_hi,   EVT_ALERT_WARN,     1 },
    { "PRESS_LOW",    _press_low,EVT_ALERT_WARN,     1 },
    { "AIR_QUALITY",  _gas_bad,  EVT_ALERT_WARN,     1 },
    { "SENSOR_ERROR", _i2c_err,  EVT_SENSOR_ERROR,   3 },
};
static const size_t s_table_len = sizeof(s_table)/sizeof(s_table[0]);

uint8_t AlertEngine_Evaluate(Nodo2Packet_t *pkt) {
    uint8_t flag = 0;
    for (size_t i = 0; i < s_table_len; i++) {
        if (s_table[i].condition(pkt)) {
            flag = s_table[i].alert_flag;
            xEventGroupSetBits(g_node_events, s_table[i].event_bit);
            ESP_LOGW(TAG, "[%s] CO2=%d flag=%d", s_table[i].name, pkt->co2_ppm, flag);
            break;
        }
    }
    if (flag == 0) xEventGroupClearBits(g_node_events, EVT_ALL_ALERTS);
    pkt->alert_flag = flag;
    return flag;
}
