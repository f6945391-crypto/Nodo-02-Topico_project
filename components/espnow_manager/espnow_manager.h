/* ====================================================================
 * espnow_manager.h — SINGLETON de comunicacion ESP-NOW
 *
 * Patron Singleton + Mutex (analogo a BtManager):
 *   - tx_mutex protege esp_now_send() (no es thread-safe)
 *   - Rol de OBSERVER: escucha EVT_SAMPLE_READY / EVT_TX_URGENT
 *
 * Metricas experimentales (P3):
 *   RSSI       → rx_ctrl->rssi en _recv_cb
 *   Latencia   → esp_timer_get_time() antes/despues de send
 *   Paq. perd. → tx_fail_count
 * ==================================================================== */
#pragma once
#include "nodo2_types.h"
#include "freertos/semphr.h"

typedef struct {
    bool              initialized;
    SemaphoreHandle_t tx_mutex;
    int8_t            last_rssi_dbm;
    uint8_t           tx_fail_count;
    uint32_t          tx_latency_us;
    uint32_t          last_tx_ms;
} EspNowManager_t;

EspNowManager_t *EspNowManager_GetInstance(void);
esp_err_t        EspNowManager_Init(EspNowManager_t *self);
esp_err_t        EspNowManager_Send(EspNowManager_t *self, Nodo2Packet_t *pkt);
