/* ====================================================================
 * espnow_manager.c — Implementacion del Singleton ESP-NOW
 * ==================================================================== */
#include "espnow_manager.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include <string.h>

static const char *TAG = "EspNowMgr";

static EspNowManager_t s_espnow_mgr = {
    .initialized = false, .tx_mutex = NULL,
    .last_rssi_dbm = 0, .tx_fail_count = 0,
    .tx_latency_us = 0, .last_tx_ms = 0,
};

static uint8_t s_gateway_mac[] = GATEWAY_MAC;
static volatile int64_t s_t_send = 0;

EspNowManager_t *EspNowManager_GetInstance(void) { return &s_espnow_mgr; }

/* Callback TX: mide latencia, actualiza tx_fail_count */
static void _send_cb(const uint8_t *mac, esp_now_send_status_t status) {
    EspNowManager_t *self = EspNowManager_GetInstance();
    int64_t now = esp_timer_get_time();
    if (status == ESP_NOW_SEND_SUCCESS) {
        self->tx_fail_count  = 0;
        self->tx_latency_us  = (uint32_t)(now - s_t_send);
        g_current_packet.tx_latency_us = self->tx_latency_us;
        ESP_LOGI(TAG, "TX OK — lat=%lu us RSSI=%d dBm",
                 (unsigned long)self->tx_latency_us, self->last_rssi_dbm);
    } else {
        self->tx_fail_count++;
        ESP_LOGW(TAG, "TX FAIL — consec=%d", self->tx_fail_count);
    }
    xEventGroupSetBitsFromISR(g_node_events, EVT_TX_DONE, NULL);
}

/* Callback RX: captura RSSI y sincroniza epoch */
static void _recv_cb(const esp_now_recv_info_t *info,
                     const uint8_t *data, int len) {
    EspNowManager_t *self = EspNowManager_GetInstance();
    /* RSSI — unico punto donde es medible en el receptor */
    if (info->rx_ctrl) {
        self->last_rssi_dbm = (int8_t)info->rx_ctrl->rssi;
        g_current_packet.rssi_dbm = self->last_rssi_dbm;
        ESP_LOGD(TAG, "RSSI=%d dBm", self->last_rssi_dbm);
    }
    /* Sincronizacion de timestamp desde Gateway (4 bytes = epoch) */
    if (len == (int)sizeof(uint32_t)) {
        uint32_t epoch = 0;
        memcpy(&epoch, data, sizeof(uint32_t));
        g_current_packet.timestamp_s = epoch;
        xEventGroupSetBits(g_node_events, EVT_TIMESTAMP_SYNC);
        ESP_LOGI(TAG, "Epoch sync: %lu", (unsigned long)epoch);
    }

    /* Comando downlink del Gateway (8 bytes = GwCommand_t) */
    else if (len == (int)sizeof(GwCommand_t)) {
        GwCommand_t cmd;
        memcpy(&cmd, data, sizeof(cmd));

        /* Solo atender comandos dirigidos a ESTE nodo */
        if (cmd.target_node == g_current_packet.node_id) {
            if (cmd.cmd == CMD_RESET && cmd.key == RESET_KEY) {
                /* Reinicio por watchdog: lo ejecuta task_reset_watchdog (P6) */
                ESP_LOGW(TAG, "CMD_RESET valido -> solicitando reinicio");
                xEventGroupSetBits(g_node_events, EVT_RESET_REQ);
            } else if (cmd.cmd == CMD_RESET) {
                ESP_LOGE(TAG, "CMD_RESET con key invalida -> ignorado");
            } else {
                ESP_LOGI(TAG, "Comando 0x%02X recibido (Nodo 2 no actua sobre el)", cmd.cmd);
            }
        }
    }
}

/* EspNowManager_Init */
esp_err_t EspNowManager_Init(EspNowManager_t *self) {
    if (self->initialized) return ESP_OK;
#if !ENABLE_ESPNOW
    return ESP_OK;
#endif
    self->tx_mutex = xSemaphoreCreateMutex();
    configASSERT(self->tx_mutex);
    nvs_flash_init();
    esp_netif_init();
    esp_event_loop_create_default();
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    /* Fija el canal para que coincida con el Gateway. En modo STA sin
     * conectarse a un AP el canal queda en el default (1) y NO es fiable;
     * por eso se fuerza explicitamente. Debe llamarse despues de wifi_start. */
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(_send_cb));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(_recv_cb));
    /* peer.channel = canal fijo del Gateway; ifidx = interfaz STA. */
    esp_now_peer_info_t peer = {
        .channel = ESPNOW_WIFI_CHANNEL,
        .ifidx   = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, s_gateway_mac, 6);
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    self->initialized = true;
    ESP_LOGI(TAG, "EspNowManager OK — GW: %02X:%02X:%02X:%02X:%02X:%02X (canal %d)",
             s_gateway_mac[0],s_gateway_mac[1],s_gateway_mac[2],
             s_gateway_mac[3],s_gateway_mac[4],s_gateway_mac[5], ESPNOW_WIFI_CHANNEL);
    return ESP_OK;
}

/* EspNowManager_Send — Thread-safe, mide latencia */
esp_err_t EspNowManager_Send(EspNowManager_t *self, Nodo2Packet_t *pkt) {
#if !ENABLE_ESPNOW
    return ESP_OK;
#endif
    if (!self->initialized) return ESP_ERR_INVALID_STATE;
    pkt->rssi_dbm = self->last_rssi_dbm;
    if (xSemaphoreTake(self->tx_mutex, pdMS_TO_TICKS(150)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    s_t_send = esp_timer_get_time();
    esp_err_t r = esp_now_send(s_gateway_mac,
                               (const uint8_t *)pkt, sizeof(Nodo2Packet_t));
    self->last_tx_ms = (uint32_t)(esp_timer_get_time() / 1000);
    xSemaphoreGive(self->tx_mutex);
    if (r != ESP_OK) ESP_LOGE(TAG, "esp_now_send: %s", esp_err_to_name(r));
    return r;
}
