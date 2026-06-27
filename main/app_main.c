/* ====================================================================
 * app_main.c — Punto de entrada del Nodo 02
 *
 * Nodo 02: Sensor CO2 / Temperatura / Humedad
 * Proyecto P3 — Red IoT ESP-NOW + MQTT
 * Curso: Topicos de Sistemas Computacionales — Ingenieria Electronica
 *
 * ================================================================
 * TABLA DE MICROSERVICIOS Y PATRONES
 * ================================================================
 *
 *  Microservicio            | Patron           | Analogia BT
 * --------------------------+------------------+--------------------
 *  task_alert_observer (P5) | Observer + FSM   | vTask_LedObserver
 *  task_sensor_sampling (P4)| Singleton Subject| callback SPP
 *  task_timestamp       (P3)| Observer         | nuevo en P3
 *  task_diag_tx         (P2)| Observer + Diag  | nuevo en P3
 *  task_oled            (P1)| Observer Facade  | LedController
 *
 *  SensorManager            | Singleton+Mutex  | BtManager
 *  EspNowManager            | Singleton+Mutex  | BtManager
 *  g_node_events            | Subject-Observer | g_cmd_events
 *  g_fsm_state              | FSM              | g_app_state
 *  alert_table[]            | Command Table    | cmd_table[]
 *  OledManager              | Facade           | LedController
 *
 * ================================================================
 * FLUJO FSM
 * ================================================================
 *
 *   INIT
 *    |  app_main inicializa Singletons
 *    v
 *   IDLE <----------------------------------------------+
 *    |  task_sensor_sampling espera PERIOD_SENSOR_MS    |
 *    v                                                  |
 *   SAMPLING                                            |
 *    |  SensorManager_ReadAll() publica EVT_SAMPLE_READY|
 *    v                                                  |
 *   EVALUATING                                          |
 *    |  AlertEngine_Evaluate() actualiza alert_flag     |
 *    v                                                  |
 *   TRANSMITTING                                        |
 *    |  EspNowManager_Send() espera EVT_TX_DONE         |
 *    +---------------------------------------------------+
 *
 *   ERROR: alcanzable desde SAMPLING si i2c_error_count > umbral
 *
 * ================================================================
 * METRICAS EXPERIMENTALES CUBIERTAS (requisito P3)
 * ================================================================
 *
 *  Metrica          | Donde se mide
 * ------------------+-----------------------------------------------
 *  RSSI             | _recv_cb -> rx_ctrl->rssi (EspNowManager)
 *  Latencia TX      | esp_timer_get_time() antes/despues de send
 *  Consumo          | INA219 -> current_ma y power_mw
 *  Perdida paquetes | tx_fail_count en EspNowManager
 *  Diagnostico bus  | i2c_master_probe() en SensorManager_Diagnose
 * ==================================================================== */
#include "nodo2_types.h"
#include "sensor_manager.h"
#include "espnow_manager.h"
#include "alert_engine.h"
#include "oled_manager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include <inttypes.h>

static const char *TAG = "NODO02";

/* Punteros a Singletons — acceso rapido desde las tareas */
static SensorManager_t *s_sensor = NULL;
static EspNowManager_t *s_espnow = NULL;

/* ====================================================================
 * MICROSERVICIO 1 — task_alert_observer
 * Prioridad 5 | Core 0
 *
 * Patron Observer: se bloquea en xEventGroupWaitBits esperando
 * EVT_SAMPLE_READY o EVT_SENSOR_ERROR publicados por SensorManager.
 *
 * Cuando recibe el evento:
 *   1. Avanza FSM: SAMPLING -> EVALUATING
 *   2. Llama AlertEngine_Evaluate() (Command Table)
 *   3. Avanza FSM: EVALUATING -> TRANSMITTING
 *   4. Si hay alerta activa, dispara EVT_TX_URGENT (envio urgente)
 *
 * Analogia directa: vTask_LedObserver del proyecto Bluetooth.
 * ==================================================================== */
static void task_alert_observer(void *arg)
{
    const EventBits_t watched = EVT_SAMPLE_READY | EVT_SENSOR_ERROR;

    for (;;) {
        EventBits_t bits = xEventGroupWaitBits(
            g_node_events, watched,
            pdTRUE,        /* limpiar bits al salir   */
            pdFALSE,       /* cualquier bit despierta */
            portMAX_DELAY);

        if (bits & EVT_SENSOR_ERROR) {
            FSM_SetState(FSM_ERROR);
            OledManager_ShowError("I2C ERROR");
            ESP_LOGE(TAG, "[alert_observer] Error de sensor detectado");
            vTaskDelay(pdMS_TO_TICKS(2000));
            FSM_SetState(FSM_IDLE);
            continue;
        }

        if (bits & EVT_SAMPLE_READY) {
            /* FSM: avanza a evaluacion */
            FSM_SetState(FSM_EVALUATING);

            uint8_t flag = AlertEngine_Evaluate(&g_current_packet);

            /* FSM: avanza a transmision */
            FSM_SetState(FSM_TRANSMITTING);

            if (flag > 0)
                ESP_LOGW(TAG, "[alert_observer] ALERTA flag=%d", flag);

            /* DISPARO UNICO de transmision por ciclo (periodica o por alerta).
             * Lo consume SOLO task_diag_tx -> garantiza un esp_now_send por
             * muestreo y evita el doble envio que causaba 'TX FAIL' al soplar. */
            xEventGroupSetBits(g_node_events, EVT_TX_URGENT);
            /* task_diag_tx cierra el ciclo FSM -> IDLE */
        }
    }
}

/* ====================================================================
 * MICROSERVICIO 2 — task_sensor_sampling
 * Prioridad 4 | Core 0
 *
 * Microservicio de adquisicion de sensores (requisito P3).
 * Llama SensorManager_ReadAll() que:
 *   - Protege el bus con i2c_mutex (Singleton)
 *   - Lee SCD41 + INA219
 *   - Publica EVT_SAMPLE_READY en g_node_events (Subject)
 * ==================================================================== */
static void task_sensor_sampling(void *arg)
{
    for (;;) {
        FSM_SetState(FSM_SAMPLING);
        SensorManager_ReadAll(s_sensor);

        /* Si entro en ERROR, espera mas antes de reintentar */
        if (FSM_GetState() == FSM_ERROR)
            vTaskDelay(pdMS_TO_TICKS(3000));

        vTaskDelay(pdMS_TO_TICKS(PERIOD_SENSOR_MS));
    }
}

/* ====================================================================
 * MICROSERVICIO 3 — task_timestamp
 * Prioridad 3 | Core 0
 *
 * Microservicio de sincronizacion de timestamp (requisito P3).
 * Espera EVT_TIMESTAMP_SYNC publicado por EspNowManager._recv_cb
 * cuando el Gateway envia el epoch actual al nodo.
 * ==================================================================== */
static void task_timestamp(void *arg)
{
    for (;;) {
        EventBits_t bits = xEventGroupWaitBits(
            g_node_events, EVT_TIMESTAMP_SYNC,
            pdTRUE, pdFALSE, portMAX_DELAY);

        if (bits & EVT_TIMESTAMP_SYNC) {
            ESP_LOGI(TAG, "[timestamp] Epoch=%" PRIu32 "s sincronizado",
                     g_current_packet.timestamp_s);
        }
    }
}

/* ====================================================================
 * MICROSERVICIO 4 — task_diag_tx
 * Prioridad 2 | Core 1
 *
 * Combina dos microservicios del requisito P3:
 *   a) Diagnostico: SensorManager_Diagnose() -> i2c_master_probe()
 *   b) Transmision periodica y urgente via EspNowManager_Send()
 *
 * Unico emisor: espera EVT_TX_URGENT (disparo unico que pone alert_observer
 * tras evaluar cada muestra). Asi hay UN solo esp_now_send por ciclo, se
 * espera su confirmacion (EVT_TX_DONE) antes de continuar, y desaparece el
 * doble envio (periodico + urgente) que provocaba 'TX FAIL'.
 * ==================================================================== */
static void task_diag_tx(void *arg)
{
    for (;;) {
        /* Diagnostico I2C cada ciclo (metrica de robustez P3) */
        SensorManager_Diagnose(s_sensor);

        /* Espera la solicitud de transmision (un disparo por muestreo).
         * Timeout de seguridad por si alert_observer no corriera. */
        EventBits_t bits = xEventGroupWaitBits(
            g_node_events, EVT_TX_URGENT,
            pdTRUE, pdFALSE,
            pdMS_TO_TICKS(PERIOD_DIAG_MS));

        if (bits & EVT_TX_URGENT) {
            esp_err_t r = EspNowManager_Send(s_espnow, &g_current_packet);

            if (r == ESP_OK) {
                /* Espera confirmacion del send_cb antes del siguiente envio */
                xEventGroupWaitBits(g_node_events, EVT_TX_DONE,
                                    pdTRUE, pdFALSE, pdMS_TO_TICKS(500));
            }
            /* FSM: TRANSMITTING -> IDLE, listo para el siguiente ciclo */
            FSM_SetState(FSM_IDLE);

            ESP_LOGI(TAG, "[diag_tx] Ciclo completo — lat=%"PRIu32"us RSSI=%ddBm",
                     g_current_packet.tx_latency_us, g_current_packet.rssi_dbm);
        }
    }
}

/* ====================================================================
 * MICROSERVICIO 5 — task_oled
 * Prioridad 1 | Core 1
 *
 * Observer con la prioridad mas baja del sistema.
 * Actualiza el display local — nunca bloquea hardware critico.
 * Usa pdFALSE en clearOnExit para no competir con task_alert_observer
 * por el bit EVT_SAMPLE_READY.
 * ==================================================================== */
static void task_oled(void *arg)
{
    for (;;) {
        EventBits_t bits = xEventGroupWaitBits(
            g_node_events, EVT_SAMPLE_READY,
            pdFALSE,   /* NO limpiar — task_alert_observer tambien lo necesita */
            pdFALSE,
            pdMS_TO_TICKS(PERIOD_OLED_MS));

        if (bits & EVT_SAMPLE_READY)
            OledManager_Render(&g_current_packet);
    }
}

/* ====================================================================
 * MICROSERVICIO 6 — task_reset_watchdog
 * Prioridad 6 (LA MAS ALTA) | Core 0
 *
 * Espera EVT_RESET_REQ, que publica EspNowManager._recv_cb cuando el
 * Gateway envia un CMD_RESET unicast valido a ESTE nodo. Al recibirlo:
 *   1. Avanza la FSM a FSM_RESET.
 *   2. Se suscribe al Task Watchdog (TWDT) y deja de alimentarlo
 *      -> el watchdog dispara el reinicio del ESP32.
 * Prioridad maxima: debe interrumpir cualquier otra tarea para detener
 * el nodo seleccionado de inmediato.
 * ==================================================================== */
static void task_reset_watchdog(void *arg)
{
    for (;;) {
        xEventGroupWaitBits(g_node_events, EVT_RESET_REQ,
                            pdTRUE, pdFALSE, portMAX_DELAY);

        FSM_SetState(FSM_RESET);
        ESP_LOGE(TAG, "[reset_wdt] Reinicio por watchdog solicitado por el Gateway");

        /* Configura/asegura el TWDT con panic y se suscribe esta tarea */
        esp_task_wdt_config_t wcfg = {
            .timeout_ms    = 2000,
            .idle_core_mask = 0,
            .trigger_panic = true,
        };
        if (esp_task_wdt_init(&wcfg) == ESP_ERR_INVALID_STATE)
            esp_task_wdt_reconfigure(&wcfg);   /* ya estaba inicializado */
        esp_task_wdt_add(NULL);

        /* No se vuelve a alimentar el TWDT -> reinicio por watchdog */
        for (;;)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ====================================================================
 * app_main
 * ==================================================================== */
void app_main(void)
{
    ESP_LOGI(TAG, "================================================");
    ESP_LOGI(TAG, "  NODO 02 — CO2 / Temperatura / Humedad        ");
    ESP_LOGI(TAG, "  Proyecto P3 — ESP-NOW + MQTT                 ");
    ESP_LOGI(TAG, "================================================");

    /* 1. EventGroup global: bus de eventos Subject-Observer */
    g_node_events = xEventGroupCreate();
    configASSERT(g_node_events != NULL);

    /* 2. FSM: estado de arranque */
    FSM_SetState(FSM_INIT);

    /* 3. Singletons: obtener instancias e inicializar */
    s_sensor = SensorManager_GetInstance();
    s_espnow = EspNowManager_GetInstance();

    ESP_ERROR_CHECK(SensorManager_Init(s_sensor));
    ESP_ERROR_CHECK(EspNowManager_Init(s_espnow));
    ESP_ERROR_CHECK(OledManager_Init());

    /* 4. FSM: sistema listo */
    FSM_SetState(FSM_IDLE);

    /* 5. Crear tareas FreeRTOS
     *
     * xTaskCreatePinnedToCore(func, nombre, stack, param, prio, handle, core)
     *
     * Core 0: adquisicion y logica critica
     * Core 1: comunicacion y salida local
     * Bus I2C protegido por i2c_mutex dentro de SensorManager (Singleton)
     */
    xTaskCreatePinnedToCore(task_reset_watchdog,  "reset_wdt",  3072, NULL, 6, NULL, 0); /* P6: la mas alta */
    xTaskCreatePinnedToCore(task_alert_observer,  "alert_obs",  4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(task_sensor_sampling, "sampling",   4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(task_timestamp,       "timestamp",  2048, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(task_diag_tx,         "diag_tx",    4096, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(task_oled,            "oled",       3072, NULL, 1, NULL, 1);

    ESP_LOGI(TAG, "6 microservicios iniciados — sistema en operacion");
}
