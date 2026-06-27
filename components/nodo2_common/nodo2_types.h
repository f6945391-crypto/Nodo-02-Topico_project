/* ====================================================================
 * nodo2_types.h  —  Tipos, constantes y primitivas globales del Nodo 02
 *
 * Nodo 02: Sensor de CO2 / Temperatura / Humedad
 * Proyecto P3 – Red IoT ESP-NOW + MQTT
 * Curso: Topicos de Sistemas Computacionales — Ingenieria Electronica
 *
 * Patrones implementados:
 *   1. Singleton       → SensorManager, EspNowManager
 *   2. Subject-Observer → EventGroup g_node_events
 *   3. FSM             → NodeFSMState_t / FSM_SetState()
 *   4. Command Table   → alert_table[] en alert_engine.c
 *   5. Facade          → OledManager
 * ==================================================================== */
#pragma once


#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_err.h"
// Cambia esto en tu archivo .c/.h




/* ---- Pines I2C ---- */
#define I2C_SDA_PIN          21
#define I2C_SCL_PIN          22
#define I2C_PORT             I2C_NUM_0
#define I2C_FREQ_HZ          100000

/* ---- Direcciones I2C ---- */
#define SCD41_I2C_ADDR       0x62
#define INA219_I2C_ADDR      0x40
#define OLED_I2C_ADDR        0x3C
#define BME680_I2C_ADDR      0x77   /* 0x77 si el pin SDO del modulo va a VDD */

/* ---- MAC del Gateway (cambiar por la MAC real del Gateway ESP32) ---- */
/*B0:CB:D8:D6:1A:FC    mi gateway*/
/* 0x58, 0xBF, 0x25, 0xA1, 0x39, 0x38       el de jhonny */ 
#define GATEWAY_MAC         { 0xB0, 0xCB, 0xD8, 0xD6, 0x1A, 0xFC}
    
/* ---- Canal WiFi de ESP-NOW ----
 * DEBE coincidir con el canal del Gateway (GW_WIFI_CHANNEL en gateway_main.c).
 * El Gateway esta fijado en canal 1: si no coincide, no hay ACK y se ve
 * "TX FAIL" en cada envio. */
#define ESPNOW_WIFI_CHANNEL  1

/* ---- Umbrales de alerta ---- */
#define CO2_WARN_PPM         1000
#define CO2_CRITICAL_PPM     2000
#define TEMP_MAX_C           30.0f
#define HUM_MAX_RH           80.0f
#define PRESS_MIN_HPA        980.0f   /* BME680 — presion baja (ajustar a la altitud local) */
#define GAS_RES_MIN_OHM      10000    /* BME680 — bajo este valor => aire degradado (ajustar) */

/* ---- Flags de instanciacion: 0 = modulo deshabilitado sin romper compilacion ---- */
#define ENABLE_SCD41         0
#define ENABLE_INA219        1
#define ENABLE_OLED          1
#define ENABLE_ESPNOW        1
#define ENABLE_BME680        1
/* ---- Periodos de tareas ---- */
#define PERIOD_SENSOR_MS     5000
#define PERIOD_OLED_MS       2000
#define PERIOD_DIAG_MS       5000

/* ====================================================================
 * PAQUETE ESP-NOW — estructura serializable
 * __attribute__((packed)): elimina padding interno para que el Gateway
 * deserialice exactamente los mismos bytes, independiente de plataforma.
 * Tamanio: 34 (base) + 4 (pressure_hpa) + 4 (gas_resistance) = 42 bytes
 * IMPORTANTE: al cambiar este struct hay que sincronizar el Gateway.
 * ==================================================================== */
typedef struct {
    uint8_t  node_id;          /* Siempre 2 para este nodo              */
    uint16_t co2_ppm;          /* SCD41 — CO2 en partes por millon      */
    float    temperature_c;    /* SCD41/BME680 — temperatura [C]        */
    float    humidity_rh;      /* SCD41/BME680 — humedad relativa %     */
    float    bus_voltage_v;    /* INA219 — voltaje del bus [V]          */
    float    current_ma;       /* INA219 — corriente del nodo [mA]      */
    float    power_mw;         /* INA219 — potencia del nodo [mW]       */
    int8_t   rssi_dbm;         /* ESP-NOW — capturado en recv_cb        */
    uint32_t timestamp_s;      /* Epoch sincronizado desde Gateway      */
    uint32_t tx_latency_us;    /* Latencia de transmision [us]          */
    uint8_t  alert_flag;       /* 0=OK, 1=WARN, 2=CRITICAL, 3=ERROR    */
    uint8_t  diag_i2c_errors;  /* Contador de errores I2C acumulados    */
    float    pressure_hpa;     /* BME680 — presion barometrica [hPa]    */
    uint32_t gas_resistance;   /* BME680 — resistencia de gas/VOC [Ohm] */
} __attribute__((packed)) Nodo2Packet_t;

/* ====================================================================
 * FSM — Maquina de estados del nodo
 *
 *   INIT -> IDLE -> SAMPLING -> EVALUATING -> TRANSMITTING -> IDLE
 *                                           -> ERROR -> IDLE
 * ==================================================================== */
typedef enum {
    FSM_INIT         = 0,
    FSM_IDLE         = 1,
    FSM_SAMPLING     = 2,
    FSM_EVALUATING   = 3,
    FSM_TRANSMITTING = 4,
    FSM_ERROR        = 5,
    FSM_RESET        = 6,   /* reinicio del nodo por watchdog (comando del Gateway) */
    FSM_STATE_MAX
} NodeFSMState_t;

void            FSM_SetState(NodeFSMState_t state);
NodeFSMState_t  FSM_GetState(void);
const char     *FSM_StateName(NodeFSMState_t state);

/* ====================================================================
 * EVENT GROUP — bits del Subject-Observer
 * Cada tarea Observer se bloquea esperando el subset de bits que le importa.
 * SensorManager publica EVT_SAMPLE_READY / EVT_SENSOR_ERROR (rol Subject).
 * EspNowManager publica EVT_TIMESTAMP_SYNC y EVT_TX_DONE.
 * AlertEngine publica EVT_ALERT_WARN / EVT_ALERT_CRITICAL.
 * ==================================================================== */
#define EVT_SAMPLE_READY     (1 << 0)
#define EVT_ALERT_WARN       (1 << 1)
#define EVT_ALERT_CRITICAL   (1 << 2)
#define EVT_SENSOR_ERROR     (1 << 3)
#define EVT_TIMESTAMP_SYNC   (1 << 4)
#define EVT_TX_URGENT        (1 << 5)
#define EVT_TX_DONE          (1 << 6)
#define EVT_RESET_REQ        (1 << 7)   /* el Gateway pidio reinicio de ESTE nodo */
#define EVT_ALL_ALERTS       (EVT_ALERT_WARN | EVT_ALERT_CRITICAL | EVT_SENSOR_ERROR)

/* ====================================================================
 * COMANDO DOWNLINK — Gateway -> Nodo (debe coincidir en los 3 nodos y el Gateway)
 * Llega por ESP-NOW como un paquete de 8 bytes (distinto del de 42 B de uplink
 * y del epoch de 4 B). Ver INFORME_CAMBIOS_GATEWAY.md.
 * ==================================================================== */
typedef struct {
    uint8_t  target_node;   /* 1 / 2 / 3                                  */
    uint8_t  cmd;           /* ver CMD_* abajo                            */
    uint16_t arg;           /* parametro opcional                         */
    uint32_t key;           /* clave de seguridad (obligatoria en RESET)  */
} __attribute__((packed)) GwCommand_t;   /* 8 bytes */

/* ---- Codigos de comando ---- */
#define CMD_RESET     0x01   /* reinicio por watchdog                     */
#define CMD_LUZ_ON    0x10   /* (Nodo 3) encender luz                     */
#define CMD_LUZ_OFF   0x11   /* (Nodo 3) apagar luz                       */
#define CMD_VENT_ON   0x12   /* (Nodo 3) encender ventilador             */
#define CMD_VENT_OFF  0x13   /* (Nodo 3) apagar ventilador               */

/* ---- Clave compartida para autorizar CMD_RESET (CAMBIAR en produccion) ---- */
#define RESET_KEY     0xA5C30FE2u

/* ---- Variables globales compartidas entre componentes ---- */
extern EventGroupHandle_t      g_node_events;
extern Nodo2Packet_t           g_current_packet;
extern volatile NodeFSMState_t g_fsm_state;
