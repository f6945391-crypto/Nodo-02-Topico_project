# Documentación técnica — Nodo 02 (Sensor CO₂ / Temperatura / Humedad)

> Proyecto P3 — Red IoT ESP-NOW + MQTT
> Curso: Tópicos de Sistemas Computacionales — Ingeniería Electrónica
> Plataforma: ESP32-WROOM-32 sobre ESP-IDF (FreeRTOS)

Este documento describe la **estructura real del firmware** del Nodo 02 tal como
está implementado hoy en el código (no según los comentarios, que en varios
puntos quedaron desactualizados al modificar el proyecto para que compilara).
La sección final [Discrepancias y pendientes](#9-discrepancias-y-pendientes)
lista todos los puntos donde el comentario, la documentación de contexto o el
diseño original difieren del código que efectivamente se ejecuta.

---

## 1. Resumen del nodo

El Nodo 02 es un **sensor ambiental** dentro de una red de nodos ESP32. Mide de
forma periódica CO₂, temperatura y humedad con un **SCD41** (Sensirion), mide su
propio consumo eléctrico con un **INA219**, evalúa umbrales de alerta y transmite
un paquete compacto al **Gateway** por **ESP-NOW**. Una pantalla **OLED 128×32**
muestra las lecturas locales (actualmente simulada por log — ver §9).

El firmware está organizado como **cinco "microservicios"** (tareas FreeRTOS) que
se comunican mediante un **EventGroup** global (patrón Subject–Observer) y
comparten un único paquete de datos `g_current_packet`. Una **máquina de estados
(FSM)** coordina el ciclo muestreo → evaluación → transmisión.

| Dato | Valor |
|------|-------|
| MCU | ESP32-WROOM-32 (dual-core Xtensa LX6) |
| Framework | ESP-IDF (FreeRTOS), `idf >= 4.1.0` |
| Nombre del proyecto CMake | `Topicos` (binario `Topicos.elf`) |
| Bus de sensores | I²C `I2C_NUM_0`, SDA=GPIO21, SCL=GPIO22, 100 kHz |
| Sensores I²C | SCD41 `0x62`, INA219 `0x40`, OLED `0x3C`, BME680 `0x76/0x77` |
| Radio | ESP-NOW (WiFi STA), peer = MAC del Gateway |
| Tamaño del paquete | **42 bytes** (`Nodo2Packet_t`, `__attribute__((packed))`) |
| Tareas | 5 (prioridades 1–5, repartidas en core 0 y core 1) |

> **Estado de validación (tag `v0.1.0`):** firmware operando con **INA219 + BME680**
> leyendo datos reales (corriente, temperatura, humedad, presión, gas/VOC) y la
> cadena de alertas funcionando. `SCD41`, `OLED` y `ESP-NOW` están **desactivados**
> por flags (`ENABLE_*`) en esta configuración. El bus I²C lo gestiona i2cdev
> (ver §9 para el historial de correcciones).

---

## 2. Estructura de carpetas

```
proyecto_nodo02/
├── CMakeLists.txt              # Proyecto raíz ESP-IDF → project(Topicos)
├── sdkconfig                   # Configuración generada por menuconfig
├── dependencies.lock           # Lock de componentes gestionados
│
├── main/                       # Componente de arranque (app_main)
│   ├── CMakeLists.txt          # Registra app_main.c + REQUIRES de los 5 componentes
│   ├── app_main.c              # ✅ Punto de entrada real: crea las 5 tareas
│   ├── idf_component.yml       # Manifiesto: esp-now, scd4x, ina219
│   ├── Kconfig.projbuild       # ⚠️ Legado del ejemplo ESP-NOW (no usado, ver §9)
│   ├── espnow_example.h        # ⚠️ Legado del ejemplo ESP-NOW (no compilado)
│   └── espnow_example_main.c   # ⚠️ Legado del ejemplo ESP-NOW (no compilado)
│
├── components/                 # Componentes propios del nodo
│   ├── nodo2_common/           # Tipos, constantes, FSM y EventGroup globales
│   │   ├── nodo2_types.h
│   │   └── CMakeLists.txt
│   ├── sensor_manager/         # Singleton de sensores (SCD41 + INA219 + I²C)
│   │   ├── sensor_manager.{c,h}
│   │   └── CMakeLists.txt
│   ├── espnow_manager/         # Singleton de comunicación ESP-NOW
│   │   ├── espnow_manager.{c,h}
│   │   └── CMakeLists.txt
│   ├── alert_engine/           # Tabla de despacho de alertas (Command Table)
│   │   ├── alert_engine.{c,h}
│   │   └── CMakeLists.txt
│   └── oled_manager/           # Facade del display (⚠️ stub, ver §9)
│       ├── oled_manager.{c,h}
│       └── CMakeLists.txt
│
├── managed_components/         # Dependencias descargadas (IDF Component Manager)
│   ├── espressif__esp-now
│   ├── esp-idf-lib__scd4x
│   ├── esp-idf-lib__ina219
│   ├── esp-idf-lib__i2cdev
│   ├── esp-idf-lib__esp_idf_lib_helpers
│   └── espressif__cmake_utilities
│
└── build/                      # Artefactos de compilación (generados, no versionar)
```

### 2.1 ¿Qué se compila realmente?

El binario lo definen los `REQUIRES`/`SRCS` de cada `CMakeLists.txt`, no la
presencia del archivo:

- `main/CMakeLists.txt` compila **solo `app_main.c`** y declara como dependencias
  los cinco componentes propios.
- `espnow_example_main.c`, `espnow_example.h` y `Kconfig.projbuild` **no se
  compilan** ni se referencian: son restos de la plantilla *ESPNOW Example* de la
  que partió el proyecto. El `README.md` también es el del ejemplo original.

---

## 3. Arquitectura y patrones de diseño

El nodo aplica cinco patrones, cada uno con su análogo en el proyecto Bluetooth
previo del curso (referenciado en los comentarios del código):

| Patrón | Dónde vive | Rol en el sistema |
|--------|-----------|-------------------|
| **Singleton + Mutex** | `SensorManager`, `EspNowManager` | Instancia única de cada recurso de hardware; el mutex serializa el acceso (bus I²C / `esp_now_send`). |
| **Subject–Observer** | EventGroup `g_node_events` | El productor publica bits de evento; cada tarea Observer se bloquea esperando solo los bits que le interesan. |
| **FSM (máquina de estados)** | `NodeFSMState_t` + `FSM_SetState()` | Coordina el ciclo de vida: INIT → IDLE → SAMPLING → EVALUATING → TRANSMITTING. |
| **Command Table / Data-Driven** | `alert_table[]` en `alert_engine.c` | Cada regla de alerta es una fila `{nombre, predicado, bit, flag}`; agregar alertas = agregar filas. |
| **Facade** | `OledManager` | Oculta el formato y renderizado del display tras tres funciones simples. |

### 3.1 Comunicación entre componentes

```
            ┌──────────────────────────────────────────────────────┐
            │                  g_node_events                        │
            │           (EventGroup global = "bus")                 │
            └──────────────────────────────────────────────────────┘
                 ▲  publica            │ notifica (bloqueo en WaitBits)
                 │                     ▼
   SensorManager ─┤              ┌── task_alert_observer (P5)
   (Subject)      │ SAMPLE_READY │── task_sensor_sampling (P4)  (productor)
                  │ SENSOR_ERROR │── task_timestamp       (P3)
   EspNowManager ─┤ TIMESTAMP_SYNC── task_diag_tx         (P2)
   (Subject)      │ TX_DONE      │── task_oled            (P1)
                  │              │
   AlertEngine ───┤ ALERT_WARN / ALERT_CRITICAL
```

Todas las tareas leen y escriben el mismo **`g_current_packet`** (definido en
`sensor_manager.c`). La coherencia se apoya en el orden del ciclo FSM y en los
mutex de cada manager, no en una cola de mensajes.

---

## 4. Tipos y constantes globales (`nodo2_common`)

Archivo: `components/nodo2_common/nodo2_types.h`. Es la cabecera compartida por
todos los componentes; no tiene `.c` propio (las funciones FSM se implementan en
`sensor_manager.c`).

### 4.1 Constantes de configuración

| Grupo | Símbolo | Valor | Notas |
|-------|---------|-------|-------|
| I²C | `I2C_SDA_PIN` / `I2C_SCL_PIN` | 21 / 22 | GPIO del bus |
| I²C | `I2C_PORT` | `I2C_NUM_0` | Puerto compartido |
| I²C | `I2C_FREQ_HZ` | 100000 | 100 kHz |
| Direcciones | `SCD41_I2C_ADDR` / `INA219_I2C_ADDR` / `OLED_I2C_ADDR` / `BME680_I2C_ADDR` | 0x62 / 0x40 / 0x3C / 0x76 | Sin conflicto en el bus (BME680 = 0x77 si SDO→VDD) |
| Gateway | `GATEWAY_MAC` | `24:6F:28:AA:BB:FF` | ⚠️ Placeholder — cambiar por la MAC real |
| Umbrales | `CO2_WARN_PPM` / `CO2_CRITICAL_PPM` | 1000 / 2000 | ppm |
| Umbrales | `TEMP_MAX_C` / `HUM_MAX_RH` | 30.0 / 80.0 | °C / %RH |
| Umbrales | `PRESS_MIN_HPA` / `GAS_RES_MIN_OHM` | 980.0 / 10000 | BME680: presión baja / aire degradado (calibrar) |
| Flags compilación | `ENABLE_SCD41/INA219/OLED/ESPNOW/BME680` | ver config | Poner a 0 deshabilita el módulo sin romper la compilación. Config validada: SCD41=0, INA219=1, OLED=0, ESPNOW=0, BME680=1 |
| Periodos | `PERIOD_SENSOR_MS` | 5000 | Periodo de muestreo |
| Periodos | `PERIOD_OLED_MS` | 2000 | Refresco del display |
| Periodos | `PERIOD_DIAG_MS` | 5000 | Timeout del ciclo de diagnóstico/TX |

### 4.2 `Nodo2Packet_t` — paquete ESP-NOW (34 bytes, `packed`)

Estructura serializable que se envía tal cual al Gateway. `__attribute__((packed))`
elimina el padding para que ambos extremos deserialicen los mismos bytes.

| Campo | Tipo | Bytes | Origen |
|-------|------|-------|--------|
| `node_id` | `uint8_t` | 1 | Fijo = 2 |
| `co2_ppm` | `uint16_t` | 2 | SCD41 |
| `temperature_c` | `float` | 4 | SCD41 |
| `humidity_rh` | `float` | 4 | SCD41 |
| `bus_voltage_v` | `float` | 4 | INA219 |
| `current_ma` | `float` | 4 | INA219 (A → mA) |
| `power_mw` | `float` | 4 | INA219 (W → mW) |
| `rssi_dbm` | `int8_t` | 1 | ESP-NOW `_recv_cb` |
| `timestamp_s` | `uint32_t` | 4 | Epoch del Gateway |
| `tx_latency_us` | `uint32_t` | 4 | `esp_timer` en `_send_cb` |
| `alert_flag` | `uint8_t` | 1 | 0=OK,1=WARN,2=CRIT,3=ERR |
| `diag_i2c_errors` | `uint8_t` | 1 | Contador acumulado |
| `pressure_hpa` | `float` | 4 | BME680 — presión [hPa] |
| `gas_resistance` | `uint32_t` | 4 | BME680 — resistencia gas/VOC [Ω] |
| **Total** | | **42** | (verificado con `sizeof`) |

> Al añadir `pressure_hpa` y `gas_resistance` el paquete pasó de 34 a **42 bytes**;
> el Gateway debe deserializar el nuevo formato.

### 4.3 Estados de la FSM (`NodeFSMState_t`)

`FSM_INIT(0) → FSM_IDLE(1) → FSM_SAMPLING(2) → FSM_EVALUATING(3) → FSM_TRANSMITTING(4)`,
más `FSM_ERROR(5)`. `FSM_STATE_MAX` es el centinela de tamaño.

Funciones (implementadas en `sensor_manager.c`):

- `void FSM_SetState(NodeFSMState_t s)` — cambia el estado global y registra la
  transición por log. Valida `s < FSM_STATE_MAX`.
- `NodeFSMState_t FSM_GetState(void)` — lectura del estado actual.
- `const char *FSM_StateName(NodeFSMState_t s)` — nombre legible del estado.

### 4.4 Bits del EventGroup `g_node_events`

| Bit | Valor | Lo publica | Lo espera |
|-----|-------|-----------|-----------|
| `EVT_SAMPLE_READY` | `1<<0` | `SensorManager_ReadAll` | `task_alert_observer`, `task_oled` |
| `EVT_ALERT_WARN` | `1<<1` | `AlertEngine_Evaluate` | (publicado; sin Observer dedicado) |
| `EVT_ALERT_CRITICAL` | `1<<2` | `AlertEngine_Evaluate` | (publicado; sin Observer dedicado) |
| `EVT_SENSOR_ERROR` | `1<<3` | `SensorManager_ReadAll`, `AlertEngine` | `task_alert_observer` |
| `EVT_TIMESTAMP_SYNC` | `1<<4` | `EspNowManager._recv_cb` | `task_timestamp` |
| `EVT_TX_URGENT` | `1<<5` | `task_alert_observer` (**siempre**, 1 por ciclo) | `task_diag_tx` (**único emisor**) |
| `EVT_TX_DONE` | `1<<6` | `EspNowManager._send_cb` | `task_diag_tx` |

> **Disparo único de transmisión:** desde el fix de transmisión, `task_alert_observer`
> levanta `EVT_TX_URGENT` **en cada ciclo** (no solo en alerta) y `task_diag_tx` es
> el **único** que lo espera. Antes `task_diag_tx` también competía por
> `EVT_SAMPLE_READY`, lo que generaba doble envío y `TX FAIL` (ver §9, #8).
| `EVT_ALL_ALERTS` | WARN\|CRIT\|ERROR | — | Máscara para `ClearBits` |

### 4.5 Variables globales compartidas

| Variable | Tipo | Definida en | Propósito |
|----------|------|-------------|-----------|
| `g_node_events` | `EventGroupHandle_t` | `sensor_manager.c` | Bus de eventos Subject–Observer |
| `g_current_packet` | `Nodo2Packet_t` | `sensor_manager.c` | Paquete compartido por todas las tareas |
| `g_fsm_state` | `volatile NodeFSMState_t` | `sensor_manager.c` | Estado actual de la FSM |

---

## 5. Tareas FreeRTOS (los 5 "microservicios")

Todas se crean en `app_main()` con `xTaskCreatePinnedToCore(func, nombre, stack,
param, prioridad, handle, core)`. Resumen:

| Tarea | Prioridad | Core | Stack | Espera (bits) | Función |
|-------|-----------|------|-------|---------------|---------|
| `task_alert_observer` | 5 | 0 | 4096 | `SAMPLE_READY \| SENSOR_ERROR` | Evalúa alertas y avanza la FSM |
| `task_sensor_sampling` | 4 | 0 | 4096 | (temporizada) | Lee sensores cada `PERIOD_SENSOR_MS` |
| `task_timestamp` | 3 | 0 | 2048 | `_SYNC` | Confirma sincronización de epoch |
| `task_diag_tx` | 2 | 1 | 4096 | `TX_URGENT` (único emisor) | Diagnostica I²C y transmite por ESP-NOW (1 envío/ciclo) |
| `task_oled` | 1 | 1 | 3072 | `SAMPLE_READY` (sin limpiar) | Renderiza el display |

**Reparto por núcleo:** core 0 concentra adquisición y lógica crítica; core 1, la
comunicación y la salida local.

### 5.1 `task_alert_observer` (P5, core 0) — Observer + FSM

Se bloquea en `xEventGroupWaitBits` por `EVT_SAMPLE_READY | EVT_SENSOR_ERROR`
(con `clearOnExit = pdTRUE`).

- Si llega `EVT_SENSOR_ERROR`: pasa la FSM a `FSM_ERROR`, muestra `"I2C ERROR"` en
  el OLED, espera 2 s y vuelve a `FSM_IDLE`.
- Si llega `EVT_SAMPLE_READY`: avanza `FSM_EVALUATING`, llama
  `AlertEngine_Evaluate(&g_current_packet)`, avanza `FSM_TRANSMITTING` y **siempre**
  levanta `EVT_TX_URGENT` (haya alerta o no) como **disparo único** de transmisión.
  Si el flag es > 0 además lo registra por log. Este es el cambio que evita el
  doble envío: `task_diag_tx` recibe un solo disparo por ciclo.

### 5.2 `task_sensor_sampling` (P4, core 0) — productor (Subject)

Bucle temporizado (no espera eventos):

1. `FSM_SetState(FSM_SAMPLING)`.
2. `SensorManager_ReadAll(s_sensor)` (lee SCD41 + INA219 y publica el evento).
3. Si quedó en `FSM_ERROR`, espera 3 s extra antes de reintentar.
4. `vTaskDelay(PERIOD_SENSOR_MS)`.

### 5.3 `task_timestamp` (P3, core 0) — Observer

Se bloquea por `EVT_TIMESTAMP_SYNC`. Cuando el Gateway envía el epoch (4 bytes vía
ESP-NOW), el `_recv_cb` lo guarda en `g_current_packet.timestamp_s` y levanta el
bit; esta tarea solo lo registra por log.

### 5.4 `task_diag_tx` (P2, core 1) — Diagnóstico + Transmisión

Combina dos microservicios del requisito P3:

1. Cada iteración llama `SensorManager_Diagnose(s_sensor)` (sondea el bus I²C).
2. Espera **solo `EVT_TX_URGENT`** con timeout `PERIOD_DIAG_MS` (el timeout queda
   como red de seguridad). Ya **no** espera `EVT_SAMPLE_READY` → es el único emisor.
3. Al despertar, llama `EspNowManager_Send(s_espnow, &g_current_packet)`; si
   devuelve `ESP_OK`, espera la confirmación `EVT_TX_DONE` (máx. 500 ms) antes del
   siguiente envío.
4. Cierra el ciclo: `FSM_SetState(FSM_IDLE)` y registra latencia y RSSI.

> **Resultado:** exactamente **un `esp_now_send` por ciclo de muestreo**. Se eliminó
> el doble envío (periódico + urgente) que aparecía al activar una alerta (soplar el
> sensor) y que provocaba `TX FAIL` / inflaba `tx_fail_count`.

### 5.5 `task_oled` (P1, core 1) — Observer Facade

Prioridad más baja. Espera `EVT_SAMPLE_READY` con **`clearOnExit = pdFALSE`** (no
consume el bit) para no competir con `task_alert_observer` por el mismo evento. Si
el bit está activo, llama `OledManager_Render(&g_current_packet)`.

---

## 6. Componentes

### 6.1 `sensor_manager` — Singleton de sensores

Encapsula el bus I²C, el SCD41, el INA219 y el BME680, protegidos por un mutex
(`i2c_mutex`). También aloja las definiciones de las variables globales y de las
funciones FSM.

**Tipo `SensorManager_t`:** `initialized`, `i2c_error_count`, `i2c_mutex`,
`i2c_port`, `scd41_dev` (`i2c_dev_t`), `ina219_dev` (`ina219_t`), `bme680_dev` (`bme680_t`).
> Nota: en el `.c` las lecturas usan los globales estáticos `s_scd41` / `s_ina219` /
> `s_bme680`, no los miembros del struct (ver §9).

**API pública:**

| Función | Firma | Descripción |
|---------|-------|-------------|
| `SensorManager_GetInstance` | `SensorManager_t *(void)` | Devuelve la instancia única (Singleton). |
| `SensorManager_Init` | `esp_err_t (SensorManager_t *self)` | Crea el mutex, inicializa bus I²C, SCD41 e INA219; fija `node_id = 2`. Idempotente. |
| `SensorManager_ReadAll` | `esp_err_t (SensorManager_t *self)` | Lee ambos sensores bajo mutex, actualiza `g_current_packet` y publica `EVT_SAMPLE_READY` o `EVT_SENSOR_ERROR`. |
| `SensorManager_Diagnose` | `esp_err_t (SensorManager_t *self)` | Verifica respuesta de SCD41/INA219, incrementa `i2c_error_count` ante fallos. |

**Funciones internas (`static`):** `_scd41_init` (init + arranque de medición
periódica), `_ina219_init` (init del descriptor + lectura de config), `_bme680_init`
(init + oversampling + filtro IIR + perfil de calentador de gas; **no aborta** si
falla: es opcional).

> **BME680 (opcional):** se lee en modo *forced* dentro de `ReadAll` (force →
> esperar `measurement_duration` → leer resultado). Un fallo del BME680 **no**
> marca `EVT_SENSOR_ERROR` ni bloquea al resto. `SensorManager_Diagnose` **no**
> sondea el BME680 (forzar una medición ahí choca con la de `ReadAll`; ver §9).

> El bus I²C lo gestiona **i2cdev** (hace `i2c_param_config` + `i2c_driver_install`
> internamente). `SensorManager_Init` llama `i2cdev_init()` **una sola vez antes**
> de los `*_init_desc`, para crear los locks de puerto. Ya **no** se instala el
> driver legacy a mano (se eliminó la antigua `_i2c_bus_init`), lo que evita el
> doble init y el conflicto de drivers en IDF v5.3. Ver §9.4.

**Detalle de conversión:** el INA219 entrega corriente/potencia en A/W; el código
las convierte a mA/mW (`i * 1000`, `p * 1000`) antes de guardarlas.

### 6.2 `espnow_manager` — Singleton de comunicación

Gestiona WiFi STA + ESP-NOW y serializa los envíos con `tx_mutex`. Captura las
métricas experimentales (RSSI, latencia, paquetes perdidos).

**Tipo `EspNowManager_t`:** `initialized`, `tx_mutex`, `last_rssi_dbm`,
`tx_fail_count`, `tx_latency_us`, `last_tx_ms`.

**API pública:**

| Función | Firma | Descripción |
|---------|-------|-------------|
| `EspNowManager_GetInstance` | `EspNowManager_t *(void)` | Instancia única. |
| `EspNowManager_Init` | `esp_err_t (EspNowManager_t *self)` | Inicializa NVS, netif, WiFi STA, ESP-NOW; registra callbacks y añade el peer del Gateway. |
| `EspNowManager_Send` | `esp_err_t (EspNowManager_t *self, Nodo2Packet_t *pkt)` | Envío thread-safe del paquete; marca el instante de salida para medir latencia. |

**Callbacks (`static`):**

- `_send_cb(mac, status)` — al confirmarse el envío, calcula `tx_latency_us`,
  resetea/incrementa `tx_fail_count` y levanta `EVT_TX_DONE` (vía
  `...FromISR`).
- `_recv_cb(info, data, len)` — captura el RSSI desde `info->rx_ctrl->rssi`
  (único punto donde es medible) y, si recibe exactamente 4 bytes, los interpreta
  como epoch y levanta `EVT_TIMESTAMP_SYNC`.

### 6.3 `alert_engine` — Command Table

Evaluador data-driven de alertas. La lógica del evaluador nunca cambia; las
reglas viven en una tabla.

**Tipo `AlertRule_t`:** `{ const char *name; bool (*condition)(const Nodo2Packet_t*); EventBits_t event_bit; uint8_t alert_flag; }`.

**Tabla `s_table[]` (orden = prioridad de evaluación):**

| Regla | Predicado | Condición | Evento | Flag |
|-------|-----------|-----------|--------|------|
| `CO2_CRITICAL` | `_co2_crit` | CO₂ ≥ 2000 | `EVT_ALERT_CRITICAL` | 2 |
| `CO2_WARN` | `_co2_warn` | 1000 ≤ CO₂ < 2000 | `EVT_ALERT_WARN` | 1 |
| `TEMP_HIGH` | `_temp_hi` | T > 30 °C | `EVT_ALERT_WARN` | 1 |
| `HUM_HIGH` | `_hum_hi` | RH > 80 % | `EVT_ALERT_WARN` | 1 |
| `PRESS_LOW` | `_press_low` | presión < 980 hPa (y > 0) | `EVT_ALERT_WARN` | 1 |
| `AIR_QUALITY` | `_gas_bad` | gas < 10000 Ω (y > 0) | `EVT_ALERT_WARN` | 1 |
| `SENSOR_ERROR` | `_i2c_err` | `diag_i2c_errors` > 5 | `EVT_SENSOR_ERROR` | 3 |

> Nota BME680: en el canal de gas, **más Ω = aire más limpio**, por eso la alerta
> salta cuando el valor es *bajo*. El umbral `GAS_RES_MIN_OHM` debe calibrarse tras
> el warm-up del calentador (la resistencia sube durante varios minutos al arrancar).

**API:** `uint8_t AlertEngine_Evaluate(Nodo2Packet_t *pkt)` — recorre la tabla,
**se detiene en la primera coincidencia** (`break`), publica el bit
correspondiente, escribe `pkt->alert_flag` y lo devuelve. Si ninguna regla
coincide, limpia `EVT_ALL_ALERTS` y devuelve 0.

> Implicación del `break`: solo se reporta la alerta de mayor prioridad por ciclo;
> el orden de la tabla define qué gana cuando varias condiciones son ciertas.

### 6.4 `oled_manager` — Facade del display (⚠️ stub)

Encapsula el formato de las tres líneas de la pantalla SSD1306 128×32.

**API:** `OledManager_Init(void)`, `OledManager_Render(const Nodo2Packet_t*)`,
`OledManager_ShowError(const char *msg)`.

`Render` formatea tres líneas (CO₂; T/H; corriente + estado OK/ALRT) y `ShowError`
muestra un mensaje de error. **Actualmente el driver real está comentado**: las
llamadas `ssd1306_*` y el `#include "ssd1306.h"` están deshabilitados, así que el
contenido solo se emite por `ESP_LOGI/ESP_LOGE` (ver §9).

### 6.5 `nodo2_common` — cabecera común

Componente sin fuentes (`INCLUDE_DIRS "."`). Exporta `nodo2_types.h` a todos los
demás. Es la única dependencia común de los cuatro managers.

### 6.6 Dependencias externas (`managed_components`)

| Componente | Uso |
|-----------|-----|
| `espressif/esp-now` (`==2.*`) | Pila ESP-NOW |
| `esp-idf-lib/scd4x` (`^1.0.4`) | Driver del SCD41 |
| `esp-idf-lib/ina219` (`*`) | Driver del INA219 |
| `esp-idf-lib/bme680` (`*`) | Driver del BME680 (temp/hum/presión/gas) |
| `esp-idf-lib/i2cdev` | Capa I²C que usan los drivers `esp-idf-lib` |
| `esp-idf-lib/esp_idf_lib_helpers` | Dependencia transitiva |
| `espressif/cmake_utilities` | Utilidades de build |

---

## 7. Flujo de ejecución

### 7.1 Arranque (`app_main`)

1. Crea el EventGroup `g_node_events` (`configASSERT` de no-NULL).
2. `FSM_SetState(FSM_INIT)`.
3. Obtiene los Singletons e inicializa: `SensorManager_Init`,
   `EspNowManager_Init`, `OledManager_Init` (todos bajo `ESP_ERROR_CHECK`).
4. `FSM_SetState(FSM_IDLE)`.
5. Crea las 5 tareas con `xTaskCreatePinnedToCore`.

### 7.2 Ciclo normal de medición

```
sampling(P4): FSM=SAMPLING → ReadAll() ─► publica EVT_SAMPLE_READY
                                              │
        ┌─────────────────────────────────────┼───────────────────────────┐
        ▼                                       ▼                           ▼
alert_observer(P5)                       diag_tx(P2)                   oled(P1)
 FSM=EVALUATING                          Diagnose() + Send()          Render()
 AlertEngine_Evaluate()                  espera EVT_TX_DONE
 FSM=TRANSMITTING                        FSM=IDLE  ◄── cierra el ciclo
 si flag>0 → EVT_TX_URGENT
```

### 7.3 Camino de error

Si `SensorManager_ReadAll` falla, publica `EVT_SENSOR_ERROR` →
`task_alert_observer` lleva la FSM a `FSM_ERROR`, muestra el error, espera y
vuelve a `FSM_IDLE`. La regla `SENSOR_ERROR` de la tabla también marca flag = 3
cuando `diag_i2c_errors` > 5.

### 7.4 Métricas experimentales (requisito P3)

| Métrica | Dónde se mide |
|---------|---------------|
| RSSI | `_recv_cb → rx_ctrl->rssi` (EspNowManager) |
| Latencia TX | `esp_timer_get_time()` antes/después del envío |
| Consumo | INA219 → `current_ma`, `power_mw` |
| Pérdida de paquetes | `tx_fail_count` en EspNowManager |
| Diagnóstico de bus | `SensorManager_Diagnose()` |

---

## 8. Compilación y carga

```bash
idf.py set-target esp32      # primera vez
idf.py menuconfig            # opcional
idf.py build
idf.py -p <PUERTO> flash monitor   # salir del monitor: Ctrl-]
```

**Antes de la primera carga real**, ajustar en `nodo2_types.h`:

- `GATEWAY_MAC` → la MAC real del Gateway.
- Verificar que SDA/SCL coincidan con el cableado del prototipo.

---

## 9. Discrepancias y pendientes

Puntos donde el código que se ejecuta difiere de los comentarios, del documento de
contexto o del diseño original. Útil como lista de "deuda técnica" a corregir.

### 9.1 Comentarios / documentación desactualizados

1. **`SensorManager_Diagnose` no usa `i2c_master_probe()`.** La tabla de métricas
   en `app_main.c` y los comentarios dicen que el diagnóstico se hace con
   `i2c_master_probe()`. En realidad hace **lecturas funcionales** (`scd4x_read_measurement`,
   `ina219_get_*`) y cuenta los fallos. Funciona, pero la documentación interna
   miente sobre el mecanismo.
2. **Tamaño del paquete.** El diseño base eran **34 bytes**; al integrar el BME680
   se añadieron `pressure_hpa` (4) y `gas_resistance` (4) → ahora **42 bytes**
   (verificado con `sizeof`). El `Contexto_nodo02.txt` menciona "≈44 bytes"
   (aproximado). Cualquier cambio aquí debe sincronizarse con el Gateway.
3. **El `README.md` es el del ejemplo ESP-NOW de Espressif**, no describe el Nodo
   02. Conviene reemplazarlo (o enlazar a este documento).

### 9.2 OLED sin driver real (stub)

4. **`oled_manager.c` no controla la pantalla.** El `#include "ssd1306.h"` y todas
   las llamadas `ssd1306_*` están comentadas; el componente
   `nopnop2002/esp-idf-ssd1306` **no está** en `managed_components` ni declarado
   como dependencia. Hoy `Render`/`ShowError` solo emiten `ESP_LOG`. Para tener
   display físico hay que añadir el componente y descomentar el código.

### 9.3 Código muerto / legado del ejemplo

5. **`main/espnow_example_main.c`, `main/espnow_example.h` y
   `main/Kconfig.projbuild`** son restos de la plantilla *ESPNOW Example*. No se
   compilan (no están en `SRCS`) y no se usan. Se pueden eliminar para reducir
   confusión.

### 9.4 Posibles problemas funcionales (revisar)

6. **Doble inicialización del bus I²C — CORREGIDO.** Antes `_i2c_bus_init()`
   instalaba el driver legacy y además `i2cdev` gestionaba el mismo puerto, lo que
   provocaba en runtime: en IDF v5.3 el panic `CONFLICT! driver_ng`, y en v5.2 un
   `register device: INVALID_STATE` + `assert xQueueSemaphoreTake` (mutex nulo)
   porque `i2cdev_init()` quedaba dentro de `_scd41_init()` y no siempre corría
   antes del INA219. **Arreglo aplicado:** se eliminó `_i2c_bus_init()` y ahora
   `SensorManager_Init()` llama `i2cdev_init()` una sola vez antes de los
   `*_init_desc`; el bus lo instala i2cdev. Si las lecturas fallan tras esto, ya es
   hardware (cableado / pull-ups en SDA-SCL / direcciones).
7. **Miembros de struct sin usar.** `SensorManager_t.scd41_dev`, `.ina219_dev` y
   `.bme680_dev` están declarados pero el `.c` opera sobre los estáticos
   `s_scd41` / `s_ina219` / `s_bme680`. Unificar (usar los del struct, coherente
   con el patrón Singleton) o eliminarlos.

   **7b. Diagnóstico forzaba medición del BME680 — CORREGIDO.** `SensorManager_Diagnose`
   llamaba `bme680_force_measurement()` y nunca leía el resultado; eso dejaba el
   sensor "ocupado" y el siguiente `ReadAll` fallaba con `Measurement is already
   running`, congelando T/H/P/gas en el primer valor. **Arreglo:** el BME680 ya no
   se sondea en `Diagnose`; solo se mide y consume en `ReadAll`. Regla general: con
   sensores en modo *forced*, un único punto debe disparar y leer la medición.
8. **Carrera por `EVT_SAMPLE_READY` / doble envío — CORREGIDO.** Antes
   `task_alert_observer` (P5) y `task_diag_tx` (P2) esperaban el mismo bit con
   `clearOnExit = pdTRUE`, y en alerta se disparaban **dos** `esp_now_send`
   seguidos (periódico + urgente) → el segundo fallaba con `TX FAIL` (visible al
   soplar el sensor). **Arreglo aplicado:** `task_alert_observer` levanta
   `EVT_TX_URGENT` **siempre** (1 vez por ciclo) y `task_diag_tx` espera **solo**
   ese bit → un único emisor, un envío por ciclo, esperando `EVT_TX_DONE` antes del
   siguiente. `task_oled` sigue leyendo `EVT_SAMPLE_READY` con `clearOnExit=pdFALSE`,
   sin conflicto.
9. **`EVT_ALERT_WARN` / `EVT_ALERT_CRITICAL` se publican pero ninguna tarea los
   espera** (solo se limpian vía `EVT_ALL_ALERTS`). La reacción a alertas se hace
   por `alert_flag` + `EVT_TX_URGENT`. Son bits informativos; documentado para que
   no se asuma que disparan un Observer.
10. **`GATEWAY_MAC` es un placeholder** (`24:6F:28:AA:BB:FF`). Sin la MAC real, el
    envío unicast no llega al Gateway.
11. **`timestamp_s` depende de que el Gateway envíe 4 bytes** de epoch por ESP-NOW;
    mientras no lo haga, queda en 0.

### 9.5 Limpieza menor

12. **`sensor_manager/CMakeLists.txt`** repite `driver` dos veces en `REQUIRES`;
    inofensivo, pero se puede limpiar.

---

## Apéndice — Mapa rápido función → archivo

| Símbolo | Archivo |
|---------|---------|
| `app_main` | `main/app_main.c` |
| `task_alert_observer`, `task_sensor_sampling`, `task_timestamp`, `task_diag_tx`, `task_oled` | `main/app_main.c` |
| `FSM_SetState`, `FSM_GetState`, `FSM_StateName` | `components/sensor_manager/sensor_manager.c` |
| `SensorManager_*`, `_i2c_bus_init`, `_scd41_init`, `_ina219_init` | `components/sensor_manager/sensor_manager.c` |
| `EspNowManager_*`, `_send_cb`, `_recv_cb` | `components/espnow_manager/espnow_manager.c` |
| `AlertEngine_Evaluate`, predicados `_co2_*`/`_temp_hi`/`_hum_hi`/`_i2c_err` | `components/alert_engine/alert_engine.c` |
| `OledManager_*` | `components/oled_manager/oled_manager.c` |
| `Nodo2Packet_t`, `NodeFSMState_t`, bits `EVT_*`, constantes | `components/nodo2_common/nodo2_types.h` |
