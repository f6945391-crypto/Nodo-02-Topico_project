# Caso de estudio — Integración del sensor BME680 en el Nodo 02

> Documento de diseño. Describe qué es el BME680 y cómo encajaría en la
> arquitectura ya existente del Nodo 02 (Singleton `SensorManager` + i2cdev +
> FSM + EventGroup + Command Table), reutilizando los mismos patrones que SCD41
> e INA219.
>
> **ESTADO: IMPLEMENTADO Y VALIDADO (tag `v0.1.0`).** El BME680 ya está integrado
> en el proyecto y leyendo datos reales (temperatura, humedad, presión y
> resistencia de gas). Notas de la puesta en marcha:
> - Dirección real usada: confirmar **0x76 vs 0x77** según el pin SDO del módulo;
>   y **CS → VCC** para forzar modo I²C (si CS queda al aire arranca en SPI y no
>   responde por I²C).
> - El BME680 se lee en modo *forced* **solo** en `ReadAll`; el diagnóstico NO
>   debe forzar mediciones (causaba `Measurement is already running`).
> - El canal de gas necesita warm-up: la resistencia sube durante varios minutos;
>   calibrar `GAS_RES_MIN_OHM` tras estabilizar (más Ω = aire más limpio).

---

## 1. ¿Qué es el BME680?

El **BME680** de Bosch Sensortec es un sensor ambiental integrado (4-en-1) en un
solo encapsulado, pensado para calidad de aire y monitoreo ambiental:

| Magnitud | Rango | Precisión típica |
|----------|-------|------------------|
| Temperatura | −40 a +85 °C | ±0.5–1.0 °C |
| Humedad relativa | 0–100 %RH | ±3 %RH |
| Presión barométrica | 300–1100 hPa | ±0.6 hPa |
| Gas (resistencia VOC) | — | resistencia en Ω que varía con compuestos orgánicos volátiles |

Características clave:

- **Interfaz I²C** (también SPI). Direcciones I²C: **0x76** (SDO→GND) o **0x77**
  (SDO→VDD, valor por defecto en muchos módulos).
- Alimentación **1.71–3.6 V** → compatible con los 3.3 V del ESP32.
- Bajo consumo, modo *forced* (una medición bajo demanda) ideal para nodos a
  batería.

### 1.1 Diferencia importante frente al SCD41 (CO₂)

El BME680 **no mide CO₂ real**. Su canal de "gas" entrega una **resistencia
óhmica** que cambia ante VOCs (compuestos orgánicos volátiles). A partir de esa
resistencia, la librería propietaria de Bosch **BSEC** calcula un índice de
calidad de aire (**IAQ**) y un **eCO₂ estimado** — pero es una estimación, no una
medición NDIR como la del SCD41.

Implicación para este proyecto: el Nodo 02 está definido como **nodo de CO₂** con
SCD41 (medición directa por espectroscopía fotoacústica). El BME680 **complementa**
(presión + VOC/IAQ + temp/humedad redundante), **no reemplaza** la medición real
de CO₂. Hay dos escenarios de uso:

- **Complemento:** SCD41 sigue dando CO₂ real; BME680 añade presión y un índice
  de calidad de aire por VOC.
- **Sustituto de bajo costo:** si se quita el SCD41, el BME680 da temp/humedad +
  un eCO₂ estimado (vía BSEC), con menor exactitud en CO₂.

---

## 2. Encaje en la arquitectura actual

La gran ventaja: el BME680 **usa el mismo stack que ya tienes**. El driver de
`esp-idf-lib` (`esp-idf-lib/bme680`) se apoya en **i2cdev**, exactamente igual
que `scd4x` e `ina219`. Por tanto se integra sin cambiar la arquitectura: es "un
dispositivo I²C más" gestionado por el Singleton `SensorManager`.

```
SensorManager (Singleton + i2c_mutex)
   ├── SCD41   (i2cdev)   0x62   → CO2 / T / H
   ├── INA219  (i2cdev)   0x40   → V / I / P
   └── BME680  (i2cdev)   0x76/0x77 → T / H / Presión / Gas (NUEVO)
        ↓
   g_current_packet  →  EventGroup (EVT_SAMPLE_READY)  →  Observers
```

Reutiliza los cinco patrones ya documentados (ver `DOCUMENTACION_NODO02.md`):
Singleton, Subject-Observer, FSM, Command Table y Facade. No se crea ningún
componente nuevo: todo vive dentro de `sensor_manager`.

---

## 3. Pasos de integración

### 3.1 Dependencia (manifiesto)

En `main/idf_component.yml`, añadir junto a las demás:

```yaml
dependencies:
  espressif/esp-now: ==2.*
  esp-idf-lib/scd4x: ^1.0.4
  esp-idf-lib/ina219: '*'
  esp-idf-lib/bme680: '*'        # <-- NUEVO
```

Registro del componente: https://components.espressif.com/components/esp-idf-lib/bme680
· Repo: https://github.com/UncleRus/esp-idf-lib (carpeta `components/bme680`)

> Como `bme680` también depende de `i2cdev`, no hay conflicto: comparte la misma
> instancia de bus ya inicializada con `i2cdev_init()` en `SensorManager_Init()`.

### 3.2 Constantes y flag (`nodo2_common/nodo2_types.h`)

Siguiendo el patrón de los `ENABLE_*` ya existentes:

```c
/* ---- Direcciones I2C ---- */
#define BME680_I2C_ADDR      0x76   /* 0x77 si SDO va a VDD */

/* ---- Flags de instanciacion ---- */
#define ENABLE_BME680        1      /* 0 = deshabilitado sin romper compilacion */

/* ---- Umbrales de alerta (ejemplos) ---- */
#define PRESS_MIN_HPA        980.0f
#define GAS_RES_MIN_OHM      10000  /* por debajo => aire degradado (ajustar) */
```

Y ampliar el paquete `Nodo2Packet_t` (recordar que es `__attribute__((packed))`;
añadir campos cambia su tamaño — hay que reflejarlo en el Gateway):

```c
typedef struct {
    ...
    float    pressure_hpa;      /* BME680 — presion barometrica [hPa]   */
    uint32_t gas_resistance;    /* BME680 — resistencia de gas [Ohm]    */
    ...
} __attribute__((packed)) Nodo2Packet_t;
```

> Importante: cualquier cambio en `Nodo2Packet_t` debe **sincronizarse con el
> Gateway**, que deserializa los mismos bytes. Documentar el nuevo tamaño.

### 3.3 SensorManager (`sensor_manager.c/.h`)

En el `.h`, añadir el descriptor al struct (coherente con el patrón Singleton):

```c
#include "bme680.h"
typedef struct {
    ...
    bme680_t bme680_dev;   /* o un static s_bme680, como ya hace el .c */
} SensorManager_t;
```

En el `.c`, un `_bme680_init()` análogo a `_scd41_init()` / `_ina219_init()`:

```c
static bme680_t s_bme680 = {0};

static esp_err_t _bme680_init(void) {
#if ENABLE_BME680
    memset(&s_bme680, 0, sizeof(s_bme680));
    ESP_RETURN_ON_ERROR(bme680_init_desc(&s_bme680, BME680_I2C_ADDR,
                        I2C_PORT, I2C_SDA_PIN, I2C_SCL_PIN), TAG, "init_desc");
    ESP_RETURN_ON_ERROR(bme680_init_sensor(&s_bme680), TAG, "init_sensor");

    /* Oversampling + filtro + heater para el canal de gas */
    bme680_set_oversampling_rates(&s_bme680, BME680_OSR_4X, BME680_OSR_2X, BME680_OSR_2X);
    bme680_set_filter_size(&s_bme680, BME680_IIR_SIZE_3);
    bme680_set_heater_profile(&s_bme680, 0, 320, 150);  /* 320°C, 150 ms */
    bme680_use_heater_profile(&s_bme680, 0);

    ESP_LOGI(TAG, "BME680 iniciado");
    return ESP_OK;
#else
    return ESP_OK;
#endif
}
```

Llamarlo en `SensorManager_Init()` después de `i2cdev_init()` (que ya está
centralizado), igual que los otros, **sin** `ESP_ERROR_CHECK` rígido si quieres
que el nodo arranque aunque falte el sensor:

```c
ESP_ERROR_CHECK(i2cdev_init());
_scd41_init();
_ina219_init();
if (_bme680_init() != ESP_OK)
    ESP_LOGW(TAG, "BME680 no disponible, continuo sin el");
```

En `SensorManager_ReadAll()`, bajo el `i2c_mutex`, añadir el bloque de lectura
(modo *forced*, una medición):

```c
#if ENABLE_BME680
{
    bme680_values_float_t v;
    if (bme680_force_measurement(&s_bme680) == ESP_OK) {
        uint32_t dur = 0;
        bme680_get_measurement_duration(&s_bme680, &dur);
        vTaskDelay(dur);
        if (bme680_get_results_float(&s_bme680, &v) == ESP_OK) {
            pkt.temperature_c = v.temperature;   /* o promediar con SCD41 */
            pkt.humidity_rh   = v.humidity;
            pkt.pressure_hpa  = v.pressure;
            pkt.gas_resistance = (uint32_t)v.gas_resistance;
        } else { self->i2c_error_count++; ok = false; }
    }
}
#endif
```

### 3.4 Motor de alertas (`alert_engine.c`)

Como es una **Command Table**, solo se agregan filas — no se toca el evaluador:

```c
static bool _press_low(const Nodo2Packet_t *p) { return p->pressure_hpa < PRESS_MIN_HPA; }
static bool _gas_bad  (const Nodo2Packet_t *p) { return p->gas_resistance > 0 && p->gas_resistance < GAS_RES_MIN_OHM; }

static const AlertRule_t s_table[] = {
    { "CO2_CRITICAL", _co2_crit, EVT_ALERT_CRITICAL, 2 },
    ...
    { "PRESS_LOW",    _press_low, EVT_ALERT_WARN,    1 },   /* NUEVO */
    { "AIR_QUALITY",  _gas_bad,   EVT_ALERT_WARN,    1 },   /* NUEVO */
};
```

### 3.5 OLED (`oled_manager.c`)

Añadir la presión / índice de gas a `OledManager_Render()` (cuando se implemente
el driver real; hoy es stub). Sin cambios estructurales.

---

## 4. Consideraciones de hardware

- **Direcciones distintas:** SCD41 (0x62), INA219 (0x40), BME680 (0x76/0x77) → no
  hay colisión en el bus compartido. Verifica el pin SDO del módulo para saber si
  es 0x76 o 0x77 y ajusta `BME680_I2C_ADDR`.
- **Pull-ups:** el mismo bus que ya usas. Con las dos resistencias de 10 kΩ en
  SDA y SCL (a 3.3 V) basta para los tres dispositivos.
- **Calentador de gas:** el canal VOC enciende un micro-calentador (~320 °C por
  ~150 ms por medición). Consume más; a batería, conviene leerlo con menor
  frecuencia que temp/presión.
- **Estabilización del gas:** la resistencia de gas tarda en estabilizarse
  (minutos/horas tras encender). Para IAQ útil se recomienda la librería **BSEC**
  de Bosch (binaria, licencia propia) — más pesada y no incluida en esp-idf-lib.

---

## 5. Resumen

El BME680 se integra **sin cambiar la arquitectura**: es un dispositivo i2cdev
más dentro del Singleton `SensorManager`, con su flag `ENABLE_BME680`, su bloque
en `ReadAll`, campos nuevos en `Nodo2Packet_t` y filas extra en la tabla de
alertas. Aporta **presión barométrica** y un **indicador de calidad de aire por
VOC**, pero **no sustituye la medición real de CO₂ del SCD41** (su "CO₂" sería
estimado vía BSEC). Encaja de forma natural porque comparte el mismo driver base
(i2cdev), el mismo bus y los mismos patrones de diseño del proyecto.
