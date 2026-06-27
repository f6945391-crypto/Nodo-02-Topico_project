/* ====================================================================
 * oled_manager.c — Implementacion de la Facade OLED (SSD1306 128x32)
 *
 * INTEGRACION CON i2cdev (esp-idf-lib):
 *   El bus I2C de este proyecto lo gestiona la libreria i2cdev (el mismo
 *   stack que usan SCD41 / INA219 / BME680). Por eso NO se usa la libreria
 *   nopnop2002 (instala su propio driver I2C y chocaria con i2cdev en
 *   IDF v5.x: "i2c driver already installed").
 *
 *   En su lugar, el SSD1306 se maneja como un dispositivo i2cdev mas:
 *   se comparte el port-lock del bus, evitando colisiones con los sensores.
 *
 *   Control byte SSD1306:  0x00 = comandos,  0x40 = datos GDDRAM.
 * ==================================================================== */
#include "oled_manager.h"
#include "esp_log.h"
#include "i2cdev.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "OledMgr";

#define OLED_WIDTH      128
#define OLED_HEIGHT     32
#define OLED_PAGES      (OLED_HEIGHT / 8)   /* 4 paginas de 8 px */
#define OLED_CTRL_CMD   0x00
#define OLED_CTRL_DATA  0x40
#define OLED_CHAR_W     6                    /* 5 px glifo + 1 px espacio */

static i2c_dev_t s_dev = {0};
static bool      s_ready = false;

/* --------------------------------------------------------------------
 * Fuente 5x7 ASCII 0x20..0x7F — column-major, bit0 = fila superior.
 * Tabla clasica "font5x7" (compatible con Adafruit GFX glcdfont).
 * ------------------------------------------------------------------ */
static const uint8_t FONT5x7[96][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* 0x20 space */
    {0x00,0x00,0x5F,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* $ */
    {0x23,0x13,0x08,0x64,0x62}, /* % */
    {0x36,0x49,0x55,0x22,0x50}, /* & */
    {0x00,0x05,0x03,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14}, /* * */
    {0x08,0x08,0x3E,0x08,0x08}, /* + */
    {0x00,0x50,0x30,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08}, /* - */
    {0x00,0x60,0x60,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14}, /* = */
    {0x00,0x41,0x22,0x14,0x08}, /* > */
    {0x02,0x01,0x51,0x09,0x06}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E}, /* @ */
    {0x7E,0x11,0x11,0x11,0x7E}, /* A */
    {0x7F,0x49,0x49,0x49,0x36}, /* B */
    {0x3E,0x41,0x41,0x41,0x22}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C}, /* D */
    {0x7F,0x49,0x49,0x49,0x41}, /* E */
    {0x7F,0x09,0x09,0x09,0x01}, /* F */
    {0x3E,0x41,0x49,0x49,0x7A}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F}, /* H */
    {0x00,0x41,0x7F,0x41,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01}, /* J */
    {0x7F,0x08,0x14,0x22,0x41}, /* K */
    {0x7F,0x40,0x40,0x40,0x40}, /* L */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E}, /* O */
    {0x7F,0x09,0x09,0x09,0x06}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46}, /* R */
    {0x46,0x49,0x49,0x49,0x31}, /* S */
    {0x01,0x01,0x7F,0x01,0x01}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F}, /* V */
    {0x3F,0x40,0x38,0x40,0x3F}, /* W */
    {0x63,0x14,0x08,0x14,0x63}, /* X */
    {0x07,0x08,0x70,0x08,0x07}, /* Y */
    {0x61,0x51,0x49,0x45,0x43}, /* Z */
    {0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20}, /* \ */
    {0x00,0x41,0x41,0x7F,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04}, /* ^ */
    {0x40,0x40,0x40,0x40,0x40}, /* _ */
    {0x00,0x01,0x02,0x04,0x00}, /* ` */
    {0x20,0x54,0x54,0x54,0x78}, /* a */
    {0x7F,0x48,0x44,0x44,0x38}, /* b */
    {0x38,0x44,0x44,0x44,0x20}, /* c */
    {0x38,0x44,0x44,0x48,0x7F}, /* d */
    {0x38,0x54,0x54,0x54,0x18}, /* e */
    {0x08,0x7E,0x09,0x01,0x02}, /* f */
    {0x0C,0x52,0x52,0x52,0x3E}, /* g */
    {0x7F,0x08,0x04,0x04,0x78}, /* h */
    {0x00,0x44,0x7D,0x40,0x00}, /* i */
    {0x20,0x40,0x44,0x3D,0x00}, /* j */
    {0x7F,0x10,0x28,0x44,0x00}, /* k */
    {0x00,0x41,0x7F,0x40,0x00}, /* l */
    {0x7C,0x04,0x18,0x04,0x78}, /* m */
    {0x7C,0x08,0x04,0x04,0x78}, /* n */
    {0x38,0x44,0x44,0x44,0x38}, /* o */
    {0x7C,0x14,0x14,0x14,0x08}, /* p */
    {0x08,0x14,0x14,0x18,0x7C}, /* q */
    {0x7C,0x08,0x04,0x04,0x08}, /* r */
    {0x48,0x54,0x54,0x54,0x20}, /* s */
    {0x04,0x3F,0x44,0x40,0x20}, /* t */
    {0x3C,0x40,0x40,0x20,0x7C}, /* u */
    {0x1C,0x20,0x40,0x20,0x1C}, /* v */
    {0x3C,0x40,0x30,0x40,0x3C}, /* w */
    {0x44,0x28,0x10,0x28,0x44}, /* x */
    {0x0C,0x50,0x50,0x50,0x3C}, /* y */
    {0x44,0x64,0x54,0x4C,0x44}, /* z */
    {0x00,0x08,0x36,0x41,0x00}, /* { */
    {0x00,0x00,0x7F,0x00,0x00}, /* | */
    {0x00,0x41,0x36,0x08,0x00}, /* } */
    {0x08,0x08,0x2A,0x1C,0x08}, /* ~ */
    {0x08,0x1C,0x2A,0x08,0x08}, /* 0x7F */
};

/* Secuencia de inicializacion SSD1306 128x32, modo de pagina (0x20,0x02) */
static const uint8_t s_init_seq[] = {
    0xAE,             /* display OFF                  */
    0xD5, 0x80,       /* clock div / freq             */
    0xA8, 0x1F,       /* multiplex = 31 (32 filas)    */
    0xD3, 0x00,       /* display offset = 0           */
    0x40,             /* start line = 0               */
    0x8D, 0x14,       /* charge pump ON               */
    0x20, 0x02,       /* memory mode = page           */
    0xA1,             /* segment remap                */
    0xC8,             /* COM scan direction descend   */
    0xDA, 0x02,       /* COM pins (128x32)            */
    0x81, 0x8F,       /* contraste                    */
    0xD9, 0xF1,       /* pre-charge                   */
    0xDB, 0x40,       /* VCOMH deselect               */
    0xA4,             /* resume a contenido de RAM    */
    0xA6,             /* display normal (no inverso)  */
    0x2E,             /* desactiva scroll             */
    0xAF,             /* display ON                   */
};

/* -------- Primitivas I2C (a traves de i2cdev) -------- */
static esp_err_t oled_cmd(const uint8_t *cmds, size_t n) {
    uint8_t ctrl = OLED_CTRL_CMD;
    esp_err_t r;
    I2C_DEV_TAKE_MUTEX(&s_dev);
    r = i2c_dev_write(&s_dev, &ctrl, 1, cmds, n);
    I2C_DEV_GIVE_MUTEX(&s_dev);
    return r;
}

static esp_err_t oled_data(const uint8_t *data, size_t n) {
    uint8_t ctrl = OLED_CTRL_DATA;
    esp_err_t r;
    I2C_DEV_TAKE_MUTEX(&s_dev);
    r = i2c_dev_write(&s_dev, &ctrl, 1, data, n);
    I2C_DEV_GIVE_MUTEX(&s_dev);
    return r;
}

/* Escribe una linea de texto en la pagina dada (0..3). Rellena con ceros
 * el resto de la fila, por lo que tambien borra el contenido previo. */
static esp_err_t oled_text(uint8_t page, const char *s) {
    if (page >= OLED_PAGES) return ESP_ERR_INVALID_ARG;
    uint8_t set[3] = { (uint8_t)(0xB0 | page), 0x00, 0x10 }; /* pagina, col=0 */
    esp_err_t r = oled_cmd(set, sizeof(set));
    if (r != ESP_OK) return r;

    uint8_t buf[OLED_WIDTH];
    size_t col = 0;
    for (size_t i = 0; s && s[i] && (col + OLED_CHAR_W) <= OLED_WIDTH; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c > 0x7F) c = 0x20;
        const uint8_t *g = FONT5x7[c - 0x20];
        for (int k = 0; k < 5; k++) buf[col++] = g[k];
        buf[col++] = 0x00;                 /* espacio entre caracteres */
    }
    while (col < OLED_WIDTH) buf[col++] = 0x00;   /* limpia el resto */
    return oled_data(buf, OLED_WIDTH);
}

static esp_err_t oled_clear(void) {
    uint8_t zeros[OLED_WIDTH];
    memset(zeros, 0, sizeof(zeros));
    for (uint8_t p = 0; p < OLED_PAGES; p++) {
        uint8_t set[3] = { (uint8_t)(0xB0 | p), 0x00, 0x10 };
        esp_err_t r = oled_cmd(set, sizeof(set));
        if (r != ESP_OK) return r;
        r = oled_data(zeros, sizeof(zeros));
        if (r != ESP_OK) return r;
    }
    return ESP_OK;
}

/* ==================================================================== */
esp_err_t OledManager_Init(void) {
#if !ENABLE_OLED
    return ESP_OK;
#endif
    /* El bus I2C ya fue inicializado por SensorManager (i2cdev_init()).
     * Aqui solo se registra el SSD1306 como un dispositivo i2cdev mas. */
    s_dev.port                 = I2C_PORT;
    s_dev.addr                 = OLED_I2C_ADDR;
    s_dev.cfg.sda_io_num       = I2C_SDA_PIN;
    s_dev.cfg.scl_io_num       = I2C_SCL_PIN;
    s_dev.cfg.master.clk_speed = I2C_FREQ_HZ;

    esp_err_t r = i2c_dev_create_mutex(&s_dev);
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "create_mutex fallo: %s — OLED deshabilitado", esp_err_to_name(r));
        s_ready = false;
        return ESP_OK;          /* no abortar el nodo por el display */
    }

    /* Confirma presencia fisica antes de configurar */
    if (i2c_dev_check_present(&s_dev) != ESP_OK) {
        ESP_LOGW(TAG, "SSD1306 no responde en 0x%02X — OLED deshabilitado", OLED_I2C_ADDR);
        s_ready = false;
        return ESP_OK;
    }

    r = oled_cmd(s_init_seq, sizeof(s_init_seq));
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "init I2C fallo: %s — OLED deshabilitado", esp_err_to_name(r));
        s_ready = false;
        return ESP_OK;
    }
    oled_clear();
    s_ready = true;
    ESP_LOGI(TAG, "OledManager OK (SSD1306 128x32 @ 0x%02X)", OLED_I2C_ADDR);
    return ESP_OK;
}

void OledManager_Render(const Nodo2Packet_t *pkt) {
#if !ENABLE_OLED
    return;
#endif
    char r0[22], r1[22], r2[22];
    snprintf(r0, sizeof(r0), "CO2: %4d ppm",  pkt->co2_ppm);
    snprintf(r1, sizeof(r1), "T:%.1f H:%.0f%%", pkt->temperature_c, pkt->humidity_rh);
    if (pkt->alert_flag > 0)
        snprintf(r2, sizeof(r2), "I:%.1fmA [!ALRT]", pkt->current_ma);
    else
        snprintf(r2, sizeof(r2), "I:%.1fmA  OK",     pkt->current_ma);

    if (s_ready) {
        oled_text(0, r0);
        oled_text(1, r1);
        oled_text(2, r2);
    }
    ESP_LOGI(TAG, "OLED | %s | %s | %s%s",
             r0, r1, r2, s_ready ? "" : "  (SIN PANEL)");
}

void OledManager_ShowError(const char *msg) {
#if !ENABLE_OLED
    return;
#endif
    if (s_ready) {
        oled_text(0, "!! ERROR !!");
        oled_text(1, msg ? msg : "");
        oled_text(2, "");
        oled_text(3, "");
    }
    ESP_LOGE(TAG, "OLED ERROR: %s", msg ? msg : "");
}

esp_err_t OledManager_Probe(void) {
#if !ENABLE_OLED
    return ESP_OK;
#endif
    if (s_dev.addr == 0) return ESP_ERR_INVALID_STATE;  /* Init aun no corrio */
    return i2c_dev_check_present(&s_dev);
}
