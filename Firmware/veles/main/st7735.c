#include "lcd.h"
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pins.h"

#define LCD_HOST        SPI3_HOST
#define CHUNK_LINES     16
#define CHUNK_BYTES     (LCD_W * CHUNK_LINES * 2)

#define DELAY_FLAG      0x80

/* MADCTL for each rotation (MY 0x80, MX 0x40, MV 0x20), plus colour order */
static const uint8_t madctl_rot[4] = {0xC0, 0xA0, 0x00, 0x60};
#define MADCTL_VALUE    (madctl_rot[ST7735_ROTATION & 3] | (ST7735_BGR ? 0x08 : 0x00))
#if ST7735_ROTATION & 1
#define OFF_X ST7735_Y_OFFSET   /* MV swaps rows and columns */
#define OFF_Y ST7735_X_OFFSET
#else
#define OFF_X ST7735_X_OFFSET
#define OFF_Y ST7735_Y_OFFSET
#endif

typedef struct {
    uint8_t cmd;
    uint8_t len;        /* data bytes; DELAY_FLAG set = wait `delay_ms` after */
    uint8_t data[16];
    uint16_t delay_ms;
} lcd_cmd_t;

/* ST7735S init for 1.8" 128x160 modules (Adafruit "INITR" family). */
static const lcd_cmd_t init_seq[] = {
    {0x01, DELAY_FLAG, {0}, 150},                                   /* SWRESET */
    {0x11, DELAY_FLAG, {0}, 255},                                   /* SLPOUT */
    {0xB1, 3, {0x01, 0x2C, 0x2D}, 0},                               /* FRMCTR1 */
    {0xB2, 3, {0x01, 0x2C, 0x2D}, 0},                               /* FRMCTR2 */
    {0xB3, 6, {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D}, 0},             /* FRMCTR3 */
    {0xB4, 1, {0x07}, 0},                                           /* INVCTR */
    {0xC0, 3, {0xA2, 0x02, 0x84}, 0},                               /* PWCTR1 */
    {0xC1, 1, {0xC5}, 0},                                           /* PWCTR2 */
    {0xC2, 2, {0x0A, 0x00}, 0},                                     /* PWCTR3 */
    {0xC3, 2, {0x8A, 0x2A}, 0},                                     /* PWCTR4 */
    {0xC4, 2, {0x8A, 0xEE}, 0},                                     /* PWCTR5 */
    {0xC5, 1, {0x0E}, 0},                                           /* VMCTR1 */
    {ST7735_INVERT ? 0x21 : 0x20, 0, {0}, 0},                       /* INVON / INVOFF */
    {0x36, 1, {0}, 0},                                              /* MADCTL, value set in lcd_init */
    {0x3A, 1, {0x05}, 0},                                           /* COLMOD 16-bit */
    {0xE0, 16, {0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D,
                0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10}, 0}, /* GMCTRP1 */
    {0xE1, 16, {0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D,
                0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10}, 0}, /* GMCTRN1 */
    {0x13, DELAY_FLAG, {0}, 10},                                    /* NORON */
    {0x29, DELAY_FLAG, {0}, 100},                                   /* DISPON */
};

static spi_device_handle_t lcd = NULL;
static uint8_t *dma_buf = NULL;

static void IRAM_ATTR pre_cb(spi_transaction_t *t) {
    gpio_set_level(LCD_PIN_DC, (int)(intptr_t)t->user);
}

static void lcd_cmd(uint8_t cmd) {
    spi_transaction_t t = {
        .length = 8,
        .tx_data = {cmd},
        .flags = SPI_TRANS_USE_TXDATA,
        .user = (void *)0,
    };
    spi_device_transmit(lcd, &t);
}

static void lcd_data(const uint8_t *d, size_t len) {
    if (!len) return;
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = d,
        .user = (void *)1,
    };
    spi_device_transmit(lcd, &t);
}

static void lcd_window(int x0, int y0, int x1, int y1) {
    x0 += OFF_X; x1 += OFF_X;
    y0 += OFF_Y; y1 += OFF_Y;
    uint8_t c[4] = {x0 >> 8, x0 & 0xFF, x1 >> 8, x1 & 0xFF};
    uint8_t r[4] = {y0 >> 8, y0 & 0xFF, y1 >> 8, y1 & 0xFF};
    lcd_cmd(0x2A);
    lcd_data(c, 4);
    lcd_cmd(0x2B);
    lcd_data(r, 4);
    lcd_cmd(0x2C);
}

esp_err_t lcd_init(void) {
    uint64_t mask = (1ULL << LCD_PIN_DC);
    if (LCD_PIN_RST >= 0) mask |= 1ULL << (LCD_PIN_RST >= 0 ? LCD_PIN_RST : 0);
    if (LCD_PIN_BLK >= 0) mask |= 1ULL << (LCD_PIN_BLK >= 0 ? LCD_PIN_BLK : 0);
    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    lcd_backlight(false);

    spi_bus_config_t bus = {
        .mosi_io_num = LCD_PIN_SDA,
        .miso_io_num = -1,
        .sclk_io_num = LCD_PIN_SCL,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = CHUNK_BYTES,
    };
    esp_err_t e = spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO);
    if (e != ESP_OK) return e;

    spi_device_interface_config_t dev = {
        .clock_speed_hz = ST7735_CLOCK_HZ,
        .mode = 0,
        .flags = SPI_DEVICE_NO_DUMMY | SPI_DEVICE_HALFDUPLEX,
        .spics_io_num = LCD_PIN_CS,
        .queue_size = 2,
        .pre_cb = pre_cb,
    };
    e = spi_bus_add_device(LCD_HOST, &dev, &lcd);
    if (e != ESP_OK) return e;

    dma_buf = heap_caps_malloc(CHUNK_BYTES, MALLOC_CAP_DMA);
    if (!dma_buf) return ESP_ERR_NO_MEM;

    if (LCD_PIN_RST >= 0) {
        gpio_set_level(LCD_PIN_RST, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(LCD_PIN_RST, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(LCD_PIN_RST, 1);
        vTaskDelay(pdMS_TO_TICKS(120));
    }

    for (size_t i = 0; i < sizeof(init_seq) / sizeof(init_seq[0]); i++) {
        const lcd_cmd_t *c = &init_seq[i];
        lcd_cmd(c->cmd);
        if (c->cmd == 0x36) {
            uint8_t m = MADCTL_VALUE;
            lcd_data(&m, 1);
        } else {
            lcd_data(c->data, c->len & ~DELAY_FLAG);
        }
        if (c->len & DELAY_FLAG) vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
    }
    return ESP_OK;
}

void lcd_flush(const uint16_t *fb) {
    lcd_window(0, 0, LCD_W - 1, LCD_H - 1);
    const uint8_t *src = (const uint8_t *)fb;
    for (int line = 0; line < LCD_H; line += CHUNK_LINES) {
        int n = LCD_H - line < CHUNK_LINES ? LCD_H - line : CHUNK_LINES;
        size_t bytes = (size_t)n * LCD_W * 2;
        memcpy(dma_buf, src + (size_t)line * LCD_W * 2, bytes);
        lcd_data(dma_buf, bytes);
    }
}

void lcd_backlight(bool on) {
    if (LCD_PIN_BLK >= 0) gpio_set_level(LCD_PIN_BLK, on ? LCD_BLK_ON_LEVEL : !LCD_BLK_ON_LEVEL);
}
