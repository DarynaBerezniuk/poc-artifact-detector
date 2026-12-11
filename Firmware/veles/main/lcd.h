#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "config.h"

#define LCD_W ST7735_WIDTH
#define LCD_H ST7735_HEIGHT

esp_err_t lcd_init(void);
void lcd_flush(const uint16_t *fb);
void lcd_backlight(bool on);
