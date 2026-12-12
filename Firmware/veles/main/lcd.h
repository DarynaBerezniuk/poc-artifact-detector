#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "config.h"

#if ST7735_ROTATION & 1
#define LCD_W ST7735_PANEL_H
#define LCD_H ST7735_PANEL_W
#else
#define LCD_W ST7735_PANEL_W
#define LCD_H ST7735_PANEL_H
#endif

esp_err_t lcd_init(void);
void lcd_flush(const uint16_t *fb);
void lcd_backlight(bool on);
