#ifndef LCD_H
#define LCD_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t lcd_init(void);
void lcd_set_backlight(bool on);
void lcd_clear(void);
void lcd_set_cursor(uint8_t col, uint8_t row);
void lcd_print(const char *s);

#ifdef __cplusplus
}
#endif

#endif