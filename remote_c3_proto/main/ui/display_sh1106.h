#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * Display hardware adapter (SH1106/SSD1306 over I2C + LVGL 8.4 canvas).
 * Exclusively owned by task_ui.
 */
bool display_sh1106_init(void);
void display_sh1106_set_power(bool on);   /* 0xAF (ON) / 0xAE (OFF) */
void display_sh1106_present(const uint8_t *fb_row_major_1024);
