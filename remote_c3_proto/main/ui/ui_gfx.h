#pragma once

/*
 * Pure 1-bit monochrome framebuffer graphics layer (128x64 = 1024 bytes SRAM).
 * Uses crisp pixel-hinted 5x8 ASCII font (6 px stride, 21 chars/row) so text
 * on the 1.3" SH1106 OLED is large, sharp, and uniform.
 * ZERO dependency on LVGL, RMT, NimBLE, or NVS.
 */

#include <stdbool.h>
#include <stdint.h>
#include "board_config.h"

#define GFX_WIDTH       OLED_WIDTH
#define GFX_HEIGHT      OLED_HEIGHT
#define GFX_STRIDE      (GFX_WIDTH / 8)                 /* 16 bytes/row */
#define GFX_FB_SIZE     (GFX_STRIDE * GFX_HEIGHT)       /* 1024 bytes */
#define GFX_FONT_W      5
#define GFX_FONT_H      8
#define GFX_CHAR_ADV    6

void gfx_clear(void);
const uint8_t *gfx_get_fb(void);

void gfx_set_px(int x, int y, bool on);
void gfx_hline(int x, int y, int w, bool on);
void gfx_vline(int x, int y, int h, bool on);
void gfx_rect(int x, int y, int w, int h, bool on);
void gfx_fill_rect(int x, int y, int w, int h, bool on);

int gfx_text_width(const char *s);
void gfx_draw_char(int x, int y, char c, bool on);
void gfx_draw_str(int x, int y, const char *s, bool on);
void gfx_draw_str_right(int x_right, int y, const char *s, bool on);
void gfx_draw_str_center(int cx, int y, const char *s, bool on);
void gfx_draw_str_clip(int x, int y, int max_w, const char *s, bool on);

void gfx_draw_bitmap(int x, int y, int w, int h, const uint8_t *bmp_msb);

/* Shared UI chrome helpers (NO footer hint bar anywhere!) */
void gfx_draw_sys_topbar(const char *title, int8_t bat_pct, bool ble_conn, int8_t rssi_pct);
void gfx_draw_ir_topbar(const char *title, const char *right_tag, bool right_inv, bool tx_flash);
void gfx_draw_scrollbar(int y_top, int h_area, int total, int visible, int scroll_top);
void gfx_draw_toast(const char *msg);
