#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ui/ui_gfx.h"
#include "ui/font_5x8.h"

/* Single static 1-bit monochrome framebuffer (128x64 = 1024 bytes SRAM) */
static uint8_t s_fb[GFX_FB_SIZE];

void gfx_clear(void)
{
    memset(s_fb, 0, sizeof(s_fb));
}

const uint8_t *gfx_get_fb(void)
{
    return s_fb;
}

void gfx_set_px(int x, int y, bool on)
{
    if ((unsigned)x >= GFX_WIDTH || (unsigned)y >= GFX_HEIGHT) {
        return;
    }
    uint8_t *byte = &s_fb[y * GFX_STRIDE + (x >> 3)];
    uint8_t mask = (uint8_t)(0x80U >> (x & 7));
    if (on) {
        *byte |= mask;
    } else {
        *byte &= (uint8_t)(~mask);
    }
}

void gfx_hline(int x, int y, int w, bool on)
{
    for (int i = 0; i < w; i++) {
        gfx_set_px(x + i, y, on);
    }
}

void gfx_vline(int x, int y, int h, bool on)
{
    for (int i = 0; i < h; i++) {
        gfx_set_px(x, y + i, on);
    }
}

void gfx_rect(int x, int y, int w, int h, bool on)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    gfx_hline(x, y, w, on);
    gfx_hline(x, y + h - 1, w, on);
    gfx_vline(x, y, h, on);
    gfx_vline(x + w - 1, y, h, on);
}

void gfx_fill_rect(int x, int y, int w, int h, bool on)
{
    for (int row = 0; row < h; row++) {
        gfx_hline(x, y + row, w, on);
    }
}

int gfx_text_width(const char *s)
{
    if (s == NULL || s[0] == '\0') {
        return 0;
    }
    int n = (int)strlen(s);
    return n * GFX_CHAR_ADV - 1;
}

void gfx_draw_char(int x, int y, char c, bool on)
{
    if (c < 0x20 || c > 0x7E) {
        c = '?';
    }
    const uint8_t *glyph = k_font_5x8[(uint8_t)(c - 0x20)];
    for (int row = 0; row < GFX_FONT_H; row++) {
        uint8_t bits = glyph[row];
        for (int col = 0; col < GFX_FONT_W; col++) {
            if (bits & (0x10U >> col)) {
                gfx_set_px(x + col, y + row, on);
            }
        }
    }
}

void gfx_draw_str(int x, int y, const char *s, bool on)
{
    if (s == NULL) {
        return;
    }
    while (*s != '\0') {
        gfx_draw_char(x, y, *s++, on);
        x += GFX_CHAR_ADV;
    }
}

void gfx_draw_str_right(int x_right, int y, const char *s, bool on)
{
    int w = gfx_text_width(s);
    gfx_draw_str(x_right - w, y, s, on);
}

void gfx_draw_str_center(int cx, int y, const char *s, bool on)
{
    int w = gfx_text_width(s);
    gfx_draw_str(cx - (w / 2), y, s, on);
}

void gfx_draw_str_clip(int x, int y, int max_w, const char *s, bool on)
{
    if (s == NULL || max_w <= 0) {
        return;
    }
    int cur = x;
    int limit = x + max_w;
    while (*s != '\0' && (cur + GFX_FONT_W) <= limit) {
        gfx_draw_char(cur, y, *s++, on);
        cur += GFX_CHAR_ADV;
    }
}

void gfx_draw_bitmap(int x, int y, int w, int h, const uint8_t *bmp_msb)
{
    int stride = (w + 7) >> 3;
    for (int row = 0; row < h; row++) {
        for (int col = 0; col < w; col++) {
            if (bmp_msb[row * stride + (col >> 3)] & (0x80U >> (col & 7))) {
                gfx_set_px(x + col, y + row, true);
            }
        }
    }
}

void gfx_draw_sys_topbar(const char *title, int8_t bat_pct, bool ble_conn, int8_t rssi_pct)
{
    char right[20];
    char bat_buf[8];

    if (bat_pct < 0) {
        strlcpy(bat_buf, "--%", sizeof(bat_buf));
    } else {
        snprintf(bat_buf, sizeof(bat_buf), "%d%%", (int)bat_pct);
    }

    if (ble_conn) {
        snprintf(right, sizeof(right), "B:%d%% %s", (int)rssi_pct, bat_buf);
    } else {
        strlcpy(right, bat_buf, sizeof(right));
    }

    int rw = gfx_text_width(right);
    gfx_draw_str_clip(1, 1, GFX_WIDTH - rw - 4, title, true);
    gfx_draw_str_right(GFX_WIDTH - 1, 1, right, true);
    gfx_hline(0, 10, GFX_WIDTH, true);
}

void gfx_draw_ir_topbar(const char *title, const char *right_tag, bool right_inv, bool tx_flash)
{
    int right_x = GFX_WIDTH - 1;

    if (tx_flash) {
        const char *tx = "[TX]";
        int tw = gfx_text_width(tx) + 2;
        gfx_fill_rect(right_x - tw + 1, 0, tw, 10, true);
        gfx_draw_str(right_x - tw + 2, 1, tx, false);
        right_x -= (tw + 2);
    }

    if (right_tag != NULL && right_tag[0] != '\0') {
        int rw = gfx_text_width(right_tag);
        if (right_inv) {
            gfx_fill_rect(right_x - rw - 1, 0, rw + 2, 10, true);
            gfx_draw_str(right_x - rw, 1, right_tag, false);
            right_x -= (rw + 4);
        } else {
            gfx_draw_str_right(right_x, 1, right_tag, true);
            right_x -= (rw + 3);
        }
    }

    gfx_draw_str_clip(1, 1, right_x - 1, title, true);
    gfx_hline(0, 10, GFX_WIDTH, true);
}

void gfx_draw_scrollbar(int y_top, int h_area, int total, int visible, int scroll_top)
{
    if (total <= visible || visible <= 0) {
        return;
    }
    int x = GFX_WIDTH - 4;
    if (scroll_top > 0) {
        /* Up caret '^' */
        gfx_set_px(x + 1, y_top + 0, true);
        gfx_set_px(x + 0, y_top + 1, true);
        gfx_set_px(x + 2, y_top + 1, true);
    }
    if (scroll_top + visible < total) {
        /* Down caret 'v' */
        int yb = y_top + h_area - 2;
        gfx_set_px(x + 0, yb, true);
        gfx_set_px(x + 2, yb, true);
        gfx_set_px(x + 1, yb + 1, true);
    }
    /* Thumb bar */
    int track_y = y_top + 3;
    int track_h = h_area - 6;
    if (track_h > 4) {
        gfx_vline(x + 1, track_y, track_h, false);
        int thumb_h = (track_h * visible) / total;
        if (thumb_h < 3) {
            thumb_h = 3;
        }
        int max_scroll = total - visible;
        int thumb_y = track_y + ((track_h - thumb_h) * scroll_top) / max_scroll;
        gfx_fill_rect(x, thumb_y, 3, thumb_h, true);
    }
}

void gfx_draw_toast(const char *msg)
{
    if (msg == NULL || msg[0] == '\0') {
        return;
    }
    int w = gfx_text_width(msg) + 6;
    if (w > GFX_WIDTH - 2) {
        w = GFX_WIDTH - 2;
    }
    int x = (GFX_WIDTH - w) / 2;
    int y = GFX_HEIGHT - 13;
    int h = 12;

    /* Solid dark outer frame + crisp inverted pill for readability */
    gfx_fill_rect(x - 1, y - 1, w + 2, h + 2, false);
    gfx_fill_rect(x, y, w, h, true);
    gfx_draw_str_center(GFX_WIDTH / 2, y + 2, msg, false);
}
