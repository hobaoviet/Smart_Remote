/*
 * Host LVGL 8.4.0 128x64 Monochrome UI Simulator & Preview Generator
 * Compiles remote_c3_proto/main/ui_lvgl.c directly against managed_components/lvgl__lvgl.
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MOCK_SILENT_LOGS 1
#include "lvgl.h"
#include "esp_lvgl_port.h"
#include "board_config.h"
#include "app_events.h"
#include "ble_client.h"
#include "ir_rmt_stub.h"

/* ================= Mock Lock & Drivers ================= */
static int s_lock_depth = 0;
static bool s_mock_ble_connected = false;
static int s_ble_send_led_calls = 0;
static uint8_t s_ble_last_led_cmd = 0xFF;
static int s_ble_scan_calls = 0;

static int s_ir_send_calls = 0;
static uint8_t s_ir_last_send_slot = 0xFF;
static int s_ir_learn_calls = 0;
static uint8_t s_ir_last_learn_slot = 0xFF;
static int s_ir_cancel_calls = 0;

static int s_contrast_calls = 0;
static uint8_t s_last_contrast = 0;

bool lvgl_port_lock(uint32_t timeout_ms)
{
    (void)timeout_ms;
    s_lock_depth++;
    return true;
}

void lvgl_port_unlock(void)
{
    assert(s_lock_depth > 0);
    s_lock_depth--;
}

bool ble_client_is_connected(void) { return s_mock_ble_connected; }

esp_err_t ble_client_send_led(uint8_t on)
{
    s_ble_send_led_calls++;
    s_ble_last_led_cmd = on;
    return s_mock_ble_connected ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void ble_client_start_scan(void)
{
    s_ble_scan_calls++;
}

void ble_client_init(void) {}

void ir_init(void) {}

esp_err_t ir_send_slot(uint8_t slot)
{
    s_ir_send_calls++;
    s_ir_last_send_slot = slot;
    return ESP_OK;
}

esp_err_t ir_start_learn(uint8_t slot)
{
    s_ir_learn_calls++;
    s_ir_last_learn_slot = slot;
    return ESP_OK;
}

void ir_cancel_learn(void)
{
    s_ir_cancel_calls++;
}

static void mock_contrast_cb(uint8_t contrast)
{
    s_contrast_calls++;
    s_last_contrast = contrast;
}

/* Include actual production UI module */
#include "../remote_c3_proto/main/ui_lvgl.c"

/* ================= Simulated 128x64 OLED Display ================= */
static uint8_t s_oled_fb[OLED_WIDTH * OLED_HEIGHT / 8];
static lv_color_t s_lv_buf[OLED_WIDTH * OLED_HEIGHT];

/* Exact same monochrome pixel callback as esp_lvgl_port v2.9.3 */
static void host_set_px_cb(lv_disp_drv_t *drv, uint8_t *buf, lv_coord_t buf_w,
                           lv_coord_t x, lv_coord_t y, lv_color_t color, lv_opa_t opa)
{
    (void)buf_w;
    (void)opa;
    buf += drv->hor_res * (y >> 3) + x;
    if (lv_color_to1(color)) {
        (*buf) &= ~(1 << (y % 8));
    } else {
        (*buf) |= (1 << (y % 8));
    }
}

static void host_flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_p)
{
    (void)area;
    memcpy(s_oled_fb, color_p, sizeof(s_oled_fb));
    lv_disp_flush_ready(drv);
}

static bool oled_get_pixel(int x, int y)
{
    uint8_t byte = s_oled_fb[OLED_WIDTH * (y >> 3) + x];
    return ((byte >> (y & 7)) & 1) != 0;
}

static void render_lvgl(uint32_t advance_ms)
{
    lv_tick_inc(advance_ms);
    lv_timer_handler();
    lv_refr_now(NULL);
}

static void save_ppm_4x(const char *path)
{
    const int scale = 4;
    const int w = OLED_WIDTH * scale;
    const int h = OLED_HEIGHT * scale;

    FILE *f = fopen(path, "wb");
    assert(f != NULL);
    fprintf(f, "P6\n%d %d\n255\n", w, h);

    for (int y = 0; y < h; y++) {
        int oy = y / scale;
        for (int x = 0; x < w; x++) {
            int ox = x / scale;
            bool on = oled_get_pixel(ox, oy);
            uint8_t rgb[3];
            if (on) {
                /* Crisp OLED ice-white pixel */
                rgb[0] = 232;
                rgb[1] = 248;
                rgb[2] = 255;
            } else {
                /* Deep OLED dark background */
                rgb[0] = 10;
                rgb[1] = 14;
                rgb[2] = 20;
            }
            fwrite(rgb, 1, 3, f);
        }
    }
    fclose(f);
}

static void print_ascii_preview(const char *title)
{
    printf("\n--- ASCII Preview: %s (128x64, half-block) ---\n", title);
    for (int y = 0; y < OLED_HEIGHT; y += 2) {
        for (int x = 0; x < OLED_WIDTH; x++) {
            bool top = oled_get_pixel(x, y);
            bool bot = oled_get_pixel(x, y + 1);
            if (top && bot) {
                printf("\xE2\x96\x88"); /* █ */
            } else if (top) {
                printf("\xE2\x96\x80"); /* ▀ */
            } else if (bot) {
                printf("\xE2\x96\x84"); /* ▄ */
            } else {
                putchar(' ');
            }
        }
        putchar('\n');
    }
}

/* ================= Test Helpers ================= */
static int s_pass = 0;
static int s_fail = 0;

static void check(bool cond, const char *name)
{
    if (cond) {
        s_pass++;
        printf("[PASS] %s\n", name);
    } else {
        s_fail++;
        printf("[FAIL] %s\n", name);
    }
}

static void send_evt(ui_evt_type_t type, int32_t value)
{
    ui_event_t evt = { .type = type, .value = value };
    ui_lvgl_handle_event(&evt);
    assert(s_lock_depth == 0);
}

int main(int argc, char **argv)
{
    const char *out_dir = (argc > 1) ? argv[1] : "previews";
    char path[256];

    printf("============================================================\n");
    printf("  LVGL 8.4.0 128x64 UI SIMULATOR & PREVIEW GENERATOR\n");
    printf("============================================================\n");

    lv_init();

    static lv_disp_draw_buf_t draw_buf;
    lv_disp_draw_buf_init(&draw_buf, s_lv_buf, NULL, OLED_WIDTH * OLED_HEIGHT);

    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = OLED_WIDTH;
    disp_drv.ver_res = OLED_HEIGHT;
    disp_drv.full_refresh = 1;
    disp_drv.draw_buf = &draw_buf;
    disp_drv.flush_cb = host_flush_cb;
    disp_drv.set_px_cb = host_set_px_cb;
    lv_disp_t *disp = lv_disp_drv_register(&disp_drv);
    assert(disp != NULL);

    ui_lvgl_init(disp, mock_contrast_cb);
    assert(s_lock_depth == 0);
    render_lvgl(50);

    /* 1. 01_home_top.ppm */
    snprintf(path, sizeof(path), "%s/01_home_top.ppm", out_dir);
    save_ppm_4x(path);
    check(s_screen == SCR_HOME && s_sel_idx == 0 &&
          strcmp(lv_label_get_text(s_lbl_title), "HOME") == 0 &&
          strcmp(lv_label_get_text(s_lbl_status), "BLE:.. --") == 0 &&
          strcmp(lv_label_get_text(s_row_lbl[0]), "Smart-Air") == 0,
          "01_home_top: HOME title, BLE:.. --, cursor on Smart-Air");
    print_ascii_preview("01_home_top");

    /* 2. 02_home_scrolled.ppm + wrap-around boundary assertions */
    send_evt(UI_EVT_NEXT, 0); /* 1 */
    send_evt(UI_EVT_NEXT, 0); /* 2 */
    send_evt(UI_EVT_NEXT, 0); /* 3 */
    send_evt(UI_EVT_NEXT, 0); /* 4 -> Cai dat */
    render_lvgl(50);
    snprintf(path, sizeof(path), "%s/02_home_scrolled.ppm", out_dir);
    save_ppm_4x(path);
    check(s_sel_idx == 4 && s_scroll_top == 2 &&
          strcmp(lv_label_get_text(s_row_lbl[2]), "Cai dat") == 0,
          "02_home_scrolled: auto-scroll reaches Cai dat (idx=4, scroll_top=2)");

    /* Test wrap-around end -> start -> end */
    send_evt(UI_EVT_NEXT, 0); /* wraps to 0 */
    bool wrapped_to_0 = (s_sel_idx == 0 && s_scroll_top == 0);
    send_evt(UI_EVT_PREV, 0); /* wraps to 4 */
    bool wrapped_to_4 = (s_sel_idx == 4 && s_scroll_top == 2);
    send_evt(UI_EVT_NEXT, 0); /* back to 0 (Smart-Air) */
    check(wrapped_to_0 && wrapped_to_4 && s_sel_idx == 0,
          "Menu wrap-around (4->0 and 0->4) stays in bounds without overflow");

    /* 3. 03_smart_air_disconnected.ppm */
    send_evt(UI_EVT_OK, 0); /* Enter SMART-AIR */
    send_evt(UI_EVT_OK, 0); /* Press OK on Den LED while BLE disconnected */
    render_lvgl(50);
    snprintf(path, sizeof(path), "%s/03_smart_air_disconnected.ppm", out_dir);
    save_ppm_4x(path);
    check(s_screen == SCR_SMART_AIR &&
          s_ble_send_led_calls == 0 &&
          strcmp(lv_label_get_text(s_row_lbl[0]), "Den LED: TAT") == 0 &&
          !lv_obj_has_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN) &&
          strcmp(lv_label_get_text(s_toast_lbl), "Chua noi BLE") == 0,
          "03_smart_air_disconnected: shows toast 'Chua noi BLE' and keeps Den LED: TAT");

    /* 4. 04_smart_air_led_on.ppm + verify label does NOT flip before Notify/READ */
    s_mock_ble_connected = true;
    send_evt(UI_EVT_BLE_STATE, 1);
    render_lvgl(1300); /* let connection toast auto-hide */
    send_evt(UI_EVT_OK, 0); /* sends BLE write(1), must NOT change label yet! */
    render_lvgl(50);
    bool stayed_tat_before_notify =
        (s_ble_send_led_calls == 1 && s_ble_last_led_cmd == 1 &&
         strcmp(lv_label_get_text(s_row_lbl[0]), "Den LED: TAT") == 0);
    send_evt(UI_EVT_LED_STATE, 1); /* S3 Notify/READ feedback */
    render_lvgl(50);
    snprintf(path, sizeof(path), "%s/04_smart_air_led_on.ppm", out_dir);
    save_ppm_4x(path);
    check(stayed_tat_before_notify &&
          strcmp(lv_label_get_text(s_row_lbl[0]), "Den LED: BAT") == 0 &&
          strcmp(lv_label_get_text(s_lbl_status), "BLE:OK --") == 0,
          "04_smart_air_led_on: label waits for S3 UI_EVT_LED_STATE=1 before flipping to BAT");
    print_ascii_preview("04_smart_air_led_on");

    /* 5. 05_study_hub.ppm (test UI_EVT_BACK returns to HOME) */
    send_evt(UI_EVT_BACK, 0);
    bool back_to_home = (s_screen == SCR_HOME);
    send_evt(UI_EVT_NEXT, 0); /* Study Hub */
    send_evt(UI_EVT_OK, 0);   /* Enter STUDY HUB */
    send_evt(UI_EVT_OK, 0);   /* Play / Pause -> toast Chua ghep Hub */
    render_lvgl(50);
    snprintf(path, sizeof(path), "%s/05_study_hub.ppm", out_dir);
    save_ppm_4x(path);
    check(back_to_home && s_screen == SCR_STUDY_HUB &&
          strcmp(lv_label_get_text(s_toast_lbl), "Chua ghep Hub") == 0,
          "05_study_hub: UI_EVT_BACK returned HOME, Study Hub shows 'Chua ghep Hub'");

    /* Return via '< Quay lai' menu item */
    send_evt(UI_EVT_PREV, 0); /* wraps to item 3: < Quay lai */
    send_evt(UI_EVT_OK, 0);
    check(s_screen == SCR_HOME, "'< Quay lai' menu item returns cleanly to HOME");

    /* 6. 06_ir_devices.ppm */
    send_evt(UI_EVT_NEXT, 0); /* 1 */
    send_evt(UI_EVT_NEXT, 0); /* 2: Thiet bi IR */
    send_evt(UI_EVT_OK, 0);   /* Enter THIET BI IR */
    send_evt(UI_EVT_OK, 0);   /* TV: Nguon -> ir_send_slot(0) */
    render_lvgl(50);
    snprintf(path, sizeof(path), "%s/06_ir_devices.ppm", out_dir);
    save_ppm_4x(path);
    check(s_screen == SCR_IR_DEVICES &&
          s_ir_send_calls == 1 && s_ir_last_send_slot == 0 &&
          strcmp(lv_label_get_text(s_toast_lbl), "Da gui IR (stub)") == 0,
          "06_ir_devices: calls ir_send_slot(0) and shows toast 'Da gui IR (stub)'");

    /* 7. 07_ir_learn_waiting.ppm */
    send_evt(UI_EVT_BACK, 0); /* HOME */
    send_evt(UI_EVT_NEXT, 0); /* 1 */
    send_evt(UI_EVT_NEXT, 0); /* 2 */
    send_evt(UI_EVT_NEXT, 0); /* 3: Hoc lenh IR */
    send_evt(UI_EVT_OK, 0);   /* Enter HOC LENH IR */
    send_evt(UI_EVT_NEXT, 0); /* Bat dau hoc */
    send_evt(UI_EVT_OK, 0);   /* Start learning slot 0 */
    render_lvgl(50);
    snprintf(path, sizeof(path), "%s/07_ir_learn_waiting.ppm", out_dir);
    save_ppm_4x(path);
    bool learn_started = (s_screen == SCR_IR_LEARN && s_ir_learning &&
                          s_ir_learn_calls == 1 && s_ir_last_learn_slot == 0 &&
                          strcmp(lv_label_get_text(s_row_lbl[1]), "Dang cho IR...") == 0);
    /* Press BACK once -> cancels learning and stays on HOC LENH IR */
    send_evt(UI_EVT_BACK, 0);
    bool learn_cancelled = (s_screen == SCR_IR_LEARN && !s_ir_learning && s_ir_cancel_calls == 1);
    /* Press BACK again -> returns to HOME */
    send_evt(UI_EVT_BACK, 0);
    check(learn_started && learn_cancelled && s_screen == SCR_HOME,
          "07_ir_learn_waiting: shows 'Dang cho IR...', BACK cancels learn then returns HOME");

    /* 8. 08_settings.ppm */
    send_evt(UI_EVT_PREV, 0); /* wraps to 4: Cai dat */
    send_evt(UI_EVT_OK, 0);   /* Enter CAI DAT */
    send_evt(UI_EVT_NEXT, 0); /* Do sang */
    send_evt(UI_EVT_OK, 0);   /* Cao -> Vua (contrast 0x7F) */
    send_evt(UI_EVT_PREV, 0); /* Quet lai BLE */
    send_evt(UI_EVT_OK, 0);   /* ble_client_start_scan + toast */
    render_lvgl(50);
    snprintf(path, sizeof(path), "%s/08_settings.ppm", out_dir);
    save_ppm_4x(path);
    check(s_screen == SCR_SETTINGS &&
          s_contrast_calls == 1 && s_last_contrast == 0x7F &&
          s_ble_scan_calls == 1 &&
          strcmp(lv_label_get_text(s_row_lbl[1]), "Do sang: Vua") == 0 &&
          strcmp(lv_label_get_text(s_toast_lbl), "Dang quet BLE...") == 0,
          "08_settings: Do sang sends contrast 0x7F, Quet lai BLE triggers scan + toast");

    printf("------------------------------------------------------------\n");
    printf("UI_PREVIEW SUMMARY: PASS=%d, FAIL=%d (8 PPM images in %s/)\n",
           s_pass, s_fail, out_dir);
    printf("------------------------------------------------------------\n");
    return (s_fail == 0) ? 0 : 1;
}
