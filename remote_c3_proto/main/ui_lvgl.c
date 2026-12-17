#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"

#include "board_config.h"
#include "app_events.h"
#include "ble_client.h"
#include "ir_rmt_stub.h"
#include "ui_lvgl.h"

#define TAG                 "UI_LVGL"
#define VISIBLE_ROWS        3
#define TOAST_DURATION_MS   1200

/*
 * In esp_lvgl_port LVGL v8 monochrome callback:
 *   lv_color_white() (to1 == 1) -> pixel bit 0 (OLED OFF / dark)
 *   lv_color_black() (to1 == 0) -> pixel bit 1 (OLED ON / lit)
 */
#define OLED_COLOR_OFF      lv_color_white()
#define OLED_COLOR_ON       lv_color_black()

typedef enum {
    SCR_HOME = 0,
    SCR_SMART_AIR,
    SCR_STUDY_HUB,
    SCR_IR_DEVICES,
    SCR_IR_LEARN,
    SCR_SETTINGS,
} ui_screen_t;

static const char *const k_screen_titles[] = {
    [SCR_HOME]       = "HOME",
    [SCR_SMART_AIR]  = "SMART-AIR",
    [SCR_STUDY_HUB]  = "STUDY HUB",
    [SCR_IR_DEVICES] = "THIET BI IR",
    [SCR_IR_LEARN]   = "HOC LENH IR",
    [SCR_SETTINGS]   = "CAI DAT",
};

static const char *const k_ir_slot_names[] = {
    "TV Nguon",
    "ML 25C",
    "ML 27C",
    "Quat",
};
#define IR_SLOT_COUNT (sizeof(k_ir_slot_names) / sizeof(k_ir_slot_names[0]))

static const char *const k_bright_names[] = { "Cao", "Vua", "Thap" };
static const uint8_t k_bright_contrast[]  = { 0xCF, 0x7F, 0x20 };
#define BRIGHT_LEVEL_COUNT 3

/* UI state */
static bool s_ui_ready = false;
static ui_contrast_cb_t s_contrast_cb = NULL;

static ui_screen_t s_screen = SCR_HOME;
static int s_sel_idx = 0;
static int s_scroll_top = 0;

static bool s_ble_connected = false;
static bool s_led_on = false;
static bool s_fan_on = false;
static bool s_mode_auto = true;
static uint8_t s_ir_learn_slot = 0;
static bool s_ir_learning = false;
static uint8_t s_bright_idx = 0;

/* LVGL widgets */
static lv_obj_t *s_lbl_title = NULL;
static lv_obj_t *s_lbl_status = NULL;
static lv_obj_t *s_row_bg[VISIBLE_ROWS] = { NULL };
static lv_obj_t *s_row_lbl[VISIBLE_ROWS] = { NULL };
static lv_obj_t *s_toast_box = NULL;
static lv_obj_t *s_toast_lbl = NULL;
static lv_timer_t *s_toast_timer = NULL;

static int get_item_count(ui_screen_t scr)
{
    switch (scr) {
    case SCR_HOME:       return 5;
    case SCR_SMART_AIR:  return 4;
    case SCR_STUDY_HUB:  return 4;
    case SCR_IR_DEVICES: return 5;
    case SCR_IR_LEARN:   return 4;
    case SCR_SETTINGS:   return 5;
    default:             return 0;
    }
}

static void get_item_text(ui_screen_t scr, int idx, char *buf, size_t len)
{
    switch (scr) {
    case SCR_HOME: {
        static const char *const items[] = {
            "Smart-Air", "Study Hub", "Thiet bi IR", "Hoc lenh IR", "Cai dat"
        };
        snprintf(buf, len, "%s", items[idx]);
        break;
    }
    case SCR_SMART_AIR:
        if (idx == 0) {
            snprintf(buf, len, "Den LED: %s", s_led_on ? "BAT" : "TAT");
        } else if (idx == 1) {
            snprintf(buf, len, "Quat: %s", s_fan_on ? "BAT" : "TAT");
        } else if (idx == 2) {
            snprintf(buf, len, "Che do: %s", s_mode_auto ? "Auto" : "Tay");
        } else {
            snprintf(buf, len, "< Quay lai");
        }
        break;

    case SCR_STUDY_HUB: {
        static const char *const items[] = {
            "Play / Pause", "Bai tiep", "Luu tu", "< Quay lai"
        };
        snprintf(buf, len, "%s", items[idx]);
        break;
    }
    case SCR_IR_DEVICES: {
        static const char *const items[] = {
            "TV: Nguon", "May lanh: 25C", "May lanh: 27C", "Quat: Bat/Tat", "< Quay lai"
        };
        snprintf(buf, len, "%s", items[idx]);
        break;
    }
    case SCR_IR_LEARN:
        if (idx == 0) {
            snprintf(buf, len, "Nut: %s", k_ir_slot_names[s_ir_learn_slot]);
        } else if (idx == 1) {
            snprintf(buf, len, "%s", s_ir_learning ? "Dang cho IR..." : "Bat dau hoc");
        } else if (idx == 2) {
            snprintf(buf, len, "Xoa ma IR");
        } else {
            snprintf(buf, len, "< Quay lai");
        }
        break;

    case SCR_SETTINGS:
        if (idx == 0) {
            snprintf(buf, len, "Quet lai BLE");
        } else if (idx == 1) {
            snprintf(buf, len, "Do sang: %s", k_bright_names[s_bright_idx]);
        } else if (idx == 2) {
            snprintf(buf, len, "Pin: --%% (ADC)");
        } else if (idx == 3) {
            snprintf(buf, len, "Ban: G1 v1.0");
        } else {
            snprintf(buf, len, "< Quay lai");
        }
        break;

    default:
        buf[0] = '\0';
        break;
    }
}

static void toast_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    if (s_toast_box != NULL) {
        lv_obj_add_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_toast_timer != NULL) {
        lv_timer_pause(s_toast_timer);
    }
}

/* Must be called while holding lvgl_port_lock */
static void show_toast_locked(const char *msg)
{
    if (!s_ui_ready || s_toast_box == NULL || s_toast_lbl == NULL) {
        ESP_LOGI(TAG, "Toast: %s", msg);
        return;
    }
    lv_label_set_text(s_toast_lbl, msg);
    lv_obj_clear_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_toast_box);

    if (s_toast_timer == NULL) {
        s_toast_timer = lv_timer_create(toast_timer_cb, TOAST_DURATION_MS, NULL);
    } else {
        lv_timer_set_period(s_toast_timer, TOAST_DURATION_MS);
        lv_timer_reset(s_toast_timer);
        lv_timer_resume(s_toast_timer);
    }
}

/* Must be called while holding lvgl_port_lock */
static void render_locked(void)
{
    if (!s_ui_ready) {
        return;
    }

    int count = get_item_count(s_screen);
    if (s_sel_idx < 0) {
        s_sel_idx = 0;
    } else if (s_sel_idx >= count) {
        s_sel_idx = count - 1;
    }

    /* Auto-scroll window to keep s_sel_idx visible */
    if (s_sel_idx < s_scroll_top) {
        s_scroll_top = s_sel_idx;
    } else if (s_sel_idx >= s_scroll_top + VISIBLE_ROWS) {
        s_scroll_top = s_sel_idx - VISIBLE_ROWS + 1;
    }
    if (s_scroll_top < 0) {
        s_scroll_top = 0;
    }

    lv_label_set_text(s_lbl_title, k_screen_titles[s_screen]);
    lv_label_set_text(s_lbl_status, s_ble_connected ? "BLE:OK --" : "BLE:.. --");

    char line[32];
    for (int r = 0; r < VISIBLE_ROWS; r++) {
        int item_idx = s_scroll_top + r;
        if (item_idx < count) {
            get_item_text(s_screen, item_idx, line, sizeof(line));
            lv_label_set_text(s_row_lbl[r], line);
            lv_obj_clear_flag(s_row_bg[r], LV_OBJ_FLAG_HIDDEN);

            bool selected = (item_idx == s_sel_idx);
            lv_obj_set_style_bg_color(s_row_bg[r],
                                      selected ? OLED_COLOR_ON : OLED_COLOR_OFF, 0);
            lv_obj_set_style_text_color(s_row_lbl[r],
                                        selected ? OLED_COLOR_OFF : OLED_COLOR_ON, 0);
        } else {
            lv_obj_add_flag(s_row_bg[r], LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void switch_screen(ui_screen_t next)
{
    s_screen = next;
    s_sel_idx = 0;
    s_scroll_top = 0;
}

static void handle_ok_locked(void)
{
    switch (s_screen) {
    case SCR_HOME:
        switch (s_sel_idx) {
        case 0: switch_screen(SCR_SMART_AIR); break;
        case 1: switch_screen(SCR_STUDY_HUB); break;
        case 2: switch_screen(SCR_IR_DEVICES); break;
        case 3: switch_screen(SCR_IR_LEARN); break;
        case 4: switch_screen(SCR_SETTINGS); break;
        default: break;
        }
        break;

    case SCR_SMART_AIR:
        if (s_sel_idx == 0) {
            if (!ble_client_is_connected()) {
                show_toast_locked("Chua noi BLE");
            } else {
                uint8_t next_led = s_led_on ? 0 : 1;
                if (ble_client_send_led(next_led) != ESP_OK) {
                    show_toast_locked("Gui BLE loi");
                }
            }
        } else if (s_sel_idx == 1) {
            s_fan_on = !s_fan_on;
            show_toast_locked(s_fan_on ? "Quat: BAT (mock)" : "Quat: TAT (mock)");
        } else if (s_sel_idx == 2) {
            s_mode_auto = !s_mode_auto;
            show_toast_locked(s_mode_auto ? "Che do: Auto" : "Che do: Tay");
        } else {
            switch_screen(SCR_HOME);
        }
        break;

    case SCR_STUDY_HUB:
        if (s_sel_idx < 3) {
            show_toast_locked("Chua ghep Hub");
        } else {
            switch_screen(SCR_HOME);
        }
        break;

    case SCR_IR_DEVICES:
        if (s_sel_idx < 4) {
            ir_send_slot((uint8_t)s_sel_idx);
            show_toast_locked("Da gui IR (stub)");
        } else {
            switch_screen(SCR_HOME);
        }
        break;

    case SCR_IR_LEARN:
        if (s_sel_idx == 0) {
            s_ir_learn_slot = (uint8_t)((s_ir_learn_slot + 1) % IR_SLOT_COUNT);
        } else if (s_sel_idx == 1) {
            if (!s_ir_learning) {
                s_ir_learning = true;
                ir_start_learn(s_ir_learn_slot);
                show_toast_locked("Dang cho IR...");
            }
        } else if (s_sel_idx == 2) {
            show_toast_locked("Da xoa IR (stub)");
        } else {
            if (s_ir_learning) {
                ir_cancel_learn();
                s_ir_learning = false;
            }
            switch_screen(SCR_HOME);
        }
        break;

    case SCR_SETTINGS:
        if (s_sel_idx == 0) {
            ble_client_start_scan();
            show_toast_locked("Dang quet BLE...");
        } else if (s_sel_idx == 1) {
            s_bright_idx = (uint8_t)((s_bright_idx + 1) % BRIGHT_LEVEL_COUNT);
            if (s_contrast_cb != NULL) {
                s_contrast_cb(k_bright_contrast[s_bright_idx]);
            }
            char msg[24];
            snprintf(msg, sizeof(msg), "Do sang: %s", k_bright_names[s_bright_idx]);
            show_toast_locked(msg);
        } else if (s_sel_idx == 2) {
            show_toast_locked("Chua gan ADC");
        } else if (s_sel_idx == 3) {
            show_toast_locked("Remote G1 v1.0");
        } else {
            switch_screen(SCR_HOME);
        }
        break;

    default:
        break;
    }
}

void ui_lvgl_init(lv_disp_t *disp, ui_contrast_cb_t contrast_cb)
{
    s_contrast_cb = contrast_cb;

    if (disp == NULL) {
        ESP_LOGW(TAG, "Display handle is NULL; running headless UI state");
        s_ui_ready = false;
        return;
    }

    if (!lvgl_port_lock(0)) {
        ESP_LOGE(TAG, "Failed to acquire LVGL lock");
        return;
    }

    lv_obj_t *scr = lv_disp_get_scr_act(disp);
    lv_obj_clean(scr);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, OLED_COLOR_OFF, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(scr, 0, 0);
    lv_obj_set_style_border_width(scr, 0, 0);

    /* Top status bar: Left title + Right BLE/Battery */
    s_lbl_title = lv_label_create(scr);
    lv_obj_set_pos(s_lbl_title, 1, 1);
    lv_obj_set_style_text_font(s_lbl_title, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_lbl_title, OLED_COLOR_ON, 0);

    s_lbl_status = lv_label_create(scr);
    lv_obj_align(s_lbl_status, LV_ALIGN_TOP_RIGHT, -1, 1);
    lv_obj_set_style_text_font(s_lbl_status, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_lbl_status, OLED_COLOR_ON, 0);

    /* Thin horizontal divider at y = 14 */
    lv_obj_t *divider = lv_obj_create(scr);
    lv_obj_remove_style_all(divider);
    lv_obj_set_pos(divider, 0, 14);
    lv_obj_set_size(divider, OLED_WIDTH, 1);
    lv_obj_set_style_bg_color(divider, OLED_COLOR_ON, 0);
    lv_obj_set_style_bg_opa(divider, LV_OPA_COVER, 0);

    /* 3 visible menu rows (y = 16, 32, 48; height = 16 px each) */
    for (int r = 0; r < VISIBLE_ROWS; r++) {
        lv_obj_t *row = lv_obj_create(scr);
        lv_obj_remove_style_all(row);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_pos(row, 0, 16 + r * 16);
        lv_obj_set_size(row, OLED_WIDTH, 16);
        lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(row, OLED_COLOR_OFF, 0);

        lv_obj_t *lbl = lv_label_create(row);
        lv_obj_set_width(lbl, OLED_WIDTH - 4);
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_CLIP);
        lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 3, 0);
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(lbl, OLED_COLOR_ON, 0);

        s_row_bg[r] = row;
        s_row_lbl[r] = lbl;
    }

    /* Toast overlay at bottom strip (y = 48..63) */
    s_toast_box = lv_obj_create(scr);
    lv_obj_remove_style_all(s_toast_box);
    lv_obj_clear_flag(s_toast_box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(s_toast_box, 0, 48);
    lv_obj_set_size(s_toast_box, OLED_WIDTH, 16);
    lv_obj_set_style_bg_color(s_toast_box, OLED_COLOR_ON, 0);
    lv_obj_set_style_bg_opa(s_toast_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_toast_box, 1, 0);
    lv_obj_set_style_border_color(s_toast_box, OLED_COLOR_OFF, 0);
    lv_obj_add_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);

    s_toast_lbl = lv_label_create(s_toast_box);
    lv_obj_center(s_toast_lbl);
    lv_obj_set_style_text_font(s_toast_lbl, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_toast_lbl, OLED_COLOR_OFF, 0);

    s_ui_ready = true;
    render_locked();

    lvgl_port_unlock();
    ESP_LOGI(TAG, "LVGL 128x64 monochrome UI initialized");
}

void ui_lvgl_handle_event(const ui_event_t *evt)
{
    if (evt == NULL) {
        return;
    }

    if (s_ui_ready && !lvgl_port_lock(0)) {
        return;
    }

    int count = get_item_count(s_screen);

    switch (evt->type) {
    case UI_EVT_NEXT:
        if (count > 0) {
            s_sel_idx = (s_sel_idx + 1) % count;
        }
        break;

    case UI_EVT_PREV:
        if (count > 0) {
            s_sel_idx = (s_sel_idx - 1 + count) % count;
        }
        break;

    case UI_EVT_OK:
        handle_ok_locked();
        break;

    case UI_EVT_BACK:
        if (s_screen == SCR_IR_LEARN && s_ir_learning) {
            ir_cancel_learn();
            s_ir_learning = false;
            show_toast_locked("Da huy hoc IR");
        } else if (s_screen != SCR_HOME) {
            switch_screen(SCR_HOME);
        }
        break;

    case UI_EVT_BLE_STATE:
        s_ble_connected = (evt->value != 0);
        if (!s_ble_connected) {
            s_led_on = false;
            show_toast_locked("Mat ket noi BLE");
        } else {
            show_toast_locked("Da noi SmartAir");
        }
        break;

    case UI_EVT_LED_STATE:
        s_led_on = (evt->value != 0);
        ESP_LOGI(TAG, "LED state synced: %s", s_led_on ? "BAT" : "TAT");
        break;

    case UI_EVT_IR_LEARN_OK:
        s_ir_learning = false;
        show_toast_locked("Hoc IR thanh cong");
        break;

    case UI_EVT_IR_LEARN_FAIL:
        s_ir_learning = false;
        show_toast_locked("Hoc IR that bai");
        break;

    default:
        break;
    }

    render_locked();

    if (s_ui_ready) {
        lvgl_port_unlock();
    }
}
