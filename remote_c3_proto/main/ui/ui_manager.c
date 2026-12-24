#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "board_config.h"
#include "app_types.h"
#include "app_events.h"
#include "app_services.h"
#include "input/keypad_matrix.h"
#include "ui/display_sh1106.h"
#include "ui/ui_gfx.h"
#include "ui/logo_ute.h"
#include "ui/ui_manager.h"

#define TAG "UI_MGR"

/* ================= Screen Dispatch Table Interface ================= */
typedef struct {
    void (*on_enter)(void);
    void (*on_key)(key_id_t key, key_gesture_t gesture);
    void (*on_event)(const app_event_t *evt);
    void (*render)(void);
} screen_ops_t;

/* ================= Static Lookup Tables (Flash) ================= */
static const key_id_t k_bindable_keys[MAX_BINDABLE_KEYS] = {
    KEY_PWR, KEY_UP, KEY_LEFT, KEY_OK, KEY_RIGHT, KEY_DOWN, KEY_REPEAT
};

static const char *const k_key_names[KEY_COUNT] = {
    [KEY_PWR]    = "PWR",
    [KEY_UP]     = "UP",
    [KEY_BACK]   = "BACK",
    [KEY_LEFT]   = "LEFT",
    [KEY_OK]     = "OK",
    [KEY_RIGHT]  = "RIGHT",
    [KEY_MODE]   = "MODE",
    [KEY_DOWN]   = "DOWN",
    [KEY_REPEAT] = "RPT",
};

static const char *const k_ac_modes[AC_MODE_COUNT] = { "COOL", "DRY", "FAN", "AUTO" };
static const char *const k_ac_fans[AC_FAN_COUNT]   = { "AUTO", "LOW", "MED", "HIGH" };
static const char *const k_timeout_labels[SCR_TO_COUNT] = { "15s", "30s", "60s", "Tat" };
static const uint32_t k_timeout_secs[SCR_TO_COUNT] = { 15, 30, 60, 0 };

/* Keyboard 10x4 layout: A-Z, 0-9, '_', '<' (del), 'O' ([OK]) */
#define KB_COLS 10
#define KB_ROWS 4
static const char k_kb_grid[KB_ROWS][KB_COLS] = {
    { 'A','B','C','D','E','F','G','H','I','J' },
    { 'K','L','M','N','O','P','Q','R','S','T' },
    { 'U','V','W','X','Y','Z','0','1','2','3' },
    { '4','5','6','7','8','9','_','<','\x01','\x01' }, /* \x01 = [OK] spanning cols 8-9 */
};

/* ================= UI State ================= */
static screen_id_t s_screen = SCR_SPLASH;
static app_settings_t s_settings;

static bool s_display_on = true;
static uint32_t s_idle_s = 0;

/* Toast & TX flash timers */
static char s_toast_msg[28] = "";
static int64_t s_toast_until_us = 0;
static int64_t s_tx_flash_until_us = 0;
static esp_timer_handle_t s_ui_anim_timer = NULL;

/* Generic list cursor state per navigation context */
static int s_menu_sel = 0, s_menu_top = 0;
static int s_air_sel = 0, s_air_top = 0;
static int s_ota_sel = 0, s_ota_top = 0;
static int s_scene_sel = 0;
static int s_timer_sel = 0;

/* Countdown timer & RTC alarm state */
typedef enum {
    TMR_ACT_BEEP = 0,
    TMR_ACT_OFF_AIR,
    TMR_ACT_OFF_AC,
    TMR_ACT_OFF_ALL,
    TMR_ACT_COUNT
} tmr_action_t;

static const char *const k_tmr_act_names[TMR_ACT_COUNT] = {
    "Bao coi", "Tat Air", "Tat AC", "Tat het"
};
static uint8_t s_tmr_h = 0;
static uint8_t s_tmr_m = 0;
static uint8_t s_tmr_s = 10;            /* Default 00:00:10 for quick test */
static uint32_t s_tmr_set_s = 10;       /* Last configured total seconds */
static uint32_t s_tmr_rem_s = 10;       /* Remaining seconds while running */
static bool s_tmr_running = false;
static int s_tmr_field = 0;             /* 0=Gio, 1=Phut, 2=Giay, 3=Het gio */
static tmr_action_t s_tmr_action = TMR_ACT_BEEP;

static bool s_alarm_on = false;
static bool s_alarm_dirty = false;
static bool s_alarm_inited_from_clk = false;
static uint8_t s_alarm_hour = 7;
static uint8_t s_alarm_min = 0;
static uint8_t s_alarm_sec = 0;
static int s_alarm_field = 0;           /* 0=Gio, 1=Phut, 2=Giay */
static int32_t s_alarm_last_fired_key = -1;

static int s_alarm_hist_sel = 0;
static int s_alarm_hist_top = 0;
static screen_id_t s_alarm_hist_return = SCR_CLOCK_TIMER;

/* Active buzzer/OLED ringing state (stopped by pressing any key) */
static bool s_ringing = false;
static uint8_t s_ring_left_s = 0;
static char s_ring_msg[26] = "";
static int s_ir_list_sel = 0, s_ir_list_top = 0;
static int s_ir_dev_sel = 0;
static int s_learn_sel = 0, s_learn_top = 0;
static int s_edit_sel = 0, s_edit_top = 0;
static int s_ctrl_sel = 0, s_ctrl_top = 0;
static bool s_ctrl_mode_on = false;
static char s_last_tx_label[IR_LABEL_MAX_LEN + 1] = "";
static key_id_t s_last_tx_key = KEY_NONE;
static int s_ac_key_sel = 0, s_ac_key_top = 0;
static bool s_ac_mode_on = false;
static int s_settings_sel = 0;
static int s_ble_sel = 0, s_ble_top = 0;

/* Selected IR device/slot context */
static uint8_t s_cur_dev = 0;
static uint8_t s_cur_slot = 0;

/* Keyboard context */
typedef enum {
    KB_CTX_NEW_SLOT = 0,
    KB_CTX_RENAME_SLOT,
} kb_ctx_t;
static kb_ctx_t s_kb_ctx = KB_CTX_NEW_SLOT;
static char s_kb_buf[IR_LABEL_MAX_LEN + 1] = "";
static int s_kb_len = 0;
static int s_kb_row = 0;
static int s_kb_col = 0;

/* Bind-key context */
typedef enum {
    BIND_CTX_THEN_CAP = 0,
    BIND_CTX_EDIT_ONLY,
} bind_ctx_t;
static bind_ctx_t s_bind_ctx = BIND_CTX_THEN_CAP;
static screen_id_t s_bind_return_scr = SCR_IR_LEARN_LIST;
static int s_bind_idx = 0;

/* IR capture context */
static screen_id_t s_cap_return_scr = SCR_IR_LEARN_LIST;
static int s_cap_remain_s = IR_CAP_TIMEOUT_S;

/* Delete confirmation context */
static confirm_target_t s_confirm;

/* ================= Helpers ================= */
static const char *key_name(key_id_t k)
{
    if (k >= 0 && k < KEY_COUNT) {
        return k_key_names[k];
    }
    return "---";
}

static bool is_tx_flashing(void)
{
    return (esp_timer_get_time() < s_tx_flash_until_us);
}

static bool is_toast_active(void)
{
    return (s_toast_msg[0] != '\0' && esp_timer_get_time() < s_toast_until_us);
}

static void show_toast(const char *msg)
{
    strlcpy(s_toast_msg, msg, sizeof(s_toast_msg));
    s_toast_until_us = esp_timer_get_time() + ((int64_t)TOAST_MS * 1000LL);
    if (s_ui_anim_timer != NULL) {
        esp_timer_stop(s_ui_anim_timer);
        esp_timer_start_once(s_ui_anim_timer, ((int64_t)TOAST_MS + 50) * 1000LL);
    }
}

static void trigger_tx_flash(void)
{
    s_tx_flash_until_us = esp_timer_get_time() + ((int64_t)TX_FLASH_MS * 1000LL);
}

static void keep_in_view(int sel, int *top, int visible, int total)
{
    if (sel < *top) {
        *top = sel;
    } else if (sel >= *top + visible) {
        *top = sel - visible + 1;
    }
    int max_top = (total > visible) ? (total - visible) : 0;
    if (*top > max_top) {
        *top = max_top;
    }
    if (*top < 0) {
        *top = 0;
    }
}

static void draw_list_row(int y, int h, const char *left, const char *right, bool selected, bool has_sb)
{
    int right_edge = has_sb ? (GFX_WIDTH - 6) : (GFX_WIDTH - 1);
    if (selected) {
        gfx_fill_rect(0, y, has_sb ? (GFX_WIDTH - 5) : GFX_WIDTH, h, true);
    }
    bool fg = !selected;
    int ty = y + (h - GFX_FONT_H) / 2;
    int rw = (right != NULL && right[0] != '\0') ? gfx_text_width(right) : 0;
    int max_lw = right_edge - 2 - (rw > 0 ? (rw + 3) : 0);
    gfx_draw_str_clip(2, ty, max_lw, left, fg);
    if (rw > 0) {
        gfx_draw_str_right(right_edge - 1, ty, right, fg);
    }
}

static void ui_anim_timer_cb(void *arg)
{
    (void)arg;
    /* Post a harmless tick to force redraw after toast/tx flash expires */
    app_event_t evt = {
        .type = EVT_IR_TX_DONE,
        .data.ir_tx.ok = true,
    };
    app_post_event(&evt);
}

/* Forward declaration of screen table */
static const screen_ops_t k_screens[SCR_COUNT];

static void goto_screen(screen_id_t next)
{
    if (next >= SCR_COUNT) {
        return;
    }
    s_screen = next;
    keypad_set_ok_long_press(s_screen == SCR_CONFIRM);
    if (k_screens[s_screen].on_enter != NULL) {
        k_screens[s_screen].on_enter();
    }
}

static void render_current(void)
{
    if (!s_display_on) {
        return;
    }
    gfx_clear();
    if (k_screens[s_screen].render != NULL) {
        k_screens[s_screen].render();
    }
    if (is_toast_active()) {
        gfx_draw_toast(s_toast_msg);
    }
    display_sh1106_present(gfx_get_fb());
}

/* ================= 1. SCR_SPLASH ================= */
static void splash_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    /* ONLY MODE enters SCR_MENU; ignore all other keys */
    if (key == KEY_MODE) {
        svc_buzzer_beep(BEEP_OK);
        goto_screen(SCR_MENU);
    }
}

static void splash_render(void)
{
    /* Left: 40x40 UTE logo | Right: branding + live RTC clock synced from S3 (NO bottom hint!) */
    gfx_draw_bitmap(2, 12, LOGO_UTE_W, LOGO_UTE_H, &k_logo_ute[0][0]);
    gfx_draw_str(48, 6, "HCM-UTE", true);
    gfx_hline(48, 16, 76, true);
    gfx_draw_str(48, 20, "SmartRemote", true);

    app_clock_t clk;
    char line[24];
    if (svc_clock_get_local(&clk)) {
        snprintf(line, sizeof(line), "%02u:%02u:%02u",
                 (unsigned)(clk.hour % 24U), (unsigned)(clk.min % 60U), (unsigned)(clk.sec % 60U));
        gfx_draw_str(48, 34, line, true);

        if (s_tmr_running) {
            if (s_tmr_rem_s >= 3600U) {
                snprintf(line, sizeof(line), "T %02u:%02uh%s",
                         (unsigned)((s_tmr_rem_s / 3600U) % 100U),
                         (unsigned)((s_tmr_rem_s % 3600U) / 60U),
                         s_alarm_on ? " A" : "");
            } else {
                snprintf(line, sizeof(line), "T %02u:%02u%s",
                         (unsigned)((s_tmr_rem_s / 60U) % 60U),
                         (unsigned)(s_tmr_rem_s % 60U),
                         s_alarm_on ? " A" : "");
            }
        } else {
            snprintf(line, sizeof(line), "%02u/%02u/%02u%s",
                     (unsigned)(clk.day % 100U), (unsigned)(clk.month % 100U),
                     (unsigned)(clk.year % 100U),
                     s_alarm_on ? " A" : "");
        }
        gfx_draw_str(48, 47, line, true);
    } else {
        gfx_draw_str(48, 34, "--:--:--", true);
        if (s_tmr_running) {
            if (s_tmr_rem_s >= 3600U) {
                snprintf(line, sizeof(line), "T %02u:%02uh",
                         (unsigned)((s_tmr_rem_s / 3600U) % 100U),
                         (unsigned)((s_tmr_rem_s % 3600U) / 60U));
            } else {
                snprintf(line, sizeof(line), "T %02u:%02u",
                         (unsigned)((s_tmr_rem_s / 60U) % 60U),
                         (unsigned)(s_tmr_rem_s % 60U));
            }
            gfx_draw_str(48, 47, line, true);
        } else {
            gfx_draw_str(48, 47, "V2.0", true);
        }
    }
}

/* ================= 2. SCR_MENU ================= */
#define MENU_ITEM_COUNT 6
static const char *const k_menu_items[MENU_ITEM_COUNT] = {
    "1. Smart-Air",
    "2. Thiet bi IR",
    "3. Kich ban",
    "4. Hen gio & BT",
    "5. Smart-Hub [Khoa]",
    "6. Cai dat",
};

static void menu_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_UP) {
        s_menu_sel = (s_menu_sel + MENU_ITEM_COUNT - 1) % MENU_ITEM_COUNT;
        keep_in_view(s_menu_sel, &s_menu_top, 4, MENU_ITEM_COUNT);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_menu_sel = (s_menu_sel + 1) % MENU_ITEM_COUNT;
        keep_in_view(s_menu_sel, &s_menu_top, 4, MENU_ITEM_COUNT);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (s_menu_sel == 0) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_SMART_AIR);
        } else if (s_menu_sel == 1) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_IR_LIST);
        } else if (s_menu_sel == 2) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_SCENES);
        } else if (s_menu_sel == 3) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_CLOCK_TIMER);
        } else if (s_menu_sel == 4) {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Dang phat trien");
        } else if (s_menu_sel == 5) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_SETTINGS);
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_SPLASH);
    }
}

static void menu_render(void)
{
    gfx_draw_sys_topbar("MENU", svc_battery_get_pct(),
                        svc_ble_is_connected(), svc_ble_get_rssi_pct());
    for (int r = 0; r < 4; r++) {
        int idx = s_menu_top + r;
        if (idx >= MENU_ITEM_COUNT) {
            break;
        }
        draw_list_row(12 + r * 13, 12, k_menu_items[idx], NULL, idx == s_menu_sel, true);
    }
    gfx_draw_scrollbar(12, 52, MENU_ITEM_COUNT, 4, s_menu_top);
}

/* ================= 3. SCR_SMART_AIR ================= */
#define AIR_ITEM_COUNT 6

static void air_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    air_state_t st;
    svc_air_get_state(&st);

    if (key == KEY_UP) {
        s_air_sel = (s_air_sel + AIR_ITEM_COUNT - 1) % AIR_ITEM_COUNT;
        keep_in_view(s_air_sel, &s_air_top, 4, AIR_ITEM_COUNT);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_air_sel = (s_air_sel + 1) % AIR_ITEM_COUNT;
        keep_in_view(s_air_sel, &s_air_top, 4, AIR_ITEM_COUNT);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (s_air_sel == 0) {
            bool next_on = !st.mode_on;
            if (svc_air_set_mode(next_on)) {
                svc_buzzer_beep(BEEP_OK);
                show_toast(next_on ? "Da bat Smart-Air" : "Da tat Smart-Air");
            } else {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Chua noi BLE");
            }
        } else if (s_air_sel >= 1 && s_air_sel <= 3) {
            uint8_t ridx = (uint8_t)(s_air_sel - 1);
            if (svc_air_set_relay(ridx, !st.relay[ridx])) {
                svc_buzzer_beep(BEEP_OK);
            } else {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Chua noi BLE");
            }
        } else if (s_air_sel == 4) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_AIR_SENSOR);
        } else {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_AIR_OTA);
        }
    } else if (key == KEY_PWR) {
        bool any_on = st.relay[0] || st.relay[1] || st.relay[2];
        if (svc_air_set_all_relays(!any_on)) {
            svc_buzzer_beep(BEEP_OK);
            show_toast(!any_on ? "Bat ca 3 relay" : "Tat ca 3 relay");
        } else {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Chua noi BLE");
        }
    } else if (key == KEY_REPEAT) {
        if (svc_air_request_sync()) {
            svc_buzzer_beep(BEEP_OK);
            show_toast("Da dong bo Air");
        } else {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Chua noi BLE");
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_MENU);
    }
}

static void air_render(void)
{
    air_state_t st;
    svc_air_get_state(&st);
    gfx_draw_sys_topbar("SMART-AIR", svc_battery_get_pct(),
                        svc_ble_is_connected(), svc_ble_get_rssi_pct());

    const char *labels[AIR_ITEM_COUNT] = {
        "Nguon Kit", "R1: Quat", "R2: Loc KK", "R3: Tao am", "Xem chi so >", "Phien ban OTA >"
    };
    for (int r = 0; r < 4; r++) {
        int idx = s_air_top + r;
        if (idx >= AIR_ITEM_COUNT) {
            break;
        }
        const char *tag = NULL;
        if (idx == 0) {
            tag = st.mode_on ? "[ON]" : "[OFF]";
        } else if (idx >= 1 && idx <= 3) {
            tag = st.relay[idx - 1] ? "[ON]" : "[OFF]";
        }
        draw_list_row(12 + r * 13, 12, labels[idx], tag, idx == s_air_sel, true);
    }
    gfx_draw_scrollbar(12, 52, AIR_ITEM_COUNT, 4, s_air_top);
}

/* ================= 4. SCR_AIR_SENSOR ================= */
static void air_sensor_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_REPEAT) {
        if (svc_air_request_sync()) {
            svc_buzzer_beep(BEEP_OK);
            show_toast("Da cap nhat");
        } else {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Chua noi BLE");
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_SMART_AIR);
    }
}

static void air_sensor_render(void)
{
    air_state_t st;
    svc_air_get_state(&st);
    gfx_draw_sys_topbar("CHI SO AIR", svc_battery_get_pct(),
                        svc_ble_is_connected(), svc_ble_get_rssi_pct());

    char line[28];
    snprintf(line, sizeof(line), "Nhiet do : %.1f C", st.temp_c);
    gfx_draw_str(3, 15, line, true);
    snprintf(line, sizeof(line), "Do am    : %.0f %%", st.hum_pct);
    gfx_draw_str(3, 27, line, true);
    snprintf(line, sizeof(line), "CO GM702B: %u ppm", (unsigned)st.co_ppm);
    gfx_draw_str(3, 39, line, true);
    snprintf(line, sizeof(line), "KhiGM102B: %u ppm", (unsigned)st.gas_ppm);
    gfx_draw_str(3, 51, line, true);
}

/* ================= 5. SCR_AIR_OTA ================= */
static bool air_ota_is_busy(ota_status_t st)
{
    return (st == OTA_ST_STARTING || st == OTA_ST_DOWNLOADING ||
            st == OTA_ST_VERIFYING || st == OTA_ST_REBOOTING);
}

static void air_ota_on_enter(void)
{
    s_ota_sel = 0;
    s_ota_top = 0;
    air_ota_info_t ota;
    svc_air_get_ota_info(&ota);
    if (svc_ble_is_connected() && !air_ota_is_busy(ota.status)) {
        svc_air_request_ota_list();
    }
}

static void air_ota_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_SMART_AIR);
        return;
    }

    air_ota_info_t ota;
    svc_air_get_ota_info(&ota);
    if (air_ota_is_busy(ota.status)) {
        return;
    }

    if (key == KEY_REPEAT) {
        if (svc_air_request_ota_list()) {
            svc_buzzer_beep(BEEP_OK);
            show_toast("Dang tai DS OTA...");
        } else {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Chua noi BLE");
        }
        return;
    }

    int total = (int)ota.count;
    if (total <= 0) {
        if (key == KEY_OK) {
            svc_buzzer_beep(BEEP_ERR);
            show_toast(svc_ble_is_connected() ? "Khong co ban OTA" : "[!] Chua noi BLE");
        }
        return;
    }
    if (s_ota_sel >= total) {
        s_ota_sel = 0;
        s_ota_top = 0;
    }

    if (key == KEY_UP) {
        s_ota_sel = (s_ota_sel + total - 1) % total;
        keep_in_view(s_ota_sel, &s_ota_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_ota_sel = (s_ota_sel + 1) % total;
        keep_in_view(s_ota_sel, &s_ota_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (svc_air_send_ota_cmd((uint8_t)s_ota_sel, ota.versions[s_ota_sel])) {
            svc_buzzer_beep(BEEP_OK);
            char msg[28];
            snprintf(msg, sizeof(msg), "Bat dau OTA %s", ota.versions[s_ota_sel]);
            show_toast(msg);
        } else {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Chua noi BLE");
        }
    }
}

static void air_ota_render(void)
{
    air_ota_info_t ota;
    svc_air_get_ota_info(&ota);
    gfx_draw_sys_topbar("OTA AIR", svc_battery_get_pct(),
                        svc_ble_is_connected(), svc_ble_get_rssi_pct());

    if (air_ota_is_busy(ota.status)) {
        char line[28];
        if (ota.target_ver[0] != '\0') {
            snprintf(line, sizeof(line), "Cap nhat: v%s", ota.target_ver);
        } else {
            strlcpy(line, "Dang cap nhat OTA", sizeof(line));
        }
        gfx_draw_str_clip(4, 15, GFX_WIDTH - 8, line, true);

        const char *stage = "Dang bat dau...";
        if (ota.status == OTA_ST_DOWNLOADING) {
            snprintf(line, sizeof(line), "Dang tai: %u%%", (unsigned)ota.progress);
            stage = line;
        } else if (ota.status == OTA_ST_VERIFYING) {
            stage = "Xac thuc SHA256...";
        } else if (ota.status == OTA_ST_REBOOTING) {
            stage = "Khoi dong lai S3...";
        }
        gfx_draw_str_clip(4, 29, GFX_WIDTH - 8, stage, true);

        /* Progress bar */
        const int bx = 6, by = 45, bw = GFX_WIDTH - 12, bh = 10;
        gfx_rect(bx, by, bw, bh, true);
        int fill = ((bw - 4) * (int)ota.progress) / 100;
        if (fill > 0) {
            gfx_fill_rect(bx + 2, by + 2, fill, bh - 4, true);
        }
        return;
    }

    if (!svc_ble_is_connected()) {
        gfx_draw_str_center(GFX_WIDTH / 2, 30, "Chua noi BLE S3", true);
        return;
    }

    if (ota.status == OTA_ST_LOADING && ota.count == 0) {
        gfx_draw_str_center(GFX_WIDTH / 2, 30, "Dang tai DS OTA...", true);
        return;
    }

    int total = (int)ota.count;
    if (total == 0) {
        char cur[26];
        snprintf(cur, sizeof(cur), "Hien tai: v%s", ota.cur_ver);
        gfx_draw_str_center(GFX_WIDTH / 2, 22, cur, true);
        gfx_draw_str_center(GFX_WIDTH / 2, 38, "Khong co ban OTA", true);
        return;
    }

    if (s_ota_sel >= total) {
        s_ota_sel = 0;
        s_ota_top = 0;
    }
    for (int r = 0; r < 4; r++) {
        int idx = s_ota_top + r;
        if (idx >= total) {
            break;
        }
        char left[16];
        snprintf(left, sizeof(left), "v%s", ota.versions[idx]);
        const char *tag = (strcmp(ota.versions[idx], ota.cur_ver) == 0) ? "[NOW]" : NULL;
        draw_list_row(12 + r * 13, 12, left, tag, idx == s_ota_sel, total > 4);
    }
    gfx_draw_scrollbar(12, 52, total, 4, s_ota_top);
}

/* ================= 6. SCR_IR_LIST ================= */
static void ir_list_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    int total = svc_ir_get_dev_count();
    if (key == KEY_UP) {
        s_ir_list_sel = (s_ir_list_sel + total - 1) % total;
        keep_in_view(s_ir_list_sel, &s_ir_list_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_ir_list_sel = (s_ir_list_sel + 1) % total;
        keep_in_view(s_ir_list_sel, &s_ir_list_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        s_cur_dev = (uint8_t)s_ir_list_sel;
        s_ir_dev_sel = 0;
        svc_buzzer_beep(BEEP_OK);
        goto_screen(SCR_IR_DEV);
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_MENU);
    }
}

static void ir_list_render(void)
{
    gfx_draw_ir_topbar("THIET BI IR", NULL, false, is_tx_flashing());
    int total = svc_ir_get_dev_count();
    for (int r = 0; r < 4; r++) {
        int idx = s_ir_list_top + r;
        if (idx >= total) {
            break;
        }
        const ir_dev_t *d = svc_ir_get_dev((uint8_t)idx);
        char tag[8];
        snprintf(tag, sizeof(tag), "%u/%u",
                 (unsigned)svc_ir_count_learned((uint8_t)idx), MAX_BINDABLE_KEYS);
        draw_list_row(12 + r * 13, 12, d->name, tag, idx == s_ir_list_sel, false);
    }
}

/* ================= 7. SCR_IR_DEV ================= */
static void ir_dev_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    const bool is_ac = (d != NULL && d->kind == IR_DEV_AC);
    const int item_cnt = is_ac ? 3 : 2;

    if (key == KEY_UP) {
        s_ir_dev_sel = (s_ir_dev_sel + item_cnt - 1) % item_cnt;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_ir_dev_sel = (s_ir_dev_sel + 1) % item_cnt;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        svc_buzzer_beep(BEEP_OK);
        if (s_ir_dev_sel == 0) {
            s_learn_sel = 0;
            s_learn_top = 0;
            goto_screen(SCR_IR_LEARN_LIST);
        } else if (is_ac && s_ir_dev_sel == 1) {
            s_ac_mode_on = false;
            goto_screen(SCR_AC_CTRL);
        } else {
            /* Normal device item 1, or AC device item 2 ("3. Nut tu hoc") */
            s_ctrl_sel = 0;
            s_ctrl_top = 0;
            s_ctrl_mode_on = false;
            s_last_tx_label[0] = '\0';
            s_last_tx_key = KEY_NONE;
            goto_screen(SCR_IR_CTRL);
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_IR_LIST);
    }
}

static void ir_dev_render(void)
{
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    const bool is_ac = (d != NULL && d->kind == IR_DEV_AC);
    char tag[8];
    snprintf(tag, sizeof(tag), "%u/%u", (unsigned)svc_ir_count_learned(s_cur_dev), MAX_BINDABLE_KEYS);
    gfx_draw_ir_topbar(d ? d->name : "IR", tag, false, is_tx_flashing());

    if (is_ac) {
        draw_list_row(14, 14, "1. Learn", NULL, s_ir_dev_sel == 0, false);
        draw_list_row(30, 14, "2. Dieu khien AC", NULL, s_ir_dev_sel == 1, false);
        draw_list_row(46, 14, "3. Nut tu hoc", NULL, s_ir_dev_sel == 2, false);
    } else {
        draw_list_row(18, 15, "1. Learn", NULL, s_ir_dev_sel == 0, false);
        draw_list_row(37, 15, "2. Dieu khien", NULL, s_ir_dev_sel == 1, false);
    }
}

/* ================= 8. SCR_IR_LEARN_LIST ================= */
static void ir_learn_list_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    int total = 1 + (d ? d->slot_count : 0);

    if (key == KEY_UP) {
        s_learn_sel = (s_learn_sel + total - 1) % total;
        keep_in_view(s_learn_sel, &s_learn_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_learn_sel = (s_learn_sel + 1) % total;
        keep_in_view(s_learn_sel, &s_learn_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (s_learn_sel == 0) {
            if (d && d->slot_count >= MAX_IR_SLOTS_PER_DEV) {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Da day slot");
            } else {
                s_kb_ctx = KB_CTX_NEW_SLOT;
                s_kb_buf[0] = '\0';
                s_kb_len = 0;
                s_kb_row = 0;
                s_kb_col = 0;
                svc_buzzer_beep(BEEP_OK);
                goto_screen(SCR_KB);
            }
        } else {
            s_cur_slot = (uint8_t)(s_learn_sel - 1);
            s_edit_sel = 0;
            s_edit_top = 0;
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_IR_EDIT);
        }
    } else if (key == KEY_REPEAT && s_learn_sel > 0) {
        s_cur_slot = (uint8_t)(s_learn_sel - 1);
        s_bind_ctx = BIND_CTX_THEN_CAP;
        s_bind_return_scr = SCR_IR_LEARN_LIST;
        s_bind_idx = 0;
        if (d) {
            for (int i = 0; i < MAX_BINDABLE_KEYS; i++) {
                if (k_bindable_keys[i] == d->slots[s_cur_slot].bound_key) {
                    s_bind_idx = i;
                    break;
                }
            }
        }
        svc_buzzer_beep(BEEP_OK);
        goto_screen(SCR_IR_BIND_KEY);
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_IR_DEV);
    }
}

static void ir_learn_list_render(void)
{
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    char tag[8];
    snprintf(tag, sizeof(tag), "%u/%u", (unsigned)svc_ir_count_learned(s_cur_dev), MAX_BINDABLE_KEYS);
    gfx_draw_ir_topbar(d ? d->short_name : "LEARN", tag, false, is_tx_flashing());

    int total = 1 + (d ? d->slot_count : 0);
    for (int r = 0; r < 4; r++) {
        int idx = s_learn_top + r;
        if (idx >= total) {
            break;
        }
        if (idx == 0) {
            draw_list_row(12 + r * 13, 12, "+ Them ten moi", NULL, idx == s_learn_sel, total > 4);
        } else {
            const ir_slot_t *s = &d->slots[idx - 1];
            char right[10];
            snprintf(right, sizeof(right), "%s %c",
                     key_name(s->bound_key), s->learned ? '*' : 'o');
            draw_list_row(12 + r * 13, 12, s->label, right, idx == s_learn_sel, total > 4);
        }
    }
    gfx_draw_scrollbar(12, 52, total, 4, s_learn_top);
}

/* ================= 9. SCR_KB ================= */
static void kb_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_UP) {
        s_kb_row = (s_kb_row + KB_ROWS - 1) % KB_ROWS;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_kb_row = (s_kb_row + 1) % KB_ROWS;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_LEFT) {
        if (s_kb_row == 3 && s_kb_col >= 8) {
            s_kb_col = 7;
        } else {
            s_kb_col = (s_kb_col + KB_COLS - 1) % KB_COLS;
        }
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_RIGHT) {
        if (s_kb_row == 3 && s_kb_col >= 8) {
            s_kb_col = 0;
        } else {
            s_kb_col = (s_kb_col + 1) % KB_COLS;
        }
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_REPEAT) {
        if (s_kb_len < IR_LABEL_MAX_LEN) {
            s_kb_buf[s_kb_len++] = '_';
            s_kb_buf[s_kb_len] = '\0';
            svc_buzzer_beep(BEEP_KEY);
        }
    } else if (key == KEY_BACK) {
        if (s_kb_len > 0) {
            s_kb_buf[--s_kb_len] = '\0';
            svc_buzzer_beep(BEEP_KEY);
        } else {
            svc_buzzer_beep(BEEP_KEY);
            goto_screen((s_kb_ctx == KB_CTX_NEW_SLOT) ? SCR_IR_LEARN_LIST : SCR_IR_EDIT);
        }
    } else if (key == KEY_OK) {
        char ch = k_kb_grid[s_kb_row][s_kb_col];
        if (ch == '<') {
            if (s_kb_len > 0) {
                s_kb_buf[--s_kb_len] = '\0';
            }
            svc_buzzer_beep(BEEP_KEY);
        } else if (ch == '\x01') {
            if (s_kb_len == 0) {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Ten trong");
                return;
            }
            if (s_kb_ctx == KB_CTX_NEW_SLOT) {
                int new_idx = svc_ir_add_slot(s_cur_dev, s_kb_buf);
                if (new_idx >= 0) {
                    s_cur_slot = (uint8_t)new_idx;
                    s_bind_ctx = BIND_CTX_THEN_CAP;
                    s_bind_return_scr = SCR_IR_LEARN_LIST;
                    s_bind_idx = 0;
                    svc_buzzer_beep(BEEP_OK);
                    show_toast("Da tao ten moi");
                    goto_screen(SCR_IR_BIND_KEY);
                } else {
                    svc_buzzer_beep(BEEP_ERR);
                    show_toast("[!] Khong them duoc");
                }
            } else {
                svc_ir_rename_slot(s_cur_dev, s_cur_slot, s_kb_buf);
                svc_buzzer_beep(BEEP_OK);
                show_toast("Da doi ten");
                goto_screen(SCR_IR_EDIT);
            }
        } else {
            if (s_kb_len < IR_LABEL_MAX_LEN) {
                s_kb_buf[s_kb_len++] = ch;
                s_kb_buf[s_kb_len] = '\0';
                svc_buzzer_beep(BEEP_KEY);
            } else {
                svc_buzzer_beep(BEEP_ERR);
            }
        }
    }
}

static void kb_render(void)
{
    char line[28];
    snprintf(line, sizeof(line), "Ten:[%s_] %d/%d", s_kb_buf, s_kb_len, IR_LABEL_MAX_LEN);
    gfx_draw_str_clip(1, 1, GFX_WIDTH - 2, line, true);
    gfx_hline(0, 10, GFX_WIDTH, true);

    const int cw = 12;
    const int ch = 12;
    const int ox = 4;
    const int oy = 12;

    for (int r = 0; r < KB_ROWS; r++) {
        for (int c = 0; c < KB_COLS; c++) {
            if (r == 3 && c == 9) {
                continue; /* [OK] spans cols 8-9 */
            }
            bool is_ok = (r == 3 && c == 8);
            int w = is_ok ? (cw * 2) : cw;
            bool sel = (r == s_kb_row) &&
                       (is_ok ? (s_kb_col >= 8) : (s_kb_col == c));
            int x = ox + c * cw;
            int y = oy + r * (ch + 1);
            if (sel) {
                gfx_fill_rect(x, y, w - 1, ch, true);
            } else {
                gfx_rect(x, y, w - 1, ch, true);
            }
            if (is_ok) {
                gfx_draw_str_center(x + (w - 1) / 2, y + 2, "OK", !sel);
            } else {
                gfx_draw_char(x + 3, y + 2, k_kb_grid[r][c], !sel);
            }
        }
    }
}

/* ================= 10. SCR_IR_BIND_KEY ================= */
static void ir_bind_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_LEFT || key == KEY_UP) {
        s_bind_idx = (s_bind_idx + MAX_BINDABLE_KEYS - 1) % MAX_BINDABLE_KEYS;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_RIGHT || key == KEY_DOWN) {
        s_bind_idx = (s_bind_idx + 1) % MAX_BINDABLE_KEYS;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        key_id_t chosen = k_bindable_keys[s_bind_idx];
        char used_by[IR_LABEL_MAX_LEN + 1] = "";
        if (svc_ir_is_key_used(s_cur_dev, chosen, (int)s_cur_slot, used_by, sizeof(used_by))) {
            /* MANDATORY DUPLICATE BLOCK */
            ESP_LOGW(TAG, "Bind blocked: key %s already registered to '%s'",
                     key_name(chosen), used_by);
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Da dang ki roi");
            return;
        }
        if (svc_ir_bind_key(s_cur_dev, s_cur_slot, chosen)) {
            svc_buzzer_beep(BEEP_OK);
            if (s_bind_ctx == BIND_CTX_THEN_CAP) {
                s_cap_return_scr = SCR_IR_LEARN_LIST;
                goto_screen(SCR_IR_CAP);
            } else {
                show_toast("Da doi nut gan");
                goto_screen(SCR_IR_EDIT);
            }
        } else {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Da dang ki roi");
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(s_bind_return_scr);
    }
}

static void ir_bind_render(void)
{
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    char top[22];
    snprintf(top, sizeof(top), "GAN PHIM:%s", d ? d->short_name : "IR");
    gfx_draw_ir_topbar(top, NULL, false, is_tx_flashing());

    const ir_slot_t *s = d ? &d->slots[s_cur_slot] : NULL;
    char line[28];
    snprintf(line, sizeof(line), "Ten lenh: %s", s ? s->label : "?");
    gfx_draw_str_clip(2, 16, GFX_WIDTH - 4, line, true);

    key_id_t chosen = k_bindable_keys[s_bind_idx];
    snprintf(line, sizeof(line), "Phim gan: [< %s >]", key_name(chosen));
    gfx_draw_str(2, 30, line, true);

    char used_by[IR_LABEL_MAX_LEN + 1] = "";
    if (svc_ir_is_key_used(s_cur_dev, chosen, (int)s_cur_slot, used_by, sizeof(used_by))) {
        snprintf(line, sizeof(line), "Da dang ki: %s", used_by);
        gfx_fill_rect(2, 43, GFX_WIDTH - 4, 12, true);
        gfx_draw_str_clip(4, 45, GFX_WIDTH - 8, line, false);
    } else {
        gfx_draw_str(2, 45, "Trang thai: Trong", true);
    }
}

/* ================= 11. SCR_IR_CAP ================= */
static void ir_cap_on_enter(void)
{
    s_cap_remain_s = IR_CAP_TIMEOUT_S;
    svc_buzzer_beep(BEEP_LEARN_START);
    svc_ir_start_capture(s_cur_dev, s_cur_slot);
}

static void ir_cap_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_BACK) {
        svc_ir_cancel_capture();
        svc_buzzer_beep(BEEP_KEY);
        show_toast("Da huy hoc");
        goto_screen(s_cap_return_scr);
    }
}

static void ir_cap_on_event(const app_event_t *evt)
{
    if (evt->type == EVT_IR_CAP_DONE) {
        const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
        char msg[28];
        snprintf(msg, sizeof(msg), "Da luu %s",
                 (d && s_cur_slot < d->slot_count) ? d->slots[s_cur_slot].label : "IR");
        svc_buzzer_beep(BEEP_LEARN_OK);
        show_toast(msg);
        goto_screen(SCR_IR_LEARN_LIST);
    } else if (evt->type == EVT_IR_CAP_TIMEOUT) {
        svc_ir_cancel_capture();
        svc_buzzer_beep(BEEP_LEARN_FAIL);
        show_toast("[!] Het gio hoc");
        goto_screen(SCR_IR_LEARN_LIST);
    } else if (evt->type == EVT_TICK_1S) {
        if (s_cap_remain_s > 0) {
            s_cap_remain_s--;
        }
        if (s_cap_remain_s == 0) {
            svc_ir_cancel_capture();
            svc_buzzer_beep(BEEP_LEARN_FAIL);
            show_toast("[!] Het gio hoc");
            goto_screen(SCR_IR_LEARN_LIST);
        }
    }
}

static void ir_cap_render(void)
{
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    const ir_slot_t *s = d ? &d->slots[s_cur_slot] : NULL;
    char top[22];
    snprintf(top, sizeof(top), "HOC LENH:%s", d ? d->short_name : "IR");
    gfx_draw_ir_topbar(top, NULL, false, false);

    char line[28];
    snprintf(line, sizeof(line), "Ten : %s", s ? s->label : "?");
    gfx_draw_str_clip(2, 16, GFX_WIDTH - 4, line, true);
    snprintf(line, sizeof(line), "Phim: %s", s ? key_name(s->bound_key) : "---");
    gfx_draw_str(2, 27, line, true);

    snprintf(line, sizeof(line), "Cho song IR... %ds", s_cap_remain_s);
    gfx_draw_str(2, 39, line, true);

    /* Countdown progress bar */
    gfx_rect(2, 50, GFX_WIDTH - 4, 9, true);
    int fill_w = ((GFX_WIDTH - 8) * s_cap_remain_s) / IR_CAP_TIMEOUT_S;
    if (fill_w > 0) {
        gfx_fill_rect(4, 52, fill_w, 5, true);
    }
}

/* ================= 12. SCR_IR_EDIT ================= */
static const char *const k_edit_items[5] = {
    "1. Doi ten",
    "2. Doi nut gan",
    "3. Hoc lai IR",
    "4. Xoa nut nay",
    "5. Xoa het IR (TB)",
};

static void ir_edit_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    const ir_slot_t *s = d ? &d->slots[s_cur_slot] : NULL;

    if (key == KEY_UP) {
        s_edit_sel = (s_edit_sel + 4) % 5;
        keep_in_view(s_edit_sel, &s_edit_top, 4, 5);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_edit_sel = (s_edit_sel + 1) % 5;
        keep_in_view(s_edit_sel, &s_edit_top, 4, 5);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK && s != NULL) {
        svc_buzzer_beep(BEEP_OK);
        if (s_edit_sel == 0) {
            s_kb_ctx = KB_CTX_RENAME_SLOT;
            strlcpy(s_kb_buf, s->label, sizeof(s_kb_buf));
            s_kb_len = (int)strlen(s_kb_buf);
            s_kb_row = 0;
            s_kb_col = 0;
            goto_screen(SCR_KB);
        } else if (s_edit_sel == 1) {
            s_bind_ctx = BIND_CTX_EDIT_ONLY;
            s_bind_return_scr = SCR_IR_EDIT;
            s_bind_idx = 0;
            for (int i = 0; i < MAX_BINDABLE_KEYS; i++) {
                if (k_bindable_keys[i] == s->bound_key) {
                    s_bind_idx = i;
                    break;
                }
            }
            goto_screen(SCR_IR_BIND_KEY);
        } else if (s_edit_sel == 2) {
            s_cap_return_scr = SCR_IR_EDIT;
            goto_screen(SCR_IR_CAP);
        } else if (s_edit_sel == 3) {
            s_confirm.kind = CONFIRM_DELETE_SLOT;
            s_confirm.dev_idx = s_cur_dev;
            s_confirm.slot_idx = s_cur_slot;
            strlcpy(s_confirm.target_name, s->label, sizeof(s_confirm.target_name));
            goto_screen(SCR_CONFIRM);
        } else if (s_edit_sel == 4) {
            s_confirm.kind = CONFIRM_CLEAR_DEVICE;
            s_confirm.dev_idx = s_cur_dev;
            s_confirm.slot_idx = 0;
            strlcpy(s_confirm.target_name, d->name, sizeof(s_confirm.target_name));
            goto_screen(SCR_CONFIRM);
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_IR_LEARN_LIST);
    }
}

static void ir_edit_render(void)
{
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    const ir_slot_t *s = d ? &d->slots[s_cur_slot] : NULL;
    char top[26];
    snprintf(top, sizeof(top), "SUA: %s (%s)",
             s ? s->label : "?", s ? key_name(s->bound_key) : "---");
    gfx_draw_ir_topbar(top, NULL, false, is_tx_flashing());

    for (int r = 0; r < 4; r++) {
        int idx = s_edit_top + r;
        if (idx >= 5) {
            break;
        }
        draw_list_row(12 + r * 13, 12, k_edit_items[idx], NULL, idx == s_edit_sel, true);
    }
    gfx_draw_scrollbar(12, 52, 5, 4, s_edit_top);
}

/* ================= 13. SCR_CONFIRM ================= */
static void confirm_on_key(key_id_t key, key_gesture_t gest)
{
    if (key == KEY_OK && gest == GEST_LONG) {
        if (s_confirm.kind == CONFIRM_DELETE_SLOT) {
            svc_ir_delete_slot(s_confirm.dev_idx, s_confirm.slot_idx);
            show_toast("Da xoa nut");
        } else {
            svc_ir_clear_device(s_confirm.dev_idx);
            show_toast("Da xoa het IR");
        }
        svc_buzzer_beep(BEEP_OK);
        s_learn_sel = 0;
        s_learn_top = 0;
        goto_screen(SCR_IR_LEARN_LIST);
    } else if (key == KEY_OK && gest == GEST_SHORT) {
        svc_buzzer_beep(BEEP_ERR);
        show_toast("Giu OK >=0.6s de xoa");
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_IR_EDIT);
    }
}

static void confirm_render(void)
{
    gfx_draw_ir_topbar("XAC NHAN", NULL, false, false);
    gfx_draw_str_center(GFX_WIDTH / 2, 20, "XAC NHAN XOA?", true);
    gfx_draw_str_center(GFX_WIDTH / 2, 34, s_confirm.target_name, true);
}

/* ================= 14. SCR_IR_CTRL ================= */
static void ctrl_send_slot_or_warn(uint8_t slot_idx)
{
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    if (!d || slot_idx >= d->slot_count) {
        return;
    }
    if (svc_ir_send_slot(s_cur_dev, slot_idx)) {
        trigger_tx_flash();
        svc_buzzer_beep(BEEP_TX);
        strlcpy(s_last_tx_label, d->slots[slot_idx].label, sizeof(s_last_tx_label));
        s_last_tx_key = d->slots[slot_idx].bound_key;
    } else {
        svc_buzzer_beep(BEEP_ERR);
        show_toast("[!] Phim chua hoc");
    }
}

static void ir_ctrl_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    if (key == KEY_MODE) {
        s_ctrl_mode_on = !s_ctrl_mode_on;
        svc_buzzer_beep(BEEP_OK);
        return;
    }
    if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_IR_DEV);
        return;
    }

    if (!s_ctrl_mode_on) {
        /* MODE:OFF — list scroll with UP/DOWN, send with OK only */
        int total = d ? d->slot_count : 0;
        if (total == 0) {
            if (key == KEY_OK) {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Chua co nut nao");
            }
            return;
        }
        if (key == KEY_UP) {
            s_ctrl_sel = (s_ctrl_sel + total - 1) % total;
            keep_in_view(s_ctrl_sel, &s_ctrl_top, 4, total);
            svc_buzzer_beep(BEEP_KEY);
        } else if (key == KEY_DOWN) {
            s_ctrl_sel = (s_ctrl_sel + 1) % total;
            keep_in_view(s_ctrl_sel, &s_ctrl_top, 4, total);
            svc_buzzer_beep(BEEP_KEY);
        } else if (key == KEY_OK) {
            ctrl_send_slot_or_warn((uint8_t)s_ctrl_sel);
        }
    } else {
        /* MODE:ON — direct send for any of the 7 bindable keys */
        char lbl[IR_LABEL_MAX_LEN + 1] = "";
        if (svc_ir_send_by_key(s_cur_dev, key, lbl, sizeof(lbl))) {
            trigger_tx_flash();
            svc_buzzer_beep(BEEP_TX);
            strlcpy(s_last_tx_label, lbl, sizeof(s_last_tx_label));
            s_last_tx_key = key;
        } else {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Phim chua hoc");
        }
    }
}

static void ir_ctrl_render(void)
{
    const ir_dev_t *d = svc_ir_get_dev(s_cur_dev);
    gfx_draw_ir_topbar(d ? d->short_name : "IR",
                       s_ctrl_mode_on ? "MODE:ON" : "MODE:OFF",
                       s_ctrl_mode_on, is_tx_flashing());

    if (!s_ctrl_mode_on) {
        int total = d ? d->slot_count : 0;
        if (total == 0) {
            gfx_draw_str_center(GFX_WIDTH / 2, 32, "Chua co nut tu hoc", true);
        } else {
            for (int r = 0; r < 4; r++) {
                int idx = s_ctrl_top + r;
                if (idx >= total) {
                    break;
                }
                const ir_slot_t *s = &d->slots[idx];
                char right[10];
                snprintf(right, sizeof(right), "%s %c",
                         key_name(s->bound_key), s->learned ? '*' : 'o');
                draw_list_row(12 + r * 13, 12, s->label, right, idx == s_ctrl_sel, total > 4);
            }
            gfx_draw_scrollbar(12, 52, total, 4, s_ctrl_top);
        }
    } else {
        /* 3x3 physical key map grid (4-5 char labels) */
        static const key_id_t grid_keys[3][3] = {
            { KEY_PWR,  KEY_UP,   KEY_BACK   },
            { KEY_LEFT, KEY_OK,   KEY_RIGHT  },
            { KEY_MODE, KEY_DOWN, KEY_REPEAT },
        };
        const int cw = 41;
        const int ch = 13;
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                key_id_t k = grid_keys[r][c];
                char cell[7] = "---";
                if (k == KEY_BACK) {
                    strlcpy(cell, "BACK", sizeof(cell));
                } else if (k == KEY_MODE) {
                    strlcpy(cell, "MODE", sizeof(cell));
                } else if (d != NULL) {
                    for (uint8_t i = 0; i < d->slot_count; i++) {
                        if (d->slots[i].bound_key == k && d->slots[i].learned) {
                            snprintf(cell, sizeof(cell), "%.5s", d->slots[i].label);
                            break;
                        }
                    }
                }
                int x = 2 + c * (cw + 1);
                int y = 12 + r * (ch + 1);
                gfx_rect(x, y, cw, ch, true);
                gfx_draw_str_center(x + cw / 2, y + 3, cell, true);
            }
        }
        char last[28];
        if (s_last_tx_label[0] != '\0') {
            snprintf(last, sizeof(last), "Last: %s (%s)", s_last_tx_label, key_name(s_last_tx_key));
        } else {
            strlcpy(last, "Last: ---", sizeof(last));
        }
        gfx_draw_str_clip(2, 55, GFX_WIDTH - 4, last, true);
    }
}

/* ================= 15. SCR_AC_CTRL ================= */
static void ac_ctrl_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_LEFT || key == KEY_RIGHT) {
        svc_ir_cycle_ac_proto((key == KEY_RIGHT) ? 1 : -1);
        svc_buzzer_beep(BEEP_KEY);
        ac_state_t ac;
        svc_ir_get_ac_state(&ac);
        char msg[26];
        snprintf(msg, sizeof(msg), "Hang AC: %s", ac.proto);
        show_toast(msg);
    } else if (key == KEY_OK) {
        svc_buzzer_beep(BEEP_OK);
        s_ac_key_sel = 0;
        s_ac_key_top = 0;
        s_ac_mode_on = false;
        goto_screen(SCR_AC_KEYS);
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_IR_DEV);
    }
}

static void ac_ctrl_render(void)
{
    ac_state_t ac;
    svc_ir_get_ac_state(&ac);
    gfx_draw_ir_topbar("DK: DIEU HOA", NULL, false, is_tx_flashing());

    char line[32];
    snprintf(line, sizeof(line), "Set: %uC | %s",
             (unsigned)ac.temp_c, k_ac_modes[ac.mode]);
    gfx_draw_str(3, 15, line, true);
    snprintf(line, sizeof(line), "Swing:%s | Gio:%s",
             ac.swing_on ? "ON " : "OFF", k_ac_fans[ac.fan]);
    gfx_draw_str(3, 27, line, true);
    snprintf(line, sizeof(line), "Nguon:%s | <%s>",
             ac.power_on ? "ON " : "OFF", ac.proto);
    gfx_draw_str_clip(3, 39, GFX_WIDTH - 6, line, true);

    /* Actionable button (NOT a footer hint) */
    gfx_fill_rect(6, 51, GFX_WIDTH - 12, 12, true);
    gfx_draw_str_center(GFX_WIDTH / 2, 53, "> [Nut dieu khien]", false);
}

/* ================= 16. SCR_AC_KEYS ================= */
static const char *const k_ac_cmds[6] = {
    "Bat/Tat",
    "Tang ND (+1C)",
    "Giam ND (-1C)",
    "Doi Mode",
    "Doi Gio",
    "Doi Swing",
};

static void ac_exec_cmd(int cmd_idx, bool step_multi)
{
    ac_state_t ac;
    svc_ir_get_ac_state(&ac);
    char msg[26];

    switch (cmd_idx) {
    case 0:
        ac.power_on = !ac.power_on;
        snprintf(msg, sizeof(msg), "Nguon: %s", ac.power_on ? "ON" : "OFF");
        break;
    case 1:
        if (ac.temp_c < 30) {
            ac.temp_c++;
            snprintf(msg, sizeof(msg), "Nhiet do: %uC", (unsigned)ac.temp_c);
        } else {
            snprintf(msg, sizeof(msg), "Nhiet do: %uC (Max)", (unsigned)ac.temp_c);
        }
        break;
    case 2:
        if (ac.temp_c > 16) {
            ac.temp_c--;
            snprintf(msg, sizeof(msg), "Nhiet do: %uC", (unsigned)ac.temp_c);
        } else {
            snprintf(msg, sizeof(msg), "Nhiet do: %uC (Min)", (unsigned)ac.temp_c);
        }
        break;
    case 3:
        if (step_multi) {
            ac.mode = (ac_mode_t)((ac.mode + 1) % AC_MODE_COUNT);
        }
        snprintf(msg, sizeof(msg), "Gui Mode: %s", k_ac_modes[ac.mode]);
        break;
    case 4:
        if (step_multi) {
            ac.fan = (ac_fan_t)((ac.fan + 1) % AC_FAN_COUNT);
        }
        snprintf(msg, sizeof(msg), "Gui Gio: %s", k_ac_fans[ac.fan]);
        break;
    case 5:
        if (step_multi) {
            ac.swing_on = !ac.swing_on;
        }
        snprintf(msg, sizeof(msg), "Gui Dao gio: %s", ac.swing_on ? "ON" : "OFF");
        break;
    default:
        return;
    }

    svc_ir_send_ac_state(&ac);
    trigger_tx_flash();
    svc_buzzer_beep(BEEP_TX);
    show_toast(msg);
}

static void ac_preview_step(int cmd_idx, int delta)
{
    ac_state_t ac;
    svc_ir_get_ac_state(&ac);
    if (cmd_idx == 3) {
        int next = ((int)ac.mode + delta) % AC_MODE_COUNT;
        if (next < 0) next += AC_MODE_COUNT;
        ac.mode = (ac_mode_t)next;
    } else if (cmd_idx == 4) {
        int next = ((int)ac.fan + delta) % AC_FAN_COUNT;
        if (next < 0) next += AC_FAN_COUNT;
        ac.fan = (ac_fan_t)next;
    } else if (cmd_idx == 5) {
        ac.swing_on = !ac.swing_on;
    } else {
        return;
    }
    /* Local preview only: do NOT transmit IR until user confirms with OK */
    svc_ir_set_ac_state(&ac);
    svc_buzzer_beep(BEEP_KEY);
}

static void ac_keys_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_MODE) {
        s_ac_mode_on = !s_ac_mode_on;
        svc_buzzer_beep(BEEP_OK);
        return;
    }
    if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_AC_CTRL);
        return;
    }
    if (!s_ac_mode_on) {
        if (key == KEY_UP) {
            s_ac_key_sel = (s_ac_key_sel + 5) % 6;
            keep_in_view(s_ac_key_sel, &s_ac_key_top, 4, 6);
            svc_buzzer_beep(BEEP_KEY);
        } else if (key == KEY_DOWN) {
            s_ac_key_sel = (s_ac_key_sel + 1) % 6;
            keep_in_view(s_ac_key_sel, &s_ac_key_top, 4, 6);
            svc_buzzer_beep(BEEP_KEY);
        } else if (key == KEY_LEFT) {
            ac_preview_step(s_ac_key_sel, -1);
        } else if (key == KEY_RIGHT) {
            ac_preview_step(s_ac_key_sel, +1);
        } else if (key == KEY_OK) {
            /* Bat/Tat & Temp step+send immediately; Mode/Gio/Swing send selected option */
            ac_exec_cmd(s_ac_key_sel, false);
        }
    } else {
        /* Direct shortcuts in MODE:ON */
        if (key == KEY_PWR)        ac_exec_cmd(0, true);
        else if (key == KEY_UP)    ac_exec_cmd(1, true);
        else if (key == KEY_DOWN)  ac_exec_cmd(2, true);
        else if (key == KEY_LEFT)  ac_exec_cmd(3, true);
        else if (key == KEY_RIGHT) ac_exec_cmd(4, true);
        else if (key == KEY_OK)    ac_exec_cmd(5, true);
    }
}

static void ac_keys_render(void)
{
    ac_state_t ac;
    svc_ir_get_ac_state(&ac);
    gfx_draw_ir_topbar("DIEU HOA",
                       s_ac_mode_on ? "MODE:ON" : "MODE:OFF",
                       s_ac_mode_on, is_tx_flashing());
    const char *tags[6] = { "PWR", "UP", "DOWN", "LEFT", "RIGHT", "OK" };
    char val_buf[10];
    for (int r = 0; r < 4; r++) {
        int idx = s_ac_key_top + r;
        if (idx >= 6) {
            break;
        }
        const char *right = tags[idx];
        if (!s_ac_mode_on) {
            bool sel = (idx == s_ac_key_sel);
            switch (idx) {
            case 0: strlcpy(val_buf, ac.power_on ? "ON" : "OFF", sizeof(val_buf)); break;
            case 1:
            case 2: snprintf(val_buf, sizeof(val_buf), "%uC", (unsigned)ac.temp_c); break;
            case 3: snprintf(val_buf, sizeof(val_buf), sel ? "<%s>" : "%s", k_ac_modes[ac.mode]); break;
            case 4: snprintf(val_buf, sizeof(val_buf), sel ? "<%s>" : "%s", k_ac_fans[ac.fan]); break;
            case 5: snprintf(val_buf, sizeof(val_buf), sel ? "<%s>" : "%s", ac.swing_on ? "ON" : "OFF"); break;
            default: val_buf[0] = '\0'; break;
            }
            right = val_buf;
        }
        draw_list_row(12 + r * 13, 12, k_ac_cmds[idx],
                      right,
                      idx == s_ac_key_sel, true);
    }
    gfx_draw_scrollbar(12, 52, 6, 4, s_ac_key_top);
}

/* ================= 17. SCR_SETTINGS ================= */
static void settings_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_UP) {
        s_settings_sel = (s_settings_sel + 2) % 3;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_settings_sel = (s_settings_sel + 1) % 3;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (s_settings_sel == 0) {
            s_settings.buzzer_on = !s_settings.buzzer_on;
            svc_settings_save_deferred(&s_settings);
            svc_buzzer_beep(BEEP_OK);
        } else if (s_settings_sel == 1) {
            s_settings.screen_timeout = (scr_timeout_opt_t)((s_settings.screen_timeout + 1) % SCR_TO_COUNT);
            svc_settings_save_deferred(&s_settings);
            s_idle_s = 0;
            svc_buzzer_beep(BEEP_OK);
        } else {
            s_ble_sel = 0;
            s_ble_top = 0;
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_BLE_LIST);
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_MENU);
    }
}

static void settings_render(void)
{
    gfx_draw_sys_topbar("CAI DAT", svc_battery_get_pct(),
                        svc_ble_is_connected(), svc_ble_get_rssi_pct());

    draw_list_row(14, 14, "Buzzer", s_settings.buzzer_on ? "[ON]" : "[OFF]",
                  s_settings_sel == 0, false);
    draw_list_row(30, 14, "Tat man sau", k_timeout_labels[s_settings.screen_timeout],
                  s_settings_sel == 1, false);
    draw_list_row(46, 14, "BLE >", svc_ble_is_connected() ? "[KN]" : "[---]",
                  s_settings_sel == 2, false);
}

/* ================= 18. SCR_BLE_LIST ================= */
static void ble_list_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    ble_dev_t devs[MAX_BLE_DEVICES];
    int count = svc_ble_get_devices(devs, MAX_BLE_DEVICES);
    int total = 1 + count;

    if (key == KEY_UP) {
        s_ble_sel = (s_ble_sel + total - 1) % total;
        keep_in_view(s_ble_sel, &s_ble_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_ble_sel = (s_ble_sel + 1) % total;
        keep_in_view(s_ble_sel, &s_ble_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (s_ble_sel == 0) {
            svc_ble_start_scan();
            svc_buzzer_beep(BEEP_OK);
            show_toast("Dang quet BLE...");
        } else {
            uint8_t idx = (uint8_t)(s_ble_sel - 1);
            if (devs[idx].connected) {
                svc_ble_disconnect();
                svc_buzzer_beep(BEEP_OK);
                show_toast("Da ngat ket noi");
            } else if (svc_ble_connect(idx)) {
                svc_buzzer_beep(BEEP_OK);
                show_toast(svc_ble_is_connected() ? "Da ket noi BLE" : "Dang ket noi...");
            } else {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Dang phat trien");
            }
        }
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_SETTINGS);
    }
}

static void ble_list_on_event(const app_event_t *evt)
{
    if (evt->type == EVT_BLE_SCAN_DONE) {
        show_toast("Quet BLE xong");
    } else if (evt->type == EVT_BLE_STATE) {
        show_toast(evt->data.ble.connected ? "Da ket noi BLE" : "Mat ket noi BLE");
    }
}

static void ble_list_render(void)
{
    gfx_draw_sys_topbar("BLE", svc_battery_get_pct(),
                        svc_ble_is_connected(), svc_ble_get_rssi_pct());

    ble_dev_t devs[MAX_BLE_DEVICES];
    int count = svc_ble_get_devices(devs, MAX_BLE_DEVICES);
    int total = 1 + count;

    for (int r = 0; r < 4; r++) {
        int idx = s_ble_top + r;
        if (idx >= total) {
            break;
        }
        if (idx == 0) {
            draw_list_row(12 + r * 13, 12,
                          svc_ble_is_scanning() ? "[ Dang quet... ]" : "[ Quet thiet bi ]",
                          NULL, idx == s_ble_sel, total > 4);
        } else {
            const ble_dev_t *bd = &devs[idx - 1];
            draw_list_row(12 + r * 13, 12, bd->name,
                          bd->connected ? "[KN*]" : "[---]",
                          idx == s_ble_sel, total > 4);
        }
    }
    gfx_draw_scrollbar(12, 52, total, 4, s_ble_top);
}

/* ================= 19. SCR_SCENES (1-Touch BLE + IR Macros) ================= */
#define SCENE_COUNT 4
typedef struct {
    const char *name;
    const char *tag;
    bool all_same;
    bool relay[3];
    bool ac_power;
    uint8_t ac_temp;
    ac_mode_t ac_mode;
    ac_fan_t ac_fan;
    bool ac_swing;
} scene_def_t;

static const scene_def_t k_scenes[SCENE_COUNT] = {
    {
        .name = "1. Di ngu",     .tag = "27C",
        .all_same = false,       .relay = { false, true, true },
        .ac_power = true,        .ac_temp = 27, .ac_mode = AC_MODE_COOL,
        .ac_fan = AC_FAN_LOW,    .ac_swing = false,
    },
    {
        .name = "2. Lam mat",    .tag = "22C",
        .all_same = false,       .relay = { true, true, false },
        .ac_power = true,        .ac_temp = 22, .ac_mode = AC_MODE_COOL,
        .ac_fan = AC_FAN_HIGH,   .ac_swing = true,
    },
    {
        .name = "3. Ra ngoai",   .tag = "OFF",
        .all_same = true,        .relay = { false, false, false },
        .ac_power = false,       .ac_temp = 25, .ac_mode = AC_MODE_COOL,
        .ac_fan = AC_FAN_AUTO,   .ac_swing = false,
    },
    {
        .name = "4. Ve nha",     .tag = "25C",
        .all_same = true,        .relay = { true, true, true },
        .ac_power = true,        .ac_temp = 25, .ac_mode = AC_MODE_COOL,
        .ac_fan = AC_FAN_AUTO,   .ac_swing = true,
    },
};

static void run_scene(int idx)
{
    if (idx < 0 || idx >= SCENE_COUNT) {
        return;
    }
    const scene_def_t *sc = &k_scenes[idx];

    /* 1. BLE Smart-Air relays (only send changed channels to keep BLE snappy) */
    bool ble_ok = svc_ble_is_connected();
    if (ble_ok) {
        if (sc->all_same) {
            svc_air_set_all_relays(sc->relay[0]);
        } else {
            air_state_t cur;
            svc_air_get_state(&cur);
            for (uint8_t i = 0; i < 3; i++) {
                if (cur.relay[i] != sc->relay[i]) {
                    svc_air_set_relay(i, sc->relay[i]);
                }
            }
        }
    }

    /* 2. IR Air Conditioner state (preserve user's selected AC brand) */
    ac_state_t ac;
    svc_ir_get_ac_state(&ac);
    ac.power_on = sc->ac_power;
    if (sc->ac_power) {
        ac.temp_c = sc->ac_temp;
        ac.mode = sc->ac_mode;
        ac.fan = sc->ac_fan;
        ac.swing_on = sc->ac_swing;
    }
    svc_ir_send_ac_state(&ac);
    trigger_tx_flash();
    svc_buzzer_beep(BEEP_LEARN_OK);

    char msg[26];
    snprintf(msg, sizeof(msg), "%s%s", sc->name + 3, ble_ok ? " (OK)" : " (IR)");
    show_toast(msg);
}

static void scenes_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_UP) {
        s_scene_sel = (s_scene_sel + SCENE_COUNT - 1) % SCENE_COUNT;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_scene_sel = (s_scene_sel + 1) % SCENE_COUNT;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        run_scene(s_scene_sel);
    } else if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_MENU);
    }
}

static void scenes_render(void)
{
    gfx_draw_ir_topbar("KICH BAN", svc_ble_is_connected() ? "BLE+IR" : "IR",
                       false, is_tx_flashing());
    for (int i = 0; i < SCENE_COUNT; i++) {
        draw_list_row(12 + i * 13, 12, k_scenes[i].name, k_scenes[i].tag,
                      i == s_scene_sel, false);
    }
}

/* ================= 20. SCR_CLOCK_TIMER (Timer & Alarm Menu) ================= */
static uint32_t tmr_configured_total_s(void)
{
    return (uint32_t)s_tmr_h * 3600U + (uint32_t)s_tmr_m * 60U + (uint32_t)s_tmr_s;
}

static void tmr_unpack_to_hms(uint32_t total_s)
{
    if (total_s > 86399U) {
        total_s = 86399U;
    }
    s_tmr_h = (uint8_t)(total_s / 3600U);
    s_tmr_m = (uint8_t)((total_s % 3600U) / 60U);
    s_tmr_s = (uint8_t)(total_s % 60U);
}

static void draw_hms_boxes(uint8_t h, uint8_t m, uint8_t s, int active_field)
{
    static const int k_bx[3] = { 11, 49, 87 };
    static const char *const k_lbl[3] = { "Gio", "Phut", "Giay" };
    const uint8_t vals[3] = { (uint8_t)(h % 24U), (uint8_t)(m % 60U), (uint8_t)(s % 60U) };

    for (int i = 0; i < 3; i++) {
        int bx = k_bx[i];
        int cx = bx + 15;
        bool sel = (i == active_field);

        if (sel) {
            /* Up caret */
            gfx_set_px(cx, 14, true);
            gfx_hline(cx - 1, 15, 3, true);
            gfx_hline(cx - 2, 16, 5, true);

            gfx_fill_rect(bx, 18, 30, 16, true);

            /* Down caret */
            gfx_hline(cx - 2, 35, 5, true);
            gfx_hline(cx - 1, 36, 3, true);
            gfx_set_px(cx, 37, true);
        } else {
            gfx_rect(bx, 18, 30, 16, true);
        }

        char num[4];
        snprintf(num, sizeof(num), "%02u", (unsigned)vals[i]);
        gfx_draw_str_center(cx, 22, num, !sel);
        gfx_draw_str_center(cx, 39, k_lbl[i], true);
    }

    /* Colon separators between HH : MM : SS */
    gfx_draw_str(43, 22, ":", true);
    gfx_draw_str(81, 22, ":", true);
}

static void start_ringing(const char *msg, uint8_t seconds)
{
    s_ringing = true;
    s_ring_left_s = seconds;
    strlcpy(s_ring_msg, msg, sizeof(s_ring_msg));
    s_idle_s = 0;
    if (!s_display_on) {
        s_display_on = true;
        display_sh1106_set_power(true);
    }
    svc_buzzer_beep(BEEP_ERR);
    show_toast(s_ring_msg);
}

static void execute_timer_action(void)
{
    if (s_tmr_action == TMR_ACT_OFF_AIR || s_tmr_action == TMR_ACT_OFF_ALL) {
        if (svc_ble_is_connected()) {
            svc_air_set_all_relays(false);
        }
    }
    if (s_tmr_action == TMR_ACT_OFF_AC || s_tmr_action == TMR_ACT_OFF_ALL) {
        ac_state_t ac;
        svc_ir_get_ac_state(&ac);
        ac.power_on = false;
        svc_ir_send_ac_state(&ac);
        trigger_tx_flash();
    }
}

static void clock_timer_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_MENU);
    } else if (key == KEY_UP) {
        s_timer_sel = (s_timer_sel + 2) % 3;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_timer_sel = (s_timer_sel + 1) % 3;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        svc_buzzer_beep(BEEP_OK);
        if (s_timer_sel == 0) {
            goto_screen(SCR_TIMER_EDIT);
        } else if (s_timer_sel == 1) {
            goto_screen(SCR_ALARM_EDIT);
        } else {
            s_alarm_hist_return = SCR_CLOCK_TIMER;
            s_alarm_hist_sel = 0;
            s_alarm_hist_top = 0;
            goto_screen(SCR_ALARM_HIST);
        }
    }
}

static void clock_timer_render(void)
{
    app_clock_t clk;
    char clk_tag[10] = "--:--";
    if (svc_clock_get_local(&clk)) {
        snprintf(clk_tag, sizeof(clk_tag), "%02u:%02u",
                 (unsigned)(clk.hour % 24U), (unsigned)(clk.min % 60U));
    }
    gfx_draw_ir_topbar("HEN GIO", clk_tag, s_ringing, is_tx_flashing());

    char right[16];
    if (s_tmr_running) {
        if (s_tmr_rem_s >= 3600U) {
            snprintf(right, sizeof(right), "%02u:%02uh*",
                     (unsigned)((s_tmr_rem_s / 3600U) % 100U),
                     (unsigned)((s_tmr_rem_s % 3600U) / 60U));
        } else {
            snprintf(right, sizeof(right), "%02u:%02u*",
                     (unsigned)((s_tmr_rem_s / 60U) % 60U),
                     (unsigned)(s_tmr_rem_s % 60U));
        }
    } else {
        strlcpy(right, "Tat", sizeof(right));
    }
    draw_list_row(12, 12, "1. Dem nguoc", right, s_timer_sel == 0, false);

    if (s_alarm_on) {
        snprintf(right, sizeof(right), "%02u:%02u*",
                 (unsigned)(s_alarm_hour % 24U), (unsigned)(s_alarm_min % 60U));
    } else {
        strlcpy(right, "Tat", sizeof(right));
    }
    draw_list_row(25, 12, "2. Bao thuc", right, s_timer_sel == 1, false);

    alarm_hist_t hist;
    svc_alarm_hist_load(&hist);
    snprintf(right, sizeof(right), "(%u/%u)",
             (unsigned)(hist.count % 10U), (unsigned)MAX_ALARM_HISTORY);
    draw_list_row(38, 12, "3. Lich su BT", right, s_timer_sel == 2, false);
}

/* ================= 21. SCR_TIMER_EDIT (Countdown HH:MM:SS) ================= */
static void timer_edit_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_CLOCK_TIMER);
        return;
    }

    if (key == KEY_OK) {
        if (!s_tmr_running) {
            uint32_t total = tmr_configured_total_s();
            if (total == 0) {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Nhap thoi gian");
            } else {
                s_tmr_rem_s = total;
                if (s_tmr_set_s == 0) {
                    s_tmr_set_s = total;
                }
                s_tmr_running = true;
                svc_buzzer_beep(BEEP_OK);
                show_toast("Bat dau dem nguoc");
            }
        } else {
            s_tmr_running = false;
            tmr_unpack_to_hms(s_tmr_rem_s);
            svc_buzzer_beep(BEEP_KEY);
            show_toast("Tam dung");
        }
        return;
    }

    if (key == KEY_REPEAT) {
        s_tmr_running = false;
        uint32_t cur = tmr_configured_total_s();
        if (s_tmr_set_s > 0 && cur != s_tmr_set_s) {
            tmr_unpack_to_hms(s_tmr_set_s);
            s_tmr_rem_s = s_tmr_set_s;
        } else {
            s_tmr_h = 0;
            s_tmr_m = 0;
            s_tmr_s = 0;
            s_tmr_rem_s = 0;
            s_tmr_set_s = 0;
        }
        svc_buzzer_beep(BEEP_KEY);
        show_toast("Da dat lai");
        return;
    }

    if (key == KEY_LEFT) {
        s_tmr_field = (s_tmr_field + 3) % 4;
        svc_buzzer_beep(BEEP_KEY);
        return;
    }
    if (key == KEY_RIGHT) {
        s_tmr_field = (s_tmr_field + 1) % 4;
        svc_buzzer_beep(BEEP_KEY);
        return;
    }

    if (key == KEY_UP || key == KEY_DOWN) {
        if (s_tmr_running) {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("Nhan OK de tam dung");
            return;
        }
        bool up = (key == KEY_UP);
        if (s_tmr_field == 0) {
            s_tmr_h = (uint8_t)((s_tmr_h + (up ? 1U : 23U)) % 24U);
        } else if (s_tmr_field == 1) {
            s_tmr_m = (uint8_t)((s_tmr_m + (up ? 1U : 59U)) % 60U);
        } else if (s_tmr_field == 2) {
            s_tmr_s = (uint8_t)((s_tmr_s + (up ? 1U : 59U)) % 60U);
        } else {
            int delta = up ? 1 : (TMR_ACT_COUNT - 1);
            s_tmr_action = (tmr_action_t)((s_tmr_action + delta) % TMR_ACT_COUNT);
        }
        if (s_tmr_field < 3) {
            s_tmr_rem_s = tmr_configured_total_s();
            s_tmr_set_s = s_tmr_rem_s;
        }
        svc_buzzer_beep(BEEP_KEY);
    }
}

static void timer_edit_render(void)
{
    gfx_draw_ir_topbar("DEM NGUOC", s_tmr_running ? "RUN" : "STOP",
                       s_tmr_running, is_tx_flashing());

    uint8_t dh = s_tmr_h;
    uint8_t dm = s_tmr_m;
    uint8_t ds = s_tmr_s;
    if (s_tmr_running) {
        dh = (uint8_t)((s_tmr_rem_s / 3600U) % 24U);
        dm = (uint8_t)((s_tmr_rem_s % 3600U) / 60U);
        ds = (uint8_t)(s_tmr_rem_s % 60U);
    }
    int active_box = (!s_tmr_running && s_tmr_field < 3) ? s_tmr_field : -1;
    draw_hms_boxes(dh, dm, ds, active_box);

    bool act_sel = (!s_tmr_running && s_tmr_field == 3);
    char act_right[16];
    snprintf(act_right, sizeof(act_right), act_sel ? "<%s>" : "%s",
             k_tmr_act_names[s_tmr_action]);
    draw_list_row(50, 12, "Het gio", act_right, act_sel, false);
}

/* ================= 22. SCR_ALARM_EDIT (Alarm HH:MM:SS) ================= */
static void alarm_edit_on_enter(void)
{
    app_clock_t clk;
    if (!s_alarm_inited_from_clk && svc_clock_get_local(&clk)) {
        uint16_t total_m = (uint16_t)((clk.hour * 60U + clk.min + 1U) % 1440U);
        s_alarm_hour = (uint8_t)(total_m / 60U);
        s_alarm_min  = (uint8_t)(total_m % 60U);
        s_alarm_sec  = 0;
        s_alarm_inited_from_clk = true;
    }
}

static void alarm_edit_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(SCR_CLOCK_TIMER);
        return;
    }

    if (key == KEY_LEFT) {
        s_alarm_field = (s_alarm_field + 2) % 3;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_RIGHT) {
        s_alarm_field = (s_alarm_field + 1) % 3;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_UP || key == KEY_DOWN) {
        bool up = (key == KEY_UP);
        if (s_alarm_field == 0) {
            s_alarm_hour = (uint8_t)((s_alarm_hour + (up ? 1U : 23U)) % 24U);
        } else if (s_alarm_field == 1) {
            s_alarm_min = (uint8_t)((s_alarm_min + (up ? 1U : 59U)) % 60U);
        } else {
            s_alarm_sec = (uint8_t)((s_alarm_sec + (up ? 1U : 59U)) % 60U);
        }
        s_alarm_inited_from_clk = true;
        s_alarm_last_fired_key = -1;
        if (s_alarm_on) {
            s_alarm_dirty = true;
        }
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (!s_alarm_on || s_alarm_dirty) {
            app_clock_t clk;
            if (!svc_clock_get_local(&clk)) {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Cho dong bo gio");
                return;
            }
            s_alarm_on = true;
            s_alarm_dirty = false;
            s_alarm_last_fired_key = -1;
            svc_alarm_hist_add(s_alarm_hour, s_alarm_min, s_alarm_sec);
            svc_buzzer_beep(BEEP_OK);
            char msg[28];
            snprintf(msg, sizeof(msg), "Bat BT %02u:%02u:%02u",
                     (unsigned)(s_alarm_hour % 24U),
                     (unsigned)(s_alarm_min % 60U),
                     (unsigned)(s_alarm_sec % 60U));
            show_toast(msg);
        } else {
            s_alarm_on = false;
            s_alarm_dirty = false;
            s_alarm_last_fired_key = -1;
            svc_buzzer_beep(BEEP_OK);
            show_toast("Da tat bao thuc");
        }
    } else if (key == KEY_REPEAT) {
        s_alarm_hist_return = SCR_ALARM_EDIT;
        s_alarm_hist_sel = 0;
        s_alarm_hist_top = 0;
        svc_buzzer_beep(BEEP_OK);
        goto_screen(SCR_ALARM_HIST);
    }
}

static void alarm_edit_render(void)
{
    app_clock_t clk;
    char clk_tag[10] = "--:--";
    if (svc_clock_get_local(&clk)) {
        snprintf(clk_tag, sizeof(clk_tag), "%02u:%02u",
                 (unsigned)(clk.hour % 24U), (unsigned)(clk.min % 60U));
    }
    gfx_draw_ir_topbar("BAO THUC", clk_tag, s_ringing, is_tx_flashing());

    draw_hms_boxes(s_alarm_hour, s_alarm_min, s_alarm_sec, s_alarm_field);

    if (s_alarm_on && !s_alarm_dirty) {
        gfx_fill_rect(12, 50, 104, 12, true);
        gfx_draw_str_center(GFX_WIDTH / 2, 52, "Trang thai: BAT", false);
    } else if (s_alarm_on && s_alarm_dirty) {
        gfx_rect(12, 50, 104, 12, true);
        gfx_draw_str_center(GFX_WIDTH / 2, 52, "Nhan OK de luu", true);
    } else {
        gfx_rect(12, 50, 104, 12, true);
        gfx_draw_str_center(GFX_WIDTH / 2, 52, "Trang thai: TAT", true);
    }
}

/* ================= 23. SCR_ALARM_HIST (Saved Alarm History) ================= */
static void alarm_hist_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_BACK) {
        svc_buzzer_beep(BEEP_KEY);
        goto_screen(s_alarm_hist_return);
        return;
    }

    alarm_hist_t hist;
    svc_alarm_hist_load(&hist);
    int total = hist.count;
    if (total == 0) {
        if (key == KEY_OK || key == KEY_REPEAT) {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("Chua co lich su");
        }
        return;
    }
    if (s_alarm_hist_sel >= total) {
        s_alarm_hist_sel = total - 1;
    }

    if (key == KEY_UP) {
        s_alarm_hist_sel = (s_alarm_hist_sel + total - 1) % total;
        keep_in_view(s_alarm_hist_sel, &s_alarm_hist_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_alarm_hist_sel = (s_alarm_hist_sel + 1) % total;
        keep_in_view(s_alarm_hist_sel, &s_alarm_hist_top, 4, total);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        const alarm_entry_t *e = &hist.items[s_alarm_hist_sel];
        s_alarm_hour = e->hour;
        s_alarm_min  = e->min;
        s_alarm_sec  = e->sec;
        s_alarm_inited_from_clk = true;
        s_alarm_last_fired_key = -1;
        s_alarm_dirty = false;

        app_clock_t clk;
        if (svc_clock_get_local(&clk)) {
            s_alarm_on = true;
            svc_alarm_hist_add(s_alarm_hour, s_alarm_min, s_alarm_sec);
            svc_buzzer_beep(BEEP_OK);
            char msg[28];
            snprintf(msg, sizeof(msg), "Bat BT %02u:%02u:%02u",
                     (unsigned)(s_alarm_hour % 24U),
                     (unsigned)(s_alarm_min % 60U),
                     (unsigned)(s_alarm_sec % 60U));
            show_toast(msg);
        } else {
            s_alarm_on = false;
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Cho dong bo gio");
        }
        goto_screen(SCR_ALARM_EDIT);
    } else if (key == KEY_REPEAT) {
        svc_alarm_hist_delete((uint8_t)s_alarm_hist_sel);
        svc_alarm_hist_load(&hist);
        if (s_alarm_hist_sel >= hist.count && hist.count > 0) {
            s_alarm_hist_sel = hist.count - 1;
        }
        if (hist.count == 0) {
            s_alarm_hist_sel = 0;
            s_alarm_hist_top = 0;
        } else {
            keep_in_view(s_alarm_hist_sel, &s_alarm_hist_top, 4, hist.count);
        }
        svc_buzzer_beep(BEEP_OK);
        show_toast("Da xoa lich su");
    }
}

static void alarm_hist_render(void)
{
    alarm_hist_t hist;
    svc_alarm_hist_load(&hist);
    char tag[8];
    snprintf(tag, sizeof(tag), "%u/%u",
             (unsigned)(hist.count % 10U), (unsigned)MAX_ALARM_HISTORY);
    gfx_draw_ir_topbar("LICH SU BT", tag, false, is_tx_flashing());

    if (hist.count == 0) {
        gfx_draw_str_center(GFX_WIDTH / 2, 32, "Chua co lich su", true);
        return;
    }

    int total = hist.count;
    if (s_alarm_hist_sel >= total) {
        s_alarm_hist_sel = total - 1;
    }
    keep_in_view(s_alarm_hist_sel, &s_alarm_hist_top, 4, total);

    for (int r = 0; r < 4; r++) {
        int idx = s_alarm_hist_top + r;
        if (idx >= total) {
            break;
        }
        const alarm_entry_t *e = &hist.items[idx];
        char label[24];
        snprintf(label, sizeof(label), "%u. %02u:%02u:%02u",
                 (unsigned)((idx + 1) % 10),
                 (unsigned)(e->hour % 24U),
                 (unsigned)(e->min % 60U),
                 (unsigned)(e->sec % 60U));
        bool is_active = s_alarm_on && !s_alarm_dirty &&
                         e->hour == s_alarm_hour &&
                         e->min  == s_alarm_min &&
                         e->sec  == s_alarm_sec;
        draw_list_row(12 + r * 13, 12, label, is_active ? "[ON]" : NULL,
                      idx == s_alarm_hist_sel, total > 4);
    }
    gfx_draw_scrollbar(12, 52, total, 4, s_alarm_hist_top);
}

/* ================= Const Flash Dispatch Table (23 Screens) ================= */
static const screen_ops_t k_screens[SCR_COUNT] = {
    [SCR_SPLASH]        = { NULL,                splash_on_key,        NULL,              splash_render        },
    [SCR_MENU]          = { NULL,                menu_on_key,          NULL,              menu_render          },
    [SCR_SMART_AIR]     = { NULL,                air_on_key,           NULL,              air_render           },
    [SCR_AIR_SENSOR]    = { NULL,                air_sensor_on_key,    NULL,              air_sensor_render    },
    [SCR_AIR_OTA]       = { air_ota_on_enter,    air_ota_on_key,       NULL,              air_ota_render       },
    [SCR_IR_LIST]       = { NULL,                ir_list_on_key,       NULL,              ir_list_render       },
    [SCR_IR_DEV]        = { NULL,                ir_dev_on_key,        NULL,              ir_dev_render        },
    [SCR_IR_LEARN_LIST] = { NULL,                ir_learn_list_on_key, NULL,              ir_learn_list_render },
    [SCR_KB]            = { NULL,                kb_on_key,            NULL,              kb_render            },
    [SCR_IR_BIND_KEY]   = { NULL,                ir_bind_on_key,       NULL,              ir_bind_render       },
    [SCR_IR_CAP]        = { ir_cap_on_enter,     ir_cap_on_key,        ir_cap_on_event,   ir_cap_render        },
    [SCR_IR_EDIT]       = { NULL,                ir_edit_on_key,       NULL,              ir_edit_render       },
    [SCR_CONFIRM]       = { NULL,                confirm_on_key,       NULL,              confirm_render       },
    [SCR_IR_CTRL]       = { NULL,                ir_ctrl_on_key,       NULL,              ir_ctrl_render       },
    [SCR_AC_CTRL]       = { NULL,                ac_ctrl_on_key,       NULL,              ac_ctrl_render       },
    [SCR_AC_KEYS]       = { NULL,                ac_keys_on_key,       NULL,              ac_keys_render       },
    [SCR_SETTINGS]      = { NULL,                settings_on_key,      NULL,              settings_render      },
    [SCR_BLE_LIST]      = { NULL,                ble_list_on_key,      ble_list_on_event, ble_list_render      },
    [SCR_SCENES]        = { NULL,                scenes_on_key,        NULL,              scenes_render        },
    [SCR_CLOCK_TIMER]   = { NULL,                clock_timer_on_key,   NULL,              clock_timer_render   },
    [SCR_TIMER_EDIT]    = { NULL,                timer_edit_on_key,    NULL,              timer_edit_render    },
    [SCR_ALARM_EDIT]    = { alarm_edit_on_enter, alarm_edit_on_key,    NULL,              alarm_edit_render    },
    [SCR_ALARM_HIST]    = { NULL,                alarm_hist_on_key,    NULL,              alarm_hist_render    },
};

/* ================= Public API ================= */
void ui_manager_init(void)
{
    svc_settings_load(&s_settings);

    const esp_timer_create_args_t anim_args = {
        .callback = ui_anim_timer_cb,
        .name = "ui_anim",
    };
    ESP_ERROR_CHECK(esp_timer_create(&anim_args, &s_ui_anim_timer));

    s_screen = SCR_SPLASH;
    s_display_on = true;
    s_idle_s = 0;

    render_current();
    ESP_LOGI(TAG, "UI manager initialized (%d screens, const Flash table)", (int)SCR_COUNT);
}

void ui_manager_handle_event(const app_event_t *evt)
{
    if (evt == NULL) {
        return;
    }

    if (evt->type == EVT_KEY) {
        s_idle_s = 0;
        if (s_ringing) {
            /* Any key dismisses active alarm/timer alert cleanly */
            s_ringing = false;
            s_ring_left_s = 0;
            if (!s_display_on) {
                s_display_on = true;
                display_sh1106_set_power(true);
            }
            svc_buzzer_beep(BEEP_OK);
            show_toast("Da tat chuong");
            render_current();
            return;
        }
        if (!s_display_on) {
            /* Wake OLED and SWALLOW the first wake key */
            s_display_on = true;
            display_sh1106_set_power(true);
            render_current();
            return;
        }
        if (k_screens[s_screen].on_key != NULL) {
            k_screens[s_screen].on_key(evt->data.key.key, evt->data.key.gesture);
        }
        render_current();
        return;
    }

    if (evt->type == EVT_AIR_OTA_UPDATE) {
        ota_status_t st = (ota_status_t)evt->data.ota.status;
        if (st == OTA_ST_SUCCESS || st == OTA_ST_FAILED) {
            s_idle_s = 0;
            if (!s_display_on) {
                s_display_on = true;
                display_sh1106_set_power(true);
            }
            if (st == OTA_ST_SUCCESS) {
                svc_buzzer_beep(BEEP_LEARN_OK);
                show_toast("OTA Thanh cong!");
            } else {
                svc_buzzer_beep(BEEP_ERR);
                const char *err_msg = "OTA That bai!";
                switch ((ota_err_t)evt->data.ota.err_code) {
                case OTA_ERR_OFFLINE:   err_msg = "OTA Loi: S3 offline"; break;
                case OTA_ERR_BUSY:      err_msg = "OTA Loi: Dang ban";   break;
                case OTA_ERR_NOT_FOUND: err_msg = "OTA Loi: Khong thay"; break;
                case OTA_ERR_SHA256:    err_msg = "OTA Loi: Sai SHA256"; break;
                case OTA_ERR_ROLLBACK:  err_msg = "OTA Loi: Rollback";   break;
                case OTA_ERR_TIMEOUT:   err_msg = "OTA Loi: Timeout";    break;
                default: break;
                }
                show_toast(err_msg);
            }
            svc_air_ack_ota_result();
        }
    }

    if (evt->type == EVT_TICK_1S) {
        /* 1. Countdown timer tick (runs globally regardless of active screen) */
        if (s_tmr_running) {
            if (s_tmr_rem_s > 0) {
                s_tmr_rem_s--;
            }
            if (s_tmr_rem_s == 0) {
                s_tmr_running = false;
                tmr_unpack_to_hms(s_tmr_set_s);
                execute_timer_action();
                char msg[28];
                snprintf(msg, sizeof(msg), "[!] Het gio (%s)", k_tmr_act_names[s_tmr_action]);
                start_ringing(msg, 15);
            }
        }

        /* 2. RTC Alarm check (exact HH:MM:SS match, 1s tolerance window) */
        if (s_alarm_on) {
            app_clock_t clk;
            if (svc_clock_get_local(&clk) &&
                clk.hour == s_alarm_hour && clk.min == s_alarm_min &&
                clk.sec >= s_alarm_sec && clk.sec <= (uint8_t)(s_alarm_sec + 1U)) {
                int32_t day_sec_key = ((int32_t)clk.day << 17) |
                                      ((int32_t)clk.hour << 12) |
                                      ((int32_t)clk.min << 6) |
                                      (int32_t)s_alarm_sec;
                if (day_sec_key != s_alarm_last_fired_key) {
                    s_alarm_last_fired_key = day_sec_key;
                    char msg[28];
                    snprintf(msg, sizeof(msg), "[!] BT %02u:%02u:%02u",
                             (unsigned)(s_alarm_hour % 24U),
                             (unsigned)(s_alarm_min % 60U),
                             (unsigned)(s_alarm_sec % 60U));
                    start_ringing(msg, 20);
                }
            }
        }

        /* 3. Active alarm/timer buzzer repeat */
        if (s_ringing) {
            if (s_ring_left_s > 0) {
                s_ring_left_s--;
                svc_buzzer_beep(BEEP_ERR);
                show_toast(s_ring_msg);
            } else {
                s_ringing = false;
            }
        }

        uint32_t limit = k_timeout_secs[s_settings.screen_timeout];
        bool keep_awake = (s_screen == SCR_IR_CAP) || s_ringing;
        if (s_screen == SCR_AIR_OTA) {
            air_ota_info_t ota;
            svc_air_get_ota_info(&ota);
            if (air_ota_is_busy(ota.status)) {
                keep_awake = true;
            }
        }
        if (s_display_on && limit > 0 && !keep_awake) {
            s_idle_s++;
            if (s_idle_s >= limit) {
                s_display_on = false;
                display_sh1106_set_power(false);
                return;
            }
        }
    }

    if (k_screens[s_screen].on_event != NULL) {
        k_screens[s_screen].on_event(evt);
    }
    render_current();
}

void ui_log_resources(void)
{
    UBaseType_t hwm_words = uxTaskGetStackHighWaterMark(NULL);
    ESP_LOGI(TAG, "Resources: task_ui stack HWM=%u B | min_free_heap=%u B | free_heap=%u B",
             (unsigned)(hwm_words * sizeof(StackType_t)),
             (unsigned)esp_get_minimum_free_heap_size(),
             (unsigned)esp_get_free_heap_size());
}
