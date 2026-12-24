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
static int s_menu_sel = 0;
static int s_air_sel = 0, s_air_top = 0;
static int s_ota_sel = 0, s_ota_top = 0;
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
    /* Left: 40x40 UTE logo | Right: crisp 5x8 text (NO bottom hint!) */
    gfx_draw_bitmap(2, 12, LOGO_UTE_W, LOGO_UTE_H, &k_logo_ute[0][0]);
    gfx_draw_str(48, 17, "HCM-UTE", true);
    gfx_hline(48, 28, 76, true);
    gfx_draw_str(48, 33, "SmartRemote", true);
    gfx_draw_str(48, 45, "V2.0", true);
}

/* ================= 2. SCR_MENU ================= */
static const char *const k_menu_items[4] = {
    "1. Smart-Air",
    "2. Thiet bi IR",
    "3. Smart-Hub [Khoa]",
    "4. Cai dat",
};

static void menu_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    if (key == KEY_UP) {
        s_menu_sel = (s_menu_sel + 3) % 4;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_menu_sel = (s_menu_sel + 1) % 4;
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (s_menu_sel == 0) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_SMART_AIR);
        } else if (s_menu_sel == 1) {
            svc_buzzer_beep(BEEP_OK);
            goto_screen(SCR_IR_LIST);
        } else if (s_menu_sel == 2) {
            svc_buzzer_beep(BEEP_ERR);
            show_toast("[!] Dang phat trien");
        } else if (s_menu_sel == 3) {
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
    for (int i = 0; i < 4; i++) {
        draw_list_row(12 + i * 13, 12, k_menu_items[i], NULL, i == s_menu_sel, false);
    }
}

/* ================= 3. SCR_SMART_AIR ================= */
static void air_on_key(key_id_t key, key_gesture_t gest)
{
    (void)gest;
    air_state_t st;
    svc_air_get_state(&st);

    if (key == KEY_UP) {
        s_air_sel = (s_air_sel + 4) % 5;
        keep_in_view(s_air_sel, &s_air_top, 4, 5);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_DOWN) {
        s_air_sel = (s_air_sel + 1) % 5;
        keep_in_view(s_air_sel, &s_air_top, 4, 5);
        svc_buzzer_beep(BEEP_KEY);
    } else if (key == KEY_OK) {
        if (s_air_sel < 3) {
            if (svc_air_set_relay((uint8_t)s_air_sel, !st.relay[s_air_sel])) {
                svc_buzzer_beep(BEEP_OK);
            } else {
                svc_buzzer_beep(BEEP_ERR);
                show_toast("[!] Chua noi BLE");
            }
        } else if (s_air_sel == 3) {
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

    const char *labels[5] = {
        "R1: Quat", "R2: Loc KK", "R3: Tao am", "Xem chi so >", "Phien ban OTA >"
    };
    for (int r = 0; r < 4; r++) {
        int idx = s_air_top + r;
        if (idx >= 5) {
            break;
        }
        const char *tag = NULL;
        if (idx < 3) {
            tag = st.relay[idx] ? "[ON]" : "[OFF]";
        }
        draw_list_row(12 + r * 13, 12, labels[idx], tag, idx == s_air_sel, true);
    }
    gfx_draw_scrollbar(12, 52, 5, 4, s_air_top);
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

/* ================= Const Flash Dispatch Table (18 Screens) ================= */
static const screen_ops_t k_screens[SCR_COUNT] = {
    [SCR_SPLASH]        = { NULL,             splash_on_key,        NULL,              splash_render        },
    [SCR_MENU]          = { NULL,             menu_on_key,          NULL,              menu_render          },
    [SCR_SMART_AIR]     = { NULL,             air_on_key,           NULL,              air_render           },
    [SCR_AIR_SENSOR]    = { NULL,             air_sensor_on_key,    NULL,              air_sensor_render    },
    [SCR_AIR_OTA]       = { air_ota_on_enter, air_ota_on_key,       NULL,              air_ota_render       },
    [SCR_IR_LIST]       = { NULL,             ir_list_on_key,       NULL,              ir_list_render       },
    [SCR_IR_DEV]        = { NULL,             ir_dev_on_key,        NULL,              ir_dev_render        },
    [SCR_IR_LEARN_LIST] = { NULL,             ir_learn_list_on_key, NULL,              ir_learn_list_render },
    [SCR_KB]            = { NULL,             kb_on_key,            NULL,              kb_render            },
    [SCR_IR_BIND_KEY]   = { NULL,             ir_bind_on_key,       NULL,              ir_bind_render       },
    [SCR_IR_CAP]        = { ir_cap_on_enter,  ir_cap_on_key,        ir_cap_on_event,   ir_cap_render        },
    [SCR_IR_EDIT]       = { NULL,             ir_edit_on_key,       NULL,              ir_edit_render       },
    [SCR_CONFIRM]       = { NULL,             confirm_on_key,       NULL,              confirm_render       },
    [SCR_IR_CTRL]       = { NULL,             ir_ctrl_on_key,       NULL,              ir_ctrl_render       },
    [SCR_AC_CTRL]       = { NULL,             ac_ctrl_on_key,       NULL,              ac_ctrl_render       },
    [SCR_AC_KEYS]       = { NULL,             ac_keys_on_key,       NULL,              ac_keys_render       },
    [SCR_SETTINGS]      = { NULL,             settings_on_key,      NULL,              settings_render      },
    [SCR_BLE_LIST]      = { NULL,             ble_list_on_key,      ble_list_on_event, ble_list_render      },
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
    ESP_LOGI(TAG, "UI manager initialized (18 screens, const Flash table)");
}

void ui_manager_handle_event(const app_event_t *evt)
{
    if (evt == NULL) {
        return;
    }

    if (evt->type == EVT_KEY) {
        s_idle_s = 0;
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
        uint32_t limit = k_timeout_secs[s_settings.screen_timeout];
        bool keep_awake = (s_screen == SCR_IR_CAP);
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
