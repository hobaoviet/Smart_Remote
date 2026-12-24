#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "board_config.h"

/* ================= 18 UI Screens ================= */
typedef enum {
    SCR_SPLASH = 0,         /* 1 */
    SCR_MENU,               /* 2 */
    SCR_SMART_AIR,          /* 3 */
    SCR_AIR_SENSOR,         /* 4 */
    SCR_AIR_OTA,            /* 5 */
    SCR_IR_LIST,            /* 6 */
    SCR_IR_DEV,             /* 7 */
    SCR_IR_LEARN_LIST,      /* 8 */
    SCR_KB,                 /* 9 */
    SCR_IR_BIND_KEY,        /* 10 */
    SCR_IR_CAP,             /* 11 */
    SCR_IR_EDIT,            /* 12 */
    SCR_CONFIRM,            /* 13 */
    SCR_IR_CTRL,            /* 14 */
    SCR_AC_CTRL,            /* 15 */
    SCR_AC_KEYS,            /* 16 */
    SCR_SETTINGS,           /* 17 */
    SCR_BLE_LIST,           /* 18 */
    SCR_SCENES,             /* 19: 1-touch BLE+IR macros */
    SCR_CLOCK_TIMER,        /* 20: Timer & Alarm menu */
    SCR_TIMER_EDIT,         /* 21: Countdown HH:MM:SS picker */
    SCR_ALARM_EDIT,         /* 22: Alarm HH:MM:SS picker */
    SCR_ALARM_HIST,         /* 23: Saved alarm history list */
    SCR_COUNT
} screen_id_t;

/* ================= 3x3 Keypad Logical Keys ================= */
typedef enum {
    KEY_NONE = -1,
    /* Row 1 */
    KEY_PWR = 0,
    KEY_UP,
    KEY_BACK,
    /* Row 2 */
    KEY_LEFT,
    KEY_OK,
    KEY_RIGHT,
    /* Row 3 */
    KEY_MODE,
    KEY_DOWN,
    KEY_REPEAT,
    KEY_COUNT
} key_id_t;

typedef enum {
    GEST_SHORT = 0,
    GEST_LONG,
} key_gesture_t;

/* ================= Buzzer Patterns ================= */
typedef enum {
    BEEP_KEY = 0,
    BEEP_OK,
    BEEP_ERR,
    BEEP_LEARN_START,
    BEEP_LEARN_OK,
    BEEP_LEARN_FAIL,
    BEEP_TX,
} beep_type_t;

/* ================= Air Conditioner Local State ================= */
typedef enum {
    AC_MODE_COOL = 0,
    AC_MODE_DRY,
    AC_MODE_FAN,
    AC_MODE_AUTO,
    AC_MODE_COUNT
} ac_mode_t;

typedef enum {
    AC_FAN_AUTO = 0,
    AC_FAN_LOW,
    AC_FAN_MED,
    AC_FAN_HIGH,
    AC_FAN_COUNT
} ac_fan_t;

typedef struct {
    bool power_on;
    uint8_t temp_c;         /* 16..30 */
    ac_mode_t mode;
    ac_fan_t fan;
    bool swing_on;
    char proto[12];         /* e.g. "DAIKIN", "PANASONIC" */
} ac_state_t;

/* ================= IR Device & Slots ================= */
typedef struct {
    char label[IR_LABEL_MAX_LEN + 1];
    key_id_t bound_key;     /* KEY_NONE if unassigned; BACK/MODE forbidden */
    bool learned;           /* true = waveform stored */
} ir_slot_t;

typedef enum {
    IR_DEV_NORMAL = 0,
    IR_DEV_AC,
} ir_dev_kind_t;

typedef struct {
    char name[18];
    char short_name[10];
    ir_dev_kind_t kind;
    uint8_t slot_count;
    ir_slot_t slots[MAX_IR_SLOTS_PER_DEV];
} ir_dev_t;

/* ================= Smart-Air State ================= */
#define MAX_OTA_VERSIONS        6
#define OTA_VER_STR_LEN         12

typedef enum {
    OTA_ST_IDLE = 0,
    OTA_ST_LOADING,
    OTA_ST_STARTING,
    OTA_ST_DOWNLOADING,
    OTA_ST_VERIFYING,
    OTA_ST_REBOOTING,
    OTA_ST_SUCCESS,
    OTA_ST_FAILED,
} ota_status_t;

typedef enum {
    OTA_ERR_NONE = 0,
    OTA_ERR_OFFLINE,
    OTA_ERR_BUSY,
    OTA_ERR_NOT_FOUND,
    OTA_ERR_DOWNLOAD,
    OTA_ERR_SHA256,
    OTA_ERR_ROLLBACK,
    OTA_ERR_TIMEOUT,
} ota_err_t;

typedef struct {
    char cur_ver[OTA_VER_STR_LEN];
    char target_ver[OTA_VER_STR_LEN];
    ota_status_t status;
    uint8_t progress;       /* 0..100 */
    ota_err_t err_code;
    uint8_t count;          /* 0..MAX_OTA_VERSIONS */
    char versions[MAX_OTA_VERSIONS][OTA_VER_STR_LEN];
} air_ota_info_t;

typedef struct {
    bool mode_on;           /* Smart-Air kit master power (device_mode) */
    bool relay[3];          /* R1=Quat, R2=Loc KK, R3=Tao am */
    float temp_c;
    float hum_pct;
    uint16_t co_ppm;        /* GM702B */
    uint16_t gas_ppm;       /* GM102B */
    uint8_t active_ota_idx; /* Index in OTA version list */
} air_state_t;

/* ================= BLE Devices (single connection model) ================= */
typedef struct {
    char name[20];
    bool connected;
    int8_t rssi_pct;        /* 0..100 */
    bool supported;         /* true for Smart-Air-S3, false for Hub stub */
} ble_dev_t;

typedef struct {
    bool synced;
    uint16_t year;
    uint8_t month;          /* 1..12 */
    uint8_t day;            /* 1..31 */
    uint8_t hour;           /* 0..23 (local UTC+7) */
    uint8_t min;            /* 0..59 */
    uint8_t sec;            /* 0..59 */
} app_clock_t;

#define MAX_ALARM_HISTORY   5

typedef struct {
    uint8_t hour;           /* 0..23 */
    uint8_t min;            /* 0..59 */
    uint8_t sec;            /* 0..59 */
    uint8_t reserved;
} alarm_entry_t;

typedef struct {
    uint8_t count;          /* 0..MAX_ALARM_HISTORY */
    alarm_entry_t items[MAX_ALARM_HISTORY];
} alarm_hist_t;

/* ================= App Settings ================= */
typedef enum {
    SCR_TO_15S = 0,
    SCR_TO_30S,
    SCR_TO_60S,
    SCR_TO_OFF,
    SCR_TO_COUNT
} scr_timeout_opt_t;

typedef struct {
    bool buzzer_on;
    scr_timeout_opt_t screen_timeout;
} app_settings_t;

/* ================= Delete Confirmation Target ================= */
typedef enum {
    CONFIRM_DELETE_SLOT = 0,
    CONFIRM_CLEAR_DEVICE,
} confirm_kind_t;

typedef struct {
    confirm_kind_t kind;
    uint8_t dev_idx;
    uint8_t slot_idx;
    char target_name[24];
} confirm_target_t;
