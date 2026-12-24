#include "sdkconfig.h"

#if CONFIG_REMOTE_USE_MOCK_SERVICES

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "board_config.h"
#include "app_types.h"
#include "app_events.h"
#include "app_services.h"
#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL
#include "services/nvs_store.h"
#include "services/ir_service.h"
#endif
#if CONFIG_REMOTE_ENABLE_BLE_REAL
#include "services/ble_service.h"
#endif

#define TAG "SVC_MOCK"

#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL
static app_settings_t s_settings = {
    .buzzer_on = true,
    .screen_timeout = SCR_TO_30S,
};
#endif

#if !CONFIG_REMOTE_ENABLE_BLE_REAL
static air_state_t s_air = {
    .relay = { false, false, false },
    .temp_c = 27.4f,
    .hum_pct = 62.0f,
    .co_ppm = 18,
    .gas_ppm = 42,
    .active_ota_idx = 1, /* v1.2.0 */
};

static ble_dev_t s_ble_devs[MAX_BLE_DEVICES] = {
    { .name = "Smart-Air-S3", .connected = false, .rssi_pct = 86, .supported = true },
    { .name = "Smart-Hub-P4", .connected = false, .rssi_pct = 71, .supported = false },
};
static uint8_t s_ble_count = 2;
static bool s_ble_scanning = false;
static int8_t s_ble_conn_idx = -1;
static esp_timer_handle_t s_ble_scan_timer = NULL;
#endif

#if !CONFIG_REMOTE_ENABLE_IR_AC_REAL
static ac_state_t s_ac_state = {
    .power_on = true,
    .temp_c = 25,
    .mode = AC_MODE_COOL,
    .fan = AC_FAN_AUTO,
    .swing_on = true,
    .proto = "DAIKIN",
};
#endif

#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL
static ir_dev_t s_ir_devs[MAX_IR_DEVICES];
static bool s_capturing = false;
static uint8_t s_cap_dev = 0;
static uint8_t s_cap_slot = 0;
static esp_timer_handle_t s_ir_cap_timer = NULL;
#endif

static esp_timer_handle_t s_tick_timer = NULL;
#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL || !CONFIG_REMOTE_ENABLE_IR_AC_REAL
static esp_timer_handle_t s_ir_tx_timer = NULL;
#endif
static esp_timer_handle_t s_bz_timer = NULL;
static uint32_t s_uptime_s = 0;

/* Non-blocking active buzzer state (GPIO10, active-high) */
static uint8_t s_bz_pulses_left = 0;
static uint32_t s_bz_on_us = 0;
static uint32_t s_bz_off_us = 0;
static bool s_bz_level = false;

static void buzzer_timer_cb(void *arg)
{
    (void)arg;
    if (s_bz_level) {
        gpio_set_level(BUZZER_GPIO, 0);
        s_bz_level = false;
        if (s_bz_pulses_left > 1) {
            s_bz_pulses_left--;
            esp_timer_start_once(s_bz_timer, s_bz_off_us);
        } else {
            s_bz_pulses_left = 0;
        }
    } else if (s_bz_pulses_left > 0) {
        gpio_set_level(BUZZER_GPIO, 1);
        s_bz_level = true;
        esp_timer_start_once(s_bz_timer, s_bz_on_us);
    }
}

static void buzzer_start_pattern(uint8_t count, uint32_t on_ms, uint32_t off_ms)
{
    if (s_bz_timer == NULL || count == 0) {
        return;
    }
    esp_timer_stop(s_bz_timer);
    s_bz_pulses_left = count;
    s_bz_on_us = on_ms * 1000U;
    s_bz_off_us = off_ms * 1000U;
    gpio_set_level(BUZZER_GPIO, 1);
    s_bz_level = true;
    esp_timer_start_once(s_bz_timer, s_bz_on_us);
}

void svc_buzzer_stop(void)
{
    if (s_bz_timer != NULL) {
        esp_timer_stop(s_bz_timer);
    }
    s_bz_pulses_left = 0;
    s_bz_level = false;
    gpio_set_level(BUZZER_GPIO, 0);
}

static const char *beep_name(beep_type_t type)
{
    switch (type) {
    case BEEP_KEY:         return "KEY";
    case BEEP_OK:          return "OK";
    case BEEP_ERR:         return "ERR";
    case BEEP_LEARN_START: return "LEARN_START";
    case BEEP_LEARN_OK:    return "LEARN_OK";
    case BEEP_LEARN_FAIL:  return "LEARN_FAIL";
    case BEEP_TX:          return "TX";
    default:               return "?";
    }
}

#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL
static bool is_bindable_key(key_id_t key)
{
    return (key == KEY_PWR || key == KEY_UP || key == KEY_LEFT ||
            key == KEY_OK || key == KEY_RIGHT || key == KEY_DOWN ||
            key == KEY_REPEAT);
}

static void init_mock_ir_devices(void)
{
    memset(s_ir_devs, 0, sizeof(s_ir_devs));

    /* 0: TV phong khach */
    strlcpy(s_ir_devs[0].name, "TV phong khach", sizeof(s_ir_devs[0].name));
    strlcpy(s_ir_devs[0].short_name, "TV", sizeof(s_ir_devs[0].short_name));
    s_ir_devs[0].kind = IR_DEV_NORMAL;
    s_ir_devs[0].slot_count = 4;
    s_ir_devs[0].slots[0] = (ir_slot_t){ .label = "Nguon",   .bound_key = KEY_PWR,   .learned = true };
    s_ir_devs[0].slots[1] = (ir_slot_t){ .label = "Tang am", .bound_key = KEY_UP,    .learned = true };
    s_ir_devs[0].slots[2] = (ir_slot_t){ .label = "Giam am", .bound_key = KEY_DOWN,  .learned = true };
    s_ir_devs[0].slots[3] = (ir_slot_t){ .label = "Kenh +",  .bound_key = KEY_RIGHT, .learned = false };

    /* 1: Dieu hoa (Learn starts empty; built-in AC encoder handles standard commands) */
    strlcpy(s_ir_devs[1].name, "Dieu hoa", sizeof(s_ir_devs[1].name));
    strlcpy(s_ir_devs[1].short_name, "DIEU HOA", sizeof(s_ir_devs[1].short_name));
    s_ir_devs[1].kind = IR_DEV_AC;
    s_ir_devs[1].slot_count = 0;

    /* 2: Quat */
    strlcpy(s_ir_devs[2].name, "Quat", sizeof(s_ir_devs[2].name));
    strlcpy(s_ir_devs[2].short_name, "QUAT", sizeof(s_ir_devs[2].short_name));
    s_ir_devs[2].kind = IR_DEV_NORMAL;
    s_ir_devs[2].slot_count = 3;
    s_ir_devs[2].slots[0] = (ir_slot_t){ .label = "Nguon",  .bound_key = KEY_PWR,  .learned = true };
    s_ir_devs[2].slots[1] = (ir_slot_t){ .label = "Toc do", .bound_key = KEY_UP,   .learned = true };
    s_ir_devs[2].slots[2] = (ir_slot_t){ .label = "Quay",   .bound_key = KEY_LEFT, .learned = false };

    /* 3: Test ESP-S3 */
    strlcpy(s_ir_devs[3].name, "Test ESP-S3", sizeof(s_ir_devs[3].name));
    strlcpy(s_ir_devs[3].short_name, "ESP-S3", sizeof(s_ir_devs[3].short_name));
    s_ir_devs[3].kind = IR_DEV_NORMAL;
    s_ir_devs[3].slot_count = 2;
    s_ir_devs[3].slots[0] = (ir_slot_t){ .label = "LED 1", .bound_key = KEY_LEFT,  .learned = true };
    s_ir_devs[3].slots[1] = (ir_slot_t){ .label = "LED 2", .bound_key = KEY_RIGHT, .learned = true };
}
#endif /* !CONFIG_REMOTE_ENABLE_IR_NVS_REAL */

static void tick_timer_cb(void *arg)
{
    (void)arg;
    s_uptime_s++;
    app_event_t evt = {
        .type = EVT_TICK_1S,
        .data.tick.uptime_s = s_uptime_s,
    };
    app_post_event(&evt);
}

#if !CONFIG_REMOTE_ENABLE_BLE_REAL
static void ble_scan_timer_cb(void *arg)
{
    (void)arg;
    s_ble_scanning = false;
    ESP_LOGI(TAG, "BLE scan done (%u devices)", (unsigned)s_ble_count);
    app_event_t evt = {
        .type = EVT_BLE_SCAN_DONE,
        .data.ble_scan.count = s_ble_count,
    };
    app_post_event(&evt);
}
#endif

#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL || !CONFIG_REMOTE_ENABLE_IR_AC_REAL
static void ir_tx_timer_cb(void *arg)
{
    (void)arg;
    app_event_t evt = {
        .type = EVT_IR_TX_DONE,
        .data.ir_tx.ok = true,
    };
    app_post_event(&evt);
}
#endif

#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL
static void ir_cap_timer_cb(void *arg)
{
    (void)arg;
    if (!s_capturing) {
        return;
    }
    s_capturing = false;
    if (s_cap_dev < MAX_IR_DEVICES && s_cap_slot < s_ir_devs[s_cap_dev].slot_count) {
        s_ir_devs[s_cap_dev].slots[s_cap_slot].learned = true;
        ESP_LOGI(TAG, "Mock IR captured dev=%u slot=%u ('%s')",
                 s_cap_dev, s_cap_slot, s_ir_devs[s_cap_dev].slots[s_cap_slot].label);
        app_event_t evt = {
            .type = EVT_IR_CAP_DONE,
            .data.ir_cap = {
                .dev_idx = s_cap_dev,
                .slot_idx = s_cap_slot,
                .num_symbols = 34,
            },
        };
        app_post_event(&evt);
    }
}
#endif

void svc_init(void)
{
    gpio_config_t bz_cfg = {
        .pin_bit_mask = (1ULL << BUZZER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&bz_cfg));
    ESP_ERROR_CHECK(gpio_set_level(BUZZER_GPIO, 0));

    const esp_timer_create_args_t bz_args = {
        .callback = buzzer_timer_cb,
        .name = "svc_buzzer",
    };
    ESP_ERROR_CHECK(esp_timer_create(&bz_args, &s_bz_timer));

#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL
    nvs_store_init();
    ir_service_init();
#else
    init_mock_ir_devices();
    const esp_timer_create_args_t cap_args = {
        .callback = ir_cap_timer_cb,
        .name = "mock_ir_cap",
    };
    ESP_ERROR_CHECK(esp_timer_create(&cap_args, &s_ir_cap_timer));
#endif

    const esp_timer_create_args_t tick_args = {
        .callback = tick_timer_cb,
        .name = "svc_tick1s",
    };
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &s_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_tick_timer, 1000 * 1000));

#if !CONFIG_REMOTE_ENABLE_BLE_REAL
    const esp_timer_create_args_t scan_args = {
        .callback = ble_scan_timer_cb,
        .name = "mock_ble_scan",
    };
    ESP_ERROR_CHECK(esp_timer_create(&scan_args, &s_ble_scan_timer));
#else
    ble_service_init();
#endif

#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL || !CONFIG_REMOTE_ENABLE_IR_AC_REAL
    const esp_timer_create_args_t tx_args = {
        .callback = ir_tx_timer_cb,
        .name = "mock_ir_tx",
    };
    ESP_ERROR_CHECK(esp_timer_create(&tx_args, &s_ir_tx_timer));
#endif

    ESP_LOGI(TAG, "Services initialized (IR_REAL=%d, AC_REAL=%d, BLE_REAL=%d, Buzzer=GPIO%d)",
             CONFIG_REMOTE_ENABLE_IR_NVS_REAL,
#ifdef CONFIG_REMOTE_ENABLE_IR_AC_REAL
             CONFIG_REMOTE_ENABLE_IR_AC_REAL,
#else
             0,
#endif
             CONFIG_REMOTE_ENABLE_BLE_REAL, BUZZER_GPIO);
}

void svc_buzzer_beep(beep_type_t type)
{
#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL
    if (!nvs_store_is_buzzer_on()) {
        return;
    }
#else
    if (!s_settings.buzzer_on) {
        return;
    }
#endif
    ESP_LOGI(TAG, "BEEP[%s]", beep_name(type));
    switch (type) {
    case BEEP_KEY:         buzzer_start_pattern(1, 25, 0);   break;
    case BEEP_OK:          buzzer_start_pattern(1, 50, 0);   break;
    case BEEP_TX:          buzzer_start_pattern(1, 45, 0);   break;
    case BEEP_LEARN_START: buzzer_start_pattern(1, 200, 0);  break;
    case BEEP_LEARN_OK:    buzzer_start_pattern(2, 80, 60);  break;
    case BEEP_ERR:
    case BEEP_LEARN_FAIL:  buzzer_start_pattern(3, 60, 55);  break;
    default:               buzzer_start_pattern(1, 40, 0);   break;
    }
}

int8_t svc_battery_get_pct(void)
{
    return -1; /* Not attached in Phase 1 -> UI shows --% */
}

/* ================= BLE & Smart-Air (Mock only when real BLE disabled) ================= */
#if !CONFIG_REMOTE_ENABLE_BLE_REAL
bool svc_ble_is_connected(void)
{
    return (s_ble_conn_idx >= 0 && s_ble_conn_idx < s_ble_count);
}

int8_t svc_ble_get_rssi_pct(void)
{
    if (!svc_ble_is_connected()) {
        return 0;
    }
    return s_ble_devs[s_ble_conn_idx].rssi_pct;
}

void svc_ble_start_scan(void)
{
    if (s_ble_scanning) {
        return;
    }
    s_ble_scanning = true;
    ESP_LOGI(TAG, "Mock BLE scan started...");
    esp_timer_stop(s_ble_scan_timer);
    esp_timer_start_once(s_ble_scan_timer, 1500 * 1000);
}

bool svc_ble_is_scanning(void)
{
    return s_ble_scanning;
}

bool svc_ble_connect(uint8_t dev_idx)
{
    if (dev_idx >= s_ble_count) {
        return false;
    }
    if (!s_ble_devs[dev_idx].supported) {
        ESP_LOGW(TAG, "BLE device '%s' not supported yet", s_ble_devs[dev_idx].name);
        return false;
    }
    /* Single connection model: disconnect previous first */
    if (s_ble_conn_idx >= 0) {
        s_ble_devs[s_ble_conn_idx].connected = false;
    }
    s_ble_conn_idx = (int8_t)dev_idx;
    s_ble_devs[dev_idx].connected = true;
    ESP_LOGI(TAG, "Mock BLE connected to '%s' (RSSI=%d%%)",
             s_ble_devs[dev_idx].name, s_ble_devs[dev_idx].rssi_pct);
    app_event_t evt = {
        .type = EVT_BLE_STATE,
        .data.ble = {
            .connected = true,
            .rssi_pct = s_ble_devs[dev_idx].rssi_pct,
            .dev_idx = s_ble_conn_idx,
        },
    };
    app_post_event(&evt);
    return true;
}

void svc_ble_disconnect(void)
{
    if (s_ble_conn_idx >= 0) {
        ESP_LOGI(TAG, "Mock BLE disconnected from '%s'", s_ble_devs[s_ble_conn_idx].name);
        s_ble_devs[s_ble_conn_idx].connected = false;
        s_ble_conn_idx = -1;
    }
    app_event_t evt = {
        .type = EVT_BLE_STATE,
        .data.ble = {
            .connected = false,
            .rssi_pct = 0,
            .dev_idx = -1,
        },
    };
    app_post_event(&evt);
}

uint8_t svc_ble_get_devices(ble_dev_t *out, uint8_t max_count)
{
    uint8_t n = (s_ble_count < max_count) ? s_ble_count : max_count;
    if (out != NULL) {
        memcpy(out, s_ble_devs, n * sizeof(ble_dev_t));
    }
    return n;
}

/* ================= Smart-Air ================= */
bool svc_air_set_relay(uint8_t idx, bool on)
{
    if (idx >= 3) {
        return false;
    }
    s_air.relay[idx] = on;
    ESP_LOGI(TAG, "Mock Air Relay R%u -> %s", (unsigned)(idx + 1), on ? "ON" : "OFF");
    return true;
}

bool svc_air_set_all_relays(bool on)
{
    for (int i = 0; i < 3; i++) {
        s_air.relay[i] = on;
    }
    ESP_LOGI(TAG, "Mock Air ALL relays -> %s", on ? "ON" : "OFF");
    return true;
}

bool svc_air_request_sync(void)
{
    /* Slightly vary sensor values so UI updates are visibly testable */
    s_air.temp_c = 26.8f + (float)(s_uptime_s % 15) * 0.1f;
    s_air.hum_pct = 58.0f + (float)(s_uptime_s % 10);
    s_air.co_ppm = (uint16_t)(16 + (s_uptime_s % 9));
    s_air.gas_ppm = (uint16_t)(40 + (s_uptime_s % 12));
    ESP_LOGI(TAG, "Mock Air telemetry synced (T=%.1fC H=%.0f%% CO=%u Gas=%u)",
             s_air.temp_c, s_air.hum_pct, s_air.co_ppm, s_air.gas_ppm);
    app_event_t evt = { .type = EVT_AIR_TELEMETRY };
    app_post_event(&evt);
    return true;
}

bool svc_air_send_ota_cmd(uint8_t ver_idx, const char *ver_str)
{
    s_air.active_ota_idx = ver_idx;
    ESP_LOGI(TAG, "Mock Air OTA cmd sent via BLE: %s (idx=%u)",
             ver_str ? ver_str : "?", (unsigned)ver_idx);
    return true;
}

void svc_air_get_state(air_state_t *out)
{
    if (out != NULL) {
        *out = s_air;
    }
}
#endif /* !CONFIG_REMOTE_ENABLE_BLE_REAL */

#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL || !CONFIG_REMOTE_ENABLE_IR_AC_REAL
static void trigger_mock_tx_done(void)
{
    esp_timer_stop(s_ir_tx_timer);
    esp_timer_start_once(s_ir_tx_timer, 120 * 1000);
}
#endif

/* ================= IR Devices & Learning (Mock only when real IR disabled) ================= */
#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL
uint8_t svc_ir_get_dev_count(void)
{
    return MAX_IR_DEVICES;
}

const ir_dev_t *svc_ir_get_dev(uint8_t dev_idx)
{
    if (dev_idx >= MAX_IR_DEVICES) {
        return NULL;
    }
    return &s_ir_devs[dev_idx];
}

uint8_t svc_ir_count_learned(uint8_t dev_idx)
{
    if (dev_idx >= MAX_IR_DEVICES) {
        return 0;
    }
    uint8_t cnt = 0;
    for (uint8_t i = 0; i < s_ir_devs[dev_idx].slot_count; i++) {
        if (s_ir_devs[dev_idx].slots[i].learned) {
            cnt++;
        }
    }
    return cnt;
}

bool svc_ir_is_key_used(uint8_t dev_idx, key_id_t key, int ignore_slot_idx,
                        char *out_label, uint8_t out_len)
{
    if (dev_idx >= MAX_IR_DEVICES || key == KEY_NONE) {
        return false;
    }
    const ir_dev_t *d = &s_ir_devs[dev_idx];
    for (uint8_t i = 0; i < d->slot_count; i++) {
        if ((int)i == ignore_slot_idx) {
            continue;
        }
        if (d->slots[i].bound_key == key) {
            if (out_label != NULL && out_len > 0) {
                strlcpy(out_label, d->slots[i].label, out_len);
            }
            return true;
        }
    }
    return false;
}

bool svc_ir_send_slot(uint8_t dev_idx, uint8_t slot_idx)
{
    if (dev_idx >= MAX_IR_DEVICES || slot_idx >= s_ir_devs[dev_idx].slot_count) {
        return false;
    }
    const ir_slot_t *s = &s_ir_devs[dev_idx].slots[slot_idx];
    if (!s->learned) {
        ESP_LOGW(TAG, "IR slot not learned: %s/%s", s_ir_devs[dev_idx].short_name, s->label);
        return false;
    }
    ESP_LOGI(TAG, "Mock IR TX: %s -> '%s'", s_ir_devs[dev_idx].short_name, s->label);
    trigger_mock_tx_done();
    return true;
}

bool svc_ir_send_by_key(uint8_t dev_idx, key_id_t key, char *out_label, uint8_t out_len)
{
    if (dev_idx >= MAX_IR_DEVICES || !is_bindable_key(key)) {
        return false;
    }
    const ir_dev_t *d = &s_ir_devs[dev_idx];
    for (uint8_t i = 0; i < d->slot_count; i++) {
        if (d->slots[i].bound_key == key) {
            if (out_label != NULL && out_len > 0) {
                strlcpy(out_label, d->slots[i].label, out_len);
            }
            if (!d->slots[i].learned) {
                return false;
            }
            ESP_LOGI(TAG, "Mock IR TX by key=%d: %s -> '%s'",
                     (int)key, d->short_name, d->slots[i].label);
            trigger_mock_tx_done();
            return true;
        }
    }
    return false;
}

bool svc_ir_start_capture(uint8_t dev_idx, uint8_t slot_idx)
{
    if (dev_idx >= MAX_IR_DEVICES || slot_idx >= s_ir_devs[dev_idx].slot_count) {
        return false;
    }
    s_capturing = true;
    s_cap_dev = dev_idx;
    s_cap_slot = slot_idx;
    esp_timer_stop(s_ir_cap_timer);
    esp_timer_start_once(s_ir_cap_timer, 3000 * 1000); /* Mock captures after ~3s */
    ESP_LOGI(TAG, "Mock IR capture started for dev=%u slot=%u ('%s') [completes in 3s]",
             dev_idx, slot_idx, s_ir_devs[dev_idx].slots[slot_idx].label);
    return true;
}

void svc_ir_cancel_capture(void)
{
    if (s_capturing) {
        s_capturing = false;
        esp_timer_stop(s_ir_cap_timer);
        ESP_LOGI(TAG, "Mock IR capture cancelled");
    }
}

int svc_ir_add_slot(uint8_t dev_idx, const char *label)
{
    if (dev_idx >= MAX_IR_DEVICES || label == NULL || label[0] == '\0') {
        return -1;
    }
    ir_dev_t *d = &s_ir_devs[dev_idx];
    if (d->slot_count >= MAX_IR_SLOTS_PER_DEV) {
        ESP_LOGW(TAG, "Device %s slot list full (%u)", d->short_name, MAX_IR_SLOTS_PER_DEV);
        return -1;
    }
    int idx = d->slot_count++;
    strlcpy(d->slots[idx].label, label, sizeof(d->slots[idx].label));
    d->slots[idx].bound_key = KEY_NONE;
    d->slots[idx].learned = false;
    ESP_LOGI(TAG, "Added IR slot %s[%d] = '%s'", d->short_name, idx, d->slots[idx].label);
    return idx;
}

bool svc_ir_rename_slot(uint8_t dev_idx, uint8_t slot_idx, const char *label)
{
    if (dev_idx >= MAX_IR_DEVICES || slot_idx >= s_ir_devs[dev_idx].slot_count ||
        label == NULL || label[0] == '\0') {
        return false;
    }
    strlcpy(s_ir_devs[dev_idx].slots[slot_idx].label, label,
            sizeof(s_ir_devs[dev_idx].slots[slot_idx].label));
    ESP_LOGI(TAG, "Renamed IR slot %s[%u] -> '%s'",
             s_ir_devs[dev_idx].short_name, slot_idx, label);
    return true;
}

bool svc_ir_bind_key(uint8_t dev_idx, uint8_t slot_idx, key_id_t key)
{
    if (dev_idx >= MAX_IR_DEVICES || slot_idx >= s_ir_devs[dev_idx].slot_count) {
        return false;
    }
    if (!is_bindable_key(key)) {
        ESP_LOGW(TAG, "Key %d is not bindable (BACK/MODE locked)", (int)key);
        return false;
    }
    char used_by[IR_LABEL_MAX_LEN + 1];
    if (svc_ir_is_key_used(dev_idx, key, (int)slot_idx, used_by, sizeof(used_by))) {
        ESP_LOGW(TAG, "Key %d already bound to '%s' in %s",
                 (int)key, used_by, s_ir_devs[dev_idx].short_name);
        return false;
    }
    s_ir_devs[dev_idx].slots[slot_idx].bound_key = key;
    ESP_LOGI(TAG, "Bound key=%d to %s[%u] ('%s')",
             (int)key, s_ir_devs[dev_idx].short_name, slot_idx,
             s_ir_devs[dev_idx].slots[slot_idx].label);
    return true;
}

bool svc_ir_delete_slot(uint8_t dev_idx, uint8_t slot_idx)
{
    if (dev_idx >= MAX_IR_DEVICES || slot_idx >= s_ir_devs[dev_idx].slot_count) {
        return false;
    }
    ir_dev_t *d = &s_ir_devs[dev_idx];
    ESP_LOGI(TAG, "Deleted IR slot %s[%u] ('%s')",
             d->short_name, slot_idx, d->slots[slot_idx].label);
    for (uint8_t i = slot_idx; i + 1 < d->slot_count; i++) {
        d->slots[i] = d->slots[i + 1];
    }
    d->slot_count--;
    memset(&d->slots[d->slot_count], 0, sizeof(ir_slot_t));
    return true;
}

bool svc_ir_clear_device(uint8_t dev_idx)
{
    if (dev_idx >= MAX_IR_DEVICES) {
        return false;
    }
    ir_dev_t *d = &s_ir_devs[dev_idx];
    for (uint8_t i = 0; i < d->slot_count; i++) {
        d->slots[i].learned = false;
    }
    ESP_LOGI(TAG, "Cleared all learned IR codes for %s", d->short_name);
    return true;
}
#endif /* !CONFIG_REMOTE_ENABLE_IR_NVS_REAL */

#if !CONFIG_REMOTE_ENABLE_IR_AC_REAL
static const char *const k_mock_ac_protos[4] = {
    "DAIKIN", "PANASONIC", "GREE", "LG"
};

void svc_ir_get_ac_state(ac_state_t *out)
{
    if (out != NULL) {
        *out = s_ac_state;
    }
}

void svc_ir_set_ac_state(const ac_state_t *st)
{
    if (st != NULL) {
        s_ac_state = *st;
    }
}

bool svc_ir_send_ac_state(const ac_state_t *st)
{
    if (st == NULL) {
        return false;
    }
    s_ac_state = *st;
    ESP_LOGI(TAG, "Mock AC TX [%s]: pwr=%d temp=%uC mode=%d fan=%d swing=%d",
             s_ac_state.proto, s_ac_state.power_on, s_ac_state.temp_c,
             (int)s_ac_state.mode, (int)s_ac_state.fan, s_ac_state.swing_on);
    trigger_mock_tx_done();
    return true;
}

void svc_ir_cycle_ac_proto(int8_t delta)
{
    int cur = 0;
    for (int i = 0; i < 4; i++) {
        if (strcmp(s_ac_state.proto, k_mock_ac_protos[i]) == 0) {
            cur = i;
            break;
        }
    }
    int next = (cur + (int)delta) % 4;
    if (next < 0) {
        next += 4;
    }
    strlcpy(s_ac_state.proto, k_mock_ac_protos[next], sizeof(s_ac_state.proto));
    ESP_LOGI(TAG, "Mock AC brand switched -> %s", s_ac_state.proto);
}
#endif /* !CONFIG_REMOTE_ENABLE_IR_AC_REAL */

/* ================= Settings (Mock only when real NVS disabled) ================= */
#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL
void svc_settings_load(app_settings_t *out)
{
    if (out != NULL) {
        *out = s_settings;
    }
}

void svc_settings_save_deferred(const app_settings_t *st)
{
    if (st != NULL) {
        s_settings = *st;
        if (!s_settings.buzzer_on) {
            svc_buzzer_stop();
        }
        ESP_LOGI(TAG, "Settings saved (mock): buzzer=%d timeout=%d",
                 s_settings.buzzer_on, (int)s_settings.screen_timeout);
    }
}
#endif /* !CONFIG_REMOTE_ENABLE_IR_NVS_REAL */

#endif /* CONFIG_REMOTE_USE_MOCK_SERVICES */
