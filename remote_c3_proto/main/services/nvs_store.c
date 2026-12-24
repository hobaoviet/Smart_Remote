#include "sdkconfig.h"

#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#include "board_config.h"
#include "app_types.h"
#include "app_services.h"
#include "services/hw_misc.h"
#include "services/nvs_store.h"

#define TAG                     "NVS_STORE"
#define NVS_NAMESPACE           "sr_v2"
#define NVS_KEY_CFG             "cfg"
#define NVS_KEY_META            "ir_meta"
#define NVS_KEY_AC              "ac_st"
#define NVS_KEY_ALARM_HIST      "al_hist"
#define NVS_META_MAGIC          0x53523201U
#define NVS_META_VERSION        1U
#define NVS_CFG_SAVE_DELAY_US   (500 * 1000LL)  /* 500 ms deferred Flash write */

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t next_wave_id;
    ir_dev_t devs[MAX_IR_DEVICES];
    uint16_t wave_ids[MAX_IR_DEVICES][MAX_IR_SLOTS_PER_DEV];
} nvs_ir_meta_blob_t;

typedef struct {
    uint16_t count;
    uint16_t reserved;
    rmt_symbol_word_t syms[IR_RAW_MAX_SYMBOLS];
} nvs_ir_wave_blob_t;

static SemaphoreHandle_t s_nvs_mutex = NULL;
static esp_timer_handle_t s_cfg_save_timer = NULL;
static esp_timer_handle_t s_ac_save_timer = NULL;
static nvs_ir_meta_blob_t s_meta_scratch;
static nvs_ir_wave_blob_t s_wave_scratch;
static app_settings_t s_settings = {
    .buzzer_on = true,
    .screen_timeout = SCR_TO_30S,
};
static ac_state_t s_ac_pending = {
    .power_on = true,
    .temp_c = 25,
    .mode = AC_MODE_COOL,
    .fan = AC_FAN_AUTO,
    .swing_on = true,
    .proto = "DAIKIN",
};
static alarm_hist_t s_alarm_hist = { .count = 0 };

static void make_wave_key(uint16_t wave_id, char out_key[12])
{
    snprintf(out_key, 12, "w%u", (unsigned)wave_id);
}

static void seed_default_ir_devices(ir_dev_t devs[MAX_IR_DEVICES],
                                    uint16_t wave_ids[MAX_IR_DEVICES][MAX_IR_SLOTS_PER_DEV],
                                    uint16_t *out_next_wave_id)
{
    memset(devs, 0, sizeof(ir_dev_t) * MAX_IR_DEVICES);
    memset(wave_ids, 0, sizeof(uint16_t) * MAX_IR_DEVICES * MAX_IR_SLOTS_PER_DEV);
    *out_next_wave_id = 1;

    /* 0: TV phong khach */
    strlcpy(devs[0].name, "TV phong khach", sizeof(devs[0].name));
    strlcpy(devs[0].short_name, "TV", sizeof(devs[0].short_name));
    devs[0].kind = IR_DEV_NORMAL;
    devs[0].slot_count = 4;
    devs[0].slots[0] = (ir_slot_t){ .label = "Nguon",   .bound_key = KEY_PWR,   .learned = false };
    devs[0].slots[1] = (ir_slot_t){ .label = "Tang am", .bound_key = KEY_UP,    .learned = false };
    devs[0].slots[2] = (ir_slot_t){ .label = "Giam am", .bound_key = KEY_DOWN,  .learned = false };
    devs[0].slots[3] = (ir_slot_t){ .label = "Kenh +",  .bound_key = KEY_RIGHT, .learned = false };

    /* 1: Dieu hoa (AC uses built-in protocol encoder; Learn starts empty for custom extra keys) */
    strlcpy(devs[1].name, "Dieu hoa", sizeof(devs[1].name));
    strlcpy(devs[1].short_name, "DIEU HOA", sizeof(devs[1].short_name));
    devs[1].kind = IR_DEV_AC;
    devs[1].slot_count = 0;

    /* 2: Quat */
    strlcpy(devs[2].name, "Quat", sizeof(devs[2].name));
    strlcpy(devs[2].short_name, "QUAT", sizeof(devs[2].short_name));
    devs[2].kind = IR_DEV_NORMAL;
    devs[2].slot_count = 3;
    devs[2].slots[0] = (ir_slot_t){ .label = "Nguon",  .bound_key = KEY_PWR,  .learned = false };
    devs[2].slots[1] = (ir_slot_t){ .label = "Toc do", .bound_key = KEY_UP,   .learned = false };
    devs[2].slots[2] = (ir_slot_t){ .label = "Quay",   .bound_key = KEY_LEFT, .learned = false };

    /* 3: Test ESP-S3 */
    strlcpy(devs[3].name, "Test ESP-S3", sizeof(devs[3].name));
    strlcpy(devs[3].short_name, "ESP-S3", sizeof(devs[3].short_name));
    devs[3].kind = IR_DEV_NORMAL;
    devs[3].slot_count = 2;
    devs[3].slots[0] = (ir_slot_t){ .label = "LED 1", .bound_key = KEY_LEFT,  .learned = false };
    devs[3].slots[1] = (ir_slot_t){ .label = "LED 2", .bound_key = KEY_RIGHT, .learned = false };
}

static void cfg_save_timer_cb(void *arg)
{
    (void)arg;
    app_settings_t snap;

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    snap = s_settings;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY_CFG, &snap, sizeof(snap));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    xSemaphoreGive(s_nvs_mutex);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Settings committed to NVS (buzzer=%d timeout=%d)",
                 snap.buzzer_on, (int)snap.screen_timeout);
    } else {
        ESP_LOGW(TAG, "Settings NVS commit failed: %s", esp_err_to_name(err));
    }
}

static void ac_save_timer_cb(void *arg)
{
    (void)arg;
    ac_state_t snap;

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    snap = s_ac_pending;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY_AC, &snap, sizeof(snap));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    xSemaphoreGive(s_nvs_mutex);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "AC state committed to NVS (%s pwr=%d %uC mode=%d fan=%d swing=%d)",
                 snap.proto, snap.power_on, (unsigned)snap.temp_c,
                 (int)snap.mode, (int)snap.fan, snap.swing_on);
    } else {
        ESP_LOGW(TAG, "AC state NVS commit failed: %s", esp_err_to_name(err));
    }
}

void nvs_store_init(void)
{
    if (s_nvs_mutex == NULL) {
        s_nvs_mutex = xSemaphoreCreateMutex();
        configASSERT(s_nvs_mutex != NULL);
    }

    if (s_cfg_save_timer == NULL) {
        const esp_timer_create_args_t args = {
            .callback = cfg_save_timer_cb,
            .name = "nvs_cfg_save",
        };
        ESP_ERROR_CHECK(esp_timer_create(&args, &s_cfg_save_timer));
    }

    if (s_ac_save_timer == NULL) {
        const esp_timer_create_args_t args = {
            .callback = ac_save_timer_cb,
            .name = "nvs_ac_save",
        };
        ESP_ERROR_CHECK(esp_timer_create(&args, &s_ac_save_timer));
    }

    /* Load persisted settings (keep defaults if absent or invalid) */
    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_OK) {
        app_settings_t loaded;
        size_t sz = sizeof(loaded);
        if (nvs_get_blob(h, NVS_KEY_CFG, &loaded, &sz) == ESP_OK && sz == sizeof(loaded)) {
            if ((int)loaded.screen_timeout >= 0 && loaded.screen_timeout < SCR_TO_COUNT) {
                s_settings = loaded;
                ESP_LOGI(TAG, "Loaded settings from NVS (buzzer=%d timeout=%d)",
                         s_settings.buzzer_on, (int)s_settings.screen_timeout);
            }
        }
        alarm_hist_t ah;
        size_t ah_sz = sizeof(ah);
        if (nvs_get_blob(h, NVS_KEY_ALARM_HIST, &ah, &ah_sz) == ESP_OK && ah_sz == sizeof(ah)) {
            if (ah.count > MAX_ALARM_HISTORY) {
                ah.count = MAX_ALARM_HISTORY;
            }
            for (uint8_t i = 0; i < ah.count; i++) {
                if (ah.items[i].hour > 23) ah.items[i].hour = 0;
                if (ah.items[i].min  > 59) ah.items[i].min  = 0;
                if (ah.items[i].sec  > 59) ah.items[i].sec  = 0;
            }
            s_alarm_hist = ah;
            ESP_LOGI(TAG, "Loaded %u alarm history entries from NVS", (unsigned)s_alarm_hist.count);
        }
        nvs_close(h);
    } else {
        ESP_LOGI(TAG, "Using default settings (NVS namespace not yet created)");
    }
    xSemaphoreGive(s_nvs_mutex);
}

bool nvs_store_is_buzzer_on(void)
{
    return s_settings.buzzer_on;
}

void svc_settings_load(app_settings_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_nvs_mutex != NULL) {
        xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
        *out = s_settings;
        xSemaphoreGive(s_nvs_mutex);
    } else {
        *out = s_settings;
    }
}

void svc_settings_save_deferred(const app_settings_t *st)
{
    if (st == NULL) {
        return;
    }
    if (s_nvs_mutex != NULL) {
        xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
        s_settings = *st;
        xSemaphoreGive(s_nvs_mutex);
    } else {
        s_settings = *st;
    }

    if (!st->buzzer_on) {
        svc_buzzer_stop();
    }

    if (s_cfg_save_timer != NULL) {
        esp_timer_stop(s_cfg_save_timer);
        esp_timer_start_once(s_cfg_save_timer, NVS_CFG_SAVE_DELAY_US);
    }
}

void nvs_store_load_ir_meta(ir_dev_t devs[MAX_IR_DEVICES],
                            uint16_t wave_ids[MAX_IR_DEVICES][MAX_IR_SLOTS_PER_DEV],
                            uint16_t *out_next_wave_id)
{
    bool loaded_ok = false;

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_OK) {
        size_t sz = sizeof(s_meta_scratch);
        if (nvs_get_blob(h, NVS_KEY_META, &s_meta_scratch, &sz) == ESP_OK &&
            sz == sizeof(s_meta_scratch) &&
            s_meta_scratch.magic == NVS_META_MAGIC &&
            s_meta_scratch.version == NVS_META_VERSION) {
            memcpy(devs, s_meta_scratch.devs, sizeof(ir_dev_t) * MAX_IR_DEVICES);
            memcpy(wave_ids, s_meta_scratch.wave_ids, sizeof(uint16_t) * MAX_IR_DEVICES * MAX_IR_SLOTS_PER_DEV);
            *out_next_wave_id = (s_meta_scratch.next_wave_id == 0) ? 1 : s_meta_scratch.next_wave_id;

            /* Sanitize bounds and verify each learned slot still has its waveform blob */
            uint16_t max_seen_id = 0;
            for (int d = 0; d < MAX_IR_DEVICES; d++) {
                if (devs[d].slot_count > MAX_IR_SLOTS_PER_DEV) {
                    devs[d].slot_count = MAX_IR_SLOTS_PER_DEV;
                }
                devs[d].name[sizeof(devs[d].name) - 1] = '\0';
                devs[d].short_name[sizeof(devs[d].short_name) - 1] = '\0';
                for (int s = 0; s < devs[d].slot_count; s++) {
                    devs[d].slots[s].label[IR_LABEL_MAX_LEN] = '\0';
                    uint16_t wid = wave_ids[d][s];
                    if (wid > max_seen_id) {
                        max_seen_id = wid;
                    }
                    if (devs[d].slots[s].learned) {
                        char key[12];
                        size_t wsz = 0;
                        make_wave_key(wid, key);
                        if (wid == 0 || nvs_get_blob(h, key, NULL, &wsz) != ESP_OK ||
                            wsz < offsetof(nvs_ir_wave_blob_t, syms)) {
                            ESP_LOGW(TAG, "Slot %s[%d] missing waveform w%u -> marked unlearned",
                                     devs[d].short_name, s, (unsigned)wid);
                            devs[d].slots[s].learned = false;
                            wave_ids[d][s] = 0;
                        }
                    }
                }
            }
            if (*out_next_wave_id <= max_seen_id) {
                *out_next_wave_id = (uint16_t)(max_seen_id + 1U);
            }
            /* Migrate legacy pre-Phase3 AC device: strip the 6 unlearned default slots */
            bool needs_resave = false;
            for (int d = 0; d < MAX_IR_DEVICES; d++) {
                if (devs[d].kind == IR_DEV_AC && devs[d].slot_count == 6 &&
                    strcmp(devs[d].slots[0].label, "Bat/Tat") == 0 &&
                    strcmp(devs[d].slots[5].label, "Doi Swing") == 0) {
                    bool any_learned = false;
                    for (int s = 0; s < 6; s++) {
                        if (devs[d].slots[s].learned) {
                            any_learned = true;
                            break;
                        }
                    }
                    if (!any_learned) {
                        devs[d].slot_count = 0;
                        memset(devs[d].slots, 0, sizeof(devs[d].slots));
                        memset(wave_ids[d], 0, sizeof(wave_ids[d]));
                        needs_resave = true;
                        ESP_LOGI(TAG, "Cleared legacy 6 unlearned default slots from '%s'",
                                 devs[d].name);
                    }
                }
            }
            loaded_ok = true;
            ESP_LOGI(TAG, "Loaded IR metadata from NVS (next_wave_id=%u)",
                     (unsigned)(*out_next_wave_id));
            if (needs_resave) {
                nvs_close(h);
                xSemaphoreGive(s_nvs_mutex);
                nvs_store_save_ir_meta(devs, wave_ids, *out_next_wave_id);
                return;
            }
        }
        nvs_close(h);
    }
    xSemaphoreGive(s_nvs_mutex);

    if (!loaded_ok) {
        seed_default_ir_devices(devs, wave_ids, out_next_wave_id);
        ESP_LOGI(TAG, "Seeded default IR devices (fresh NVS)");
        nvs_store_save_ir_meta(devs, wave_ids, *out_next_wave_id);
    }
}

esp_err_t nvs_store_save_ir_meta(const ir_dev_t devs[MAX_IR_DEVICES],
                                 const uint16_t wave_ids[MAX_IR_DEVICES][MAX_IR_SLOTS_PER_DEV],
                                 uint16_t next_wave_id)
{
    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    memset(&s_meta_scratch, 0, sizeof(s_meta_scratch));
    s_meta_scratch.magic = NVS_META_MAGIC;
    s_meta_scratch.version = NVS_META_VERSION;
    s_meta_scratch.next_wave_id = (next_wave_id == 0) ? 1 : next_wave_id;
    memcpy(s_meta_scratch.devs, devs, sizeof(ir_dev_t) * MAX_IR_DEVICES);
    memcpy(s_meta_scratch.wave_ids, wave_ids, sizeof(uint16_t) * MAX_IR_DEVICES * MAX_IR_SLOTS_PER_DEV);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY_META, &s_meta_scratch, sizeof(s_meta_scratch));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    xSemaphoreGive(s_nvs_mutex);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_store_save_ir_meta failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvs_store_save_wave(uint16_t wave_id,
                              const rmt_symbol_word_t *syms,
                              uint16_t count)
{
    if (wave_id == 0 || syms == NULL || count < IR_RAW_MIN_SYMBOLS || count > IR_RAW_MAX_SYMBOLS) {
        return ESP_ERR_INVALID_ARG;
    }

    char key[12];
    make_wave_key(wave_id, key);

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    s_wave_scratch.count = count;
    s_wave_scratch.reserved = 0;
    memcpy(s_wave_scratch.syms, syms, (size_t)count * sizeof(rmt_symbol_word_t));

    size_t blob_sz = offsetof(nvs_ir_wave_blob_t, syms) +
                     (size_t)count * sizeof(rmt_symbol_word_t);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, key, &s_wave_scratch, blob_sz);
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    xSemaphoreGive(s_nvs_mutex);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save waveform %s (%u syms): %s",
                 key, (unsigned)count, esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Saved waveform %s (%u syms, %u bytes)",
                 key, (unsigned)count, (unsigned)blob_sz);
    }
    return err;
}

esp_err_t nvs_store_load_wave(uint16_t wave_id,
                              rmt_symbol_word_t *out_syms,
                              uint16_t max_syms,
                              uint16_t *out_count)
{
    if (wave_id == 0 || out_syms == NULL || out_count == NULL || max_syms == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    char key[12];
    make_wave_key(wave_id, key);
    const size_t hdr_sz = offsetof(nvs_ir_wave_blob_t, syms);

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        xSemaphoreGive(s_nvs_mutex);
        return err;
    }

    size_t blob_sz = 0;
    err = nvs_get_blob(h, key, NULL, &blob_sz);
    if (err != ESP_OK || blob_sz < hdr_sz || blob_sz > sizeof(s_wave_scratch)) {
        nvs_close(h);
        xSemaphoreGive(s_nvs_mutex);
        return (err == ESP_OK) ? ESP_ERR_INVALID_SIZE : err;
    }

    err = nvs_get_blob(h, key, &s_wave_scratch, &blob_sz);
    nvs_close(h);

    if (err == ESP_OK) {
        if (s_wave_scratch.count < IR_RAW_MIN_SYMBOLS || s_wave_scratch.count > IR_RAW_MAX_SYMBOLS ||
            s_wave_scratch.count > max_syms) {
            err = ESP_ERR_INVALID_SIZE;
        } else {
            size_t expected_sz = hdr_sz + (size_t)s_wave_scratch.count * sizeof(rmt_symbol_word_t);
            if (blob_sz != expected_sz) {
                err = ESP_ERR_INVALID_SIZE;
            } else {
                memcpy(out_syms, s_wave_scratch.syms, (size_t)s_wave_scratch.count * sizeof(rmt_symbol_word_t));
                *out_count = s_wave_scratch.count;
            }
        }
    }
    xSemaphoreGive(s_nvs_mutex);
    return err;
}

bool nvs_store_wave_exists(uint16_t wave_id)
{
    if (wave_id == 0) {
        return false;
    }
    char key[12];
    make_wave_key(wave_id, key);
    size_t blob_sz = 0;
    bool ok = false;

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, key, NULL, &blob_sz) == ESP_OK &&
            blob_sz >= offsetof(nvs_ir_wave_blob_t, syms)) {
            ok = true;
        }
        nvs_close(h);
    }
    xSemaphoreGive(s_nvs_mutex);
    return ok;
}

void nvs_store_erase_wave(uint16_t wave_id)
{
    if (wave_id == 0) {
        return;
    }
    char key[12];
    make_wave_key(wave_id, key);

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t err = nvs_erase_key(h, key);
        if (err == ESP_OK) {
            nvs_commit(h);
            ESP_LOGI(TAG, "Erased waveform %s from NVS", key);
        }
        nvs_close(h);
    }
    xSemaphoreGive(s_nvs_mutex);
}

void nvs_store_load_ac_state(ac_state_t *out)
{
    if (out == NULL) {
        return;
    }

    ac_state_t def = {
        .power_on = true,
        .temp_c = 25,
        .mode = AC_MODE_COOL,
        .fan = AC_FAN_AUTO,
        .swing_on = true,
        .proto = "DAIKIN",
    };

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        ac_state_t loaded;
        size_t sz = sizeof(loaded);
        if (nvs_get_blob(h, NVS_KEY_AC, &loaded, &sz) == ESP_OK && sz == sizeof(loaded)) {
            loaded.proto[sizeof(loaded.proto) - 1] = '\0';
            if (loaded.temp_c < 16) {
                loaded.temp_c = 16;
            } else if (loaded.temp_c > 30) {
                loaded.temp_c = 30;
            }
            if ((int)loaded.mode < 0 || loaded.mode >= AC_MODE_COUNT) {
                loaded.mode = AC_MODE_COOL;
            }
            if ((int)loaded.fan < 0 || loaded.fan >= AC_FAN_COUNT) {
                loaded.fan = AC_FAN_AUTO;
            }
            if (loaded.proto[0] == '\0') {
                strlcpy(loaded.proto, "DAIKIN", sizeof(loaded.proto));
            }
            def = loaded;
            ESP_LOGI(TAG, "Loaded AC state from NVS (%s pwr=%d %uC mode=%d fan=%d swing=%d)",
                     def.proto, def.power_on, (unsigned)def.temp_c,
                     (int)def.mode, (int)def.fan, def.swing_on);
        }
        nvs_close(h);
    }
    s_ac_pending = def;
    xSemaphoreGive(s_nvs_mutex);

    *out = def;
}

void nvs_store_save_ac_state_deferred(const ac_state_t *st)
{
    if (st == NULL) {
        return;
    }

    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    s_ac_pending = *st;
    s_ac_pending.proto[sizeof(s_ac_pending.proto) - 1] = '\0';
    xSemaphoreGive(s_nvs_mutex);

    if (s_ac_save_timer != NULL) {
        esp_timer_stop(s_ac_save_timer);
        esp_timer_start_once(s_ac_save_timer, NVS_CFG_SAVE_DELAY_US);
    }
}

static void save_alarm_hist_locked(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY_ALARM_HIST, &s_alarm_hist, sizeof(s_alarm_hist));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Alarm history NVS save failed: %s", esp_err_to_name(err));
    }
}

void svc_alarm_hist_load(alarm_hist_t *out)
{
    if (out == NULL) {
        return;
    }
    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    *out = s_alarm_hist;
    xSemaphoreGive(s_nvs_mutex);
}

void svc_alarm_hist_add(uint8_t hour, uint8_t min, uint8_t sec)
{
    if (hour > 23 || min > 59 || sec > 59) {
        return;
    }
    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);

    /* Remove duplicate if already present, then insert at front (MRU) */
    int dup = -1;
    for (uint8_t i = 0; i < s_alarm_hist.count; i++) {
        if (s_alarm_hist.items[i].hour == hour &&
            s_alarm_hist.items[i].min  == min &&
            s_alarm_hist.items[i].sec  == sec) {
            dup = (int)i;
            break;
        }
    }
    if (dup >= 0) {
        for (int i = dup; i > 0; i--) {
            s_alarm_hist.items[i] = s_alarm_hist.items[i - 1];
        }
    } else {
        uint8_t new_cnt = (s_alarm_hist.count < MAX_ALARM_HISTORY)
                        ? (uint8_t)(s_alarm_hist.count + 1U)
                        : MAX_ALARM_HISTORY;
        for (int i = (int)new_cnt - 1; i > 0; i--) {
            s_alarm_hist.items[i] = s_alarm_hist.items[i - 1];
        }
        s_alarm_hist.count = new_cnt;
    }
    s_alarm_hist.items[0] = (alarm_entry_t){
        .hour = hour, .min = min, .sec = sec, .reserved = 0
    };
    save_alarm_hist_locked();
    xSemaphoreGive(s_nvs_mutex);
    ESP_LOGI(TAG, "Saved alarm history %02u:%02u:%02u (total=%u)",
             (unsigned)hour, (unsigned)min, (unsigned)sec, (unsigned)s_alarm_hist.count);
}

void svc_alarm_hist_delete(uint8_t idx)
{
    xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    if (idx < s_alarm_hist.count) {
        for (uint8_t i = idx; i + 1U < s_alarm_hist.count; i++) {
            s_alarm_hist.items[i] = s_alarm_hist.items[i + 1U];
        }
        s_alarm_hist.count--;
        memset(&s_alarm_hist.items[s_alarm_hist.count], 0, sizeof(alarm_entry_t));
        save_alarm_hist_locked();
    }
    xSemaphoreGive(s_nvs_mutex);
}

#endif /* CONFIG_REMOTE_ENABLE_IR_NVS_REAL */
