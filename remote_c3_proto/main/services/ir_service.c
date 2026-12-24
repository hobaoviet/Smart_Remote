#include "sdkconfig.h"

#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"

#include "board_config.h"
#include "app_types.h"
#include "app_events.h"
#include "app_services.h"
#include "services/nvs_store.h"
#include "services/ir_service.h"
#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
#include "services/ir_ac_encoder.h"
_Static_assert(sizeof(rmt_symbol_word_t) == sizeof(ir_sym_word_t),
               "ir_sym_word_t must match rmt_symbol_word_t size");
#endif

#define TAG                     "IR_SVC"

/* RMT v5 parameters (proven on ESP32-C3 SuperMini in ir_test_c3) */
#define IR_RESOLUTION_HZ        1000000     /* 1 tick = 1 us */
#define IR_CARRIER_HZ           38000
#define IR_DUTY_CYCLE           0.33f
#define IR_RX_MIN_NS            1250
#define IR_RX_MAX_NS            25000000    /* 25 ms */
#define IR_MIN_LEARN_SYMBOLS    10
#define IR_BUF_MAX_SYMBOLS      512         /* Shared static TX/RX buffer (future-proof for Phase 3 AC) */
#define IR_TX_ECHO_GUARD_US     (15 * 1000LL)
#define TASK_IR_STACK_BYTES     3584
#define TASK_IR_PRIO            6

typedef enum {
    IR_CMD_SEND_WAVE = 0,
    IR_CMD_START_CAPTURE,
    IR_CMD_CANCEL_CAPTURE,
#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
    IR_CMD_SEND_AC,
#endif
} ir_cmd_type_t;

typedef struct {
    ir_cmd_type_t type;
    uint8_t dev_idx;
    uint8_t slot_idx;
    uint16_t wave_id;
#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
    ac_state_t ac;
#endif
} ir_cmd_t;

/* Metadata mirror (guarded by s_meta_mutex for mutations; persisted in NVS) */
static ir_dev_t s_ir_devs[MAX_IR_DEVICES];
static uint16_t s_wave_ids[MAX_IR_DEVICES][MAX_IR_SLOTS_PER_DEV];
static uint16_t s_next_wave_id = 1;
#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
static ac_state_t s_ac_state = {
    .power_on = true,
    .temp_c = 25,
    .mode = AC_MODE_COOL,
    .fan = AC_FAN_AUTO,
    .swing_on = true,
    .proto = "DAIKIN",
};
#endif
static SemaphoreHandle_t s_meta_mutex = NULL;

/* Exclusive RMT v5 resources owned ONLY by task_ir */
static rmt_channel_handle_t s_tx_chan = NULL;
static rmt_channel_handle_t s_rx_chan = NULL;
static rmt_encoder_handle_t s_copy_encoder = NULL;
static QueueHandle_t s_cmd_queue = NULL;
static QueueHandle_t s_rx_queue = NULL;
static QueueSetHandle_t s_qset = NULL;

/* Single static waveform buffer (2048 B) owned exclusively by task_ir */
static rmt_symbol_word_t s_ir_buf[IR_BUF_MAX_SYMBOLS];
static bool s_rx_enabled = false;
static bool s_capturing = false;
static uint8_t s_cap_dev = 0;
static uint8_t s_cap_slot = 0;
static int64_t s_cap_deadline_us = 0;
static int64_t s_last_tx_done_us = 0;

static const rmt_receive_config_t s_rx_cfg = {
    .signal_range_min_ns = IR_RX_MIN_NS,
    .signal_range_max_ns = IR_RX_MAX_NS,
};

static bool is_bindable_key(key_id_t key)
{
    return (key == KEY_PWR || key == KEY_UP || key == KEY_LEFT ||
            key == KEY_OK || key == KEY_RIGHT || key == KEY_DOWN ||
            key == KEY_REPEAT);
}

/* ISR callback: ONLY forward event to queue (no log/NVS/blocking work) */
static bool IRAM_ATTR on_rmt_rx_done(rmt_channel_handle_t channel,
                                     const rmt_rx_done_event_data_t *edata,
                                     void *user_ctx)
{
    (void)channel;
    QueueHandle_t q = (QueueHandle_t)user_ctx;
    BaseType_t high_task_wakeup = pdFALSE;
    xQueueSendFromISR(q, edata, &high_task_wakeup);
    return high_task_wakeup == pdTRUE;
}

static void log_first_symbols(const rmt_symbol_word_t *syms, size_t count)
{
    size_t show = (count < 5) ? count : 5;
    for (size_t i = 0; i < show; i++) {
        ESP_LOGI(TAG, "  sym[%u]: (L0=%u,%uus | L1=%u,%uus)",
                 (unsigned)i,
                 (unsigned)syms[i].level0, (unsigned)syms[i].duration0,
                 (unsigned)syms[i].level1, (unsigned)syms[i].duration1);
    }
}

static void stop_rx_capture_locked(void)
{
    if (s_rx_enabled) {
        esp_err_t err = rmt_disable(s_rx_chan);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "rmt_disable(rx) failed: %s", esp_err_to_name(err));
        }
        s_rx_enabled = false;
    }
    s_capturing = false;
    /* Drain any stale RX notifications queued in the set */
    rmt_rx_done_event_data_t dummy;
    while (xQueueReceive(s_rx_queue, &dummy, 0) == pdTRUE) {
    }
}

static esp_err_t start_rx_capture_locked(uint8_t dev_idx, uint8_t slot_idx)
{
    stop_rx_capture_locked();

    /* Anti-self-echo guard if capture starts right after an IR transmission */
    int64_t since_tx_us = esp_timer_get_time() - s_last_tx_done_us;
    if (s_last_tx_done_us > 0 && since_tx_us < IR_TX_ECHO_GUARD_US) {
        int64_t wait_ms = (IR_TX_ECHO_GUARD_US - since_tx_us + 999) / 1000;
        if (wait_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)wait_ms));
        }
    }

    esp_err_t err = rmt_enable(s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_enable(rx) failed: %s", esp_err_to_name(err));
        return err;
    }
    s_rx_enabled = true;

    err = rmt_receive(s_rx_chan, s_ir_buf,
                      (size_t)IR_RAW_MAX_SYMBOLS * sizeof(rmt_symbol_word_t),
                      &s_rx_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_receive failed: %s", esp_err_to_name(err));
        stop_rx_capture_locked();
        return err;
    }

    s_capturing = true;
    s_cap_dev = dev_idx;
    s_cap_slot = slot_idx;
    /* Safety margin (+500 ms) so UI's own 10s countdown handles normal timeout smoothly */
    s_cap_deadline_us = esp_timer_get_time() + ((int64_t)IR_CAP_TIMEOUT_S * 1000000LL) + 500000LL;

    ESP_LOGI(TAG, "IR RX armed for dev=%u slot=%u (timeout=%ds)",
             (unsigned)dev_idx, (unsigned)slot_idx, IR_CAP_TIMEOUT_S);
    return ESP_OK;
}

static void handle_send_wave(uint8_t dev_idx, uint8_t slot_idx, uint16_t wave_id)
{
    /* Ensure RX is disabled during TX to prevent self-echo */
    stop_rx_capture_locked();

    uint16_t count = 0;
    esp_err_t err = nvs_store_load_wave(wave_id, s_ir_buf, IR_RAW_MAX_SYMBOLS, &count);
    if (err != ESP_OK || count < IR_RAW_MIN_SYMBOLS || count > IR_RAW_MAX_SYMBOLS) {
        ESP_LOGW(TAG, "IR TX load failed dev=%u slot=%u w%u (%s)",
                 (unsigned)dev_idx, (unsigned)slot_idx, (unsigned)wave_id, esp_err_to_name(err));
        app_event_t evt = { .type = EVT_IR_TX_DONE, .data.ir_tx.ok = false };
        app_post_event(&evt);
        return;
    }

    /* Enforce final symbol ends LOW (LED off) */
    s_ir_buf[count - 1].level1 = 0;
    s_ir_buf[count - 1].duration1 = 0;

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };

    err = rmt_transmit(s_tx_chan, s_copy_encoder, s_ir_buf,
                       (size_t)count * sizeof(rmt_symbol_word_t), &tx_cfg);
    if (err == ESP_OK) {
        /* Note: rmt_tx_wait_all_done() takes milliseconds directly, NOT ticks */
        err = rmt_tx_wait_all_done(s_tx_chan, 1000);
    }
    s_last_tx_done_us = esp_timer_get_time();

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "IR TX OK dev=%u slot=%u w%u (%u syms)",
                 (unsigned)dev_idx, (unsigned)slot_idx, (unsigned)wave_id, (unsigned)count);
    } else {
        ESP_LOGE(TAG, "IR TX failed: %s", esp_err_to_name(err));
    }

    app_event_t evt = {
        .type = EVT_IR_TX_DONE,
        .data.ir_tx.ok = (err == ESP_OK),
    };
    app_post_event(&evt);
}

#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
static void handle_send_ac(const ac_state_t *ac)
{
    /* Ensure RX is disabled during TX to prevent self-echo */
    stop_rx_capture_locked();

    size_t count = ir_ac_encode(ac, (ir_sym_word_t *)s_ir_buf, IR_BUF_MAX_SYMBOLS);
    if (count == 0 || count > IR_BUF_MAX_SYMBOLS) {
        ESP_LOGE(TAG, "AC encode failed for proto='%s' (count=%u)",
                 ac->proto, (unsigned)count);
        app_event_t evt = { .type = EVT_IR_TX_DONE, .data.ir_tx.ok = false };
        app_post_event(&evt);
        return;
    }

    /* Enforce final symbol terminates LOW (LED off) */
    s_ir_buf[count - 1].level1 = 0;
    s_ir_buf[count - 1].duration1 = 0;

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };

    esp_err_t err = rmt_transmit(s_tx_chan, s_copy_encoder, s_ir_buf,
                                 count * sizeof(rmt_symbol_word_t), &tx_cfg);
    if (err == ESP_OK) {
        /* Note: rmt_tx_wait_all_done() takes milliseconds directly, NOT ticks */
        err = rmt_tx_wait_all_done(s_tx_chan, 1500);
    }
    s_last_tx_done_us = esp_timer_get_time();

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "AC IR TX OK [%s]: pwr=%d %uC mode=%d fan=%d swing=%d (%u syms)",
                 ac->proto, ac->power_on, (unsigned)ac->temp_c,
                 (int)ac->mode, (int)ac->fan, ac->swing_on, (unsigned)count);
        log_first_symbols(s_ir_buf, count);
    } else {
        ESP_LOGE(TAG, "AC IR TX failed [%s]: %s", ac->proto, esp_err_to_name(err));
    }

    app_event_t evt = {
        .type = EVT_IR_TX_DONE,
        .data.ir_tx.ok = (err == ESP_OK),
    };
    app_post_event(&evt);
}
#endif

static void handle_rx_frame(const rmt_rx_done_event_data_t *rx_evt)
{
    if (!s_capturing) {
        return;
    }

    size_t count = rx_evt->num_symbols;
    if (count > IR_RAW_MAX_SYMBOLS) {
        count = IR_RAW_MAX_SYMBOLS;
    }

    if (count < IR_MIN_LEARN_SYMBOLS) {
        ESP_LOGW(TAG, "Ignored short IR noise (%u syms), re-arming RX", (unsigned)count);
        if (s_rx_enabled) {
            esp_err_t rrc = rmt_receive(s_rx_chan, s_ir_buf,
                                        (size_t)IR_RAW_MAX_SYMBOLS * sizeof(rmt_symbol_word_t),
                                        &s_rx_cfg);
            if (rrc != ESP_OK) {
                ESP_LOGW(TAG, "rmt_receive re-arm failed: %s", esp_err_to_name(rrc));
            }
        }
        return;
    }

    uint8_t dev_idx = s_cap_dev;
    uint8_t slot_idx = s_cap_slot;
    stop_rx_capture_locked();

    /* Invert VS1838B active-low RX levels -> active-high TX levels for S8050 */
    for (size_t i = 0; i < count; i++) {
        s_ir_buf[i].level0 = (s_ir_buf[i].level0 == 0) ? 1 : 0;
        s_ir_buf[i].level1 = (s_ir_buf[i].level1 == 0) ? 1 : 0;
    }
    /* Always terminate final symbol LOW */
    s_ir_buf[count - 1].level1 = 0;
    s_ir_buf[count - 1].duration1 = 0;

    uint16_t wave_id = 0;
    bool valid_target = false;
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    if (dev_idx < MAX_IR_DEVICES && slot_idx < s_ir_devs[dev_idx].slot_count) {
        valid_target = true;
        wave_id = s_wave_ids[dev_idx][slot_idx];
        if (wave_id == 0) {
            wave_id = s_next_wave_id++;
            if (s_next_wave_id == 0) {
                s_next_wave_id = 1;
            }
        }
    }
    xSemaphoreGive(s_meta_mutex);

    if (!valid_target) {
        return;
    }

    esp_err_t save_err = nvs_store_save_wave(wave_id, s_ir_buf, (uint16_t)count);
    if (save_err == ESP_OK) {
        xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
        if (dev_idx < MAX_IR_DEVICES && slot_idx < s_ir_devs[dev_idx].slot_count) {
            s_wave_ids[dev_idx][slot_idx] = wave_id;
            s_ir_devs[dev_idx].slots[slot_idx].learned = true;
            nvs_store_save_ir_meta(s_ir_devs, s_wave_ids, s_next_wave_id);
        }
        xSemaphoreGive(s_meta_mutex);

        ESP_LOGI(TAG, "Learned %s[%u] ('%s') -> w%u (%u syms)",
                 s_ir_devs[dev_idx].short_name, (unsigned)slot_idx,
                 s_ir_devs[dev_idx].slots[slot_idx].label,
                 (unsigned)wave_id, (unsigned)count);
        log_first_symbols(s_ir_buf, count);

        app_event_t evt = {
            .type = EVT_IR_CAP_DONE,
            .data.ir_cap = {
                .dev_idx = dev_idx,
                .slot_idx = slot_idx,
                .num_symbols = (uint16_t)count,
            },
        };
        app_post_event(&evt);
    } else {
        ESP_LOGE(TAG, "Failed to persist learned IR waveform (%s)", esp_err_to_name(save_err));
        app_event_t evt = { .type = EVT_IR_CAP_TIMEOUT };
        app_post_event(&evt);
    }
}

static void task_ir(void *arg)
{
    (void)arg;

    while (1) {
        TickType_t wait_ticks = s_capturing ? pdMS_TO_TICKS(100) : portMAX_DELAY;
        QueueSetMemberHandle_t active = xQueueSelectFromSet(s_qset, wait_ticks);

        if (active == s_cmd_queue) {
            ir_cmd_t cmd;
            if (xQueueReceive(s_cmd_queue, &cmd, 0) == pdTRUE) {
                switch (cmd.type) {
                case IR_CMD_SEND_WAVE:
                    handle_send_wave(cmd.dev_idx, cmd.slot_idx, cmd.wave_id);
                    break;
                case IR_CMD_START_CAPTURE:
                    if (start_rx_capture_locked(cmd.dev_idx, cmd.slot_idx) != ESP_OK) {
                        app_event_t evt = { .type = EVT_IR_CAP_TIMEOUT };
                        app_post_event(&evt);
                    }
                    break;
                case IR_CMD_CANCEL_CAPTURE:
                    if (s_capturing || s_rx_enabled) {
                        stop_rx_capture_locked();
                        ESP_LOGI(TAG, "IR capture cancelled");
                    }
                    break;
#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
                case IR_CMD_SEND_AC:
                    handle_send_ac(&cmd.ac);
                    break;
#endif
                }
            }
        } else if (active == s_rx_queue) {
            rmt_rx_done_event_data_t rx_evt;
            if (xQueueReceive(s_rx_queue, &rx_evt, 0) == pdTRUE) {
                handle_rx_frame(&rx_evt);
            }
        } else if (s_capturing) {
            if (esp_timer_get_time() >= s_cap_deadline_us) {
                ESP_LOGW(TAG, "IR capture safety timeout for dev=%u slot=%u",
                         (unsigned)s_cap_dev, (unsigned)s_cap_slot);
                stop_rx_capture_locked();
                app_event_t evt = { .type = EVT_IR_CAP_TIMEOUT };
                app_post_event(&evt);
            }
        }
    }
}

void ir_service_init(void)
{
    s_meta_mutex = xSemaphoreCreateMutex();
    configASSERT(s_meta_mutex != NULL);

    nvs_store_load_ir_meta(s_ir_devs, s_wave_ids, &s_next_wave_id);
#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
    nvs_store_load_ac_state(&s_ac_state);
    if (ir_ac_proto_find(s_ac_state.proto) < 0) {
        strlcpy(s_ac_state.proto, ir_ac_proto_name(0), sizeof(s_ac_state.proto));
    }
#endif

    /* Force IR_TX LOW immediately before RMT init so S8050 stays OFF at boot */
    gpio_config_t tx_idle_cfg = {
        .pin_bit_mask = (1ULL << IR_TX_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&tx_idle_cfg));
    ESP_ERROR_CHECK(gpio_set_level(IR_TX_GPIO, 0));

    s_cmd_queue = xQueueCreate(4, sizeof(ir_cmd_t));
    s_rx_queue = xQueueCreate(4, sizeof(rmt_rx_done_event_data_t));
    s_qset = xQueueCreateSet(8);
    configASSERT(s_cmd_queue != NULL && s_rx_queue != NULL && s_qset != NULL);
    ESP_ERROR_CHECK(xQueueAddToSet(s_cmd_queue, s_qset) == pdPASS ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(xQueueAddToSet(s_rx_queue, s_qset) == pdPASS ? ESP_OK : ESP_FAIL);

    /* RMT TX channel (GPIO6, 38 kHz 33% duty) */
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = IR_TX_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = IR_RESOLUTION_HZ,
        .trans_queue_depth = 4,
        .flags.invert_out = false,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &s_tx_chan));

    rmt_carrier_config_t carrier_cfg = {
        .frequency_hz = IR_CARRIER_HZ,
        .duty_cycle = IR_DUTY_CYCLE,
        .flags.polarity_active_low = false,
        .flags.always_on = false,
    };
    ESP_ERROR_CHECK(rmt_apply_carrier(s_tx_chan, &carrier_cfg));

    rmt_copy_encoder_config_t copy_cfg = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_cfg, &s_copy_encoder));
    ESP_ERROR_CHECK(rmt_enable(s_tx_chan));

    /* RMT RX channel (GPIO7, VS1838B active-low; enabled only during capture) */
    rmt_rx_channel_config_t rx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = IR_RX_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = IR_RESOLUTION_HZ,
        .flags.invert_in = false,
    };
    ESP_ERROR_CHECK(rmt_new_rx_channel(&rx_cfg, &s_rx_chan));

    rmt_rx_event_callbacks_t rx_cbs = {
        .on_recv_done = on_rmt_rx_done,
    };
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(s_rx_chan, &rx_cbs, s_rx_queue));

    BaseType_t ok = xTaskCreate(task_ir, "task_ir",
                                TASK_IR_STACK_BYTES, NULL, TASK_IR_PRIO, NULL);
    configASSERT(ok == pdPASS);

    ESP_LOGI(TAG, "Real IR RMT v5 service ready (TX=GPIO%d 38kHz, RX=GPIO%d)",
             IR_TX_GPIO, IR_RX_GPIO);
}

/* ================= Public Service Implementation (app_services.h) ================= */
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
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    for (uint8_t i = 0; i < s_ir_devs[dev_idx].slot_count; i++) {
        if (s_ir_devs[dev_idx].slots[i].learned) {
            cnt++;
        }
    }
    xSemaphoreGive(s_meta_mutex);
    return cnt;
}

bool svc_ir_is_key_used(uint8_t dev_idx, key_id_t key, int ignore_slot_idx,
                        char *out_label, uint8_t out_len)
{
    if (dev_idx >= MAX_IR_DEVICES || key == KEY_NONE) {
        return false;
    }
    bool found = false;
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    const ir_dev_t *d = &s_ir_devs[dev_idx];
    for (uint8_t i = 0; i < d->slot_count; i++) {
        if ((int)i == ignore_slot_idx) {
            continue;
        }
        if (d->slots[i].bound_key == key) {
            if (out_label != NULL && out_len > 0) {
                strlcpy(out_label, d->slots[i].label, out_len);
            }
            found = true;
            break;
        }
    }
    xSemaphoreGive(s_meta_mutex);
    return found;
}

bool svc_ir_send_slot(uint8_t dev_idx, uint8_t slot_idx)
{
    if (dev_idx >= MAX_IR_DEVICES || s_cmd_queue == NULL) {
        return false;
    }

    uint16_t wave_id = 0;
    bool ok = false;
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    if (slot_idx < s_ir_devs[dev_idx].slot_count &&
        s_ir_devs[dev_idx].slots[slot_idx].learned &&
        s_wave_ids[dev_idx][slot_idx] != 0) {
        wave_id = s_wave_ids[dev_idx][slot_idx];
        ok = true;
    }
    xSemaphoreGive(s_meta_mutex);

    if (!ok) {
        ESP_LOGW(TAG, "Slot dev=%u[%u] not learned yet", (unsigned)dev_idx, (unsigned)slot_idx);
        return false;
    }

    ir_cmd_t cmd = {
        .type = IR_CMD_SEND_WAVE,
        .dev_idx = dev_idx,
        .slot_idx = slot_idx,
        .wave_id = wave_id,
    };
    return (xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE);
}

bool svc_ir_send_by_key(uint8_t dev_idx, key_id_t key, char *out_label, uint8_t out_len)
{
    if (dev_idx >= MAX_IR_DEVICES || !is_bindable_key(key) || s_cmd_queue == NULL) {
        return false;
    }

    uint8_t matched_slot = 0xFF;
    uint16_t wave_id = 0;
    bool learned = false;

    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    const ir_dev_t *d = &s_ir_devs[dev_idx];
    for (uint8_t i = 0; i < d->slot_count; i++) {
        if (d->slots[i].bound_key == key) {
            matched_slot = i;
            if (out_label != NULL && out_len > 0) {
                strlcpy(out_label, d->slots[i].label, out_len);
            }
            if (d->slots[i].learned && s_wave_ids[dev_idx][i] != 0) {
                learned = true;
                wave_id = s_wave_ids[dev_idx][i];
            }
            break;
        }
    }
    xSemaphoreGive(s_meta_mutex);

    if (matched_slot == 0xFF || !learned) {
        return false;
    }

    ir_cmd_t cmd = {
        .type = IR_CMD_SEND_WAVE,
        .dev_idx = dev_idx,
        .slot_idx = matched_slot,
        .wave_id = wave_id,
    };
    return (xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE);
}

bool svc_ir_start_capture(uint8_t dev_idx, uint8_t slot_idx)
{
    if (dev_idx >= MAX_IR_DEVICES || s_cmd_queue == NULL) {
        return false;
    }
    bool valid = false;
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    valid = (slot_idx < s_ir_devs[dev_idx].slot_count);
    xSemaphoreGive(s_meta_mutex);
    if (!valid) {
        return false;
    }

    ir_cmd_t cmd = {
        .type = IR_CMD_START_CAPTURE,
        .dev_idx = dev_idx,
        .slot_idx = slot_idx,
        .wave_id = 0,
    };
    return (xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE);
}

void svc_ir_cancel_capture(void)
{
    if (s_cmd_queue == NULL) {
        return;
    }
    ir_cmd_t cmd = { .type = IR_CMD_CANCEL_CAPTURE };
    xQueueSend(s_cmd_queue, &cmd, 0);
}

int svc_ir_add_slot(uint8_t dev_idx, const char *label)
{
    if (dev_idx >= MAX_IR_DEVICES || label == NULL || label[0] == '\0') {
        return -1;
    }

    int idx = -1;
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    ir_dev_t *d = &s_ir_devs[dev_idx];
    if (d->slot_count < MAX_IR_SLOTS_PER_DEV) {
        idx = d->slot_count++;
        strlcpy(d->slots[idx].label, label, sizeof(d->slots[idx].label));
        d->slots[idx].bound_key = KEY_NONE;
        d->slots[idx].learned = false;
        s_wave_ids[dev_idx][idx] = 0;
        nvs_store_save_ir_meta(s_ir_devs, s_wave_ids, s_next_wave_id);
        ESP_LOGI(TAG, "Added IR slot %s[%d] = '%s'", d->short_name, idx, d->slots[idx].label);
    }
    xSemaphoreGive(s_meta_mutex);
    return idx;
}

bool svc_ir_rename_slot(uint8_t dev_idx, uint8_t slot_idx, const char *label)
{
    if (dev_idx >= MAX_IR_DEVICES || label == NULL || label[0] == '\0') {
        return false;
    }

    bool ok = false;
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    if (slot_idx < s_ir_devs[dev_idx].slot_count) {
        strlcpy(s_ir_devs[dev_idx].slots[slot_idx].label, label,
                sizeof(s_ir_devs[dev_idx].slots[slot_idx].label));
        nvs_store_save_ir_meta(s_ir_devs, s_wave_ids, s_next_wave_id);
        ESP_LOGI(TAG, "Renamed %s[%u] -> '%s'",
                 s_ir_devs[dev_idx].short_name, (unsigned)slot_idx, label);
        ok = true;
    }
    xSemaphoreGive(s_meta_mutex);
    return ok;
}

bool svc_ir_bind_key(uint8_t dev_idx, uint8_t slot_idx, key_id_t key)
{
    if (dev_idx >= MAX_IR_DEVICES || !is_bindable_key(key)) {
        return false;
    }

    char used_by[IR_LABEL_MAX_LEN + 1];
    if (svc_ir_is_key_used(dev_idx, key, (int)slot_idx, used_by, sizeof(used_by))) {
        ESP_LOGW(TAG, "Key %d already bound to '%s'", (int)key, used_by);
        return false;
    }

    bool ok = false;
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    if (slot_idx < s_ir_devs[dev_idx].slot_count) {
        s_ir_devs[dev_idx].slots[slot_idx].bound_key = key;
        nvs_store_save_ir_meta(s_ir_devs, s_wave_ids, s_next_wave_id);
        ESP_LOGI(TAG, "Bound key=%d to %s[%u] ('%s')",
                 (int)key, s_ir_devs[dev_idx].short_name, (unsigned)slot_idx,
                 s_ir_devs[dev_idx].slots[slot_idx].label);
        ok = true;
    }
    xSemaphoreGive(s_meta_mutex);
    return ok;
}

bool svc_ir_delete_slot(uint8_t dev_idx, uint8_t slot_idx)
{
    if (dev_idx >= MAX_IR_DEVICES) {
        return false;
    }

    uint16_t erased_wid = 0;
    bool ok = false;

    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    ir_dev_t *d = &s_ir_devs[dev_idx];
    if (slot_idx < d->slot_count) {
        erased_wid = s_wave_ids[dev_idx][slot_idx];
        ESP_LOGI(TAG, "Deleted IR slot %s[%u] ('%s', w%u)",
                 d->short_name, (unsigned)slot_idx, d->slots[slot_idx].label,
                 (unsigned)erased_wid);
        for (uint8_t i = slot_idx; i + 1 < d->slot_count; i++) {
            d->slots[i] = d->slots[i + 1];
            s_wave_ids[dev_idx][i] = s_wave_ids[dev_idx][i + 1];
        }
        d->slot_count--;
        memset(&d->slots[d->slot_count], 0, sizeof(ir_slot_t));
        s_wave_ids[dev_idx][d->slot_count] = 0;
        nvs_store_save_ir_meta(s_ir_devs, s_wave_ids, s_next_wave_id);
        ok = true;
    }
    xSemaphoreGive(s_meta_mutex);

    if (erased_wid != 0) {
        nvs_store_erase_wave(erased_wid);
    }
    return ok;
}

bool svc_ir_clear_device(uint8_t dev_idx)
{
    if (dev_idx >= MAX_IR_DEVICES) {
        return false;
    }

    uint16_t to_erase[MAX_IR_SLOTS_PER_DEV];
    uint8_t erase_cnt = 0;

    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    ir_dev_t *d = &s_ir_devs[dev_idx];
    for (uint8_t i = 0; i < d->slot_count; i++) {
        if (s_wave_ids[dev_idx][i] != 0) {
            to_erase[erase_cnt++] = s_wave_ids[dev_idx][i];
            s_wave_ids[dev_idx][i] = 0;
        }
        d->slots[i].learned = false;
    }
    nvs_store_save_ir_meta(s_ir_devs, s_wave_ids, s_next_wave_id);
    xSemaphoreGive(s_meta_mutex);

    for (uint8_t i = 0; i < erase_cnt; i++) {
        nvs_store_erase_wave(to_erase[i]);
    }
    ESP_LOGI(TAG, "Cleared %u learned IR waveforms for %s",
             (unsigned)erase_cnt, s_ir_devs[dev_idx].short_name);
    return true;
}

#if CONFIG_REMOTE_ENABLE_IR_AC_REAL
void svc_ir_get_ac_state(ac_state_t *out)
{
    if (out == NULL) {
        return;
    }
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    *out = s_ac_state;
    xSemaphoreGive(s_meta_mutex);
}

void svc_ir_set_ac_state(const ac_state_t *st)
{
    if (st == NULL) {
        return;
    }
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    s_ac_state = *st;
    s_ac_state.proto[sizeof(s_ac_state.proto) - 1] = '\0';
    ac_state_t snap = s_ac_state;
    xSemaphoreGive(s_meta_mutex);

    nvs_store_save_ac_state_deferred(&snap);
}

bool svc_ir_send_ac_state(const ac_state_t *st)
{
    if (st == NULL || s_cmd_queue == NULL) {
        return false;
    }
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    s_ac_state = *st;
    s_ac_state.proto[sizeof(s_ac_state.proto) - 1] = '\0';
    if (ir_ac_proto_find(s_ac_state.proto) < 0) {
        strlcpy(s_ac_state.proto, ir_ac_proto_name(0), sizeof(s_ac_state.proto));
    }
    ac_state_t snap = s_ac_state;
    xSemaphoreGive(s_meta_mutex);

    nvs_store_save_ac_state_deferred(&snap);

    ir_cmd_t cmd = {
        .type = IR_CMD_SEND_AC,
        .ac = snap,
    };
    return (xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE);
}

void svc_ir_cycle_ac_proto(int8_t delta)
{
    uint8_t n = ir_ac_proto_count();
    if (n == 0) {
        return;
    }
    xSemaphoreTake(s_meta_mutex, portMAX_DELAY);
    int cur = ir_ac_proto_find(s_ac_state.proto);
    if (cur < 0) {
        cur = 0;
    }
    int next = (cur + (int)delta) % (int)n;
    if (next < 0) {
        next += (int)n;
    }
    strlcpy(s_ac_state.proto, ir_ac_proto_name((uint8_t)next), sizeof(s_ac_state.proto));
    ac_state_t snap = s_ac_state;
    xSemaphoreGive(s_meta_mutex);

    nvs_store_save_ac_state_deferred(&snap);
    ESP_LOGI(TAG, "AC brand switched -> %s", snap.proto);
}
#endif /* CONFIG_REMOTE_ENABLE_IR_AC_REAL */

#endif /* CONFIG_REMOTE_ENABLE_IR_NVS_REAL */
