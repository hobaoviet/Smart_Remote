#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"

#define TAG                 "IR_C3"

/* Pinout (ESP32-C3 SuperMini) */
#define IR_TX_GPIO          GPIO_NUM_6
#define IR_RX_GPIO          GPIO_NUM_7
#define BTN_LEARN_GPIO      GPIO_NUM_3
#define BTN_SEND_GPIO       GPIO_NUM_1
#define BUZZER_GPIO         GPIO_NUM_10

/* RMT configuration */
#define IR_RESOLUTION_HZ    1000000     /* 1 tick = 1 us */
#define IR_CARRIER_HZ       38000
#define IR_DUTY_CYCLE       0.33f
#define MAX_IR_SYMS         256
#define RX_MIN_NS           1250
#define RX_MAX_NS           25000000    /* 25 ms */

/* Slots & NVS */
#define NUM_SLOTS           2
#define NVS_NAMESPACE       "ir_test_slots"
static const char *const k_slot_keys[NUM_SLOTS] = { "slot1", "slot2" };

/* Button timing */
#define BTN_SCAN_MS         10
#define BTN_DEBOUNCE_COUNT  3           /* 30 ms */
#define BTN_LONG_PRESS_MS   600
#define LEARN_TIMEOUT_MS    10000       /* 10 s */

typedef struct {
    uint16_t count;
    rmt_symbol_word_t syms[MAX_IR_SYMS];
} ir_slot_data_t;

static ir_slot_data_t s_slots[NUM_SLOTS];
static uint8_t s_active_slot = 0;       /* 0 = SLOT 1, 1 = SLOT 2 */

static volatile bool s_learn_mode = false;
static TickType_t s_learn_deadline = 0;

static rmt_channel_handle_t s_tx_chan = NULL;
static rmt_channel_handle_t s_rx_chan = NULL;
static rmt_encoder_handle_t s_copy_encoder = NULL;
static QueueHandle_t s_rx_queue = NULL;
static SemaphoreHandle_t s_rx_mutex = NULL;
static SemaphoreHandle_t s_state_mutex = NULL;
static bool s_rx_enabled = false;

static rmt_symbol_word_t s_rx_buf[MAX_IR_SYMS];
static const rmt_receive_config_t s_rx_cfg = {
    .signal_range_min_ns = RX_MIN_NS,
    .signal_range_max_ns = RX_MAX_NS,
};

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

static void buzzer_beep(int count, int on_ms, int off_ms)
{
    for (int i = 0; i < count; i++) {
        gpio_set_level(BUZZER_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        gpio_set_level(BUZZER_GPIO, 0);
        if (i + 1 < count) {
            vTaskDelay(pdMS_TO_TICKS(off_ms));
        }
    }
}

static void init_gpio(void)
{
    /* Force IR_TX LOW immediately */
    gpio_config_t tx_idle_cfg = {
        .pin_bit_mask = (1ULL << IR_TX_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&tx_idle_cfg));
    ESP_ERROR_CHECK(gpio_set_level(IR_TX_GPIO, 0));

    /* Buzzer output active-high, default LOW */
    gpio_config_t bz_cfg = {
        .pin_bit_mask = (1ULL << BUZZER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&bz_cfg));
    ESP_ERROR_CHECK(gpio_set_level(BUZZER_GPIO, 0));

    /* Buttons input with internal pull-up */
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BTN_LEARN_GPIO) | (1ULL << BTN_SEND_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));
}

static void init_rmt(void)
{
    s_rx_queue = xQueueCreate(4, sizeof(rmt_rx_done_event_data_t));
    configASSERT(s_rx_queue != NULL);
    s_rx_mutex = xSemaphoreCreateMutex();
    configASSERT(s_rx_mutex != NULL);
    s_state_mutex = xSemaphoreCreateMutex();
    configASSERT(s_state_mutex != NULL);

    /* TX Channel */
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

    /* RX Channel */
    rmt_rx_channel_config_t rx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = IR_RX_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = IR_RESOLUTION_HZ,
        .flags.invert_in = false,
    };
    ESP_ERROR_CHECK(rmt_new_rx_channel(&rx_cfg, &s_rx_chan));

    rmt_rx_event_callbacks_t cbs = {
        .on_recv_done = on_rmt_rx_done,
    };
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(s_rx_chan, &cbs, s_rx_queue));
    ESP_ERROR_CHECK(rmt_enable(s_rx_chan));
    s_rx_enabled = true;
    ESP_ERROR_CHECK(rmt_receive(s_rx_chan, s_rx_buf, sizeof(s_rx_buf), &s_rx_cfg));
}

static void nvs_load_slots(void)
{
    memset(s_slots, 0, sizeof(s_slots));

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No saved IR slots yet in NVS (%s)", esp_err_to_name(err));
        return;
    }

    const size_t header_sz = offsetof(ir_slot_data_t, syms);
    for (int idx = 0; idx < NUM_SLOTS; idx++) {
        size_t blob_sz = 0;
        err = nvs_get_blob(h, k_slot_keys[idx], NULL, &blob_sz);
        if (err != ESP_OK || blob_sz < header_sz || blob_sz > sizeof(ir_slot_data_t)) {
            ESP_LOGI(TAG, "SLOT %d: empty", idx + 1);
            continue;
        }

        ir_slot_data_t tmp;
        memset(&tmp, 0, sizeof(tmp));
        err = nvs_get_blob(h, k_slot_keys[idx], &tmp, &blob_sz);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "SLOT %d read error: %s", idx + 1, esp_err_to_name(err));
            continue;
        }

        if (tmp.count > MAX_IR_SYMS) {
            ESP_LOGW(TAG, "SLOT %d invalid count=%u (> %d), ignoring",
                     idx + 1, (unsigned)tmp.count, MAX_IR_SYMS);
            continue;
        }

        size_t expected_sz = header_sz + (size_t)tmp.count * sizeof(rmt_symbol_word_t);
        if (blob_sz != expected_sz) {
            ESP_LOGW(TAG, "SLOT %d size mismatch (got=%u, expected=%u), ignoring",
                     idx + 1, (unsigned)blob_sz, (unsigned)expected_sz);
            continue;
        }

        s_slots[idx] = tmp;
        ESP_LOGI(TAG, "SLOT %d loaded: %u symbols", idx + 1, (unsigned)s_slots[idx].count);
    }

    nvs_close(h);
}

static esp_err_t nvs_save_slot(uint8_t idx)
{
    if (idx >= NUM_SLOTS || s_slots[idx].count > MAX_IR_SYMS) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open RW failed: %s", esp_err_to_name(err));
        return err;
    }

    size_t blob_sz = offsetof(ir_slot_data_t, syms) +
                     (size_t)s_slots[idx].count * sizeof(rmt_symbol_word_t);
    err = nvs_set_blob(h, k_slot_keys[idx], &s_slots[idx], blob_sz);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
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

static esp_err_t ir_send_slot(uint8_t idx)
{
    if (idx >= NUM_SLOTS) {
        return ESP_ERR_INVALID_ARG;
    }

    static rmt_symbol_word_t tx_buf[MAX_IR_SYMS];
    uint16_t count = 0;

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    count = s_slots[idx].count;
    if (count >= 4 && count <= MAX_IR_SYMS) {
        memcpy(tx_buf, s_slots[idx].syms, (size_t)count * sizeof(rmt_symbol_word_t));
    }
    xSemaphoreGive(s_state_mutex);

    if (count < 4 || count > MAX_IR_SYMS) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Enforce final symbol ends LOW */
    tx_buf[count - 1].level1 = 0;
    tx_buf[count - 1].duration1 = 0;

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };

    xSemaphoreTake(s_rx_mutex, portMAX_DELAY);

    /* Pause RX and flush queue to avoid self-echo */
    if (s_rx_enabled) {
        ESP_ERROR_CHECK(rmt_disable(s_rx_chan));
        s_rx_enabled = false;
    }
    xQueueReset(s_rx_queue);

    esp_err_t err = rmt_transmit(s_tx_chan, s_copy_encoder, tx_buf,
                                 (size_t)count * sizeof(rmt_symbol_word_t), &tx_cfg);
    if (err == ESP_OK) {
        err = rmt_tx_wait_all_done(s_tx_chan, pdMS_TO_TICKS(1000));
    }

    /* Guard delay before re-enabling RX */
    vTaskDelay(pdMS_TO_TICKS(15));

    xQueueReset(s_rx_queue);
    ESP_ERROR_CHECK(rmt_enable(s_rx_chan));
    s_rx_enabled = true;
    ESP_ERROR_CHECK(rmt_receive(s_rx_chan, s_rx_buf, sizeof(s_rx_buf), &s_rx_cfg));

    xSemaphoreGive(s_rx_mutex);
    return err;
}

static void ir_rx_task(void *arg)
{
    (void)arg;
    rmt_rx_done_event_data_t evt;
    static rmt_symbol_word_t raw_syms[MAX_IR_SYMS];

    while (1) {
        if (xQueueReceive(s_rx_queue, &evt, pdMS_TO_TICKS(100)) != pdTRUE) {
            if (s_learn_mode) {
                TickType_t now = xTaskGetTickCount();
                if ((int32_t)(now - s_learn_deadline) >= 0) {
                    s_learn_mode = false;
                    ESP_LOGW(TAG, "Learn timeout (10s) for SLOT %u", (unsigned)(s_active_slot + 1));
                    buzzer_beep(3, 60, 60);
                }
            }
            continue;
        }

        size_t count = evt.num_symbols;
        if (count > MAX_IR_SYMS) {
            count = MAX_IR_SYMS;
        }
        memcpy(raw_syms, evt.received_symbols, count * sizeof(rmt_symbol_word_t));

        /* Re-arm RX safely under mutex */
        xSemaphoreTake(s_rx_mutex, portMAX_DELAY);
        if (s_rx_enabled) {
            esp_err_t rrc = rmt_receive(s_rx_chan, s_rx_buf, sizeof(s_rx_buf), &s_rx_cfg);
            if (rrc != ESP_OK) {
                ESP_LOGW(TAG, "rmt_receive re-arm failed: %s", esp_err_to_name(rrc));
            }
        }
        xSemaphoreGive(s_rx_mutex);

        if (!s_learn_mode) {
            continue;
        }

        if (count < 10) {
            ESP_LOGW(TAG, "Ignored short noise frame (%u symbols) while learning", (unsigned)count);
            continue;
        }

        s_learn_mode = false;
        uint8_t slot = s_active_slot;

        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_slots[slot].count = (uint16_t)count;
        for (size_t i = 0; i < count; i++) {
            /* Invert VS1838B active-low RX levels to active-high TX levels for S8050 */
            s_slots[slot].syms[i].level0 = (raw_syms[i].level0 == 0) ? 1 : 0;
            s_slots[slot].syms[i].duration0 = raw_syms[i].duration0;
            s_slots[slot].syms[i].level1 = (raw_syms[i].level1 == 0) ? 1 : 0;
            s_slots[slot].syms[i].duration1 = raw_syms[i].duration1;
        }
        /* Always terminate last symbol with level1=0, duration1=0 */
        s_slots[slot].syms[count - 1].level1 = 0;
        s_slots[slot].syms[count - 1].duration1 = 0;
        esp_err_t save_err = nvs_save_slot(slot);
        xSemaphoreGive(s_state_mutex);

        if (save_err == ESP_OK) {
            ESP_LOGI(TAG, "Learned & saved SLOT %u (%u symbols, inverted RX->TX)",
                     (unsigned)(slot + 1), (unsigned)count);
            log_first_symbols(s_slots[slot].syms, count);
            buzzer_beep(2, 90, 70);
        } else {
            ESP_LOGE(TAG, "Failed to save SLOT %u to NVS: %s",
                     (unsigned)(slot + 1), esp_err_to_name(save_err));
            buzzer_beep(3, 60, 60);
        }
    }
}

static void button_task(void *arg)
{
    (void)arg;

    int learn_stable = 1, learn_last = 1;
    uint8_t learn_deb = BTN_DEBOUNCE_COUNT;
    uint32_t learn_hold_ms = 0;
    bool learn_long_fired = false;

    int send_stable = 1, send_last = 1;
    uint8_t send_deb = BTN_DEBOUNCE_COUNT;

    while (1) {
        /* Button 1 (BTN_LEARN, GPIO3): short=toggle slot / cancel learn, long>=600ms=enter learn */
        int raw_learn = gpio_get_level(BTN_LEARN_GPIO);
        if (raw_learn == learn_last) {
            if (learn_deb < BTN_DEBOUNCE_COUNT) {
                learn_deb++;
            }
        } else {
            learn_last = raw_learn;
            learn_deb = 1;
        }

        if (learn_deb >= BTN_DEBOUNCE_COUNT && raw_learn != learn_stable) {
            learn_stable = raw_learn;
            if (learn_stable == 0) {
                learn_hold_ms = 0;
                learn_long_fired = false;
            } else {
                if (!learn_long_fired) {
                    if (s_learn_mode) {
                        s_learn_mode = false;
                        ESP_LOGI(TAG, "Learn mode cancelled");
                    }
                    s_active_slot = (uint8_t)((s_active_slot + 1) % NUM_SLOTS);
                    ESP_LOGI(TAG, "Selected SLOT %u (%u symbols)",
                             (unsigned)(s_active_slot + 1),
                             (unsigned)s_slots[s_active_slot].count);
                    buzzer_beep(s_active_slot + 1, 60, 60);
                }
                learn_hold_ms = 0;
                learn_long_fired = false;
            }
        } else if (learn_stable == 0 && !learn_long_fired) {
            learn_hold_ms += BTN_SCAN_MS;
            if (learn_hold_ms >= BTN_LONG_PRESS_MS) {
                learn_long_fired = true;
                s_learn_deadline = xTaskGetTickCount() + pdMS_TO_TICKS(LEARN_TIMEOUT_MS);
                s_learn_mode = true;
                ESP_LOGI(TAG, "LEARN MODE started for SLOT %u (10s timeout) - press button on S3!",
                         (unsigned)(s_active_slot + 1));
                buzzer_beep(1, 220, 0);
            }
        }

        /* Button 2 (BTN_SEND, GPIO1): replay active slot */
        int raw_send = gpio_get_level(BTN_SEND_GPIO);
        if (raw_send == send_last) {
            if (send_deb < BTN_DEBOUNCE_COUNT) {
                send_deb++;
            }
        } else {
            send_last = raw_send;
            send_deb = 1;
        }

        if (send_deb >= BTN_DEBOUNCE_COUNT && raw_send != send_stable) {
            send_stable = raw_send;
            if (send_stable == 0) {
                esp_err_t err = ir_send_slot(s_active_slot);
                if (err == ESP_ERR_INVALID_STATE) {
                    ESP_LOGW(TAG, "SLOT %u is empty! Hold BTN_LEARN (GPIO%d) to learn first.",
                             (unsigned)(s_active_slot + 1), BTN_LEARN_GPIO);
                    buzzer_beep(3, 60, 60);
                } else if (err == ESP_OK) {
                    ESP_LOGI(TAG, "Replayed SLOT %u (%u symbols) via GPIO%d",
                             (unsigned)(s_active_slot + 1),
                             (unsigned)s_slots[s_active_slot].count,
                             IR_TX_GPIO);
                    buzzer_beep(1, 45, 0);
                } else {
                    ESP_LOGE(TAG, "TX failed for SLOT %u: %s",
                             (unsigned)(s_active_slot + 1), esp_err_to_name(err));
                    buzzer_beep(3, 60, 60);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(BTN_SCAN_MS));
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    init_gpio();
    init_rmt();
    nvs_load_slots();

    s_active_slot = 0; /* Default SLOT 1 */

    BaseType_t ok;
    ok = xTaskCreate(ir_rx_task, "ir_rx_c3", 4096, NULL, 6, NULL);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(button_task, "btn_c3", 3072, NULL, 5, NULL);
    configASSERT(ok == pdPASS);

    buzzer_beep(1, 60, 0);

    ESP_LOGI(TAG, "ir_test_c3 ready (TX=GPIO%d, RX=GPIO%d, BTN_LEARN=GPIO%d, BTN_SEND=GPIO%d, BZ=GPIO%d)",
             IR_TX_GPIO, IR_RX_GPIO, BTN_LEARN_GPIO, BTN_SEND_GPIO, BUZZER_GPIO);
    ESP_LOGI(TAG, "Guide: BTN_LEARN short=switch SLOT 1/2 (1/2 beeps) | hold>=600ms=learn 10s (long beep)");
    ESP_LOGI(TAG, "       BTN_SEND short=replay active slot (1 beep=OK, 3 beeps=empty). Active: SLOT 1");
}
