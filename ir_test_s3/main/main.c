#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"

#define TAG                 "IR_S3"

/* Pinout (ESP32-S3-DevKitC-1) */
#define IR_TX_GPIO          GPIO_NUM_6
#define IR_RX_GPIO          GPIO_NUM_7
#define LED1_GPIO           GPIO_NUM_4
#define LED2_GPIO           GPIO_NUM_5
#define BTN_SIM1_GPIO       GPIO_NUM_1
#define BTN_SIM2_GPIO       GPIO_NUM_2

/* RMT configuration */
#define IR_RESOLUTION_HZ    1000000     /* 1 tick = 1 us */
#define IR_CARRIER_HZ       38000
#define IR_DUTY_CYCLE       0.33f
#define MAX_IR_SYMS         128
#define RX_MIN_NS           1250
#define RX_MAX_NS           25000000    /* 25 ms */

/* NEC protocol constants */
#define NEC_ADDR            0x00FF
#define NEC_CMD_LED1        0x01
#define NEC_CMD_LED2        0x02

#define NEC_HDR_MARK_US     9000
#define NEC_HDR_SPACE_US    4500
#define NEC_BIT_MARK_US     560
#define NEC_BIT0_SPACE_US   560
#define NEC_BIT1_SPACE_US   1690

#define BTN_SCAN_MS         10
#define BTN_DEBOUNCE_COUNT  3           /* 30 ms */

static rmt_channel_handle_t s_tx_chan = NULL;
static rmt_channel_handle_t s_rx_chan = NULL;
static rmt_encoder_handle_t s_copy_encoder = NULL;
static QueueHandle_t s_rx_queue = NULL;
static SemaphoreHandle_t s_rx_mutex = NULL;
static bool s_rx_enabled = false;

static rmt_symbol_word_t s_rx_buf[MAX_IR_SYMS];
static const rmt_receive_config_t s_rx_cfg = {
    .signal_range_min_ns = RX_MIN_NS,
    .signal_range_max_ns = RX_MAX_NS,
};

static bool s_led1_state = false;
static bool s_led2_state = false;

typedef struct {
    gpio_num_t gpio;
    int stable_level;
    int last_raw;
    uint8_t debounce_cnt;
    uint16_t cmd;
    const char *label;
} btn_sim_t;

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

    /* LED1 & LED2 output active-high, default LOW */
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << LED1_GPIO) | (1ULL << LED2_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    ESP_ERROR_CHECK(gpio_set_level(LED1_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(LED2_GPIO, 0));

    /* Buttons input with internal pull-up */
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BTN_SIM1_GPIO) | (1ULL << BTN_SIM2_GPIO),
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

static size_t build_nec_frame(rmt_symbol_word_t *out, uint16_t addr, uint8_t cmd)
{
    size_t idx = 0;
    uint8_t inv_cmd = (uint8_t)(~cmd);
    uint32_t data = ((uint32_t)addr) | ((uint32_t)cmd << 16) | ((uint32_t)inv_cmd << 24);

    /* Leading AGC pulse */
    out[idx++] = (rmt_symbol_word_t){
        .level0 = 1,
        .duration0 = NEC_HDR_MARK_US,
        .level1 = 0,
        .duration1 = NEC_HDR_SPACE_US,
    };

    /* 32 bits LSB first */
    for (int i = 0; i < 32; i++) {
        uint32_t bit = (data >> i) & 0x01U;
        out[idx++] = (rmt_symbol_word_t){
            .level0 = 1,
            .duration0 = NEC_BIT_MARK_US,
            .level1 = 0,
            .duration1 = bit ? NEC_BIT1_SPACE_US : NEC_BIT0_SPACE_US,
        };
    }

    /* Stop pulse ending LOW */
    out[idx++] = (rmt_symbol_word_t){
        .level0 = 1,
        .duration0 = NEC_BIT_MARK_US,
        .level1 = 0,
        .duration1 = 0,
    };

    return idx;
}

static esp_err_t ir_send_nec(uint16_t addr, uint8_t cmd)
{
    rmt_symbol_word_t syms[40];
    size_t count = build_nec_frame(syms, addr, cmd);

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };

    xSemaphoreTake(s_rx_mutex, portMAX_DELAY);

    /* Pause RX and drop queued events to prevent self-echo */
    if (s_rx_enabled) {
        ESP_ERROR_CHECK(rmt_disable(s_rx_chan));
        s_rx_enabled = false;
    }
    xQueueReset(s_rx_queue);

    esp_err_t err = rmt_transmit(s_tx_chan, s_copy_encoder, syms,
                                 count * sizeof(rmt_symbol_word_t), &tx_cfg);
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

static bool in_range(uint32_t val, uint32_t min_v, uint32_t max_v)
{
    return (val >= min_v) && (val <= max_v);
}

static bool decode_nec_active_low(const rmt_symbol_word_t *syms, size_t num_syms,
                                  uint16_t *out_addr, uint8_t *out_cmd)
{
    if (num_syms < 34) {
        return false;
    }

    /* VS1838B active-low: level0=0 (mark), level1=1 (space) */
    if (syms[0].level0 != 0 || !in_range(syms[0].duration0, 7000, 11000)) {
        return false;
    }
    if (syms[0].level1 != 1 || !in_range(syms[0].duration1, 3000, 6000)) {
        return false;
    }

    uint32_t raw = 0;
    for (int i = 0; i < 32; i++) {
        const rmt_symbol_word_t *s = &syms[1 + i];
        if (s->level0 != 0 || !in_range(s->duration0, 300, 900)) {
            return false;
        }
        if (s->level1 != 1) {
            return false;
        }
        if (in_range(s->duration1, 1200, 2300)) {
            raw |= (1UL << i);
        } else if (!in_range(s->duration1, 250, 900)) {
            return false;
        }
    }

    uint16_t addr = (uint16_t)(raw & 0xFFFFU);
    uint8_t cmd = (uint8_t)((raw >> 16) & 0xFFU);
    uint8_t inv_cmd = (uint8_t)((raw >> 24) & 0xFFU);

    if ((uint8_t)(cmd ^ inv_cmd) != 0xFFU) {
        return false;
    }

    *out_addr = addr;
    *out_cmd = cmd;
    return true;
}

static void log_first_symbols(const rmt_symbol_word_t *syms, size_t num_syms)
{
    size_t show = (num_syms < 5) ? num_syms : 5;
    for (size_t i = 0; i < show; i++) {
        ESP_LOGW(TAG, "  sym[%u]: (L0=%u,%uus | L1=%u,%uus)",
                 (unsigned)i,
                 (unsigned)syms[i].level0, (unsigned)syms[i].duration0,
                 (unsigned)syms[i].level1, (unsigned)syms[i].duration1);
    }
}

static void ir_rx_task(void *arg)
{
    (void)arg;
    rmt_rx_done_event_data_t evt;
    static rmt_symbol_word_t local_syms[MAX_IR_SYMS];

    while (1) {
        if (xQueueReceive(s_rx_queue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        size_t count = evt.num_symbols;
        if (count > MAX_IR_SYMS) {
            count = MAX_IR_SYMS;
        }
        memcpy(local_syms, evt.received_symbols, count * sizeof(rmt_symbol_word_t));

        /* Re-arm RX safely under mutex */
        xSemaphoreTake(s_rx_mutex, portMAX_DELAY);
        if (s_rx_enabled) {
            esp_err_t rrc = rmt_receive(s_rx_chan, s_rx_buf, sizeof(s_rx_buf), &s_rx_cfg);
            if (rrc != ESP_OK) {
                ESP_LOGW(TAG, "rmt_receive re-arm failed: %s", esp_err_to_name(rrc));
            }
        }
        xSemaphoreGive(s_rx_mutex);

        if (count < 4) {
            continue;
        }

        uint16_t addr = 0;
        uint8_t cmd = 0;
        if (decode_nec_active_low(local_syms, count, &addr, &cmd)) {
            if (addr == NEC_ADDR && cmd == NEC_CMD_LED1) {
                s_led1_state = !s_led1_state;
                gpio_set_level(LED1_GPIO, s_led1_state ? 1 : 0);
                ESP_LOGI(TAG, "RX NEC addr=0x%04X cmd=0x%02X -> LED1 (GPIO%d) = %s",
                         addr, cmd, LED1_GPIO, s_led1_state ? "ON" : "OFF");
            } else if (addr == NEC_ADDR && cmd == NEC_CMD_LED2) {
                s_led2_state = !s_led2_state;
                gpio_set_level(LED2_GPIO, s_led2_state ? 1 : 0);
                ESP_LOGI(TAG, "RX NEC addr=0x%04X cmd=0x%02X -> LED2 (GPIO%d) = %s",
                         addr, cmd, LED2_GPIO, s_led2_state ? "ON" : "OFF");
            } else {
                ESP_LOGW(TAG, "RX NEC unknown addr=0x%04X cmd=0x%02X (num_symbols=%u)",
                         addr, cmd, (unsigned)count);
                log_first_symbols(local_syms, count);
            }
        } else {
            ESP_LOGW(TAG, "RX non-NEC/invalid frame (num_symbols=%u)", (unsigned)count);
            log_first_symbols(local_syms, count);
        }
    }
}

static void button_task(void *arg)
{
    (void)arg;
    btn_sim_t btns[2] = {
        {
            .gpio = BTN_SIM1_GPIO,
            .stable_level = 1,
            .last_raw = 1,
            .debounce_cnt = BTN_DEBOUNCE_COUNT,
            .cmd = NEC_CMD_LED1,
            .label = "LED1",
        },
        {
            .gpio = BTN_SIM2_GPIO,
            .stable_level = 1,
            .last_raw = 1,
            .debounce_cnt = BTN_DEBOUNCE_COUNT,
            .cmd = NEC_CMD_LED2,
            .label = "LED2",
        },
    };

    while (1) {
        for (int i = 0; i < 2; i++) {
            int raw = gpio_get_level(btns[i].gpio);
            if (raw == btns[i].last_raw) {
                if (btns[i].debounce_cnt < BTN_DEBOUNCE_COUNT) {
                    btns[i].debounce_cnt++;
                }
            } else {
                btns[i].last_raw = raw;
                btns[i].debounce_cnt = 1;
            }

            if (btns[i].debounce_cnt >= BTN_DEBOUNCE_COUNT && raw != btns[i].stable_level) {
                btns[i].stable_level = raw;
                if (raw == 0) {
                    esp_err_t err = ir_send_nec(NEC_ADDR, btns[i].cmd);
                    if (err == ESP_OK) {
                        ESP_LOGI(TAG, "TX sample NEC for %s: addr=0x%04X cmd=0x%02X",
                                 btns[i].label, NEC_ADDR, btns[i].cmd);
                    } else {
                        ESP_LOGE(TAG, "TX failed for %s: %s",
                                 btns[i].label, esp_err_to_name(err));
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(BTN_SCAN_MS));
    }
}

void app_main(void)
{
    init_gpio();
    init_rmt();

    BaseType_t ok;
    ok = xTaskCreate(ir_rx_task, "ir_rx_s3", 3072, NULL, 6, NULL);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(button_task, "btn_s3", 3072, NULL, 5, NULL);
    configASSERT(ok == pdPASS);

    ESP_LOGI(TAG, "ir_test_s3 ready (TX=GPIO%d, RX=GPIO%d, LED1=GPIO%d, LED2=GPIO%d)",
             IR_TX_GPIO, IR_RX_GPIO, LED1_GPIO, LED2_GPIO);
    ESP_LOGI(TAG, "BTN_SIM1(GPIO%d): send NEC 0x%04X/0x%02X | BTN_SIM2(GPIO%d): send NEC 0x%04X/0x%02X",
             BTN_SIM1_GPIO, NEC_ADDR, NEC_CMD_LED1,
             BTN_SIM2_GPIO, NEC_ADDR, NEC_CMD_LED2);
}
