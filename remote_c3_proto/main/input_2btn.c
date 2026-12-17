#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

#include "board_config.h"
#include "app_events.h"

#define TAG                 "INPUT_2BTN"
#define SCAN_PERIOD_MS      10
#define DEBOUNCE_COUNT      3       /* 3 * 10 ms = 30 ms */
#define LONG_PRESS_TICKS    60      /* 60 * 10 ms = 600 ms */

typedef struct {
    gpio_num_t gpio;
    ui_evt_type_t short_evt;
    ui_evt_type_t long_evt;
    int stable_level;       /* 1 = released, 0 = pressed */
    int last_raw;
    uint8_t debounce_cnt;
    uint16_t hold_ticks;
    bool long_fired;
} btn_state_t;

static void post_ui_event(ui_evt_type_t type)
{
    if (g_ui_evt_queue == NULL) {
        return;
    }
    ui_event_t evt = {
        .type = type,
        .value = 0,
    };
    if (xQueueSend(g_ui_evt_queue, &evt, 0) != pdTRUE) {
        ESP_LOGW(TAG, "UI event queue full, dropped evt=%d", (int)type);
    }
}

static void btn_update(btn_state_t *b)
{
    int raw = gpio_get_level(b->gpio);

    if (raw == b->last_raw) {
        if (b->debounce_cnt < DEBOUNCE_COUNT) {
            b->debounce_cnt++;
        }
    } else {
        b->last_raw = raw;
        b->debounce_cnt = 1;
    }

    if (b->debounce_cnt >= DEBOUNCE_COUNT && raw != b->stable_level) {
        b->stable_level = raw;
        if (b->stable_level == 0) {
            /* Pressed */
            b->hold_ticks = 0;
            b->long_fired = false;
        } else {
            /* Released */
            if (!b->long_fired) {
                post_ui_event(b->short_evt);
            }
            b->hold_ticks = 0;
            b->long_fired = false;
        }
    } else if (b->stable_level == 0) {
        /* Still held down */
        if (!b->long_fired) {
            b->hold_ticks++;
            if (b->hold_ticks >= LONG_PRESS_TICKS) {
                b->long_fired = true;
                post_ui_event(b->long_evt);
            }
        }
    }
}

static void input_task(void *arg)
{
    (void)arg;

    btn_state_t btns[2] = {
        {
            .gpio = BTN_MOVE_GPIO,
            .short_evt = UI_EVT_NEXT,
            .long_evt = UI_EVT_PREV,
            .stable_level = 1,
            .last_raw = 1,
            .debounce_cnt = DEBOUNCE_COUNT,
            .hold_ticks = 0,
            .long_fired = false,
        },
        {
            .gpio = BTN_OK_GPIO,
            .short_evt = UI_EVT_OK,
            .long_evt = UI_EVT_BACK,
            .stable_level = 1,
            .last_raw = 1,
            .debounce_cnt = DEBOUNCE_COUNT,
            .hold_ticks = 0,
            .long_fired = false,
        },
    };

    while (1) {
        btn_update(&btns[0]);
        btn_update(&btns[1]);
        vTaskDelay(pdMS_TO_TICKS(SCAN_PERIOD_MS));
    }
}

void input_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BTN_MOVE_GPIO) | (1ULL << BTN_OK_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    BaseType_t ok = xTaskCreate(input_task, "input_2btn", 2048, NULL, 5, NULL);
    configASSERT(ok == pdPASS);

    ESP_LOGI(TAG, "2-button input ready (MOVE=GPIO%d, OK=GPIO%d)",
             BTN_MOVE_GPIO, BTN_OK_GPIO);
}
