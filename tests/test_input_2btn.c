/*
 * Host Unit Test for remote_c3_proto/main/input_2btn.c
 * Directly includes the production source file with minimal ESP-IDF/FreeRTOS mocks.
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOCK_SILENT_LOGS 1
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "board_config.h"
#include "app_events.h"

/* ================= Mock State ================= */
static int s_gpio_levels[32];
static gpio_config_t s_last_gpio_cfg;
static int s_gpio_cfg_calls = 0;
static int s_task_create_calls = 0;

QueueHandle_t g_ui_evt_queue = (QueueHandle_t)0x1;

typedef struct {
    ui_evt_type_t type;
    int tick_ms;
} recorded_evt_t;

static recorded_evt_t s_events[64];
static int s_event_count = 0;
static int s_sim_time_ms = 0;

esp_err_t gpio_config(const gpio_config_t *pGPIOConfig)
{
    s_last_gpio_cfg = *pGPIOConfig;
    s_gpio_cfg_calls++;
    return ESP_OK;
}

int gpio_get_level(gpio_num_t gpio_num)
{
    assert(gpio_num >= 0 && gpio_num < 32);
    return s_gpio_levels[gpio_num];
}

esp_err_t gpio_set_level(gpio_num_t gpio_num, uint32_t level)
{
    assert(gpio_num >= 0 && gpio_num < 32);
    s_gpio_levels[gpio_num] = level ? 1 : 0;
    return ESP_OK;
}

BaseType_t xTaskCreate(TaskFunction_t pxTaskCode,
                       const char *const pcName,
                       const uint32_t usStackDepth,
                       void *const pvParameters,
                       unsigned uxPriority,
                       TaskHandle_t *const pxCreatedTask)
{
    (void)pxTaskCode;
    (void)pcName;
    (void)usStackDepth;
    (void)pvParameters;
    (void)uxPriority;
    (void)pxCreatedTask;
    s_task_create_calls++;
    return pdPASS;
}

void vTaskDelay(const TickType_t xTicksToDelay)
{
    (void)xTicksToDelay;
}

BaseType_t xQueueSend(QueueHandle_t xQueue, const void *pvItemToQueue, TickType_t xTicksToWait)
{
    (void)xQueue;
    (void)xTicksToWait;
    const ui_event_t *evt = (const ui_event_t *)pvItemToQueue;
    assert(s_event_count < 64);
    s_events[s_event_count].type = evt->type;
    s_events[s_event_count].tick_ms = s_sim_time_ms;
    s_event_count++;
    return pdTRUE;
}

/* Include the actual production module */
#include "../remote_c3_proto/main/input_2btn.c"

/* ================= Test Helpers ================= */
static int s_pass = 0;
static int s_fail = 0;

static void check(bool cond, const char *name)
{
    if (cond) {
        s_pass++;
        printf("[PASS] %s\n", name);
    } else {
        s_fail++;
        printf("[FAIL] %s\n", name);
    }
}

static void reset_sim(btn_state_t btns[2])
{
    for (int i = 0; i < 32; i++) {
        s_gpio_levels[i] = 1; /* pull-up idle = HIGH */
    }
    s_event_count = 0;
    s_sim_time_ms = 0;

    btns[0] = (btn_state_t){
        .gpio = BTN_MOVE_GPIO,
        .short_evt = UI_EVT_NEXT,
        .long_evt = UI_EVT_PREV,
        .stable_level = 1,
        .last_raw = 1,
        .debounce_cnt = DEBOUNCE_COUNT,
        .hold_ticks = 0,
        .long_fired = false,
    };
    btns[1] = (btn_state_t){
        .gpio = BTN_OK_GPIO,
        .short_evt = UI_EVT_OK,
        .long_evt = UI_EVT_BACK,
        .stable_level = 1,
        .last_raw = 1,
        .debounce_cnt = DEBOUNCE_COUNT,
        .hold_ticks = 0,
        .long_fired = false,
    };
}

static void step_ms(btn_state_t btns[2], int ms)
{
    int ticks = ms / SCAN_PERIOD_MS;
    for (int i = 0; i < ticks; i++) {
        s_sim_time_ms += SCAN_PERIOD_MS;
        btn_update(&btns[0]);
        btn_update(&btns[1]);
    }
}

int main(void)
{
    printf("============================================================\n");
    printf("  UNIT TEST: input_2btn.c (2-Button State Machine)\n");
    printf("============================================================\n");

    /* Verify input_init() GPIO config */
    input_init();
    uint64_t expected_mask = (1ULL << BTN_MOVE_GPIO) | (1ULL << BTN_OK_GPIO);
    check(s_gpio_cfg_calls == 1 &&
          s_last_gpio_cfg.pin_bit_mask == expected_mask &&
          s_last_gpio_cfg.mode == GPIO_MODE_INPUT &&
          s_last_gpio_cfg.pull_up_en == GPIO_PULLUP_ENABLE &&
          s_last_gpio_cfg.pull_down_en == GPIO_PULLDOWN_DISABLE &&
          s_task_create_calls == 1,
          "input_init configures GPIO3/GPIO1 with pull-up and creates scan task");

    btn_state_t btns[2];

    /* Scenario 1: Short glitch 10-20 ms must be ignored (debounce = 30 ms) */
    reset_sim(btns);
    s_gpio_levels[BTN_MOVE_GPIO] = 0;
    step_ms(btns, 10);
    s_gpio_levels[BTN_MOVE_GPIO] = 1;
    step_ms(btns, 50);

    s_gpio_levels[BTN_MOVE_GPIO] = 0;
    step_ms(btns, 20);
    s_gpio_levels[BTN_MOVE_GPIO] = 1;
    step_ms(btns, 50);

    s_gpio_levels[BTN_OK_GPIO] = 0;
    step_ms(btns, 20);
    s_gpio_levels[BTN_OK_GPIO] = 1;
    step_ms(btns, 50);
    check(s_event_count == 0,
          "Scenario 1: 10ms & 20ms glitches rejected by 30ms debounce");

    /* Scenario 2: BTN_MOVE stable press 100 ms then release -> exactly 1 UI_EVT_NEXT */
    reset_sim(btns);
    s_gpio_levels[BTN_MOVE_GPIO] = 0;
    step_ms(btns, 100);
    s_gpio_levels[BTN_MOVE_GPIO] = 1;
    step_ms(btns, 50);
    check(s_event_count == 1 && s_events[0].type == UI_EVT_NEXT,
          "Scenario 2: BTN_MOVE 100ms press + release -> 1x UI_EVT_NEXT");

    /* Scenario 3: BTN_MOVE hold 700ms -> 1x UI_EVT_PREV at >=600ms; hold to 1500ms no repeat; release no NEXT */
    reset_sim(btns);
    s_gpio_levels[BTN_MOVE_GPIO] = 0;
    step_ms(btns, 700);
    bool fired_at_700 = (s_event_count == 1 && s_events[0].type == UI_EVT_PREV &&
                         s_events[0].tick_ms >= 600 && s_events[0].tick_ms <= 650);
    step_ms(btns, 800); /* total 1500 ms */
    bool no_repeat_at_1500 = (s_event_count == 1);
    s_gpio_levels[BTN_MOVE_GPIO] = 1;
    step_ms(btns, 100);
    bool no_next_on_release = (s_event_count == 1);
    check(fired_at_700 && no_repeat_at_1500 && no_next_on_release,
          "Scenario 3: BTN_MOVE 700ms..1500ms hold -> 1x UI_EVT_PREV, no repeat, no NEXT on release");

    /* Scenario 4: BTN_OK short press -> UI_EVT_OK; hold 700ms -> 1x UI_EVT_BACK, release no OK */
    reset_sim(btns);
    s_gpio_levels[BTN_OK_GPIO] = 0;
    step_ms(btns, 100);
    s_gpio_levels[BTN_OK_GPIO] = 1;
    step_ms(btns, 50);
    bool ok_short = (s_event_count == 1 && s_events[0].type == UI_EVT_OK);

    s_gpio_levels[BTN_OK_GPIO] = 0;
    step_ms(btns, 700);
    s_gpio_levels[BTN_OK_GPIO] = 1;
    step_ms(btns, 100);
    bool ok_long = (s_event_count == 2 && s_events[1].type == UI_EVT_BACK);
    check(ok_short && ok_long,
          "Scenario 4: BTN_OK short -> UI_EVT_OK; 700ms hold -> 1x UI_EVT_BACK, no OK on release");

    /* Scenario 5: Interleaved / simultaneous presses do not jam state */
    reset_sim(btns);
    s_gpio_levels[BTN_MOVE_GPIO] = 0;
    step_ms(btns, 50);
    s_gpio_levels[BTN_OK_GPIO] = 0;
    step_ms(btns, 60);
    s_gpio_levels[BTN_MOVE_GPIO] = 1; /* MOVE released at 110ms -> NEXT */
    step_ms(btns, 50);
    s_gpio_levels[BTN_OK_GPIO] = 1;   /* OK released at 110ms -> OK */
    step_ms(btns, 50);
    /* Follow-up normal press on both to confirm neither is stuck */
    s_gpio_levels[BTN_MOVE_GPIO] = 0;
    step_ms(btns, 80);
    s_gpio_levels[BTN_MOVE_GPIO] = 1;
    step_ms(btns, 50);
    check(s_event_count == 3 &&
          s_events[0].type == UI_EVT_NEXT &&
          s_events[1].type == UI_EVT_OK &&
          s_events[2].type == UI_EVT_NEXT,
          "Scenario 5: Simultaneous/interleaved 2-button presses produce clean sequence without jamming");

    printf("------------------------------------------------------------\n");
    printf("INPUT_2BTN SUMMARY: PASS=%d, FAIL=%d\n", s_pass, s_fail);
    printf("------------------------------------------------------------\n");
    return (s_fail == 0) ? 0 : 1;
}
