#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#include "board_config.h"
#include "app_types.h"
#include "app_events.h"
#include "input/keypad_matrix.h"

#define TAG                 "KEYPAD"
#define SCAN_PERIOD_MS      10  /* >= 1 FreeRTOS tick at CONFIG_FREERTOS_HZ=100 */
#define DEBOUNCE_SAMPLES    ((DEBOUNCE_MS + SCAN_PERIOD_MS - 1) / SCAN_PERIOD_MS)
#define LONG_PRESS_SAMPLES  (LONG_PRESS_MS / SCAN_PERIOD_MS)

static volatile bool s_ok_long_press = false;

void keypad_set_ok_long_press(bool enable)
{
    s_ok_long_press = enable;
}

static const gpio_num_t k_row_gpios[MATRIX_ROW_COUNT] = {
    MATRIX_ROW_1_GPIO,
    MATRIX_ROW_2_GPIO,
    MATRIX_ROW_3_GPIO,
};

static const gpio_num_t k_col_gpios[MATRIX_COL_COUNT] = {
    MATRIX_COL_1_GPIO,
    MATRIX_COL_2_GPIO,
    MATRIX_COL_3_GPIO,
};

static const key_id_t k_keymap[MATRIX_ROW_COUNT][MATRIX_COL_COUNT] = {
    { KEY_PWR,  KEY_UP,   KEY_BACK   },
    { KEY_LEFT, KEY_OK,   KEY_RIGHT  },
    { KEY_MODE, KEY_DOWN, KEY_REPEAT },
};

/*
 * Scans 3x3 diode-less matrix safely:
 * - Only ONE row is driven LOW as output at a time; others are Hi-Z input
 *   to prevent VDD/GND shorts if multiple keys are accidentally held.
 * - Accepts strictly 1 pressed key (pressed_count == 1) to eliminate ghosting.
 */
static key_id_t matrix_scan_single_key(void)
{
    key_id_t found = KEY_NONE;
    int pressed_count = 0;

    for (int r = 0; r < MATRIX_ROW_COUNT; r++) {
        gpio_set_direction(k_row_gpios[r], GPIO_MODE_OUTPUT);
        gpio_set_level(k_row_gpios[r], 0);
        esp_rom_delay_us(10);

        for (int c = 0; c < MATRIX_COL_COUNT; c++) {
            if (gpio_get_level(k_col_gpios[c]) == 0) {
                pressed_count++;
                found = k_keymap[r][c];
            }
        }

        /* Release row back to Hi-Z input before scanning next row */
        gpio_set_direction(k_row_gpios[r], GPIO_MODE_INPUT);
    }

    if (pressed_count != 1) {
        return KEY_NONE;
    }
    return found;
}

static void post_key(key_id_t key, key_gesture_t gesture)
{
    app_event_t evt = {
        .type = EVT_KEY,
        .data.key = {
            .key = key,
            .gesture = gesture,
        },
    };
    if (!app_post_event(&evt)) {
        ESP_LOGW(TAG, "Event queue full, dropped key=%d gest=%d", (int)key, (int)gesture);
    }
}

static void task_input(void *arg)
{
    (void)arg;

    key_id_t stable_key = KEY_NONE;
    key_id_t last_raw = KEY_NONE;
    uint16_t deb_cnt = DEBOUNCE_SAMPLES;
    uint16_t hold_cnt = 0;
    bool press_fired = false;
    bool long_fired = false;

    while (1) {
        key_id_t raw = matrix_scan_single_key();

        if (raw == last_raw) {
            if (deb_cnt < DEBOUNCE_SAMPLES) {
                deb_cnt++;
            }
        } else {
            last_raw = raw;
            deb_cnt = 1;
        }

        if (deb_cnt >= DEBOUNCE_SAMPLES && raw != stable_key) {
            key_id_t prev = stable_key;
            stable_key = raw;

            if (prev != KEY_NONE && stable_key == KEY_NONE) {
                /* Key released: emit GEST_SHORT only if deferred for long-press detection */
                if (!press_fired && !long_fired) {
                    post_key(prev, GEST_SHORT);
                }
                hold_cnt = 0;
                press_fired = false;
                long_fired = false;
            } else if (stable_key != KEY_NONE) {
                /* New key pressed: fire immediately on press unless long-press is active */
                hold_cnt = 0;
                long_fired = false;
                if (stable_key == KEY_OK && s_ok_long_press) {
                    press_fired = false;
                } else {
                    press_fired = true;
                    post_key(stable_key, GEST_SHORT);
                }
            }
        } else if (stable_key != KEY_NONE && !press_fired && !long_fired) {
            hold_cnt++;
            if (hold_cnt >= LONG_PRESS_SAMPLES) {
                long_fired = true;
                post_key(stable_key, GEST_LONG);
            }
        }

        const TickType_t delay_ticks =
            (pdMS_TO_TICKS(SCAN_PERIOD_MS) > 0) ? pdMS_TO_TICKS(SCAN_PERIOD_MS) : 1;
        vTaskDelay(delay_ticks);
    }
}

void keypad_matrix_init(void)
{
    /* Rows start as Hi-Z input (active-low one at a time during scan) */
    uint64_t row_mask = 0;
    for (int r = 0; r < MATRIX_ROW_COUNT; r++) {
        row_mask |= (1ULL << k_row_gpios[r]);
    }
    gpio_config_t row_cfg = {
        .pin_bit_mask = row_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&row_cfg));

    /* Columns are inputs (external 100k pull-up on PCB; internal pull-up also safe) */
    uint64_t col_mask = 0;
    for (int c = 0; c < MATRIX_COL_COUNT; c++) {
        col_mask |= (1ULL << k_col_gpios[c]);
    }
    gpio_config_t col_cfg = {
        .pin_bit_mask = col_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&col_cfg));

    BaseType_t ok = xTaskCreate(task_input, "task_input",
                                TASK_INPUT_STACK_BYTES, NULL, TASK_INPUT_PRIO, NULL);
    configASSERT(ok == pdPASS);

    ESP_LOGI(TAG, "3x3 matrix keypad ready (ROW=%d/%d/%d, COL=%d/%d/%d)",
             MATRIX_ROW_1_GPIO, MATRIX_ROW_2_GPIO, MATRIX_ROW_3_GPIO,
             MATRIX_COL_1_GPIO, MATRIX_COL_2_GPIO, MATRIX_COL_3_GPIO);
}
