#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "board_config.h"
#include "app_types.h"
#include "app_events.h"
#include "app_services.h"
#include "input/keypad_matrix.h"
#include "ui/display_sh1106.h"
#include "ui/ui_manager.h"

#define TAG "MAIN"

QueueHandle_t g_app_evt_queue = NULL;

/*
 * task_ui is the EXCLUSIVE owner of display_sh1106 and ui_manager.
 * No other task may touch OLED / I2C / LVGL canvas.
 */
static void task_ui(void *arg)
{
    (void)arg;

    display_sh1106_init();
    ui_manager_init();
    ui_log_resources();

    app_event_t evt;
    uint32_t tick_cnt = 0;

    while (1) {
        if (xQueueReceive(g_app_evt_queue, &evt, portMAX_DELAY) == pdTRUE) {
            ui_manager_handle_event(&evt);
            if (evt.type == EVT_TICK_1S) {
                tick_cnt++;
                if ((tick_cnt % 60U) == 0U) {
                    ui_log_resources();
                }
            }
        }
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

    g_app_evt_queue = xQueueCreate(APP_EVT_QUEUE_LEN, sizeof(app_event_t));
    configASSERT(g_app_evt_queue != NULL);

    svc_init();

    BaseType_t ok = xTaskCreate(task_ui, "task_ui",
                                TASK_UI_STACK_BYTES, NULL, TASK_UI_PRIO, NULL);
    configASSERT(ok == pdPASS);

    keypad_matrix_init();

    ESP_LOGI(TAG, "SmartRemote-V2 started (OLED SDA=GPIO%d SCL=GPIO%d, IR TX=GPIO%d RX=GPIO%d)",
             OLED_I2C_SDA, OLED_I2C_SCL, IR_TX_GPIO, IR_RX_GPIO);
}
