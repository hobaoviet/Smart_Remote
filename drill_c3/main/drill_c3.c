#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define LED_GPIO GPIO_NUM_3   // Chân GPIO3 nối qua điện trở ra chân dài (+) của LED rời

static const char *TAG = "BLINK_C3";

void app_main(void)
{
    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);

    while (1) {
        gpio_set_level(LED_GPIO, 1);   // 1 (3.3V) = BẬT LED rời
        ESP_LOGI(TAG, "LED BAT");
        vTaskDelay(pdMS_TO_TICKS(500));

        gpio_set_level(LED_GPIO, 0);   // 0 (GND)  = TẮT LED rời
        ESP_LOGI(TAG, "LED TAT");
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}