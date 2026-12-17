#include <stdbool.h>
#include <stdint.h>

#include "esp_log.h"
#include "ir_rmt_stub.h"

#define TAG "IR_STUB"

static bool s_learning = false;
static uint8_t s_learn_slot = 0;

void ir_init(void)
{
    s_learning = false;
    s_learn_slot = 0;
    ESP_LOGI(TAG, "IR RMT stub initialized (Phase 1)");
}

esp_err_t ir_send_slot(uint8_t slot)
{
    ESP_LOGI(TAG, "ir_send_slot(%u) [stub]", (unsigned)slot);
    return ESP_OK;
}

esp_err_t ir_start_learn(uint8_t slot)
{
    s_learning = true;
    s_learn_slot = slot;
    ESP_LOGI(TAG, "ir_start_learn(slot=%u) [stub] - waiting for IR...", (unsigned)slot);
    return ESP_OK;
}

void ir_cancel_learn(void)
{
    if (s_learning) {
        ESP_LOGI(TAG, "ir_cancel_learn(slot=%u) [stub]", (unsigned)s_learn_slot);
        s_learning = false;
    }
}
