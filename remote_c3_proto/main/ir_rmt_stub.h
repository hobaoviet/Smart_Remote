#pragma once

#include <stdint.h>
#include "esp_err.h"

void ir_init(void);
esp_err_t ir_send_slot(uint8_t slot);
esp_err_t ir_start_learn(uint8_t slot);
void ir_cancel_learn(void);
