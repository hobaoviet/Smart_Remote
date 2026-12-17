#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

void ble_client_init(void);
void ble_client_start_scan(void);
bool ble_client_is_connected(void);
esp_err_t ble_client_send_led(uint8_t on);
