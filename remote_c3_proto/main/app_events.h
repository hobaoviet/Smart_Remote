#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "app_types.h"

typedef enum {
    EVT_KEY = 0,
    EVT_IR_CAP_DONE,
    EVT_IR_CAP_TIMEOUT,
    EVT_IR_TX_DONE,
    EVT_BLE_STATE,
    EVT_BLE_SCAN_DONE,
    EVT_AIR_TELEMETRY,
    EVT_AIR_OTA_UPDATE,
    EVT_BAT_UPDATE,
    EVT_SCREEN_TIMEOUT,
    EVT_TICK_1S,
} app_evt_type_t;

typedef struct {
    app_evt_type_t type;
    union {
        struct {
            key_id_t key;
            key_gesture_t gesture;
        } key;
        struct {
            uint8_t dev_idx;
            uint8_t slot_idx;
            uint16_t num_symbols;
        } ir_cap;
        struct {
            bool ok;
        } ir_tx;
        struct {
            bool connected;
            int8_t rssi_pct;
            int8_t dev_idx;
        } ble;
        struct {
            uint8_t count;
        } ble_scan;
        struct {
            uint8_t status;
            uint8_t progress;
            uint8_t err_code;
        } ota;
        struct {
            int8_t pct;     /* -1 = no battery attached */
        } bat;
        struct {
            uint32_t uptime_s;
        } tick;
    } data;
} app_event_t;

extern QueueHandle_t g_app_evt_queue;

static inline bool app_post_event(const app_event_t *evt)
{
    if (g_app_evt_queue == NULL || evt == NULL) {
        return false;
    }
    return (xQueueSend(g_app_evt_queue, evt, 0) == pdTRUE);
}
