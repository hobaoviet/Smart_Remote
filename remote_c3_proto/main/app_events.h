#pragma once

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

typedef enum {
    UI_EVT_NEXT = 0,
    UI_EVT_PREV,
    UI_EVT_OK,
    UI_EVT_BACK,
    UI_EVT_BLE_STATE,       /* value: 0 = disconnected, 1 = connected & ready */
    UI_EVT_LED_STATE,       /* value: 0 = OFF, 1 = ON */
    UI_EVT_IR_LEARN_OK,     /* value: IR slot index */
    UI_EVT_IR_LEARN_FAIL,   /* value: IR slot index */
} ui_evt_type_t;

typedef struct {
    ui_evt_type_t type;
    int32_t value;
} ui_event_t;

extern QueueHandle_t g_ui_evt_queue;

void input_init(void);
