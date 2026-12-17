#pragma once

#include <assert.h>
#include <stdint.h>
#include <stdbool.h>

typedef int BaseType_t;
typedef uint32_t TickType_t;
typedef void *QueueHandle_t;
typedef void *TaskHandle_t;

#define pdTRUE          1
#define pdFALSE         0
#define pdPASS          1
#define portMAX_DELAY   0xFFFFFFFFUL
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define configASSERT(x) assert(x)
