#pragma once

#include "FreeRTOS.h"

typedef void (*TaskFunction_t)(void *);

BaseType_t xTaskCreate(TaskFunction_t pxTaskCode,
                       const char *const pcName,
                       const uint32_t usStackDepth,
                       void *const pvParameters,
                       unsigned uxPriority,
                       TaskHandle_t *const pxCreatedTask);

void vTaskDelay(const TickType_t xTicksToDelay);
