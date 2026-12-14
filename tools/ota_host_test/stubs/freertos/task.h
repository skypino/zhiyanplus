#pragma once
#include "FreeRTOS.h"
typedef void (*TaskFn)(void *);
void vTaskDelay(TickType_t ticks);
BaseType_t xTaskCreate(TaskFn fn, const char *name, unsigned stack, void *arg, unsigned prio,
                       TaskHandle_t *out);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t);
