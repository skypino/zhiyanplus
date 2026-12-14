#pragma once
/* 最小 FreeRTOS 桩：只为在 x86 上跑真实的 ota_relay.c（见 tools/ota_host_test/README.md） */
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned UBaseType_t;
typedef uint32_t StackType_t;
typedef void *TaskHandle_t;
typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;

#define pdTRUE  1
#define pdFALSE 0
#define pdPASS  1
#define pdFAIL  0
#define portMAX_DELAY 0xFFFFFFFFu
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))

/* 临界区：用一把全局递归锁模拟（宿主是单进程多线程） */
typedef struct { int unused; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {0}
void host_port_lock(void);
void host_port_unlock(void);
#define portENTER_CRITICAL(m) ((void)(m), host_port_lock())
#define portEXIT_CRITICAL(m)  ((void)(m), host_port_unlock())
#define taskENTER_CRITICAL(m) portENTER_CRITICAL(m)
#define taskEXIT_CRITICAL(m)  portEXIT_CRITICAL(m)
