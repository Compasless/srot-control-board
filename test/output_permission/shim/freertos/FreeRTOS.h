#pragma once
#include <cstdint>
using TickType_t = uint32_t;
using BaseType_t = int32_t;
using UBaseType_t = uint32_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portMAX_DELAY UINT32_MAX
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
// Tests are single threaded. These delimit real production critical sections;
// they do not establish scheduler timing or cross-core race freedom on a host.
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
TickType_t xTaskGetTickCount();
void vTaskDelay(TickType_t);
void vTaskDelayUntil(TickType_t*,TickType_t);
UBaseType_t uxTaskGetStackHighWaterMark(void*);
