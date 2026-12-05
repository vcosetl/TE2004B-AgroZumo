#ifndef TASK_H_SHIM
#define TASK_H_SHIM
#include "FreeRTOS.h"
typedef void (*TaskFunction_t)(void *);
BaseType_t xTaskCreateAffinitySet(TaskFunction_t fn, const char *name, uint32_t stack, void *arg,
                                  UBaseType_t prio, uint32_t affinity, TaskHandle_t *h);
void vTaskStartScheduler(void);
void vTaskDelay(TickType_t t);
void vTaskDelayUntil(TickType_t *last, TickType_t inc);
TickType_t xTaskGetTickCount(void);
void vTaskDelete(TaskHandle_t h);
unsigned get_core_num(void);
#endif
