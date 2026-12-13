#ifndef SHIM_TASK_H
#define SHIM_TASK_H
#include "FreeRTOS.h"
typedef void *TaskHandle_t;
extern uint32_t shim_now_ms;
static inline TickType_t xTaskGetTickCount(void) { return shim_now_ms; }
static inline void vTaskDelay(TickType_t t) { (void)t; }
static inline BaseType_t xTaskCreate(void (*f)(void *), const char *n, int s, void *p, int pr, TaskHandle_t *h) {
  (void)f; (void)n; (void)s; (void)p; (void)pr; if (h) *h = 0; return pdPASS; }
#endif
/* task names / priorities normally from config.h */
#define ADHOC_DECK_RANGING_TX_TASK_NAME "RANGING_TX"
#define ADHOC_DECK_RANGING_RX_TASK_NAME "RANGING_RX"
#define ADHOC_DECK_TASK_PRI 1
