#ifndef SHIM_SEMPHR_H
#define SHIM_SEMPHR_H
#include "FreeRTOS.h"
typedef void *SemaphoreHandle_t;
#define xSemaphoreCreateMutex() ((SemaphoreHandle_t)1)
#define xSemaphoreCreateBinary() ((SemaphoreHandle_t)1)
#define xSemaphoreTake(s, t) pdTRUE
#define xSemaphoreGive(s) pdTRUE
#endif
