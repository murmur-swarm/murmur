/* Host shim: minimal FreeRTOS types for running SEU-NetSI swarm_ranging.c off-target. */
#ifndef SHIM_FREERTOS_H
#define SHIM_FREERTOS_H
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
typedef uint32_t portTickType;
typedef uint32_t TickType_t;
typedef long BaseType_t;
typedef unsigned long UBaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdFAIL 0
#define portMAX_DELAY 0xffffffffUL
#define configTICK_RATE_HZ 1000
#define M2T(X) ((unsigned int)(X))
#define T2M(X) ((unsigned int)(X))
#define configASSERT(x)
#endif
