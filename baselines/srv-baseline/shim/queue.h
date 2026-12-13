#ifndef SHIM_QUEUE_H
#define SHIM_QUEUE_H
#include "FreeRTOS.h"
typedef void *QueueHandle_t;
/* The host driver processes each received message synchronously: the ISR-side
 * send copies the item into a one-slot buffer that the driver then hands to
 * processRangingMessage(). */
extern unsigned char shim_rx_slot[];
extern int shim_rx_slot_size;
extern int shim_rx_slot_full;
static inline QueueHandle_t xQueueCreate(int len, int size) { (void)len; shim_rx_slot_size = size; return (QueueHandle_t)1; }
static inline BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *item, BaseType_t *w) {
  (void)q; (void)w; memcpy(shim_rx_slot, item, shim_rx_slot_size); shim_rx_slot_full = 1; return pdPASS; }
static inline BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t t) { (void)t; return xQueueSendFromISR(q, item, 0); }
static inline BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t t) { (void)q; (void)item; (void)t; return pdFALSE; }
#endif
