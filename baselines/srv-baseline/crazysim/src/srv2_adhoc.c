/**
 * SRv2 on CrazySim: the adhocdeck API (adhocdeck.h) that swarm_ranging.c
 * uses -- uwbGetAddress, uwbRegisterListener, uwbSendPacketBlock -- on top
 * of srv2_radio_dw.c. One FreeRTOS task serialises TX and dispatches RX/TX
 * events to the registered listeners, like adhocdeck.c's uwbTask/ISR.
 */
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "adhocdeck.h"
#include "srv2_radio.h"
#include "srv2_swarm_glue.h"

#define BIT_IRQ 0x1u
#define BIT_TXQ 0x2u

static uint16_t myAddress;
static UWB_Message_Listener_t listeners[UWB_MESSAGE_TYPE_COUNT];
static QueueHandle_t txQueue;
static TaskHandle_t uwbTask;
static UWB_Packet_t txPacket, rxPacket;
/* frames with the Stage-2 trailer (srv2_swarm_glue.c): SRv2 packet + trailer */
static uint8_t txFrame[UWB_PACKET_SIZE_MAX + SRV2_GLUE_TRAILER_MAX], rxFrame[1023];
static int txBusy;
static uint16_t antDelay;
uint32_t srv2TxCount, srv2RxCount, srv2RxErrors;

uint16_t uwbGetAddress() { return myAddress; }

void uwbRegisterListener(UWB_Message_Listener_t *listener)
{
  if (listener->type < UWB_MESSAGE_TYPE_COUNT) listeners[listener->type] = *listener;
}

int uwbSendPacket(UWB_Packet_t *packet)
{
  int ok = xQueueSend(txQueue, packet, 0) == pdTRUE;
  if (ok) xTaskNotify(uwbTask, BIT_TXQ, eSetBits);
  return ok;
}

int uwbSendPacketBlock(UWB_Packet_t *packet)
{
  int ok = xQueueSend(txQueue, packet, portMAX_DELAY) == pdTRUE;
  if (ok) xTaskNotify(uwbTask, BIT_TXQ, eSetBits);
  return ok;
}

int uwbSendPacketWait(UWB_Packet_t *packet, int wait)
{
  int ok = xQueueSend(txQueue, packet, M2T(wait)) == pdTRUE;
  if (ok) xTaskNotify(uwbTask, BIT_TXQ, eSetBits);
  return ok;
}

static void irq(void)
{
  BaseType_t woken = pdFALSE;
  xTaskNotifyFromISR(uwbTask, BIT_IRQ, eSetBits, &woken);
}

static void startNextTx(void)
{
  if (txBusy) return;
  if (xQueueReceive(txQueue, &txPacket, 0) != pdTRUE) return;
  uint16_t len = txPacket.header.length;
  if (len > UWB_PACKET_SIZE_MAX) len = UWB_PACKET_SIZE_MAX;
  memcpy(txFrame, &txPacket, len);
  len += srv2GlueBuildTrailer(&txFrame[len], SRV2_GLUE_TRAILER_MAX);
  if (srv2RadioTx(txFrame, len) == 0) {
    txBusy = 1;
    srv2TxCount++;
  } else {
    srv2RadioRxEnable();
  }
}

static void uwbTaskMain(void *arg)
{
  (void)arg;
  vTaskDelay(M2T(2));                 /* the virtual DW1000 learns its clock from the first tick */
  srv2RadioConfigure(myAddress, antDelay);
  while (1) {
    uint32_t bits = 0;
    xTaskNotifyWait(0, 0xFFFFFFFFu, &bits, portMAX_DELAY);
    if (bits & BIT_IRQ) {
      for (;;) {
        uint16_t len = 0;
        int ev = srv2RadioService(rxFrame, sizeof(rxFrame), &len);
        if (ev == SRV2_EV_NONE) break;
        if (ev == SRV2_EV_TX_DONE) {
          UWB_MESSAGE_TYPE t = txPacket.header.type;
          if (t < UWB_MESSAGE_TYPE_COUNT && listeners[t].txCb) listeners[t].txCb(&txPacket);
          txBusy = 0;
          srv2RadioRxEnable();
        } else if (ev == SRV2_EV_RX) {
          srv2RxCount++;
          len = srv2GlueStripTrailer(rxFrame, len);
          if (len > sizeof(rxPacket)) len = sizeof(rxPacket);
          memset(&rxPacket, 0, sizeof(rxPacket));
          memcpy(&rxPacket, rxFrame, len);
          UWB_MESSAGE_TYPE t = rxPacket.header.type;
          if (t < UWB_MESSAGE_TYPE_COUNT && listeners[t].rxCb) listeners[t].rxCb(&rxPacket);
          srv2RadioRxEnable();
        } else {
          srv2RxErrors++;
        }
      }
    }
    startNextTx();
  }
}

void srv2AdhocInit(uint16_t address, uint16_t antennaDelay)
{
  myAddress = address;
  antDelay = antennaDelay;
  txQueue = xQueueCreate(UWB_TX_QUEUE_SIZE, sizeof(UWB_Packet_t));
  srv2RadioInit(address, antennaDelay, irq);
  xTaskCreate(uwbTaskMain, "UWB", 8 * configMINIMAL_STACK_SIZE, NULL, 4, &uwbTask);
}
