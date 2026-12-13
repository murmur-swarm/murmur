#ifndef SRV2_RADIO_H
#define SRV2_RADIO_H
#include <stdint.h>
enum { SRV2_EV_NONE = 0, SRV2_EV_TX_DONE = 1, SRV2_EV_RX = 2, SRV2_EV_RX_ERROR = 3 };
typedef void (*srv2_radio_irq_cb)(void);
void srv2RadioInit(uint16_t address, uint16_t antennaDelay, srv2_radio_irq_cb cb);
void srv2RadioConfigure(uint16_t address, uint16_t antennaDelay);
int srv2RadioTx(const uint8_t *data, uint16_t len);
int srv2RadioService(uint8_t *buf, uint16_t maxlen, uint16_t *len);
void srv2RadioRxEnable(void);
#endif
