/**
 * SRv2 on CrazySim: the radio side, on Murmur's virtual DW1000 (vdw1000.c).
 * Only this file includes the DW1000 driver API (deca_device_api.h), so it
 * never meets the DW3000 types that adhocdeck.h declares.
 *
 * Radio settings as SRv2's adhocdeck.h (DW3000): channel 5, 64 MHz PRF,
 * 128-symbol preamble, PAC 8, code 9, 6.8 Mb/s, extended PHR (frames up to
 * 1023 B; SRv2 uses 256), non-standard SFD. Frame filtering off (SRv2 frames
 * carry no 802.15.4 MAC header). Receiver always on; immediate TX with the
 * receiver re-armed after TX done (adhocdeck uses DWT_RESPONSE_EXPECTED,
 * which the virtual DW1000 does not model; the effect is the same).
 */
#include <stdint.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "deca_types.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "vdw1000_sitl.h"
#include "srv2_radio.h"

static dwt_config_t radioConfig = {
  5, DWT_PRF_64M, DWT_PLEN_128, DWT_PAC8, 9, 9, 1, DWT_BR_6M8, DWT_PHRMODE_EXT, (129 + 8 - 8)
};

static srv2_radio_irq_cb irqCb;

static void irqHandler(void) { if (irqCb) irqCb(); }

void srv2RadioInit(uint16_t address, uint16_t antennaDelay, srv2_radio_irq_cb cb)
{
  irqCb = cb;
  vdwSitlInit();
  vdwSitlSetIrqHandler(irqHandler);
  (void)address;
  (void)antennaDelay;
}

void srv2RadioConfigure(uint16_t address, uint16_t antennaDelay)
{
  dwt_initialise(DWT_LOADUCODE);
  dwt_configure(&radioConfig);
  dwt_setpanid(0xDECA);
  dwt_setaddress16(address);
  dwt_setrxantennadelay(antennaDelay);
  dwt_settxantennadelay(antennaDelay);
  dwt_enableframefilter(DWT_FF_NOTYPE_EN);           /* no filtering */
  dwt_setinterrupt(DWT_INT_TFRS | DWT_INT_RFCG | DWT_INT_RPHE | DWT_INT_RFCE | DWT_INT_RFSL |
                   DWT_INT_RFTO | DWT_INT_RXPTO | DWT_INT_SFDT | DWT_INT_ARFE, 1);
  dwt_rxenable(0);
}

int srv2RadioTx(const uint8_t *data, uint16_t len)
{
  dwt_forcetrxoff();
  if (dwt_writetxdata(len + 2, (uint8 *)data, 0) != DWT_SUCCESS) return -1;
  if (dwt_writetxfctrl(len + 2, 0) != DWT_SUCCESS) return -2;
  if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS) return -3;
  return 0;
}

/* Returns SRV2_EV_* for the pending event and clears it; for RX copies the frame. */
int srv2RadioService(uint8_t *buf, uint16_t maxlen, uint16_t *len)
{
  uint32 status = dwt_read32bitreg(SYS_STATUS_ID);
  if (status & SYS_STATUS_TXFRS) {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_TX);
    return SRV2_EV_TX_DONE;                           /* caller re-arms RX after reading the stamp */
  }
  if (status & SYS_STATUS_RXFCG) {
    uint32 finfo = dwt_read32bitreg(RX_FINFO_ID);
    uint16_t flen = (uint16_t)(finfo & RX_FINFO_RXFL_MASK_1023);
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_GOOD);
    if (flen < 2) { dwt_rxenable(0); return SRV2_EV_NONE; }
    flen -= 2;                                        /* FCS */
    if (flen > maxlen) flen = maxlen;
    dwt_readrxdata(buf, flen, 0);
    *len = flen;
    return SRV2_EV_RX;                                /* caller re-arms after reading the stamp */
  }
  if (status & (SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXRFTO | SYS_STATUS_RXPTO)) {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXRFTO | SYS_STATUS_RXPTO);
    dwt_rxenable(0);
    return SRV2_EV_RX_ERROR;
  }
  return SRV2_EV_NONE;
}

void srv2RadioRxEnable(void) { dwt_rxenable(0); }
