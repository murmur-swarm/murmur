/**
 * @file  twr_test.c
 * @brief Phase B validation app: DS-TWR between simulated Crazyflies through
 *        the virtual DW1000 and the CrazySim radio medium.
 *
 * Node index i = CRTP port - 19950, short address i + 1.  Node 1 (address 2)
 * is the responder; every other node is an initiator that polls it every
 * TWR_PERIOD_MS (all initiators on the same ticks, so with several
 * initiators their POLLs collide on purpose).
 *
 * Exchange (asymmetric DS-TWR, Eq. (6) of the paper):
 *   initiator: POLL (immediate) -> RESPONSE rx -> FINAL (delayed, carries
 *              poll_tx, resp_rx, final_tx)
 *   responder: POLL rx -> RESPONSE (delayed) -> FINAL rx -> range
 * The responder prints one line per exchange:
 *   TWR init=<a> seq=<s> ds=<m> ss=<m> t_ms=<tick>
 * where ss is the single-sided range (Rb - Da)/2 from the same stamps, whose
 * clock-drift error c Da (e_resp - e_init)/2 checks the clock model.
 *
 * Radio settings and antenna delays as on the BP-TWR-400 boards
 * (bphero_uwb.c, port.h).  Environment: TWR_RESP_DELAY_US (1000),
 * TWR_FINAL_DELAY_US (1500), TWR_PERIOD_MS (50).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "deca_types.h"
#include "deca_device_api.h"
#include "deca_regs.h"

#include "sitl_device.h"
#include "vdw1000_sitl.h"

extern uint16_t crtp_port;          /* main_sitl.c */

#define C_LIGHT        299702547.0  /* in air, as the BP-TWR-400 firmware */
#define DW_TICKS_PER_S (499.2e6 * 128.0)
#define MASK40         0xFFFFFFFFFFULL
#define PAN_ID         0xDECA
#define RX_ANT_DLY     33024        /* port.h of the BP-TWR-400 firmware */
#define TX_ANT_DLY     0
#define RESPONDER_IDX  1

static dwt_config_t radioConfig = {
  2, DWT_PRF_64M, DWT_PLEN_512, DWT_PAC16, 9, 9, 1, DWT_BR_6M8, DWT_PHRMODE_STD,
  (512 + 1 + 8 - 16)
};

static SemaphoreHandle_t irqSem;
static int myIdx;
static uint16_t myAddr;
static uint32_t respDelayUs, finalDelayUs, periodMs;

typedef enum { ST_IDLE, ST_WAIT_POLL_TX, ST_WAIT_RESP, ST_WAIT_FINAL_TX,
               ST_LISTEN, ST_WAIT_RESP_TX, ST_WAIT_FINAL } state_t;
static state_t state;
static uint8_t seq;
static uint64_t pollTx, respRx, finalTx;          /* initiator */
static uint64_t pollRx, respTx;                   /* responder */
static uint16_t peerAddr;
static uint8_t peerSeq;
static uint32_t nTimeouts, nErrors, nLateTx, nOk;

static uint64_t u40(const uint8_t *p)
{
  uint64_t v = 0;
  for (int i = 4; i >= 0; i--) {
    v = (v << 8) | p[i];
  }
  return v;
}

static void put40(uint8_t *p, uint64_t v)
{
  for (int i = 0; i < 5; i++) {
    p[i] = (uint8_t)(v >> (8 * i));
  }
}

static uint64_t txStamp(void) { uint8_t b[5]; dwt_readtxtimestamp(b); return u40(b); }
static uint64_t rxStamp(void) { uint8_t b[5]; dwt_readrxtimestamp(b); return u40(b); }
static int64_t d40(uint64_t a, uint64_t b) { return (int64_t)((a - b) & MASK40); }

static void irqHandler(void)
{
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(irqSem, &woken);
}

/* 802.15.4 data frame: fc(2) seq pan(2) dst(2) src(2) payload, FCS by chip. */
static int sendFrame(uint16_t dst, const uint8_t *payload, uint16_t plen, int delayed, uint32_t dxHi32)
{
  uint8_t f[64];
  f[0] = 0x41;                 /* data frame, PAN ID compression */
  f[1] = 0x88;                 /* short destination and source */
  f[2] = seq;
  f[3] = PAN_ID & 0xFF; f[4] = PAN_ID >> 8;
  f[5] = dst & 0xFF;    f[6] = dst >> 8;
  f[7] = myAddr & 0xFF; f[8] = myAddr >> 8;
  memcpy(&f[9], payload, plen);
  uint16_t len = 9 + plen + 2;
  dwt_writetxdata(len, f, 0);
  dwt_writetxfctrl(len, 0);
  if (delayed) {
    dwt_setdelayedtrxtime(dxHi32);
    return dwt_starttx(DWT_START_TX_DELAYED);
  }
  return dwt_starttx(DWT_START_TX_IMMEDIATE);
}

static void listen(uint16_t timeoutUus)
{
  dwt_setrxtimeout(timeoutUus);
  dwt_rxenable(0);
}

static uint64_t usToTicks(uint32_t us) { return (uint64_t)((double)us * 1e-6 * DW_TICKS_PER_S); }

/* Delayed TX at stamp + delay: returns the hi32 to program and the 40-bit
 * TX stamp that the chip will report (low 9 bits dropped + antenna delay). */
static uint32_t delayedTx(uint64_t from, uint32_t delayUs, uint64_t *stampOut)
{
  uint64_t t = (from + usToTicks(delayUs)) & MASK40;
  uint32_t hi = (uint32_t)(t >> 8);
  *stampOut = ((((uint64_t)(hi & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY) & MASK40;
  return hi;
}

static void onRxFrame(const uint8_t *f, uint16_t len, uint64_t rxTs)
{
  if (len < 12 || f[0] != 0x41) {
    return;
  }
  uint16_t src = f[7] | (f[8] << 8);
  uint8_t kind = f[9];
  uint8_t fseq = f[2];

  if (myIdx == RESPONDER_IDX) {
    if (kind == 'P' && state == ST_LISTEN) {
      pollRx = rxTs;
      peerAddr = src;
      peerSeq = fseq;
      uint8_t p[2] = {'R', fseq};
      uint32_t hi = delayedTx(pollRx, respDelayUs, &respTx);
      seq = fseq;
      if (sendFrame(src, p, sizeof(p), 1, hi) != DWT_SUCCESS) {
        nLateTx++;
        listen(0);
        return;
      }
      state = ST_WAIT_RESP_TX;
    } else if (kind == 'F' && state == ST_WAIT_FINAL && src == peerAddr && fseq == peerSeq && len >= 9 + 16 + 2) {
      uint64_t finalRx = rxTs;
      uint64_t iPollTx = u40(&f[10]), iRespRx = u40(&f[15]), iFinalTx = u40(&f[20]);
      double Ra = (double)d40(iRespRx, iPollTx);
      double Da = (double)d40(iFinalTx, iRespRx);
      double Rb = (double)d40(finalRx, respTx);
      double Db = (double)d40(respTx, pollRx);
      double tofDs = (Ra * Rb - Da * Db) / (Ra + Rb + Da + Db);
      double tofSs = (Rb - Da) / 2.0;
      nOk++;
      printf("TWR init=%u seq=%u ds=%.5f ss=%.5f t_ms=%lu\n", (unsigned)(peerAddr - 1), (unsigned)peerSeq,
             tofDs / DW_TICKS_PER_S * C_LIGHT, tofSs / DW_TICKS_PER_S * C_LIGHT,
             (unsigned long)xTaskGetTickCount());
      fflush(stdout);
      state = ST_LISTEN;
      listen(0);
    }
    return;
  }

  /* initiator */
  if (kind == 'R' && state == ST_WAIT_RESP && fseq == seq && src == RESPONDER_IDX + 1) {
    respRx = rxTs;
    uint8_t p[16];
    uint32_t hi = delayedTx(respRx, finalDelayUs, &finalTx);
    p[0] = 'F';
    put40(&p[1], pollTx);
    put40(&p[6], respRx);
    put40(&p[11], finalTx);
    if (sendFrame(src, p, sizeof(p), 1, hi) != DWT_SUCCESS) {
      nLateTx++;
      state = ST_IDLE;
      return;
    }
    state = ST_WAIT_FINAL_TX;
  }
}

static void handleIrq(void)
{
  uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);

  if (st & SYS_STATUS_TXFRS) {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_TX);
    if (state == ST_WAIT_POLL_TX) {
      pollTx = txStamp();
      state = ST_WAIT_RESP;
      listen((uint16_t)(respDelayUs + 1500));
    } else if (state == ST_WAIT_FINAL_TX) {
      state = ST_IDLE;
    } else if (state == ST_WAIT_RESP_TX) {
      state = ST_WAIT_FINAL;
      listen((uint16_t)(finalDelayUs + 1500));
    }
  }
  if (st & SYS_STATUS_RXFCG) {
    uint8_t f[128];
    uint16_t len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023;
    uint64_t ts = rxStamp();
    if (len > sizeof(f)) {
      len = sizeof(f);
    }
    dwt_readrxdata(f, len, 0);
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_GOOD);
    state_t before = state;
    onRxFrame(f, len, ts);
    if (myIdx == RESPONDER_IDX && state == before && (state == ST_LISTEN || state == ST_WAIT_FINAL)) {
      listen(state == ST_WAIT_FINAL ? (uint16_t)(finalDelayUs + 1500) : 0);  /* not for us: keep listening */
    } else if (myIdx != RESPONDER_IDX && state == before && state == ST_WAIT_RESP) {
      state = ST_IDLE;
    }
  }
  if (st & (SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXRFTO)) {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXRFTO);
    if (st & SYS_STATUS_RXRFTO) {
      nTimeouts++;
    } else {
      nErrors++;
    }
    if (myIdx == RESPONDER_IDX) {
      state = ST_LISTEN;
      listen(0);
    } else if (state == ST_WAIT_RESP) {
      state = ST_IDLE;
    }
  }
}

static uint32_t envU32(const char *name, uint32_t dflt)
{
  const char *v = getenv(name);
  return v ? (uint32_t)strtoul(v, NULL, 10) : dflt;
}

static void twrTask(void *arg)
{
  (void)arg;
  dwt_initialise(DWT_LOADUCODE);
  dwt_configure(&radioConfig);
  dwt_setpanid(PAN_ID);
  dwt_setaddress16(myAddr);
  dwt_setrxantennadelay(RX_ANT_DLY);
  dwt_settxantennadelay(TX_ANT_DLY);
  dwt_enableframefilter(DWT_FF_DATA_EN);
  dwt_setinterrupt(DWT_INT_TFRS | DWT_INT_RFCG | DWT_INT_ARFE | DWT_INT_RFSL | DWT_INT_SFDT
                   | DWT_INT_RPHE | DWT_INT_RFCE | DWT_INT_RFTO, 1);
  printf("twr_test: node %d addr %u %s, resp delay %lu us, final delay %lu us\n", myIdx, myAddr,
         myIdx == RESPONDER_IDX ? "responder" : "initiator", (unsigned long)respDelayUs,
         (unsigned long)finalDelayUs);

  if (myIdx == RESPONDER_IDX) {
    state = ST_LISTEN;
    listen(0);
  } else {
    state = ST_IDLE;
  }

  TickType_t next = xTaskGetTickCount() + M2T(1000);  /* let all nodes come up */
  while (1) {
    TickType_t now = xTaskGetTickCount();
    TickType_t wait = (myIdx != RESPONDER_IDX && next > now) ? next - now : portMAX_DELAY;
    if (myIdx != RESPONDER_IDX && next <= now) {
      wait = 0;
    }
    if (xSemaphoreTake(irqSem, wait) == pdTRUE) {
      handleIrq();
      continue;
    }
    if (myIdx != RESPONDER_IDX && xTaskGetTickCount() >= next) {
      next += M2T(periodMs);
      if (state != ST_IDLE) {
        state = ST_IDLE;          /* previous exchange did not finish */
        dwt_forcetrxoff();
      }
      seq++;
      uint8_t p[1] = {'P'};
      sendFrame(RESPONDER_IDX + 1, p, sizeof(p), 0, 0);
      state = ST_WAIT_POLL_TX;
      if ((seq % 50) == 0) {
        const vdwSitlStats_t *s = vdwSitlStats();
        printf("twr_test: node %d seq %u ok %lu timeouts %lu errors %lu late %lu irqs %lu\n", myIdx, seq,
               (unsigned long)nOk, (unsigned long)nTimeouts, (unsigned long)nErrors,
               (unsigned long)nLateTx, (unsigned long)s->irqs);
        fflush(stdout);
      }
    }
  }
}

void twrTestSitlInit(void)
{
  myIdx = (int)crtp_port - 19950;
  myAddr = (uint16_t)(myIdx + 1);
  respDelayUs = envU32("TWR_RESP_DELAY_US", 1000);
  finalDelayUs = envU32("TWR_FINAL_DELAY_US", 1500);
  periodMs = envU32("TWR_PERIOD_MS", 50);
  irqSem = xSemaphoreCreateBinary();
  vdwSitlInit();
  vdwSitlSetIrqHandler(irqHandler);
  xTaskCreate(twrTask, "TWRTEST", 4 * configMINIMAL_STACK_SIZE, NULL, 3, NULL);
}
