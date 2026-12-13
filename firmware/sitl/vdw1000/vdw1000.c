/**
 * @file  vdw1000.c
 * @brief Virtual DW1000 for the Crazyflie SITL.  See vdw1000_sitl.h and
 *        vdw_wire.h; the radio itself (clocks, propagation, losses) is the
 *        medium in sim/crazysim/uwb_medium.py.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "deca_types.h"
#include "deca_device_api.h"
#include "deca_regs.h"

#include "sitl_device.h"
#include "vdw1000_sitl.h"
#include "vdw_wire.h"

#define VDW_MASK40          0xFFFFFFFFFFULL
#define VDW_TICKS_PER_S     (499.2e6 * 128.0)
#define VDW_TX_POWERUP_US   10.0     /* delayed TX needs this much lead (TXPUTE) */
#define VDW_BUF_LEN         1024
#define VDW_OUT_LEN         4096

static struct {
  uint64_t now;
  uint32_t status;
  uint32_t mask;
  uint32_t finfo;
  uint8_t  rxBuf[VDW_BUF_LEN];
  uint16_t rxLen;
  uint8_t  phrMode;          /* DWT_PHRMODE_STD (frames <= 127 B) or DWT_PHRMODE_EXT (<= 1023 B) */
  uint64_t rxStamp;
  uint64_t txStamp;
  uint8_t  txBuf[VDW_BUF_LEN];
  uint16_t txLen;
  uint16_t txOffset;
  uint32_t dxHi32;
  uint16_t rxTimeoutUus;
  /* configuration */
  uint8_t  chan, prf, rate, nsSFD;
  uint16_t plenSymbols;
  uint16_t txAnt, rxAnt, panId, addr16, frameFilter;
  /* last RX diagnostics */
  float    rslDbm, fpDbm;
  uint16_t rxPreamCount;
  /* output to the medium */
  uint8_t  out[VDW_OUT_LEN];
  uint16_t outLen;
  void   (*irqHandler)(void);
  void   (*alarmHandler)(void);
  int      trace;
  vdwSitlStats_t stats;
} vdw;

/* ---------------------------------------------------------------- helpers */

static void put16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static uint16_t get16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static uint32_t get32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static uint64_t get64(const uint8_t *p) { uint64_t v; memcpy(&v, p, 8); return v; }

/* Signed difference a - b of two 40-bit times. */
static int64_t diff40(uint64_t a, uint64_t b)
{
  int64_t d = (int64_t)((a - b) & VDW_MASK40);
  if (d >= (int64_t)(1ULL << 39)) {
    d -= (int64_t)(1ULL << 40);
  }
  return d;
}

static void unsupported(const char *what)
{
  vdw.stats.unsupported++;
  printf("vdw1000: unsupported %s\n", what);
}

static uint8_t *outReserve(uint8_t type, uint16_t len)
{
  if ((uint32_t)vdw.outLen + 3u + len > VDW_OUT_LEN) {
    printf("vdw1000: output buffer full, command %u dropped\n", type);
    return NULL;
  }
  uint8_t *p = &vdw.out[vdw.outLen];
  p[0] = type;
  put16(&p[1], len);
  vdw.outLen += 3u + len;
  return &p[3];
}

static void emitConfig(void)
{
  uint8_t *p = outReserve(VDW_CMD_CONFIG, 18);
  if (p == NULL) {
    return;
  }
  p[0] = vdw.chan;
  p[1] = vdw.prf;
  put16(&p[2], vdw.plenSymbols);
  p[4] = vdw.rate;
  p[5] = vdw.nsSFD;
  put16(&p[6], vdw.txAnt);
  put16(&p[8], vdw.rxAnt);
  put16(&p[10], vdw.panId);
  put16(&p[12], vdw.addr16);
  put16(&p[14], vdw.frameFilter);
  put16(&p[16], 0);   /* reserved */
}

static void emitTrxOff(void)
{
  (void)outReserve(VDW_CMD_TRXOFF, 0);
}

static uint16_t plenToSymbols(uint8_t code)
{
  switch (code) {
    case DWT_PLEN_64:   return 64;
    case DWT_PLEN_128:  return 128;
    case DWT_PLEN_256:  return 256;
    case DWT_PLEN_512:  return 512;
    case DWT_PLEN_1024: return 1024;
    case DWT_PLEN_1536: return 1536;
    case DWT_PLEN_2048: return 2048;
    case DWT_PLEN_4096: return 4096;
    default:
      unsupported("preamble length code");
      return 128;
  }
}

/* Synchronisation header (preamble + SFD) in device time units: the time from
 * the start of transmission to the RMARKER.  Same rules as the medium and as
 * simulator/core/uwb_link.py. */
static double shrSeconds(void)
{
  double sym = (vdw.prf == DWT_PRF_16M) ? 993.59e-9 : 1017.63e-9;
  int sfd;
  if (vdw.rate == DWT_BR_110K) {
    sfd = 64;
  } else if (vdw.rate == DWT_BR_850K) {
    sfd = vdw.nsSFD ? 16 : 8;
  } else {
    sfd = 8;
  }
  return (vdw.plenSymbols + sfd) * sym;
}

static void updateIrq(uint32_t statusBefore)
{
  int lineBefore = (statusBefore & vdw.mask) != 0;
  int lineAfter = (vdw.status & vdw.mask) != 0;
  if (!lineBefore && lineAfter) {
    vdw.stats.irqs++;
    if (vdw.irqHandler != NULL) {
      vdw.irqHandler();
    }
  }
}

/* ------------------------------------------------------ SITL device hooks */

static void vdwOnStep(const uint8_t *data, uint16_t len)
{
  if (len >= 8) {
    vdw.now = get64(data) & VDW_MASK40;
  }
}

static void vdwOnEvent(const uint8_t *data, uint16_t len)
{
  uint32_t before = vdw.status;
  if (len < 9) {
    printf("vdw1000: short event (%u bytes)\n", len);
    return;
  }
  vdw.now = get64(data) & VDW_MASK40;
  uint8_t kind = data[8];
  const uint8_t *p = &data[9];
  uint16_t rest = len - 9;

  switch (kind) {
    case VDW_EVT_RX_OK: {
      if (rest < 10) {
        break;
      }
      uint16_t flen = get16(&p[8]);
      if (flen > VDW_BUF_LEN || rest < 10u + flen + 10u) {
        printf("vdw1000: bad RX event\n");
        break;
      }
      vdw.rxStamp = get64(p) & VDW_MASK40;
      memcpy(vdw.rxBuf, &p[10], flen);
      vdw.rxLen = flen;
      memcpy(&vdw.rslDbm, &p[10 + flen], 4);
      memcpy(&vdw.fpDbm, &p[14 + flen], 4);
      vdw.rxPreamCount = get16(&p[18 + flen]);
      vdw.finfo = (flen & RX_FINFO_RXFL_MASK_1023) | ((uint32_t)(vdw.rxPreamCount & 0xFFF) << 20);
      vdw.status |= SYS_STATUS_RXPRD | SYS_STATUS_RXSFDD | SYS_STATUS_LDEDONE
                  | SYS_STATUS_RXPHD | SYS_STATUS_RXDFR | SYS_STATUS_RXFCG;
      vdw.stats.rxGood++;
      break;
    }
    case VDW_EVT_RX_ERR:
      if (rest >= 4) {
        vdw.status |= get32(p);
        vdw.stats.rxErrors++;
      }
      break;
    case VDW_EVT_RX_TO:
      vdw.status |= SYS_STATUS_RXRFTO;
      vdw.stats.rxTimeouts++;
      break;
    case VDW_EVT_ALARM:
      if (vdw.trace) {
        printf("vdw1000: alarm now=%010llx\n", (unsigned long long)vdw.now);
      }
      if (vdw.alarmHandler != NULL) {
        vdw.alarmHandler();
      }
      return;
    case VDW_EVT_TX_DONE:
      if (rest >= 8) {
        vdw.txStamp = get64(p) & VDW_MASK40;
        vdw.status |= SYS_STATUS_TXFRB | SYS_STATUS_TXPRS | SYS_STATUS_TXPHS | SYS_STATUS_TXFRS;
        vdw.stats.txDone++;
      }
      break;
    default:
      printf("vdw1000: unknown event kind %u\n", kind);
      return;
  }
  if (vdw.trace) {
    printf("vdw1000: evt %u now=%010llx status=%08x\n", kind,
           (unsigned long long)vdw.now, (unsigned)vdw.status);
  }
  updateIrq(before);
}

static uint16_t vdwTakeOutput(uint8_t *buf, uint16_t max)
{
  uint16_t n = vdw.outLen;
  if (n > max) {
    printf("vdw1000: output larger than reply, truncated\n");
    n = max;
  }
  memcpy(buf, vdw.out, n);
  vdw.outLen = 0;
  return n;
}

static const sitlDeviceOps_t vdwOps = {
  .onStep = vdwOnStep,
  .onEvent = vdwOnEvent,
  .takeOutput = vdwTakeOutput,
};

void vdwSitlInit(void)
{
  const char *t = getenv("VDW_TRACE");
  vdw.trace = (t != NULL && t[0] == '1');
  sitlDeviceRegister(&vdwOps);
}

void vdwSitlSetIrqHandler(void (*handler)(void))
{
  vdw.irqHandler = handler;
}

uint64_t vdwSitlNow(void)
{
  return vdw.now;
}

void vdwSitlSetAlarmHandler(void (*handler)(void))
{
  vdw.alarmHandler = handler;
}

static void emitAlarm(uint8_t flags, uint64_t t)
{
  uint8_t *p = outReserve(VDW_CMD_ALARM, 9);
  if (p != NULL) {
    p[0] = flags;
    t &= VDW_MASK40;
    memcpy(&p[1], &t, 8);
  }
}

void vdwSitlAlarmAt(uint64_t dwTime)
{
  emitAlarm(0, dwTime);
}

void vdwSitlAlarmCancel(void)
{
  emitAlarm(VDW_FLAG_CANCEL, 0);
}

const vdwSitlStats_t *vdwSitlStats(void)
{
  return &vdw.stats;
}

/* --------------------------------------------- Decawave driver API subset */

int dwt_initialise(uint16 config)
{
  (void)config;
  void (*h)(void) = vdw.irqHandler;
  void (*ah)(void) = vdw.alarmHandler;
  int trace = vdw.trace;
  uint64_t now = vdw.now;
  memset(&vdw, 0, sizeof(vdw));
  vdw.irqHandler = h;
  vdw.alarmHandler = ah;
  vdw.trace = trace;
  vdw.now = now;
  vdw.chan = 5;                 /* DW1000 reset defaults */
  vdw.prf = DWT_PRF_16M;
  vdw.plenSymbols = 64;
  vdw.rate = DWT_BR_6M8;
  emitConfig();
  return DWT_SUCCESS;
}

int dwt_configure(dwt_config_t *config)
{
  vdw.chan = config->chan;
  vdw.prf = config->prf;
  vdw.plenSymbols = plenToSymbols(config->txPreambLength);
  vdw.rate = config->dataRate;
  vdw.nsSFD = config->nsSFD;
  vdw.phrMode = config->phrMode;
  emitConfig();
  return DWT_SUCCESS;
}

void dwt_setrxantennadelay(uint16 antennaDly) { vdw.rxAnt = antennaDly; emitConfig(); }
void dwt_settxantennadelay(uint16 antennaDly) { vdw.txAnt = antennaDly; emitConfig(); }
void dwt_setpanid(uint16 panID)               { vdw.panId = panID; emitConfig(); }
void dwt_setaddress16(uint16 shortAddress)    { vdw.addr16 = shortAddress; emitConfig(); }

void dwt_enableframefilter(uint16 bitmask)
{
  vdw.frameFilter = bitmask;
  emitConfig();
}

int dwt_writetxdata(uint16 txFrameLength, uint8 *txFrameBytes, uint16 txBufferOffset)
{
  if (txFrameLength < 2 || (uint32_t)txBufferOffset + txFrameLength > VDW_BUF_LEN) {
    return DWT_ERROR;
  }
  memcpy(&vdw.txBuf[txBufferOffset], txFrameBytes, txFrameLength - 2u);  /* FCS added by the chip */
  return DWT_SUCCESS;
}

int dwt_writetxfctrl(uint16 txFrameLength, uint16 txBufferOffset)
{
  /* DW1000: 127-byte frames with the standard PHR, up to 1023 bytes with the
     non-standard extended PHR (DWT_PHRMODE_EXT, user manual 4.1.4). */
  if (txFrameLength < 2 || txFrameLength > (vdw.phrMode == DWT_PHRMODE_EXT ? 1023 : 127)) {
    return DWT_ERROR;
  }
  vdw.txLen = txFrameLength;
  vdw.txOffset = txBufferOffset;
  return DWT_SUCCESS;
}

void dwt_setdelayedtrxtime(uint32 starttime)
{
  vdw.dxHi32 = starttime;
}

static uint64_t dxTicks(void)
{
  return ((uint64_t)(vdw.dxHi32 & 0xFFFFFFFEUL)) << 8;   /* low 9 bits ignored */
}

int dwt_starttx(uint8 mode)
{
  uint8_t flags = 0;
  if (mode & DWT_RESPONSE_EXPECTED) {
    unsupported("DWT_RESPONSE_EXPECTED");
  }
  if (mode & DWT_START_TX_DELAYED) {
    double lead = (double)diff40(dxTicks(), vdw.now) / VDW_TICKS_PER_S - shrSeconds();
    if (lead < VDW_TX_POWERUP_US * 1e-6) {
      /* Driver: HPDWARN/TXPUTE -> TRXOFF, DWT_ERROR (status bit stays set). */
      vdw.status |= SYS_STATUS_HPDWARN;
      vdw.stats.txLate++;
      emitTrxOff();
      if (vdw.trace) {
        printf("vdw1000: delayed TX late by %.1f us\n", (VDW_TX_POWERUP_US * 1e-6 - lead) * 1e6);
      }
      return DWT_ERROR;
    }
    flags |= VDW_FLAG_DELAYED;
  }
  uint16_t dlen = vdw.txLen - 2u;
  uint8_t *p = outReserve(VDW_CMD_TX, (uint16_t)(7u + dlen));
  if (p == NULL) {
    return DWT_ERROR;
  }
  p[0] = flags;
  put32(&p[1], vdw.dxHi32);
  put16(&p[5], vdw.txLen);
  memcpy(&p[7], &vdw.txBuf[vdw.txOffset], dlen);
  vdw.stats.txStarted++;
  return DWT_SUCCESS;
}

void dwt_readtxtimestamp(uint8 *timestamp)
{
  for (int i = 0; i < 5; i++) {
    timestamp[i] = (uint8)(vdw.txStamp >> (8 * i));
  }
}

void dwt_readrxtimestamp(uint8 *timestamp)
{
  for (int i = 0; i < 5; i++) {
    timestamp[i] = (uint8)(vdw.rxStamp >> (8 * i));
  }
}

uint32 dwt_readsystimestamphi32(void)
{
  return (uint32)(vdw.now >> 8);
}

void dwt_forcetrxoff(void)
{
  /* Driver: radio off, then clear all TX, RX error and RX good events. */
  vdw.status &= ~(SYS_STATUS_ALL_TX | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_GOOD);
  emitTrxOff();
}

int dwt_rxenable(int delayed)
{
  uint8_t flags = 0;
  int rc = DWT_SUCCESS;
  if (delayed) {
    if (diff40(dxTicks(), vdw.now) < 0) {
      /* Driver: HPDWARN -> forcetrxoff, immediate RX, DWT_ERROR. */
      dwt_forcetrxoff();
      vdw.stats.rxLate++;
      rc = DWT_ERROR;
    } else {
      flags |= VDW_FLAG_DELAYED;
    }
  }
  uint8_t *p = outReserve(VDW_CMD_RXEN, 7);
  if (p != NULL) {
    p[0] = flags;
    put32(&p[1], vdw.dxHi32);
    put16(&p[5], vdw.rxTimeoutUus);
  }
  vdw.stats.rxEnabled++;
  return rc;
}

void dwt_setrxtimeout(uint16 time)
{
  vdw.rxTimeoutUus = time;
}

void dwt_setdblrxbuffmode(int enable)
{
  if (enable) {
    unsupported("double RX buffer");
  }
}

void dwt_setinterrupt(uint32 bitmask, uint8 enable)
{
  if (enable) {
    vdw.mask |= bitmask;
  } else {
    vdw.mask &= ~bitmask;
  }
}

void dwt_readrxdata(uint8 *buffer, uint16 length, uint16 rxBufferOffset)
{
  if ((uint32_t)rxBufferOffset + length > VDW_BUF_LEN) {
    unsupported("RX read beyond buffer");
    return;
  }
  memcpy(buffer, &vdw.rxBuf[rxBufferOffset], length);
}

void dwt_readdiagnostics(dwt_rxdiag_t *d)
{
  /* Reproduce the received level through the usual formula
   * RSL = 10 log10(C 2^17 / N^2) - A, inverting the user-manual correction
   * applied by dwGetReceivePower() above -88 dBm.  C saturates at 65535 as
   * the 16-bit register does (about -62 dBm with N = 500). */
  double A = (vdw.prf == DWT_PRF_16M) ? 115.72 : 121.74;
  double k = (vdw.prf == DWT_PRF_16M) ? 2.3334 : 1.1667;
  double rsl = (double)vdw.rslDbm;
  double raw = rsl <= -88.0 ? rsl : (rsl - 88.0 * k) / (1.0 + k);
  double n = vdw.rxPreamCount > 0 ? vdw.rxPreamCount : 1;
  double c = n * n * pow(10.0, (raw + A) / 10.0) / 131072.0;
  double fp = n * pow(10.0, ((double)vdw.fpDbm + A) / 20.0) / sqrt(3.0);  /* F1 = F2 = F3 */
  memset(d, 0, sizeof(*d));
  d->maxGrowthCIR = (uint16)(c > 65535.0 ? 65535.0 : c);
  d->rxPreamCount = vdw.rxPreamCount;
  d->firstPathAmp1 = d->firstPathAmp2 = d->firstPathAmp3 = (uint16)(fp > 65535.0 ? 65535.0 : fp);
  d->stdNoise = 30;
  d->maxNoise = 600;
  d->firstPath = 745u << 6;
}

void dwt_setleds(uint8 test) { (void)test; }
void dwt_enable_pa(void) {}
void dwt_SetTxPower(dwt_config_t *config) { (void)config; }

uint32 dwt_read32bitoffsetreg(int regFileID, int regOffset)
{
  if (regFileID == SYS_STATUS_ID && regOffset == 0) {
    return vdw.status | (((vdw.status & vdw.mask) != 0) ? SYS_STATUS_IRQS : 0);
  }
  if (regFileID == SYS_MASK_ID && regOffset == 0) {
    return vdw.mask;
  }
  if (regFileID == RX_FINFO_ID && regOffset == 0) {
    return vdw.finfo;
  }
  if (regFileID == SYS_TIME_ID && regOffset == 1) {
    return (uint32)(vdw.now >> 8);
  }
  printf("vdw1000: unsupported read reg 0x%02x+%d\n", regFileID, regOffset);
  vdw.stats.unsupported++;
  return 0;
}

int dwt_write32bitoffsetreg(int regFileID, int regOffset, uint32 regval)
{
  if (regFileID == SYS_STATUS_ID && regOffset == 0) {
    vdw.status &= ~regval;     /* write 1 to clear */
    return DWT_SUCCESS;
  }
  if (regFileID == SYS_MASK_ID && regOffset == 0) {
    uint32_t before = vdw.status;
    vdw.mask = regval;
    (void)before;              /* rising edge by unmasking is not modelled */
    return DWT_SUCCESS;
  }
  printf("vdw1000: unsupported write reg 0x%02x+%d\n", regFileID, regOffset);
  vdw.stats.unsupported++;
  return DWT_ERROR;
}
