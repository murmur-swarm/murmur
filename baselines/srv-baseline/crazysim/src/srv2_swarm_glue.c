/**
 * SRv2 on CrazySim, Stage 2: SRv2 ranges into Murmur's swarm app (estimator,
 * guidance and flight unchanged) through its external-source input
 * (murmurAppSetExternalSource, firmware/murmur_app in murmur-swarm/murmur).
 *
 * Range instants (measured in Stage 1, N = 2 and 6, ideal medium):
 *  - regular range from peer j: the distance at the previous message received
 *    from j (residual 0.4 cm = the int-cm truncation);
 *  - compensatory range: own last TX before that message (residual 1.2-1.7 cm
 *    at ~1 m/s; the candidate buffer makes the exact exchange vary).
 * Only effective ranges are used (a compensatory range right after another
 * one for the same peer repeats it, Lemma 1).
 *
 * Trailer on every SRv2 frame (added in srv2_adhoc.c after the SRv2 packet,
 * removed before SRv2 sees the frame; counted in the airtime):
 *   'S', sender (1..N), acc x/y/z int16 mm/s^2, acc_age u16 ms (window start =
 *   the sender's previous TX), nshare u8, nshare x (peer u8, cm u16, age u16 ms),
 *   trailer length u16.
 * The acceleration is the sender's mean world-frame acceleration since its
 * previous frame, held from that frame on (Murmur's R2 semantics). With
 * SRV2_SHARE=1 ("srv2-shared") the frame also carries the effective ranges the
 * sender computed since its previous frame, with their measurement ages;
 * SRV2_SHARE=0 ("srv2-local", SRv2 as published) carries none. Ages are
 * relative to the frame, so no common clock is needed.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "murmur_app.h"
#include "srv2_swarm_glue.h"

#define TR_TAG        0x53u              /* 'S' */
#define TR_FIXED      13u                /* tag, sender, acc 6, acc_age 2, nshare 1, length 2 */
#define TR_ENTRY      5u
#define SHARE_MAX     48
#define TX_HIST       16

static int on, share, me, n;
static uint32_t lastTxMs;                /* own previous TX (acceleration window start) */
static uint32_t txHist[TX_HIST];
static int txHead, txCount;
static uint32_t rxLast[SRV2_GLUE_MAX_ADDR + 1], rxPrev[SRV2_GLUE_MAX_ADDR + 1];
static uint8_t lastWasComp[SRV2_GLUE_MAX_ADDR + 1];
static struct { uint8_t peer; uint16_t cm; uint32_t tMs; } shareQ[SHARE_MAX];
static int shareN;
static uint32_t nOwn, nShared, nDropped, nTrailers;

/* Swarm time: firmware time minus SRV2_T0_MS (500 ms), the offset at which the
   Murmur ranging core starts its first cycle; the app's take-off sequence and
   run_swarm.py's scoring assume it (the barometer is not valid before ~1 s). */
static uint32_t t0Ms = 500;
static double tS(uint32_t ms) { return ((double)ms - (double)t0Ms) * 1e-3; }
static double nowS(void) { return tS(xTaskGetTickCount()); }

static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static int16_t clamp16(double v)
{
  if (!(v == v)) return 0;
  if (v > 32767.0) return 32767;
  if (v < -32767.0) return -32767;
  return (int16_t)lround(v);
}

/* ---- Murmur platform symbols the app references (no Murmur ranging core here) ---- */
void mu_plat_log(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vprintf(fmt, ap);
  va_end(ap);
  printf(" t_ms=%lu\n", (unsigned long)xTaskGetTickCount());
  fflush(stdout);
}
double mu_cycle_us(void) { return 0.0; }
double mu_response_offset_us(uint8_t initiator, uint8_t responder) { (void)initiator; (void)responder; return -1.0; }
double mu_report_build_offset_us(uint8_t addr) { (void)addr; return 0.0; }
double mu_baro_offset_us(void) { return 0.0; }

void srv2GlueInit(int meIndex, int nDrones, int shareRanges, double windowS, double closeLagS, uint32_t originMs)
{
  t0Ms = originMs;
  me = meIndex;
  n = nDrones;
  share = shareRanges;
  static murmur_app_ext_source_t src;
  src.now_s = nowS;
  src.window_s = windowS;
  src.close_lag_s = closeLagS;
  murmurAppSetExternalSource(&src);
  lastTxMs = xTaskGetTickCount();
  on = 1;
}

int srv2GlueActive(void) { return on; }

/* ---- events from the ranging wrapper's 1-ms task (RX before ranges of the same tick) ---- */
void srv2GlueOnTx(uint32_t tMs)
{
  if (!on) return;
  txHist[txHead] = tMs;
  txHead = (txHead + 1) % TX_HIST;
  if (txCount < TX_HIST) txCount++;
}

void srv2GlueOnRx(int peer, uint32_t tMs)
{
  if (!on || peer < 1 || peer > SRV2_GLUE_MAX_ADDR) return;
  rxPrev[peer] = rxLast[peer];
  rxLast[peer] = tMs;
}

/* own last TX strictly before t (0 if none) */
static uint32_t txBefore(uint32_t t)
{
  uint32_t best = 0;
  for (int i = 0; i < txCount; i++) {
    const uint32_t v = txHist[i];
    if (v < t && v > best) best = v;
  }
  return best;
}

void srv2GlueOnRange(int peer, int src, int cm, uint32_t tMs)
{
  (void)tMs;
  if (!on || peer < 1 || peer > n || peer == me + 1) return;
  if (src == 2) {
    if (lastWasComp[peer]) return;               /* stale repeat (Lemma 1) */
    lastWasComp[peer] = 1;
  } else {
    lastWasComp[peer] = 0;
  }
  if (cm <= 0 || rxPrev[peer] == 0) { nDropped++; return; }
  uint32_t inst = rxPrev[peer];
  if (src == 2) {
    const uint32_t t = txBefore(inst);
    if (t == 0) { nDropped++; return; }
    inst = t;
  }
  murmurAppExtRange(tS(inst), me, peer - 1, cm * 0.01);
  nOwn++;
  if (share) {
    taskENTER_CRITICAL();
    if (shareN < SHARE_MAX) {
      shareQ[shareN].peer = (uint8_t)peer;
      shareQ[shareN].cm = (uint16_t)cm;
      shareQ[shareN].tMs = inst;
      shareN++;
    }
    taskEXIT_CRITICAL();
  }
}

/* ---- trailer (UWB task) ---- */
uint16_t srv2GlueBuildTrailer(uint8_t *buf, uint16_t max)
{
  if (!on || max < TR_FIXED) return 0;
  const uint32_t now = xTaskGetTickCount();
  double acc[3];
  const int have = murmurAppExtTakeOwnSample(acc);
  const uint32_t ageAcc = now - lastTxMs;
  if (have) murmurAppExtSample(tS(lastTxMs), me, acc);   /* own copy: same semantics */
  lastTxMs = now;
  uint16_t k = 0;
  buf[k++] = TR_TAG;
  buf[k++] = (uint8_t)(me + 1);
  for (int i = 0; i < 3; i++) { put16(&buf[k], (uint16_t)clamp16(have ? 1000.0 * acc[i] : 0.0)); k += 2; }
  put16(&buf[k], have ? (ageAcc > 65000u ? 65000u : ageAcc) : 0xFFFFu); k += 2;
  const uint16_t nPos = k++;
  uint8_t cnt = 0;
  taskENTER_CRITICAL();
  for (int i = 0; i < shareN && k + TR_ENTRY + 2u <= max; i++) {
    const uint32_t age = now - shareQ[i].tMs;
    if (age > 65000u) continue;
    buf[k++] = shareQ[i].peer;
    put16(&buf[k], shareQ[i].cm); k += 2;
    put16(&buf[k], age); k += 2;
    cnt++;
  }
  shareN = 0;
  taskEXIT_CRITICAL();
  buf[nPos] = cnt;
  put16(&buf[k], (uint16_t)(k + 2u)); k += 2;
  nTrailers++;
  return k;
}

/* Splits a received frame: returns the SRv2 part's length (len if there is no trailer). */
uint16_t srv2GlueStripTrailer(const uint8_t *frame, uint16_t len)
{
  if (!on || len < TR_FIXED) return len;
  const uint16_t tl = get16(&frame[len - 2]);
  if (tl < TR_FIXED || tl > len) return len;
  const uint8_t *t = &frame[len - tl];
  if (t[0] != TR_TAG) return len;
  const uint32_t now = xTaskGetTickCount();
  const int from = t[1];
  if (from >= 1 && from <= n && from != me + 1) {
    const uint16_t ageAcc = get16(&t[8]);
    if (ageAcc != 0xFFFFu && ageAcc <= now) {
      double acc[3];
      for (int i = 0; i < 3; i++) acc[i] = (int16_t)get16(&t[2 + 2 * i]) * 1e-3;
      murmurAppExtSample(tS(now - ageAcc), from - 1, acc);
    }
    const uint8_t cnt = t[10];
    uint16_t k = 11;
    for (uint8_t e = 0; e < cnt && k + TR_ENTRY + 2u <= tl; e++, k += TR_ENTRY) {
      const int peer = t[k];
      const uint16_t cm = get16(&t[k + 1]);
      const uint16_t age = get16(&t[k + 3]);
      if (peer < 1 || peer > n || peer == from || age > now) continue;
      murmurAppExtRange(tS(now - age), from - 1, peer - 1, cm * 0.01);
      nShared++;
    }
  }
  return (uint16_t)(len - tl);
}

void srv2GlueLogStats(uint32_t tMs)
{
  if (!on) return;
  printf("SR GLUE own=%lu shared=%lu dropped=%lu trailers=%lu t_ms=%lu\n", (unsigned long)nOwn,
         (unsigned long)nShared, (unsigned long)nDropped, (unsigned long)nTrailers, (unsigned long)tMs);
}
