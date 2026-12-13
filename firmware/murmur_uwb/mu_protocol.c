/**
 * @file  mu_protocol.c
 * @brief Murmur UWB ranging core: interleaved DS-TWR with radio-anchored
 *        timing (R8) and holdover (R9).  See mu_protocol.h and the paper,
 *        Section IV-B.
 *
 * Ported from the BP-TWR-400 firmware (node_ranging.c, node_tdma.c,
 * node_main.c, node_common.c).  Kept unchanged: Algorithm 1
 * (ilv_schedule.c), the frame layouts of P, Q, G and D, the interleaved
 * exchange (sub-slot k, partial FINAL on a response-window timeout,
 * abandoned block without any RESPONSE), the asymmetric DS-TWR formula on
 * 32-bit stamps, and the diagnostic counters of the REPORT tail.
 *
 * Changed (R8): the MCU timer is gone.  Every transmission is a delayed TX at
 * a radio time anchored to the beacon's hardware timestamp T_b, Eq. (4):
 *     POLL of block s      T_b + (T_B + s T_blk)(1 + eta)
 *     REPORT of drone a    T_b + (T_B + (N-1) T_blk + (a-1) T_rep)(1 + eta)
 *     next BEACON (ref.)   T_b + T_cyc                 (reference clock)
 * RESPONSE k at POLL RX + k phase + resp_offset and FINAL at POLL TX +
 * C phase + final_offset, as before.  The MCU wakes up tx_prep_lead_us
 * before each of its own transmissions (mu_plat_alarm_at) and otherwise
 * only reacts to radio events, so no busy-wait remains.  eta is estimated
 * from successive beacon intervals.  The beacon payload adds a 16-bit cycle
 * ID (Table III).  R9: a drone that misses a beacon extrapolates T_b.
 * Distances are rounded to the nearest centimetre (the firmware truncated,
 * paper TODO R5).
 */
#include <math.h>
#include <stdio.h>
#include <stdbool.h>
#include <string.h>

#include "deca_types.h"
#include "deca_device_api.h"
#include "deca_regs.h"

#include "ilv_schedule.h"
#include "mu_app.h"
#include "mu_platform.h"
#include "mu_protocol.h"

/* ----------------------------------------------------------- app hooks */

__attribute__((weak)) void mu_app_on_cycle(uint16_t cycle_id, char src)
{
  (void)cycle_id; (void)src;
}
__attribute__((weak)) void mu_app_on_range(uint16_t cycle_id, uint8_t initiator, uint16_t cm)
{
  (void)cycle_id; (void)initiator; (void)cm;
}
__attribute__((weak)) uint8_t mu_app_report_extra(uint16_t cycle_id, uint8_t *buf, uint8_t max)
{
  (void)cycle_id; (void)buf; (void)max;
  return 0;
}
__attribute__((weak)) void mu_app_on_report(uint16_t cycle_id, uint8_t from, uint8_t count,
                                            const uint8_t *peers, const uint16_t *cm,
                                            const uint8_t *extra, uint8_t extra_len)
{
  (void)cycle_id; (void)from; (void)count; (void)peers; (void)cm; (void)extra; (void)extra_len;
}

/* ----------------------------------------------------------- constants */

#define TICKS_PER_US     63897.6                 /* 499.2 MHz x 128 / 1e6  */
#define MASK40           0xFFFFFFFFFFULL
#define UUS_TICKS        65536ULL                /* dwt_setrxtimeout unit  */
#define SPEED_OF_LIGHT   299702547.0             /* in air, as the firmware */

/* 802.15.4 header of the BP-TWR-400 firmware: data frame, PAN ID compression,
 * ACK request bit (unused), 16-bit addresses; then the payload. */
#define FC0              0x61u
#define FC1              0x88u
#define HDR_LEN          9u
#define FCS_LEN          2u
#define FRAME_LEN(p)     (HDR_LEN + (p) + FCS_LEN)
#define BCAST            0xFFFFu

/* Payload layouts (node_common.h / bphero_uwb.h of the BP-TWR-400 firmware) */
#define B_PAYLOAD_LEN    3u                      /* 'B', cycle ID (u16 LE) */
#define P_PAYLOAD_LEN    1u
#define Q_PAYLOAD_LEN    1u
#define G_HDR_LEN        4u                      /* 'G', init, mask, count */
#define TS_LEN           4u
#define G_POLLTX_IDX     G_HDR_LEN
#define G_RESP0_IDX      (G_POLLTX_IDX + TS_LEN)
#define G_FINALTX_IDX(c) (G_RESP0_IDX + TS_LEN * (c))
#define G_PAYLOAD_LEN(c) (G_FINALTX_IDX(c) + TS_LEN)
#define D_HDR_LEN        3u
#define D_ENTRY_LEN      3u
#define D_STATS_LEN      18u
#define D_STATS_EXTRA    10u

#define MAX_FRAME        127u

/* ----------------------------------------------------------- state */

typedef enum {
  RS_OFF = 0,
  RS_RX,              /* listening, nothing pending                        */
  RS_TX_BEACON,       /* delayed TX programmed / on air                    */
  RS_TX_POLL,
  RS_COLLECT,         /* initiator: response window open                   */
  RS_TX_FINAL,
  RS_TX_RESP,
  RS_TX_REPORT,
} radio_state_t;

typedef enum { TM_BEACON = 0, TM_POLL, TM_REPORT, TM_WATCH, TM_COUNT } timer_kind_t;

typedef struct {
  bool     active;
  int64_t  at;                         /* extended local DW time of the alarm */
  int64_t  target;                     /* TX RMARKER (TX timers)              */
} mu_timer_t;

static struct {
  mu_config_t cfg;
  uint8_t  cap;                        /* C = ceil(N/2)                       */
  uint8_t  sched[MU_MAX_NODES][2 + MU_MAX_CAP];
  int8_t   my_block;                   /* -1: sink                            */
  int8_t   resp_index[MU_MAX_NODES + 1]; /* my sub-slot in initiator i's block */
  int64_t  t_blk, t_cyc, t_b_off, t_rep, phase, resp_off, final_off, lead, watch;
  int64_t  alarm_slack;

  radio_state_t rs;
  int64_t  ext_ref;                    /* last known extended local time      */
  bool     ext_init;

  /* cycle */
  bool     have_cycle;
  uint16_t cycle_id;
  int64_t  t_b;                        /* beacon RMARKER (extended)           */
  int64_t  last_beacon_t_b;            /* last *received* beacon               */
  uint16_t last_beacon_id;
  bool     have_last_beacon;
  double   eta;                        /* clock rate vs reference, fraction   */
  mu_timer_t tm[TM_COUNT];

  /* initiator (n_ilv) */
  uint8_t  coll_expected, coll_received;
  uint16_t coll_mask;
  uint32_t coll_resp_rx32[MU_MAX_CAP];
  int64_t  poll_tx;                    /* extended                            */
  int64_t  window_end;

  /* responder */
  uint8_t  resp_init;                  /* initiator of the pending exchange   */
  uint8_t  resp_block;
  uint8_t  resp_k;
  bool     resp_valid;                 /* RESPONSE sent for resp_init          */
  uint64_t poll_rx40, resp_tx40;

  /* per-cycle row (responder ranges) and local table */
  uint16_t row_mask;
  uint16_t row_cm[MU_MAX_NODES];

  uint8_t  seq;
  uint8_t  txbuf[MAX_FRAME];
  mu_stats_t st;
} S;

/* ----------------------------------------------------------- time helpers */

static int64_t us_to_ticks(double us)
{
  return (int64_t)llround(us * TICKS_PER_US);
}

/* Extend a 40-bit time to the 64-bit timeline closest to ext_ref. */
static int64_t ext40(uint64_t t40)
{
  int64_t d = (int64_t)((t40 - (uint64_t)S.ext_ref) & MASK40);
  if (d >= (int64_t)(1ULL << 39)) {
    d -= (int64_t)(1ULL << 40);
  }
  return S.ext_ref + d;
}

static int64_t now_ext(void)
{
  uint64_t hi = dwt_readsystimestamphi32();
  if (!S.ext_init) {
    S.ext_init = true;
    S.ext_ref = (int64_t)(hi << 8);
  }
  int64_t t = ext40(hi << 8);
  S.ext_ref = t;
  return t;
}

static int64_t scaled(int64_t offset)
{
  return (int64_t)llround((double)offset * (1.0 + S.eta));
}

static uint64_t rd40(void (*rd)(uint8 *))
{
  uint8 b[5];
  uint64_t v = 0;
  rd(b);
  for (int i = 4; i >= 0; i--) {
    v = (v << 8) | b[i];
  }
  return v;
}

static void put32le(uint8_t *p, uint32_t v)
{
  for (int i = 0; i < 4; i++) {
    p[i] = (uint8_t)(v >> (8 * i));
  }
}

static uint32_t get32le(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put16be(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v >> 8);
  p[1] = (uint8_t)v;
}

/* ----------------------------------------------------------- timers */

static void arm_earliest(void)
{
  int best = -1;
  for (int k = 0; k < TM_COUNT; k++) {
    if (S.tm[k].active && (best < 0 || S.tm[k].at < S.tm[best].at)) {
      best = k;
    }
  }
  if (best < 0) {
    mu_plat_alarm_cancel();
  } else {
    mu_plat_alarm_at((uint64_t)S.tm[best].at & MASK40);
  }
}

static void timer_set(timer_kind_t k, int64_t at, int64_t target)
{
  S.tm[k].active = true;
  S.tm[k].at = at;
  S.tm[k].target = target;
}

static void timer_clear(timer_kind_t k)
{
  S.tm[k].active = false;
}

/* ----------------------------------------------------------- radio helpers */

static void rx_on(uint16_t timeout_uus)
{
  dwt_forcetrxoff();
  dwt_setrxtimeout(timeout_uus);
  dwt_rxenable(0);
}

static void listen(void)
{
  S.rs = RS_RX;
  rx_on(0);
}

static uint16_t window_remaining_uus(void)
{
  int64_t rem = S.window_end - now_ext();
  if (rem <= 0) {
    return 0;
  }
  rem /= (int64_t)UUS_TICKS;
  return rem > 0xFFFF ? 0xFFFFu : (rem == 0 ? 1u : (uint16_t)rem);
}

static size_t build_header(uint16_t dst)
{
  uint8_t *f = S.txbuf;
  f[0] = FC0;
  f[1] = FC1;
  f[2] = S.seq++;
  f[3] = (uint8_t)(MU_PAN_ID & 0xFF);
  f[4] = (uint8_t)(MU_PAN_ID >> 8);
  f[5] = (uint8_t)(dst & 0xFF);
  f[6] = (uint8_t)(dst >> 8);
  f[7] = S.cfg.my_addr;
  f[8] = 0;
  return HDR_LEN;
}

/* Delayed TX whose TX timestamp is (within 8 ns) @p target, extended time.
 * All anchors are timestamps, i.e. antenna times (Eq. (4)), so the chip is
 * programmed with target - TX antenna delay; it reports the programmed time
 * with the low 9 bits cleared + the antenna delay.  Returns false if the chip
 * refused (late); otherwise *stamp (if given) is that TX stamp.  Turns the
 * receiver off (half duplex). */
static bool tx_delayed(uint16_t frame_len, int64_t target, int64_t *stamp)
{
  uint32_t hi = (uint32_t)(((uint64_t)(target - S.cfg.tx_ant_dly) & MASK40) >> 8);
  dwt_forcetrxoff();
  dwt_writetxdata(frame_len, S.txbuf, 0);
  dwt_writetxfctrl(frame_len, 0);
  dwt_setdelayedtrxtime(hi);
  if (dwt_starttx(DWT_START_TX_DELAYED) != DWT_SUCCESS) {
    S.st.late_tx++;
    return false;
  }
  if (stamp != NULL) {
    *stamp = ext40(((uint64_t)(hi & 0xFFFFFFFEUL)) << 8) + S.cfg.tx_ant_dly;
  }
  return true;
}

/* ----------------------------------------------------------- schedule */

static const uint8_t *block_responders(uint8_t blk) { return &S.sched[blk][2]; }
static uint8_t block_count(uint8_t blk) { return S.sched[blk][1]; }
static uint8_t block_initiator(uint8_t blk) { return S.sched[blk][0]; }

static int find_block(uint8_t initiator)
{
  for (uint8_t s = 0; s < S.cfg.node_count - 1; s++) {
    if (block_initiator(s) == initiator) {
      return s;
    }
  }
  return -1;
}

/* ----------------------------------------------------------- cycle */

static void log_stat(void)
{
  mu_plat_log("MU STAT id=%u P=%u A=%u F=%u H=%u B=%u Pr=%u As=%u Fr=%u Mt=%u pg=%u ew=%u hold=%u "
              "late=%u/%u/%u/%u/%u rxerr=%u rxto=%u stray=%u rep=%u rng=%u",
              S.cycle_id, S.st.poll_sent, S.st.resp_received, S.st.final_sent, S.st.late_tx,
              S.st.beacon_received, S.st.poll_received, S.st.resp_sent, S.st.final_received,
              S.st.report_sent, S.st.partial_g, S.st.empty_window, S.st.holdover,
              S.st.late_beacon, S.st.late_poll, S.st.late_resp, S.st.late_final, S.st.late_report,
              S.st.rx_errors, S.st.rx_timeouts, S.st.stray, S.st.reports_received, S.st.ranges);
}

static void start_cycle(int64_t t_b, uint16_t id, char src)
{
  S.have_cycle = true;
  S.t_b = t_b;
  S.cycle_id = id;
  S.row_mask = 0;
  S.coll_expected = 0;
  mu_plat_log("MU CYC id=%u tb=%010llx src=%c eta_ppm=%.3f", id,
              (unsigned long long)((uint64_t)t_b & MASK40), src, S.eta * 1e6);
  if ((id % 50u) == 0u) {
    log_stat();
  }
  mu_app_on_cycle(id, src);

  /* An unfinished role of the previous cycle must not leak into this one. */
  if (S.rs == RS_COLLECT) {
    S.st.stray++;
    listen();
  }

  if (S.my_block >= 0) {
    int64_t target = t_b + scaled(S.t_b_off + S.my_block * S.t_blk);
    timer_set(TM_POLL, target - S.lead, target);
  }
  int64_t rep = t_b + scaled(S.t_b_off + (S.cfg.node_count - 1) * S.t_blk
                             + (int64_t)(S.cfg.my_addr - 1) * S.t_rep);
  timer_set(TM_REPORT, rep - S.lead, rep);

  if (S.cfg.my_addr == MU_TIMING_REF_ADDR) {
    int64_t next = t_b + S.t_cyc;
    timer_set(TM_BEACON, next - S.lead, next);
  } else if (S.cfg.holdover) {
    timer_set(TM_WATCH, t_b + scaled(S.t_cyc) + S.watch, 0);
  }
  arm_earliest();
}

/* ----------------------------------------------------------- transmissions */

static void send_beacon(int64_t target)
{
  uint16_t id = (uint16_t)(S.have_cycle ? S.cycle_id + 1u : 0u);
  size_t n = build_header(BCAST);
  S.txbuf[n++] = 'B';
  S.txbuf[n++] = (uint8_t)(id & 0xFF);
  S.txbuf[n++] = (uint8_t)(id >> 8);
  if (!tx_delayed(FRAME_LEN(B_PAYLOAD_LEN), target, NULL)) {
    S.st.late_beacon++;
    mu_plat_log("MU EVT id=%u ev=late_beacon", S.cycle_id);
    /* keep the period: next cycle that is still ahead of us */
    int64_t next = target + S.t_cyc;
    int64_t now = now_ext();
    while (next - S.lead <= now) {
      next += S.t_cyc;
    }
    timer_set(TM_BEACON, next - S.lead, next);
    S.cycle_id = id;
    listen();
    return;
  }
  S.rs = RS_TX_BEACON;
}

static void send_poll(int64_t target)
{
  size_t n = build_header(BCAST);
  S.txbuf[n++] = 'P';
  S.coll_expected = block_count((uint8_t)S.my_block);
  S.coll_received = 0;
  S.coll_mask = 0;
  memset(S.coll_resp_rx32, 0, sizeof(S.coll_resp_rx32));
  if (!tx_delayed(FRAME_LEN(P_PAYLOAD_LEN), target, NULL)) {
    S.st.late_poll++;
    S.coll_expected = 0;
    mu_plat_log("MU EVT id=%u ev=late_poll", S.cycle_id);
    listen();
    return;
  }
  S.st.poll_sent++;
  S.rs = RS_TX_POLL;
}

static void send_final(void)
{
  uint8_t c = S.cap;
  int64_t target = S.poll_tx + c * S.phase + S.final_off;
  uint32_t hi = (uint32_t)(((uint64_t)(target - S.cfg.tx_ant_dly) & MASK40) >> 8);
  int64_t final_tx = ext40(((uint64_t)(hi & 0xFFFFFFFEUL)) << 8) + S.cfg.tx_ant_dly;  /* = TX stamp */
  size_t n = build_header(BCAST);
  uint8_t *p = &S.txbuf[n];
  p[0] = 'G';
  p[1] = S.cfg.my_addr;
  p[2] = (uint8_t)(S.coll_mask & 0xFF);
  p[3] = S.coll_expected;
  put32le(&p[G_POLLTX_IDX], (uint32_t)S.poll_tx);
  for (uint8_t k = 0; k < c; k++) {
    put32le(&p[G_RESP0_IDX + TS_LEN * k], S.coll_resp_rx32[k]);
  }
  put32le(&p[G_FINALTX_IDX(c)], (uint32_t)final_tx);
  if (!tx_delayed(FRAME_LEN(G_PAYLOAD_LEN(c)), target, NULL)) {
    S.st.late_final++;
    mu_plat_log("MU EVT id=%u ev=late_final", S.cycle_id);
    S.coll_expected = 0;
    listen();
    return;
  }
  S.rs = RS_TX_FINAL;
}

static void close_window(void)
{
  if (S.coll_received > 0) {
    if (S.coll_received < S.coll_expected) {
      S.st.partial_g++;
      mu_plat_log("MU EVT id=%u ev=partial_g mask=%02x", S.cycle_id, S.coll_mask);
    }
    send_final();
  } else {
    S.st.empty_window++;
    mu_plat_log("MU EVT id=%u ev=empty_window", S.cycle_id);
    S.coll_expected = 0;
    listen();
  }
}

static void send_report(int64_t target)
{
  size_t n = build_header(BCAST);
  uint8_t *p = &S.txbuf[n];
  uint8_t count = 0;
  char list[MU_MAX_NODES * 12];
  size_t ll = 0;
  list[0] = '\0';
  p[0] = 'D';
  p[1] = S.cfg.my_addr;
  for (uint8_t idx = 0; idx < S.cfg.node_count; idx++) {
    if (!(S.row_mask & (1u << idx))) {
      continue;
    }
    uint8_t off = (uint8_t)(D_HDR_LEN + D_ENTRY_LEN * count);
    p[off] = (uint8_t)(idx + 1);
    put16be(&p[off + 1], S.row_cm[idx]);
    count++;
    ll += (size_t)MU_SNPRINTF(&list[ll], sizeof(list) - ll, "%s%u:%u", ll ? "," : "",
                           (unsigned)(idx + 1), (unsigned)S.row_cm[idx]);
  }
  p[2] = count;
  uint16_t plen = (uint16_t)(D_HDR_LEN + D_ENTRY_LEN * count);
  if (S.cfg.diag_stats) {
    uint8_t *st = &p[plen];
    const uint16_t v[9] = {S.st.poll_sent, S.st.resp_received, S.st.final_sent, S.st.late_tx,
                           S.st.beacon_received, S.st.poll_received, S.st.resp_sent,
                           S.st.final_received, S.st.report_sent};
    for (int i = 0; i < 9; i++) {
      put16be(&st[2 * i], v[i]);
    }
    put16be(&st[D_STATS_LEN + 0], S.st.partial_g);
    put16be(&st[D_STATS_LEN + 2], S.st.empty_window);
    memset(&st[D_STATS_LEN + 4], 0, 6);      /* fault PC and count: none in SITL */
    plen += D_STATS_LEN + D_STATS_EXTRA;
  }
  {
    uint8_t room = (uint8_t)(MAX_FRAME - FRAME_LEN(plen));
    if (room > MU_APP_EXTRA_MAX) {
      room = MU_APP_EXTRA_MAX;
    }
    uint8_t extra = mu_app_report_extra(S.cycle_id, &p[plen], room);
    uint8_t peers[MU_MAX_NODES];
    uint16_t cms[MU_MAX_NODES];
    for (uint8_t e = 0; e < count; e++) {
      peers[e] = p[D_HDR_LEN + D_ENTRY_LEN * e];
      cms[e] = (uint16_t)((p[D_HDR_LEN + D_ENTRY_LEN * e + 1] << 8) | p[D_HDR_LEN + D_ENTRY_LEN * e + 2]);
    }
    mu_app_on_report(S.cycle_id, S.cfg.my_addr, count, peers, cms, &p[plen], extra);
    plen = (uint16_t)(plen + extra);
  }
  /* Own row reaches the own estimator without the radio. */
  mu_plat_log("MU REP id=%u from=%u n=%u e=%s", S.cycle_id, S.cfg.my_addr, count, list);
  if (!tx_delayed((uint16_t)FRAME_LEN(plen), target, NULL)) {
    S.st.late_report++;
    mu_plat_log("MU EVT id=%u ev=late_report", S.cycle_id);
    listen();
    return;
  }
  S.rs = RS_TX_REPORT;
}

/* ----------------------------------------------------------- reception */

static void on_beacon(const uint8_t *f, uint16_t len, uint64_t rx40)
{
  if (S.cfg.my_addr == MU_TIMING_REF_ADDR || f[7] != MU_TIMING_REF_ADDR || len < FRAME_LEN(B_PAYLOAD_LEN)) {
    return;
  }
  uint16_t id = (uint16_t)(f[10] | (f[11] << 8));
  int64_t t_b = ext40(rx40);
  S.st.beacon_received++;
  /* eta from successive beacons: the reference sends every T_cyc of its clock */
  if (S.have_last_beacon) {
    uint16_t dk = (uint16_t)(id - S.last_beacon_id);
    if (dk >= 1u && dk <= 20u) {
      double est = (double)(t_b - S.last_beacon_t_b) / ((double)dk * (double)S.t_cyc) - 1.0;
      double lim = S.cfg.max_eta_ppm * 1e-6;
      if (fabs(est) <= lim) {
        S.eta = est;
      }
    }
  }
  S.have_last_beacon = true;
  S.last_beacon_t_b = t_b;
  S.last_beacon_id = id;
  timer_clear(TM_WATCH);
  start_cycle(t_b, id, 'B');
}

static void on_poll(const uint8_t *f, uint64_t rx40)
{
  uint8_t init = f[7];
  if (init == 0 || init > S.cfg.node_count) {
    return;
  }
  int8_t k = S.resp_index[init];
  if (k < 0) {
    return;                                   /* not a responder of this block */
  }
  S.st.poll_received++;
  int blk = find_block(init);
  int64_t target = ext40(rx40) + (int64_t)k * S.phase + S.resp_off;
  size_t n = build_header((uint16_t)init);
  S.txbuf[n++] = 'Q';
  S.resp_valid = false;
  if (!tx_delayed(FRAME_LEN(Q_PAYLOAD_LEN), target, NULL)) {
    S.st.late_resp++;
    mu_plat_log("MU EVT id=%u ev=late_resp i=%u k=%d lead_us=%.1f", S.cycle_id, init, k,
                (double)(target - now_ext()) / TICKS_PER_US);
    listen();
    return;
  }
  S.resp_init = init;
  S.resp_block = (uint8_t)blk;
  S.resp_k = (uint8_t)k;
  S.poll_rx40 = rx40;
  S.rs = RS_TX_RESP;
}

static void on_response(const uint8_t *f, uint64_t rx40)
{
  if (S.rs != RS_COLLECT) {
    return;
  }
  const uint8_t *resp = block_responders((uint8_t)S.my_block);
  for (uint8_t k = 0; k < S.coll_expected; k++) {
    if (resp[k] == f[7]) {
      if (!(S.coll_mask & (1u << k))) {
        S.coll_resp_rx32[k] = (uint32_t)rx40;
        S.coll_mask |= (uint16_t)(1u << k);
        S.coll_received++;
        S.st.resp_received++;
      }
      break;
    }
  }
}

/* Received level of the frame just received [dBm]: DW1000 user manual 4.7.2,
   RSL = 10 log10(C 2^17 / N^2) - A (64 MHz PRF: A = 121.74), with the manual's
   correction of the estimate above -88 dBm (slope 1 + 1.1667). */
static double rx_level_dbm(void)
{
  dwt_rxdiag_t dg;
  dwt_readdiagnostics(&dg);
  double c = dg.maxGrowthCIR > 0 ? (double)dg.maxGrowthCIR : 1.0;
  double n = dg.rxPreamCount > 0 ? (double)dg.rxPreamCount : 1.0;
  double raw = 10.0 * log10(c * 131072.0 / (n * n)) - 121.74;
  const double k = 1.1667;
  return raw <= -88.0 ? raw : raw * (1.0 + k) + 88.0 * k;
}

/* Range bias versus received level, Decawave APS011 (channel 2, 64 MHz PRF);
   the same table as simulator/core/uwb_link.py. Clamped at the ends. */
static double aps011_bias_m(double rsl)
{
  static const double L[9] = { -93.0, -89.0, -85.0, -81.0, -77.0, -73.0, -69.0, -65.0, -61.0 };
  static const double B[9] = { 0.081, 0.071, 0.049, 0.035, 0.0, -0.051, -0.082, -0.100, -0.110 };
  if (rsl <= L[0]) return B[0];
  if (rsl >= L[8]) return B[8];
  int i = 0;
  while (rsl > L[i + 1]) i++;
  return B[i] + (B[i + 1] - B[i]) * (rsl - L[i]) / (L[i + 1] - L[i]);
}

static void on_final(const uint8_t *f, uint16_t len, uint64_t rx40)
{
  uint8_t init = f[HDR_LEN + 1];
  uint8_t mask = f[HDR_LEN + 2];
  S.st.final_received++;
  if (init == 0 || init > S.cfg.node_count || S.resp_index[init] < 0) {
    return;
  }
  if (len < FRAME_LEN(G_PAYLOAD_LEN(S.cap))) {
    return;
  }
  int8_t k = S.resp_index[init];
  if (!(mask & (1u << k))) {
    return;                                    /* initiator missed my RESPONSE */
  }
  if (!S.resp_valid || S.resp_init != init) {
    return;                                    /* I did not answer this POLL */
  }
  S.resp_valid = false;
  const uint8_t *p = &f[HDR_LEN];
  uint32_t poll_tx = get32le(&p[G_POLLTX_IDX]);
  uint32_t resp_rx = get32le(&p[G_RESP0_IDX + TS_LEN * k]);
  uint32_t final_tx = get32le(&p[G_FINALTX_IDX(S.cap)]);
  /* Eq. (5), modulo 2^32 */
  double Ra = (double)(uint32_t)(resp_rx - poll_tx);
  double Rb = (double)(uint32_t)((uint32_t)rx40 - (uint32_t)S.resp_tx40);
  double Da = (double)(uint32_t)(final_tx - resp_rx);
  double Db = (double)(uint32_t)((uint32_t)S.resp_tx40 - (uint32_t)S.poll_rx40);
  double tof_ticks = (Ra * Rb - Da * Db) / (Ra + Rb + Da + Db);    /* Eq. (6) */
  double d = tof_ticks * DWT_TIME_UNITS * SPEED_OF_LIGHT;
  double rsl = rx_level_dbm();                 /* of the FINAL just received */
  if (S.cfg.rsl_bias_correct) {
    d -= aps011_bias_m(rsl);
  }
  long cm = lround(d * 100.0);
  if (cm < 0) {
    cm = 0;
  }
  if (cm > 0xFFFF) {
    cm = 0xFFFF;
  }
  uint8_t idx = (uint8_t)(init - 1);
  S.row_cm[idx] = (uint16_t)cm;
  S.row_mask |= (uint16_t)(1u << idx);
  S.st.ranges++;
  mu_app_on_range(S.cycle_id, init, (uint16_t)cm);
  mu_plat_log("MU RNG id=%u blk=%u i=%u j=%u d_mm=%.2f cm=%ld rsl=%.1f tq=%010llx", S.cycle_id,
              (unsigned)(S.resp_block + 1), init, S.cfg.my_addr, d * 1000.0, cm, rsl,
              (unsigned long long)(S.resp_tx40 & MASK40));
}

static void on_report(const uint8_t *f, uint16_t len)
{
  const uint8_t *p = &f[HDR_LEN];
  uint8_t src = p[1];
  uint8_t count = p[2];
  if (src == 0 || src > S.cfg.node_count || count > S.cfg.node_count - 1) {
    return;
  }
  uint16_t need = (uint16_t)(D_HDR_LEN + D_ENTRY_LEN * count);
  if (S.cfg.diag_stats) {
    need += D_STATS_LEN + D_STATS_EXTRA;
  }
  if (len < FRAME_LEN(need)) {
    return;
  }
  char list[MU_MAX_NODES * 12];
  size_t ll = 0;
  uint8_t peers[MU_MAX_NODES];
  uint16_t cms[MU_MAX_NODES];
  list[0] = '\0';
  for (uint8_t e = 0; e < count; e++) {
    uint8_t off = (uint8_t)(D_HDR_LEN + D_ENTRY_LEN * e);
    uint8_t peer = p[off];
    uint16_t cm = (uint16_t)((p[off + 1] << 8) | p[off + 2]);
    peers[e] = peer;
    cms[e] = cm;
    ll += (size_t)MU_SNPRINTF(&list[ll], sizeof(list) - ll, "%s%u:%u", ll ? "," : "", peer, cm);
  }
  S.st.reports_received++;
  {
    uint16_t std_len = (uint16_t)FRAME_LEN(need);
    uint8_t extra = (uint8_t)(len > std_len ? len - std_len : 0u);
    if (extra > MU_APP_EXTRA_MAX) {
      extra = MU_APP_EXTRA_MAX;
    }
    mu_app_on_report(S.cycle_id, src, count, peers, cms, &p[need], extra);
  }
  mu_plat_log("MU REP id=%u from=%u n=%u e=%s", S.cycle_id, src, count, list);
}

static void on_rx_good(void)
{
  uint8_t f[MAX_FRAME];
  uint16_t len = (uint16_t)(dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023);
  uint64_t rx40 = rd40(dwt_readrxtimestamp);
  if (len > sizeof(f)) {
    len = sizeof(f);
  }
  dwt_readrxdata(f, len, 0);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_GOOD);
  if (len < FRAME_LEN(1) || f[0] != FC0 || f[1] != FC1) {
    return;
  }
  switch (f[HDR_LEN]) {
    case 'B': on_beacon(f, len, rx40); break;
    case 'P':
      if (f[5] == 0xFF && f[6] == 0xFF) {
        on_poll(f, rx40);
      }
      break;
    case 'Q': on_response(f, rx40); break;
    case 'G': on_final(f, len, rx40); break;
    case 'D': on_report(f, len); break;
    default: break;
  }
}

/* After any reception: put the receiver back according to the state. */
static void rearm_rx(void)
{
  if (S.rs == RS_COLLECT) {
    if (S.coll_received >= S.coll_expected) {
      send_final();                         /* all RESPONSEs in */
      return;
    }
    uint16_t rem = window_remaining_uus();
    if (rem == 0) {
      close_window();
    } else {
      rx_on(rem);
    }
  } else if (S.rs == RS_RX) {
    rx_on(0);
  }
  /* a delayed TX is pending: the receiver stays off */
}

static void on_tx_done(void)
{
  uint64_t tx40 = rd40(dwt_readtxtimestamp);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_TX);
  switch (S.rs) {
    case RS_TX_BEACON:
      S.st.beacon_sent++;
      start_cycle(ext40(tx40), (uint16_t)(S.have_cycle ? S.cycle_id + 1u : 0u), 'T');
      listen();
      break;
    case RS_TX_POLL:
      S.poll_tx = ext40(tx40);
      S.window_end = S.poll_tx + S.cap * S.phase;
      S.rs = RS_COLLECT;
      rearm_rx();
      break;
    case RS_TX_FINAL:
      S.st.final_sent++;
      S.coll_expected = 0;
      listen();
      break;
    case RS_TX_RESP:
      S.resp_tx40 = tx40;
      S.resp_valid = true;
      S.st.resp_sent++;
      listen();
      break;
    case RS_TX_REPORT:
      S.st.report_sent++;
      listen();
      break;
    default:
      listen();
      break;
  }
}

/* ----------------------------------------------------------- public API */

void mu_timing_preset(mu_timing_preset_t preset, uint8_t node_count, mu_timing_t *t)
{
  int c = (node_count + 1) / 2;
  if (preset == MU_TIMING_FIRMWARE) {
    double need_ms = ceil((c + 2) * (1.667 + 0.15) / 0.5) * 0.5;
    double slot_ms = need_ms > 10.0 ? need_ms : 10.0;
    double block_ms = slot_ms + 5.0;
    t->slot_us = slot_ms * 1000.0;
    t->guard_us = 5000.0;
    t->beacon_us = block_ms * 1000.0;
    t->report_us = floor(block_ms / 2.0) * 1000.0;
    t->phase_us = floor(slot_ms * 1000.0 / (c + 2));
    t->resp_offset_us = 1000.0;
    t->final_offset_us = 1667.0;
  } else {
    t->phase_us = 1000.0;
    t->slot_us = (c + 2) * 1000.0;
    t->guard_us = 500.0;
    t->beacon_us = 2000.0;
    t->report_us = 3500.0;
    t->resp_offset_us = 850.0;
    t->final_offset_us = 850.0;
  }
}

void mu_config_defaults(mu_config_t *cfg)
{
  cfg->holdover = 1;
  cfg->diag_stats = 1;
  cfg->rsl_bias_correct = 1;
  cfg->tx_ant_dly = 0;
  cfg->tx_prep_lead_us = 800.0;
  cfg->beacon_watch_us = 1000.0;
  cfg->max_eta_ppm = 100.0;
  cfg->first_beacon_delay_us = 500000u;
}

int mu_init(const mu_config_t *cfg)
{
  uint8_t scratch[MU_MAX_NODES * MU_MAX_NODES];
  memset(&S, 0, sizeof(S));
  S.cfg = *cfg;
  uint8_t n = cfg->node_count;
  if (n < 2 || n > MU_MAX_NODES || cfg->my_addr < 1 || cfg->my_addr > n) {
    return -1;
  }
  S.cap = (uint8_t)((n + 1) / 2);
  if (ilv_schedule_build(n, &S.sched[0][0], sizeof(S.sched), (uint8_t)(2 + MU_MAX_CAP),
                         scratch, sizeof(scratch)) != ILV_SCHEDULE_OK) {
    return -2;
  }
  S.my_block = -1;
  for (int i = 0; i <= MU_MAX_NODES; i++) {
    S.resp_index[i] = -1;
  }
  for (uint8_t s = 0; s < n - 1; s++) {
    if (block_initiator(s) == cfg->my_addr) {
      S.my_block = (int8_t)s;
    }
    for (uint8_t k = 0; k < block_count(s); k++) {
      if (block_responders(s)[k] == cfg->my_addr) {
        S.resp_index[block_initiator(s)] = (int8_t)k;
      }
    }
  }
  const mu_timing_t *t = &cfg->timing;
  /* The C + 2 phases must fit the active slot (build-time check of node_tdma.c). */
  if ((S.cap + 2) * t->phase_us > t->slot_us + 1e-6) {
    return -3;
  }
  S.t_blk = us_to_ticks(t->slot_us + t->guard_us);
  S.t_b_off = us_to_ticks(t->beacon_us);
  S.t_rep = us_to_ticks(t->report_us);
  S.t_cyc = us_to_ticks(t->beacon_us + (n - 1) * (t->slot_us + t->guard_us) + n * t->report_us);
  S.phase = us_to_ticks(t->phase_us);
  S.resp_off = us_to_ticks(t->resp_offset_us);
  S.final_off = us_to_ticks(t->final_offset_us);
  S.lead = us_to_ticks(cfg->tx_prep_lead_us);
  S.watch = us_to_ticks(cfg->beacon_watch_us);
  S.alarm_slack = us_to_ticks(5.0);

  /* Schedule summary for the log. Each append is clamped: snprintf returns
   * the untruncated length, so an unclamped offset can run past the buffer
   * (seen at N=12 with a 160-byte line: stack smashing). */
  char line[256];
  size_t ll = 0;
  line[0] = '\0';
  for (uint8_t s = 0; s < n - 1 && ll < sizeof(line) - 1; s++) {
    int w = MU_SNPRINTF(&line[ll], sizeof(line) - ll, "%s%u>", s ? " " : "", block_initiator(s));
    if (w > 0) ll += (size_t)w;
    if (ll > sizeof(line) - 1) ll = sizeof(line) - 1;
    for (uint8_t k = 0; k < block_count(s) && ll < sizeof(line) - 1; k++) {
      w = MU_SNPRINTF(&line[ll], sizeof(line) - ll, "%s%u", k ? "," : "", block_responders(s)[k]);
      if (w > 0) ll += (size_t)w;
      if (ll > sizeof(line) - 1) ll = sizeof(line) - 1;
    }
  }
  mu_plat_log("MU INIT addr=%u N=%u C=%u Tcyc_us=%.1f blk_us=%.1f phase_us=%.1f holdover=%u sched=%s",
              cfg->my_addr, n, S.cap,
              t->beacon_us + (n - 1) * (t->slot_us + t->guard_us) + n * t->report_us,
              t->slot_us + t->guard_us, t->phase_us, cfg->holdover, line);

  dwt_setinterrupt(DWT_INT_TFRS | DWT_INT_RFCG | DWT_INT_RFCE | DWT_INT_RFSL | DWT_INT_RPHE
                   | DWT_INT_SFDT | DWT_INT_RFTO | DWT_INT_ARFE, 1);
  return 0;
}

void mu_set_rsl_bias_correct(uint8_t on)
{
  S.cfg.rsl_bias_correct = on ? 1u : 0u;   /* single byte, read once per FINAL */
}

void mu_start(void)
{
  now_ext();
  listen();
  if (S.cfg.my_addr == MU_TIMING_REF_ADDR) {
    int64_t first = now_ext() + us_to_ticks(S.cfg.first_beacon_delay_us);
    timer_set(TM_BEACON, first - S.lead, first);
    arm_earliest();
  }
}

void mu_on_alarm(void)
{
  /* SYS_TIME reads drop the low 8 bits (4 ns) and a platform timer may fire
   * a little early: timers within ALARM_SLACK count as due. */
  int64_t now = now_ext() + S.alarm_slack;
  for (;;) {
    int best = -1;
    for (int k = 0; k < TM_COUNT; k++) {
      if (S.tm[k].active && S.tm[k].at <= now && (best < 0 || S.tm[k].at < S.tm[best].at)) {
        best = k;
      }
    }
    if (best < 0) {
      break;
    }
    mu_timer_t tm = S.tm[best];
    timer_clear((timer_kind_t)best);
    switch ((timer_kind_t)best) {
      case TM_BEACON:
        send_beacon(tm.target);
        break;
      case TM_POLL:
        if (S.rs == RS_RX) {
          send_poll(tm.target);
        } else {
          S.st.stray++;
          mu_plat_log("MU EVT id=%u ev=busy_poll rs=%d", S.cycle_id, (int)S.rs);
        }
        break;
      case TM_REPORT:
        if (S.rs == RS_RX) {
          send_report(tm.target);
        } else {
          S.st.stray++;
          mu_plat_log("MU EVT id=%u ev=busy_report rs=%d", S.cycle_id, (int)S.rs);
        }
        break;
      case TM_WATCH: {
        /* R9 holdover: no beacon within the watch window -> extrapolate. */
        S.st.holdover++;
        int64_t t_b = S.t_b + scaled(S.t_cyc);
        mu_plat_log("MU EVT id=%u ev=holdover", (unsigned)(uint16_t)(S.cycle_id + 1u));
        start_cycle(t_b, (uint16_t)(S.cycle_id + 1u), 'H');
        break;
      }
      default:
        break;
    }
  }
  arm_earliest();
}

void mu_on_irq(void)
{
  uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
  now_ext();
  if (st & SYS_STATUS_TXFRS) {
    on_tx_done();
  }
  if (st & SYS_STATUS_RXFCG) {
    on_rx_good();
    rearm_rx();
  } else if (st & (SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXRFTO)) {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXRFTO);
    if (st & SYS_STATUS_RXRFTO) {
      S.st.rx_timeouts++;
      if (S.rs == RS_COLLECT) {
        close_window();                     /* response window deadline */
        arm_earliest();
        return;
      }
    } else {
      S.st.rx_errors++;
    }
    rearm_rx();
  }
  arm_earliest();
}

const mu_stats_t *mu_stats(void)
{
  return &S.st;
}

/* ----------------------------------------------------------- schedule accessors */

double mu_cycle_us(void)
{
  const mu_timing_t *t = &S.cfg.timing;
  return t->beacon_us + (S.cfg.node_count - 1) * (t->slot_us + t->guard_us)
         + S.cfg.node_count * t->report_us;
}

double mu_response_offset_us(uint8_t initiator, uint8_t responder)
{
  const mu_timing_t *t = &S.cfg.timing;
  int blk = find_block(initiator);
  if (blk < 0) {
    return -1.0;
  }
  for (uint8_t k = 0; k < block_count((uint8_t)blk); k++) {
    if (block_responders((uint8_t)blk)[k] == responder) {
      return t->beacon_us + blk * (t->slot_us + t->guard_us) + t->resp_offset_us + k * t->phase_us;
    }
  }
  return -1.0;
}

double mu_baro_offset_us(void)
{
  const mu_timing_t *t = &S.cfg.timing;
  return t->beacon_us + 0.5 * (S.cfg.node_count - 1) * (t->slot_us + t->guard_us);
}

double mu_report_build_offset_us(uint8_t addr)
{
  const mu_timing_t *t = &S.cfg.timing;
  return t->beacon_us + (S.cfg.node_count - 1) * (t->slot_us + t->guard_us)
         + (addr - 1) * t->report_us - S.cfg.tx_prep_lead_us;
}
