/**
 * @file  mu_protocol.h
 * @brief Murmur UWB ranging core (interleaved DS-TWR, radio-anchored).
 *
 * Event driven and single threaded: the platform calls the mu_on_* functions
 * from one task.  The DW1000 must be initialised and configured (channel,
 * PRF, preamble, data rate, antenna delays, PAN ID, short address = my_addr,
 * data-frame filtering) before mu_init(); the core sets the interrupt mask.
 *
 * Log lines (mu_plat_log), for analysis:
 *   MU CYC  id=<cycle> tb=<40-bit hex> src=<B|H|T> eta_ppm=<estimate>
 *           B: beacon received, H: holdover, T: sent (timing reference)
 *   MU RNG  id=<cycle> blk=<block> i=<initiator> j=<me> d_mm=<range>
 *           cm=<shared value> tq=<RESPONSE TX stamp, hex>
 *   MU REP  id=<cycle> from=<sender> n=<entries> e=<peer:cm,...>
 *           (also for the own report: from=<me>)
 *   MU EVT  id=<cycle> ev=<event> [detail]
 *   MU STAT id=<cycle> P= A= F= H= B= Pr= As= Fr= Mt= pg= ew= hold= late=
 */
#ifndef MU_PROTOCOL_H
#define MU_PROTOCOL_H

#include <stdint.h>
#include "mu_config.h"

/** Validate @p cfg, build and validate the schedule (Algorithm 1).
 *  Returns 0 on success, negative on error (then do not range). */
int mu_init(const mu_config_t *cfg);

/** Start ranging: the timing reference schedules its first beacon; every
 *  drone turns its receiver on. */
void mu_start(void);

/** Switch the received-level range-bias correction (APS011) at run time,
 *  e.g. to log raw ranges for a tape-measure check. 0 = off. */
void mu_set_rsl_bias_correct(uint8_t on);

/** DW1000 interrupt (from task context). */
void mu_on_irq(void);

/** Alarm requested through mu_plat_alarm_at() expired. */
void mu_on_alarm(void);

/** Cumulative counters (the diagnostic REPORT tail and MU STAT). */
typedef struct {
  uint16_t poll_sent, resp_received, final_sent, late_tx, beacon_received;
  uint16_t poll_received, resp_sent, final_received, report_sent;
  uint16_t partial_g, empty_window, holdover, beacon_sent, reports_received;
  uint16_t ranges, late_poll, late_resp, late_final, late_report, late_beacon;
  uint16_t rx_errors, rx_timeouts, stray;
} mu_stats_t;

const mu_stats_t *mu_stats(void);

#endif /* MU_PROTOCOL_H */
