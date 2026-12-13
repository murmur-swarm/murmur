/**
 * @file  mu_app.h
 * @brief Data interface of the ranging core for an application on top of it
 *        (the Murmur swarm app: estimator + guidance, Phase D).
 *
 * The hooks are weak no-ops in the core, so a build without an application
 * (murmur_node, Phase C) behaves exactly as before.  All hooks run in the
 * protocol task and must return quickly.
 *
 * REPORT extension: the application may append up to MU_APP_EXTRA_MAX bytes
 * to its own REPORT (after the entries and the optional diagnostic tail);
 * receivers hand any bytes beyond the standard layout to mu_app_on_report.
 * Collectors that parse the standard layout ignore them.
 */
#ifndef MU_APP_H
#define MU_APP_H

#include <stdint.h>

#define MU_APP_EXTRA_MAX 24u

/** A cycle starts (src: 'B' beacon received, 'H' holdover, 'T' beacon sent). */
void mu_app_on_cycle(uint16_t cycle_id, char src);

/** This drone (responder) measured its range to @p initiator in this cycle. */
void mu_app_on_range(uint16_t cycle_id, uint8_t initiator, uint16_t cm);

/** Bytes to append to this drone's REPORT of @p cycle_id; returns the length (<= max). */
uint8_t mu_app_report_extra(uint16_t cycle_id, uint8_t *buf, uint8_t max);

/**
 * A REPORT: received from @p from, or this drone's own (from == my address)
 * when it is sent.  peers[e] / cm[e]: the sender's row (ranges it measured as
 * responder, initiator = peer).  @p cycle_id is the receiver's current cycle.
 */
void mu_app_on_report(uint16_t cycle_id, uint8_t from, uint8_t count, const uint8_t *peers,
                      const uint16_t *cm, const uint8_t *extra, uint8_t extra_len);

/* ---- schedule accessors (valid after mu_init) ---- */

/** Nominal cycle length T_cyc [us, timing-reference clock]. */
double mu_cycle_us(void);

/**
 * Nominal RESPONSE time of the pair (initiator, responder) after the beacon
 * [us]: T_B + s T_blk + resp_offset + k phase (block s of the initiator,
 * sub-slot k of the responder).  Returns a negative value if the pair is not
 * scheduled with this orientation.
 */
double mu_response_offset_us(uint8_t initiator, uint8_t responder);

/** Nominal time after the beacon at which drone @p addr builds its REPORT
 *  (report slot minus the wake-up lead) [us]. */
double mu_report_build_offset_us(uint8_t addr);

/** Common time after the beacon at which every REPORT's mean barometer is
 *  stamped (middle of the ranging blocks: T_B + (N-1)/2 T_blk) [us]. Using one
 *  stamp per cycle lets the swarm EKF fuse the barometers of a cycle as one
 *  batch of differences (R2 sharing). */
double mu_baro_offset_us(void);

#endif /* MU_APP_H */
