/**
 * @file  mu_config.h
 * @brief Murmur UWB ranging core: build limits and runtime configuration.
 *
 * The core (mu_protocol.c) implements the interleaved DS-TWR protocol of the
 * paper (Section IV-B) with radio-anchored timing (R8) and optional holdover
 * (R9).  It is platform independent: it talks to the radio only through the
 * Decawave DW1000 driver API (deca_device_api.h) and to the MCU only through
 * mu_platform.h.  Frame layouts are byte-compatible with the BP-TWR-400
 * firmware (BPHero_UWB_BP400_Location), so its passive collector and the
 * host logger keep working.
 */
#ifndef MU_CONFIG_H
#define MU_CONFIG_H

#include <stdint.h>

/** Largest swarm the static tables support (addresses 1..MU_MAX_NODES). */
#ifndef MU_MAX_NODES
#define MU_MAX_NODES 12
#endif
/** Largest responder count per block, ceil(MU_MAX_NODES / 2). */
#define MU_MAX_CAP   ((MU_MAX_NODES + 1) / 2)

/** Address of the timing reference (beacon sender).  A protocol role only. */
#define MU_TIMING_REF_ADDR 1u

/** PAN identifier of the BP-TWR-400 firmware (bphero_uwb.h NET_PANID). */
#ifndef MU_PAN_ID
#define MU_PAN_ID 0xF0F2u
#endif

/** Durations of Table I, in microseconds (see mu_timing_preset()). */
typedef struct {
  double beacon_us;        /**< T_B, beacon block                          */
  double slot_us;          /**< T_slot, active part of a ranging block     */
  double guard_us;         /**< T_guard, radio-silent part of a block      */
  double phase_us;         /**< T_slot / (C + 2)                           */
  double report_us;        /**< T_rep, one report slot                     */
  double resp_offset_us;   /**< POLL RX -> RESPONSE (k = 0) RMARKER        */
  double final_offset_us;  /**< POLL TX + C phases -> FINAL RMARKER        */
} mu_timing_t;

typedef enum {
  MU_TIMING_FIRMWARE = 0,  /**< committed BP-TWR-400 firmware (node_tdma.h) */
  MU_TIMING_ANCHORED = 1,  /**< radio-anchored target of Table I            */
} mu_timing_preset_t;

typedef struct {
  uint8_t  node_count;     /**< N, addresses 1..N, node N is the sink       */
  uint8_t  my_addr;        /**< this drone's address                         */
  mu_timing_t timing;
  uint8_t  holdover;       /**< R9: extrapolate the schedule on a lost beacon */
  uint8_t  diag_stats;     /**< append the 28-byte diagnostic tail to REPORT */
  uint8_t  rsl_bias_correct; /**< subtract the DW1000 range bias vs received level (APS011, ch 2 / 64 MHz PRF) */
  uint16_t tx_ant_dly;     /**< configured TX antenna delay [DW1000 ticks]   */
  double   tx_prep_lead_us;     /**< wake-up lead before a delayed TX         */
  double   beacon_watch_us;     /**< holdover: wait this long past the
                                     expected beacon before extrapolating   */
  double   max_eta_ppm;         /**< clamp of the clock-rate estimate         */
  uint32_t first_beacon_delay_us; /**< timing reference: start-up delay      */
} mu_config_t;

/**
 * Fill @p t with a timing preset for @p node_count drones.  Same rules as
 * ProtocolTiming.firmware / .radio_anchored in simulator/core/uwb_protocol.py:
 *  - FIRMWARE: T_slot = max(10 ms, ceil((C + 2) 1.817 ms / 0.5 ms) 0.5 ms),
 *    T_guard = 5 ms, T_B = T_blk, T_rep = floor(T_blk / 2) (whole ms),
 *    phase = floor(T_slot / (C + 2)) (whole us), RESPONSE offset 1 ms,
 *    FINAL offset 1.667 ms.
 *  - ANCHORED: phase 1 ms, T_slot = (C + 2) ms, T_guard = 0.5 ms,
 *    T_B = 2 ms, T_rep = 3.5 ms, RESPONSE and FINAL offsets 0.85 ms.
 */
void mu_timing_preset(mu_timing_preset_t preset, uint8_t node_count, mu_timing_t *t);

/** Defaults for everything except node_count, my_addr and timing. */
void mu_config_defaults(mu_config_t *cfg);

#endif /* MU_CONFIG_H */
