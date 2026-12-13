/**
 * @file    node_ranging.h
 * @brief   Mesh DS-TWR ranging — public API.
 * @details Public surface of the ranging module:
 *            - Init (node_ranging_init).
 *            - Slot dispatcher (node_ranging_run_slot) — called by the
 *              TIM1 ISR in node_tdma.c.
 *            - Beacon TX / RX handlers.
 *            - DS-TWR exchange handlers (Poll / Ack / Final / Measurement).
 *              Measurement is broadcast at the end of every PAIR slot so the
 *              leader's distance matrix is populated incrementally — no
 *              dedicated D-broadcast / MEAS slot is needed.
 *            - Phase 4 (auto-repeat) externs + hook.
 *
 *          All TDMA scheduling concerns live in node_tdma.c.
 */

#ifndef NODE_RANGING_H
#define NODE_RANGING_H

#include <stdint.h>
#include <stdbool.h>
#include "frame_header.h"   /* srd_msg_dsss */
#include "bphero_uwb.h"     /* USE_INTERLEAVED_DSTWR */

/**
 * @brief  Initialise the ranging module — per-pair Kalman states + TDMA init.
 * @details Call once after BPhero_UWB_Init() and before mesh ranging or
 *          the first 'P' is dispatched.
 */
void node_ranging_init(void);

/**
 * @brief Reset ranging data for a new TDMA cycle.
 *
 * Clears the distance buffer for all nodes and, if the current node
 * is the leader, also clears the distance matrix.
 */
void node_ranging_reset_cycle_data(void);

/**
 * @brief  Run the work for the current TDMA slot.
 * @details Single dispatcher for every slot kind — fed by the TIM1 ISR in
 *          node_tdma.c.  Switches on node_tdma_current_slot_kind() so the
 *          "what kind of slot is this" decision lives in exactly one place.
 *
 *            PAIR   → initiator Poll to the peer at n_dest_addr (upper-triangle:
 *                     N1 → N2,N3  |  N2 → N3  |  N3 → (none)).  The responder
 *                     broadcasts 'M' at the end of the slot so the matrix is
 *                     populated incrementally on the leader and on every listener.
 *            END    → cycle complete — nothing to do.
 *
 *          n_dest_addr is advanced at the end so the next call to
 *          node_tdma_start_timer() schedules against the new pointer value.
 *          Phase 4 (auto-repeat) is restarted when the leader observes the
 *          last unique measurement broadcast of the cycle.
 */
void node_ranging_run_slot(void);

/* ============================================================================
 *  Phase 4 — auto-repeat ranging cycles (leader only)
 * ========================================================================== */

/** Enable/disable Phase 4 auto-ranging. */
extern volatile bool node_ranging_phase4_enabled;

/** Continuous mode flag (true = run until stopped). */
extern volatile bool node_ranging_phase4_continuous;

/** Remaining cycles in finite mode (decremented after each report). */
extern volatile uint32_t node_ranging_phase4_remaining_iterations;

/**
 * @brief  Background service hook for non-ISR ranging work.
 * @details Used by the leader to watchdog Phase 4 auto-repeat cycles and by
 *          the responder/collector to process deferred Final computations,
 *          UART exports and cycle resets outside of the DW1000 RX callback.
 */
void node_ranging_service(void);

/**
 * @brief  Send TDMA synchronization Beacon ('B').
 * @details Intended to be called by the leader at the beginning of a TDMA cycle.
 *          Broadcasts a Beacon, records the local TDMA cycle start time, and
 *          starts the TDMA timer for this node's first slot.
 */
void node_ranging_send_beacon(void);

/**
 * @brief  RX-side handler for the Beacon ('B') message.
 * @param  msg  The just-received Beacon frame.
 * @details Records the local TDMA cycle start time and starts the TDMA timer.
 */
void node_ranging_handle_beacon(const srd_msg_dsss *msg);

/**
 * @brief  RX-side handler for the Poll ('P') message.
 * @param  msg    The just-received Poll frame.
 * @param  rx_ts  RX timestamp captured in the DW1000 callback.
 * @details Builds an Ack with the previous filtered distance for this
 *          peer (cm) and transmits immediately.  Records the Poll RX
 *          timestamp captured in the callback plus the Ack TX timestamp
 *          so the DS-TWR computation in handle_final has valid values.
 */
void node_ranging_handle_poll(const srd_msg_dsss *msg, uint64 rx_ts);

/**
 * @brief  Handle Ack ('A') — continue as Initiator: send Final with timestamps.
 * @details This node sent a Poll and received an Ack back. Records the Ack RX
 *          timestamp, schedules a delayed Final TX, and embeds the three
 *          initiator-side timestamps (poll_tx, resp_rx, final_tx) so the
 *          Responder can compute the DS-TWR distance.
 *
 * @note   Final TX uses DWT_START_TX_DELAYED for precise timestamp control.
 *         The delay (~1.67 ms) gives the MCU time to read the Ack RX timestamp,
 *         build the Final payload, and write it to the DW1000 before scheduled TX.
 *         If the scheduled time is already in the past, TX is aborted and RX is
 *         re-enabled.
 */
void node_ranging_handle_ack(const srd_msg_dsss *msg, uint64 rx_ts);

/**
 * @brief  Handle Final ('F') — capture responder timing for deferred compute.
 * @details This node is the Responder: it sent the Ack and now receives the
 *          Final containing the Initiator's three timestamps.  The callback
 *          path snapshots the timing data only; DS-TWR math and Measurement
 *          broadcast are deferred to @ref node_ranging_service.
 */
void node_ranging_handle_final(const srd_msg_dsss *msg, uint64 rx_ts);

/**
 * @brief  Handle Measurement ('M') — broadcast result of a PAIR exchange.
 * @details The responder broadcasts this message after computing the DS-TWR
 *          result from the Final frame.  Every listener inspects (src, peer)
 *          in the payload: the initiator updates its local distance table,
 *          and the leader fills the cycle's distance matrix symmetrically.
 */
void node_ranging_handle_measurement(const srd_msg_dsss *msg);

#if USE_INTERLEAVED_DSTWR
/**
 * @brief  Initiator-side handler for an interleaved Response ('Q').
 * @param  msg    The just-received Response frame (sourceAddr = responder).
 * @param  rx_ts  RX timestamp captured in the DW1000 callback.
 * @details Stores rx_ts into this initiator's per-responder collection array at
 *          the responder's sub-slot position (from the schedule table), and once
 *          every expected Response is in, builds and broadcasts the 'G' Final.
 * @return 1 while the interleaved collection owns RX re-arm; 0 if inactive.
 */
uint8_t node_ranging_handle_interleaved_response(const srd_msg_dsss *msg,
                                                  uint64 rx_ts);

/**
 * @brief  Responder-side handler for a broadcast interleaved Poll ('P' to 0xFFFF).
 * @param  msg    The Poll frame (sourceAddr = initiator).
 * @param  rx_ts  RX timestamp captured in the DW1000 callback.
 * @details If this node is a responder for that initiator, schedules a delayed
 *          Response ('Q') in its sub-slot, records poll_rx / resp_tx, and opens
 *          RX to await the 'G' Final.
 * @return 1 when delayed TX was scheduled and owns RX re-arm; otherwise 0.
 */
uint8_t node_ranging_handle_interleaved_poll(const srd_msg_dsss *msg,
                                              uint64 rx_ts);

/**
 * @brief  Responder-side handler for the interleaved Final ('G').
 * @param  msg    The Final frame carrying Poll_Tx, the per-sub-slot RX array,
 *                Final_Tx and the valid mask.
 * @param  rx_ts  RX timestamp captured in the DW1000 callback.
 * @details Extracts this responder's Resp[k] timestamp, snapshots into the
 *          shared n_pending_final, and defers the DS-TWR compute to
 *          node_ranging_process_pending_final() (full reuse of the pairwise
 *          path); the result is accumulated into this cycle's row and reported
 *          once per cycle by the 'D' distance table (milestone 2).
 */
void node_ranging_handle_interleaved_final(const srd_msg_dsss *msg, uint64 rx_ts);

/**
 * @brief  Handle a 'D' distance-table broadcast (milestone 2).
 * @param  msg        The received 'D' frame ('D', src, count, entries, [stats]).
 * @param  frame_len  On-air frame length — guards the variable-length payload.
 * @details Each node broadcasts its responder-measured row once per cycle in
 *          its report sub-slot.  Receivers update their local distance table
 *          (entries whose peer == my_addr), the collector fills the matrix and
 *          triggers the UART export, and the leader tracks cycle completeness.
 */
void node_ranging_handle_d_table(const srd_msg_dsss *msg, uint16_t frame_len);

/**
 * @brief  Initiator-side hook for RX events during the response window.
 * @param  status_reg  SYS_STATUS snapshot taken by Node_Rx_Callback before
 *                     the status bits were cleared.
 * @return 1 if an active 'Q' collection owned the event (RXRFTO deadline →
 *         partial 'G' broadcast, or other RX error → timeout re-armed with
 *         the remaining window); 0 when no collection is active and the
 *         caller should run its default RX-error handling.
 */
uint8_t node_ranging_handle_ilv_rx_event(uint32 status_reg);
#endif /* USE_INTERLEAVED_DSTWR */

#endif /* NODE_RANGING_H */
