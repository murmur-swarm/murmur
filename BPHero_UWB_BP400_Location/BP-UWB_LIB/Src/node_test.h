/**
 * @file    node_test.h
 * @brief   Leader-driven test framework — public API.
 * @details Wire protocol: PC sends "tN\n" over UART → collector parses
 *          and forwards a 'C' (CONTROL) frame to the leader.  The leader
 *          then broadcasts a 'T' (TRIGGER) frame when needed.  Mesh nodes
 *          emit 'R' (RESULT) frames to the collector so the user sees one
 *          combined log on the collector UART.
 *
 *          Phase implementations live in node_test_phases.c.  This module
 *          owns the protocol scaffolding only:
 *              - 'T' frame TX/RX (with retransmission + dedup).
 *              - 'R' frame TX/RX (with leader-side print).
 *              - Listener loop that drives UART command parsing,
 *                pending-trigger handling and the RX-stuck watchdog.
 *              - Cancellable wait helper used by phase code.
 *
 * @note    Block 0a behaviour: any unimplemented phase is reported as
 *          EVT_UNKNOWN_PHASE so commands like "t9" exercise the entire
 *          roundtrip even before the matching phase exists.
 */

#ifndef NODE_TEST_H
#define NODE_TEST_H

#include <stdint.h>
#include "frame_header.h"   /* srd_msg_dsss */

/* ============================================================================
 *  Event Type Codes — carried in 'R' frame payload[2]
 * ========================================================================= */
#define EVT_PING_OK         1   /**< Phase ping succeeded.                 */
#define EVT_PING_FAIL       2   /**< Phase ping exhausted retries.         */
#define EVT_MEAS_OK         3   /**< Single-pair distance measurement OK.  */
#define EVT_MEAS_FAIL       4   /**< Distance measurement failed.          */
#define EVT_PHASE_ENTERED   9   /**< Node has begun executing phase N.     */
#define EVT_PHASE_DONE     10   /**< Node finished phase N successfully.   */
#define EVT_UNKNOWN_PHASE  99   /**< Phase id has no implementation.       */

/** @brief Sentinel used inside a TRIGGER's peer_arg field meaning "all peers". */
#define TRIGGER_PEER_ALL    0xFF

/* ============================================================================
 *  RX dispatcher hooks — called from Node_Rx_Callback in node_main.c
 * ========================================================================= */

/**
 * @brief  Slave received a TRIGGER ('T') frame.
 * @param  msg  The just-received frame (cast over rx_buffer).
 * @details Dedup against the last seq, snapshot phase / peer fields for
 *          the listener to act on outside ISR context.  Safe to call from
 *          ISR — never blocks.
 */
void node_test_handle_trigger(const srd_msg_dsss *msg);

/**
 * @brief  Leader received a CONTROL ('C') frame from the collector.
 * @param  msg  The just-received frame.
 * @details Snapshots the forwarded ASCII command for execution in the main loop.
 */
void node_test_handle_control(const srd_msg_dsss *msg);

/**
 * @brief  Leader received a RESULT ('R') frame from a slave.
 * @param  msg  The just-received frame (cast over rx_buffer).
 * @details Slaves call this on their own RX path too but no-op there;
 *          only the leader formats and prints to UART.
 */
void node_test_handle_result(const srd_msg_dsss *msg);

/**
 * @brief  Mark "the radio just received something" for the watchdog.
 * @details Called once per RX from Node_Rx_Callback regardless of frame
 *          type or error status.  The listener uses this timestamp to
 *          decide when to force-refresh a stuck radio.
 */
void node_test_kick_watchdog(void);

/* ============================================================================
 *  Listener — owns the main loop after node_main() finishes init
 * ========================================================================= */

/**
 * @brief  Run the listener forever (UART parser + trigger handler + watchdog).
 * @details Implements the (β) preemption policy: a freshly-arrived trigger
 *          can interrupt in-flight phase work via @ref node_test_wait_cancellable.
 * @return  Does not return.
 */
void node_test_listen(void);

/* ============================================================================
 *  Helpers exposed for phase implementations (node_test_phases.c)
 * ========================================================================= */

/**
 * @brief  Send a RESULT event to the collector.
 * @param  evt    Event type — EVT_*.
 * @param  peer   Peer addr in the event (0 if not applicable).
 * @param  phase  Current phase id.
 * @param  value  Generic 16-bit value (RTT ms / distance cm / phase code).
 */
void node_test_send_result(uint8_t evt, uint8_t peer,
                           uint8_t phase, uint16_t value);

/**
 * @brief  Cancellable busy-wait — exits early if a new trigger arrives.
 * @param  ms  Maximum wait in milliseconds.
 * @return 1 if cancelled by an incoming trigger, 0 if completed normally.
 * @note   Phases call this between sub-steps so a freshly-arrived trigger
 *         supersedes any in-flight phase work.
 */
uint8_t node_test_wait_cancellable(uint32_t ms);

#endif /* NODE_TEST_H */
