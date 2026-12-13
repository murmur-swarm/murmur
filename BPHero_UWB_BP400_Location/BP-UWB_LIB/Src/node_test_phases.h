/**
 * @file    node_test_phases.h
 * @brief   Phase implementations for the leader-driven test framework.
 * @details Each phase is a separate function the listener dispatches by
 *          phase id.  Phases use only the helpers exposed by node_test.h
 *          (node_test_send_result, node_test_wait_cancellable) plus the
 *          DW1000 primitives in node_common.h.
 *
 *          Adding a new phase:
 *              1. Implement node_phaseN_run(uint8_t phase) in
 *                 node_test_phases.c.
 *              2. Add the prototype here.
 *              3. Add a switch case for it in node_test_listen()
 *                 (node_test.c).
 */

#ifndef NODE_TEST_PHASES_H
#define NODE_TEST_PHASES_H

#include <stdint.h>

/**
 * @brief  Phase 1 — staggered link test (t1 trigger).
 * @details Each node pings every peer with retry/timeout, emitting an
 *          EVT_PING_OK or EVT_PING_FAIL 'R' frame per attempt.  A
 *          per-address sub-stagger prevents two nodes from initiating
 *          Polls at the same time, since each disables its own DW1000
 *          ISR while busy-polling SYS_STATUS for the Ack.
 *
 * @param  phase  Phase id (passed through to the EVT 'R' frames so
 *                phase2_run can reuse this body and still tag events
 *                correctly).
 */
void node_phase1_run(uint8_t phase);

/**
 * @brief  Phase 2 — continuous link test (t2 trigger).
 * @details Calls node_phase1_run() N times back-to-back on a fixed
 *          period so every node resyncs at each iteration boundary.
 *          The fixed period is required because node_phase1_run mutes
 *          the DW1000 ISR for its whole ping loop — without a barrier
 *          a fast node would already be polling its peer while that
 *          peer is still inside its previous ping loop (ISR off → no Ack).
 *
 *          Cancellable: a new TRIGGER arriving mid-run aborts the
 *          remaining iterations.  Slaves emit `EVT_PING_OK/FAIL` at
 *          the same rate as phase1 (no per-iteration marker).
 *
 * @param  phase  Phase id (2).
 */
void node_phase2_run(uint8_t phase);

#endif /* NODE_TEST_PHASES_H */
