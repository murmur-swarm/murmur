/**
 * @file    node_test_phases.c
 * @brief   Phase implementations for the leader-driven test framework.
 * @details Each phase is dispatched by id from the listener in node_test.c.
 *          Phases consume only the helpers exposed via node_test.h
 *          (node_test_send_result, node_test_wait_cancellable) plus the
 *          DW1000 primitives in node_common.h.  No private state is shared
 *          between phases — each function is self-contained.
 */

#include <stdio.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "port.h"
#include "frame_header.h"           /* srd_msg_dsss */
#include "bphero_uwb.h"             /* msg_f_send, rx_buffer, FRAME_LEN_MAX */
#include "node_main.h"              /* g_node_cfg */
#include "node_common.h"            /* POLL_FRAME_LEN, LINK_TEST_*, DW_IRQ_MASK */
#include "node_test.h"              /* EVT_*, node_test_send_result, ... */
#include "node_test_phases.h"

/* ============================================================================
 *  Phase 1 — staggered link test (t1)
 * --------------------------------------------------------------------------
 *  Each node pings every peer with retry/timeout and emits one 'R' frame
 *  per ping (success or failure).  A per-addr sub-stagger inside the phase
 *  prevents two nodes from initiating Polls at the same time, since each
 *  disables its own DW1000 ISR while busy-polling SYS_STATUS for the Ack.
 * ========================================================================= */

/** Per-node slot inside phase 1 — must exceed worst-case time for one
 *  node to ping all peers (LINK_TEST_RETRIES × LINK_TEST_TIMEOUT_MS × peers). */
#define PHASE1_PER_NODE_MS  100

void node_phase1_run(uint8_t phase)
{
    uint8_t  peer, attempt;
    uint16_t len;
    uint8_t  ok, rtt;
    uint32_t t0, rtt_ms, status;

    /* --- Sub-stagger: serialise the initiator role across nodes.
     *     N1=0ms, N2=400ms, N3=800ms — each gets a clear slot. --- */
    if (g_node_cfg.my_addr > 1)
    {
        if (node_test_wait_cancellable(
            (uint32_t)(g_node_cfg.my_addr - 1) * PHASE1_PER_NODE_MS))
            return;
    }

    /* --- Mute DW1000 ISR for the whole ping loop.  'R' frames are still
     *     sent inside this window — node_test_send_result's TX path does
     *     not need the ISR. --- */
    dwt_setinterrupt(DW_IRQ_MASK, 0);

    for (peer = 1; peer <= g_node_cfg.node_count; peer++)
    {
        if (peer == g_node_cfg.my_addr)
            continue;

        ok  = 0;
        rtt = 0;

        for (attempt = 1; attempt <= LINK_TEST_RETRIES; attempt++)
        {
            /* --- Send Poll --- */
            dwt_forcetrxoff();
            msg_f_send.destAddr[0]    = peer;
            msg_f_send.destAddr[1]    = 0;
            msg_f_send.seqNum         = node_next_seqnum();
            msg_f_send.messageData[0] = 'P';

            dwt_writetxdata(POLL_FRAME_LEN, (uint8 *)&msg_f_send, 0);
            dwt_writetxfctrl(POLL_FRAME_LEN, 0);
            t0 = HAL_GetTick();
            dwt_starttx(DWT_START_TX_IMMEDIATE);
            (void)node_wait_tx_done();

            /* --- Wait for Ack with HAL safety timeout --- */
            dwt_setrxtimeout(LINK_TEST_RX_TIMEOUT);
            dwt_rxenable(0);

            status = 0;
            while (1)
            {
                status = dwt_read32bitreg(SYS_STATUS_ID);
                if (status & (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR))
                    break;
                if ((HAL_GetTick() - t0) > LINK_TEST_TIMEOUT_MS)
                    break;
            }
            rtt_ms = HAL_GetTick() - t0;

            if (status & SYS_STATUS_RXFCG)
            {
                len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023;
                if (len <= FRAME_LEN_MAX)
                    dwt_readrxdata(rx_buffer, len, 0);

                dwt_write32bitreg(SYS_STATUS_ID,
                    SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR);

                if (rx_buffer[9] == 'A')
                {
                    ok  = 1;
                    rtt = (rtt_ms > 255) ? 255 : (uint8_t)rtt_ms;
                    break;   /* success — no more retries */
                }
            }

            dwt_write32bitreg(SYS_STATUS_ID,
                SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR);
        }

        node_test_send_result(
            ok ? EVT_PING_OK : EVT_PING_FAIL, peer, phase, (uint16_t)rtt);
    }

    /* --- Restore ISR-driven RX for the listener loop and PHASE_DONE 'R'.
     *
     * The forcetrxoff is critical: node_test_send_result above already
     * called node_rx_reenable(0) for the last 'R' frame, so the radio is
     * already in RX.  Calling node_rx_reenable on an already-RX radio
     * while simultaneously unmasking the IRQ leaves the DW1000 state
     * machine in a half-recovered state — the chip stops servicing
     * incoming Polls reliably (manifested in t2 as N3 -> N2 always
     * failing once N2 entered phase2_run's wait_cancellable).
     * Force the radio to a clean idle first, then bring IRQ + RX up
     * in a known order. */
    dwt_forcetrxoff();
    dwt_setinterrupt(DW_IRQ_MASK, 1);
    node_rx_reenable(0);
}

/* ============================================================================
 *  Phase 2 — continuous link test (t2)
 * --------------------------------------------------------------------------
 *  Loops node_phase1_run on a fixed period so every node resyncs at each
 *  iteration boundary.  Two things make the iteration fragile and explain
 *  the safeguards below:
 *
 *  1. phase1_run mutes the local DW1000 ISR for its entire ping loop.
 *     A neighbour's ISR-off window can latch a stray RXFCG bit (from a
 *     Poll that landed mid-disable) without ever servicing it; the
 *     SYS_STATUS-polled Ack wait on the *next* iteration then trips on
 *     this stale flag and reads the wrong frame.
 *     Fix: dwt_forcetrxoff() + node_rx_reenable(0) at the top of every
 *     iteration to flush the radio.
 *
 *  2. UART lock contention on the leader (HAL_UART_Transmit holds the
 *     HAL lock; if a slave's 'R' frame ISR-prints during a leader UART
 *     write, HAL_BUSY drops the print).  A longer iteration period
 *     means fewer overlapping windows.
 *
 *  Total t2 runtime at PERIOD=3000 ms × CYCLES iterations.  PHASE2_CYCLES
 *  is set conservatively low for early bring-up — bump it to 10 once
 *  iter-2 reliability is confirmed.
 * ========================================================================= */

/** @brief Number of phase-1 cycles run by phase 2.
 *  @note  Low for bring-up — final target is 10. */
#define PHASE2_CYCLES           25

/** @brief Fixed period between iterations (ms).  ~1.5 s is the empirical
 *  worst case for one sweep; 3 s gives 2x safety margin so a slow
 *  iteration never spills into the next. */
#define PHASE2_ITER_PERIOD_MS   (int)(1.5 * NODE_COUNT * PHASE1_PER_NODE_MS)

void node_phase2_run(uint8_t phase)
{
    uint8_t i;

    for (i = 0; i < PHASE2_CYCLES; i++)
    {
        uint32_t iter_start = HAL_GetTick();
        uint32_t elapsed;

        /* Iteration header — only the leader prints, so the logger shows
         * one clean banner per iteration instead of one per node. */
        if (g_node_cfg.is_leader)
        {
            printf("[N%d] PHASE 2 ITER %u/%u\r\n",
                   g_node_cfg.my_addr,
                   (unsigned)(i + 1),
                   (unsigned)PHASE2_CYCLES);
        }

        /* Hard-reset the radio state before every sweep — flushes any
         * stale RXFCG / RX_ERR bits left by a Poll that landed during
         * the previous iteration's ISR-off window.  Without this, the
         * first ping of every iter (other than #0) reads the wrong
         * frame and the whole sweep cascades into FAIL. */
        dwt_forcetrxoff();
        node_rx_reenable(0);

        /* One full phase-1 sweep — same per-node sub-stagger and ISR
         * gymnastics as 't1', tagged with the current phase id. */
        node_phase1_run(phase);

        /* Sleep until the next period boundary so all nodes start the
         * next iteration in lock-step.  Cancellable: a fresh TRIGGER
         * preempts the remaining iterations. */
        elapsed = HAL_GetTick() - iter_start;
        if (elapsed < PHASE2_ITER_PERIOD_MS)
        {
            if (node_test_wait_cancellable(PHASE2_ITER_PERIOD_MS - elapsed))
                return;
        }
    }
}
