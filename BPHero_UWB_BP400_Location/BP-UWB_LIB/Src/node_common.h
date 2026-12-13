/**
 * @file    node_common.h
 * @brief   Shared primitives for the mesh node modules.
 * @details Bottom-of-the-stack helpers consumed by every node_* module:
 *            - DW1000 RX/TX house-keeping (buffer clear, TX-complete wait,
 *              RX re-arm).
 *            - Frame-length constants for the on-air DS-TWR exchanges.
 *            - Per-node rolling sequence number for IEEE 802.15.4 frames.
 *            - The DW1000 interrupt mask used both by BPhero_UWB_Init() and
 *              by modules that need to mute/unmute the DW1000 ISR around a
 *              SYS_STATUS-polled section.
 *
 *          No business logic lives here — only the primitives that several
 *          modules legitimately share.  Anything that belongs to a single
 *          responsibility area (mesh ranging, link test, test framework)
 *          stays with that module.
 */

#ifndef NODE_COMMON_H
#define NODE_COMMON_H

#include <stdint.h>
#include "deca_device_api.h"
#include "bphero_uwb.h"          /* DEBUG_MODE */

/* ============================================================================
 * Frame Length Constants
 * --------------------------------------------------------------------------
 * DW1000 length convention:
 *   dwt_writetxfctrl(LEN, 0)
 *
 * LEN = MAC header + payload + FCS placeholder.
 * The chip transmits LEN - FCS_LEN bytes from the buffer, then appends
 * FCS_LEN hardware FCS bytes.
 *
 * Important: omitting FCS_LEN causes the last 2 payload bytes to be omitted
 * from the transmitted frame.
 * ========================================================================= */

/**
 * Measurement frame layout (broadcast):
 *   [0]='M'  [1]=src(responder)  [2]=peer(initiator)
 *   [3]=dist_hi (cm)         [4]=dist_lo (cm)
 *
 * In DEBUG_MODE the payload is extended with cumulative DS-TWR stage
 * counters (uint16 BE) so the leader can read every node's per-stage
 * counters without a dedicated reporting slot:
 *
 *   Initiator-side (this node sent Poll):
 *     [5-6]   poll_sent           [7-8]   ack_received
 *     [9-10]  final_sent          [11-12] hpdwarn_count
 *     [13-14] beacon_received
 *
 *   Responder-side (this node received Poll):
 *     [15-16] poll_received       [17-18] ack_sent
 *     [19-20] final_received      [21-22] m_broadcast_sent
 *
 * Sent by the responder at the end of each PAIR slot.
 */
enum {
    MAC_HDR_LEN = 9,
    FCS_LEN     = 2,

    BEACON_PAYLOAD_LEN = 1,
    POLL_PAYLOAD_LEN   = 1,
    ACK_PAYLOAD_LEN    = 1,
    FINAL_PAYLOAD_LEN  = 14,
    /* Interleaved Final ('G'): header + Poll_Tx + ILV_CAP responder RX + Final_Tx. */
    ILV_FINAL_PAYLOAD_LEN = (ILV_FIN_FINALTX_IDX + FINAL_MSG_TS_LEN),
    /* Interleaved 'D' distance-table (milestone 2), variable length:
     *   [0]='D'  [1]=src  [2]=count, then count x {peer, dist_hi, dist_lo},
     *   then (DEBUG_MODE only) the 18 counter bytes at offset 3 + 3*count,
     *   then the 4 interleaved-only bytes of ILV_D_STATS_EXTRA_LEN. */
    ILV_D_HDR_LEN   = 3,
    ILV_D_ENTRY_LEN = 3,
#if DEBUG_MODE
    ILV_D_STATS_LEN = 18,
    /* Interleaved-only 'D' tail, all values big-endian.  These live on the
     * node that owns them and reach the collector ONLY by riding that node's
     * 'D' broadcast — the firmware otherwise printf's them to its own local
     * UART, which nothing is listening to (only the collector is on the host
     * port).  Kept out of node_ranging_pack_stats() because that 18-byte block
     * is shared with the pairwise 'M' frame, which has neither a 'G' phase nor
     * this diagnostic path.  Layout:
     *   [0..1]  partial_g     (u16)  slots saved by the response-window deadline
     *   [2..3]  empty_window  (u16)  slots abandoned with no 'Q' at all
     *   [4..7]  fault_pc      (u32)  faulting PC of the last hard fault this
     *                                node recovered from (0 = none); maps to a
     *                                source line via the .map file
     *   [8..9]  fault_count   (u16)  hard faults since power-on (climbing =
     *                                reset loop, not a one-shot) */
    ILV_D_STATS_EXTRA_LEN = 10,
#else
    ILV_D_STATS_LEN = 0,
    ILV_D_STATS_EXTRA_LEN = 0,
#endif
    ILV_D_PAYLOAD_MAX = ILV_D_HDR_LEN + ILV_D_ENTRY_LEN * ILV_ROW_MAX
                      + ILV_D_STATS_LEN + ILV_D_STATS_EXTRA_LEN,
#if DEBUG_MODE
    MEAS_PAYLOAD_LEN   = 23   /* dist + 9 cumulative counters */
#else
    MEAS_PAYLOAD_LEN   = 5    /* dist only — lean production */
#endif
};

#define FRAME_LEN(payload_len) \
    (MAC_HDR_LEN + (payload_len) + FCS_LEN)

#define BEACON_FRAME_LEN  FRAME_LEN(BEACON_PAYLOAD_LEN)  /**< Beacon      ('B') */
#define POLL_FRAME_LEN    FRAME_LEN(POLL_PAYLOAD_LEN)    /**< Poll        ('P') */
#define ACK_FRAME_LEN     FRAME_LEN(ACK_PAYLOAD_LEN)     /**< Ack         ('A') */
#define FINAL_FRAME_LEN   FRAME_LEN(FINAL_PAYLOAD_LEN)   /**< Final       ('F') */
#define MEAS_FRAME_LEN    FRAME_LEN(MEAS_PAYLOAD_LEN)    /**< Measurement ('M') */
#define ILV_FINAL_FRAME_LEN FRAME_LEN(ILV_FINAL_PAYLOAD_LEN) /**< Interleaved Final ('G') */
#define ILV_RESP_FRAME_LEN  ACK_FRAME_LEN                     /**< Interleaved Response ('Q') — 1-byte payload, Ack-sized */
#define ILV_D_FRAME_LEN_MAX FRAME_LEN(ILV_D_PAYLOAD_MAX)      /**< Interleaved distance table ('D'), full row */

/** Compile-time assertion: fails compilation if COND is false. */
#define STATIC_ASSERT(COND, MSG) \
    typedef char static_assertion_##MSG[(COND) ? 1 : -1]

/* Verify DW1000 base frame length assumption (MAC header + FCS). */
STATIC_ASSERT(FRAME_LEN(0) == 11, dw1000_base_frame_len_mismatch);

/* Interleaved 'G' Final must fit the 16-bit-addressing user payload (100 B). */
STATIC_ASSERT(ILV_FINAL_PAYLOAD_LEN <= MAX_USER_PAYLOAD_STRING_SS, ilv_final_fits_payload);

/* Interleaved 'D' distance table (full row + DEBUG counters) must fit too. */
STATIC_ASSERT(ILV_D_PAYLOAD_MAX <= MAX_USER_PAYLOAD_STRING_SS, ilv_d_table_fits_payload);

/* ============================================================================
 *  UART / Timing
 * ========================================================================= */

/** @brief HAL_UART_Transmit timeout — effectively unlimited blocking wait. */
#define UART_TX_TIMEOUT          0xFFFF

/** @brief node_wait_tx_done() safety timeout.  Far longer than any frame at
 *  the active PHY, but bounded so a rejected or glitched TX cannot hang. */
#define DWT_TX_TIMEOUT_MS        50

/* ============================================================================
 *  DW1000 Interrupt Mask
 * --------------------------------------------------------------------------
 *  Identical to the mask passed to dwt_setinterrupt() in BPhero_UWB_Init().
 *  Modules that drive the radio in SYS_STATUS-polled mode (link test,
 *  phase1) toggle this off and on so a busy-wait does not race the ISR.
 * ========================================================================= */
#define DW_IRQ_MASK  (DWT_INT_RFCG  | DWT_INT_ARFE | DWT_INT_RFSL | \
                      DWT_INT_SFDT  | DWT_INT_RPHE | DWT_INT_RFCE | \
                      DWT_INT_RFTO)

/* ============================================================================
 *  Link-Test Polling Constants (shared by node_link_test and node_test_phases)
 * ========================================================================= */
#define LINK_TEST_RETRIES        1      /**< Max Poll attempts per peer.       */
#define LINK_TEST_TIMEOUT_MS     20     /**< HAL_GetTick safety timeout (ms).  */
#define LINK_TEST_RX_TIMEOUT     (RESP_RX_TIMEOUT_UUS * 10)  /**< DW1000 RX timeout. */
#define LINK_TEST_STAGGER_MS     500    /**< Per-addr delay before testing (ms). */
#define LINK_RESULT_FRAME_LEN    20     /**< 'L' result frame TX length.       */

/* ============================================================================
 *  Public API
 * ========================================================================= */

/** @brief Zero-fill the shared DW1000 receive buffer (rx_buffer). */
void node_clear_rx_buffer(void);

/**
 * @brief  Busy-wait for the DW1000 TX-complete (TXFRS) flag, then clear it.
 * @return 1 when TXFRS was observed; 0 when the safety timeout expired.
 * @details Bounded by DWT_TX_TIMEOUT_MS using DWT->CYCCNT, so the timeout
 *          remains live even inside an IRQ that prevents SysTick from running.
 */
uint8_t node_wait_tx_done(void);

/**
 * @brief  Re-enable DW1000 frame reception with the standard frame filter.
 * @param  timeout  RX timeout in DW1000 units (0 = no timeout).
 */
void node_rx_reenable(uint16_t timeout);

/**
 * @brief  Allocate the next IEEE 802.15.4 sequence number.
 * @return Post-increment of an internal uint8_t — wraps 255 → 0 naturally.
 * @note   One rolling counter per node, shared across all on-air frames.
 *         Helps receivers de-duplicate retransmissions.
 */
uint8_t node_next_seqnum(void);

/**
 * @brief  Enable the Cortex-M3 DWT cycle counter for ISR-safe busy-waits.
 * @details Call once at boot, before any code that may need
 *          ``node_busywait_us``.  Idempotent.
 *
 *          DWT counts independently of SysTick, so the counter keeps
 *          advancing while the CPU is inside an ISR that out-prioritises
 *          SysTick (true for TIM1 here: priority 1 vs. SysTick priority 15).
 */
void node_dwt_init(void);

/**
 * @brief  Busy-wait for the requested number of microseconds.  ISR-safe.
 * @param  us  Delay in microseconds.  Max ~59 s (32-bit cycle wrap @ 72 MHz).
 * @details Uses DWT->CYCCNT, so it works correctly even when called from
 *          inside an ISR that prevents SysTick from advancing HAL_GetTick().
 *          Requires ``node_dwt_init()`` to have been called once at boot.
 */
void node_busywait_us(uint32_t us);

/* ============================================================================
 *  Hard-fault survive-reset capture
 *
 *  The fault handlers used to spin in while(1) with no watchdog, so a single
 *  hard fault took a node off the air permanently and could sink a whole run.
 *  Instead the HardFault stub (stm32f1xx_it.c) stashes the faulting context in
 *  the unused RTC backup registers — which survive NVIC_SystemReset — and
 *  resets.  node_faultlog_init() pulls it back into RAM at boot so send_d_table
 *  can carry it to the collector over the radio (only the collector is on the
 *  host UART, so a local print never reaches the log).
 * ========================================================================= */

/** @brief Marker in BKP->DR1 meaning "a captured fault is present". */
#define FAULTLOG_MAGIC  0xF00Du

/** @brief Last captured fault, valid across the reset it triggered.  Zero when
 *         this node has not faulted since power-on.  Read by send_d_table. */
extern volatile uint32_t g_fault_pc;     /**< faulting PC (→ .map line).       */
extern volatile uint32_t g_fault_cfsr;   /**< SCB->CFSR fault-class bits.       */
extern volatile uint16_t g_fault_count;  /**< faults since power-on (loop tell).*/

/**
 * @brief  Fault-context store, tail-called from the HardFault asm stub.
 * @param  stack  The faulting context's stacked frame (MSP or PSP); index 6 is
 *                the stacked PC, index 5 the stacked LR.
 * @details Writes PC / CFSR / LR / an incremented count to BKP and issues
 *          NVIC_SystemReset().  Runs in fault context — touches only BKP, SCB
 *          and NVIC; the backup domain is already unlocked by
 *          node_faultlog_init().  Does not return.
 */
void node_faultlog_capture(uint32_t *stack);

/**
 * @brief  Unlock the backup domain and hoist any pre-reset fault into RAM.
 * @details Call once at boot after the UART is up.  Enables PWR/BKP access
 *          (so the fault handler can later write BKP), and if a captured fault
 *          is present, copies it into g_fault_* and prints it locally.
 */
void node_faultlog_init(void);

#endif /* NODE_COMMON_H */
