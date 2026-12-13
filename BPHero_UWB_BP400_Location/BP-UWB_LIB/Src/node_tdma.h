/**
 * @file    node_tdma.h
 * @brief   TDMA cycle scheduler — public API.
 * @details Owns the TDMA cycle state machine that drives mesh ranging:
 *
 *            Slot 0       → Beacon ('B') — sent by the leader, RX-handled
 *                           by every slave.  The frame TX itself lives in
 *                           node_ranging.c (radio concern); the cycle-state
 *                           reset is delegated here via node_tdma_start_cycle().
 *            Slots 1..M   → PAIR   — this node initiates a Poll to every
 *                           peer with addr > my_addr (upper-triangle schedule),
 *                           M = N*(N-1)/2 pair slots in total.  The responder
 *                           broadcasts 'M' at the end of each PAIR slot so
 *                           every listener (including the leader) updates its
 *                           local table without a dedicated reporting slot.
 *          Total slots per cycle: N*(N-1)/2 + 1.
 *
 *          The single source of truth for "what kind of slot is this" is
 *          node_tdma_current_slot_kind() — every consumer (timer ISR, slot
 *          dispatcher in node_ranging.c, delay calculator) goes through this
 *          function so the decision lives in exactly one place.
 *
 *          n_dest_addr is the cycle pointer.  It is owned by node_tdma.c —
 *          external code may read it but must not mutate it directly; use
 *          node_tdma_start_cycle() (reset to first slot) or
 *          node_tdma_advance() (move to next slot) instead.
 */
#ifndef NODE_TDMA_H
#define NODE_TDMA_H

#include <stdint.h>
#include "bphero_uwb.h"          /* DEBUG_MODE — must be visible in every TU so
                                  * NODE_TDMA_SLOT_MS resolves consistently. */

/* ============================================================================
 *  TDMA Pairwise Scheduler — constants
 * ========================================================================= */

/** @brief User-selected active duration of one TDMA data slot.
 * @details Runtime code never resizes this value.  For interleaved ranging the
 *          active slot alone is divided into Poll, Q and G phases; the guard
 *          below is not available to those phases.  Compile-time assertions
 *          reject modeled timing budgets that do not fit, but the selected
 *          slot still requires validation on the target hardware. */
#if DEBUG_MODE
#define NODE_TDMA_SLOT_MS      10u // ms (diagnostic margin)
#else
#define NODE_TDMA_SLOT_MS      5u // ms (lean production)
#endif

/** @brief User-selected silent guard between successive ranging slots.
 * @details The guard absorbs configured skew and runtime variation.  It is not
 *          part of the active Poll/Q/G timing budget and must remain radio
 *          silent.  Compile-time checks validate only the modeled minimum;
 *          scope/sniffer testing decides whether the chosen value is adequate. */
#define NODE_TDMA_GUARD_MS     5u // ms

/** @brief Period between the start of successive slots — slot + guard. */
#define NODE_TDMA_BLOCK_MS     (NODE_TDMA_SLOT_MS + NODE_TDMA_GUARD_MS)

/* Single source of truth for the pairwise/interleaved delayed-Final RMARKER
 * offset.  Runtime code converts it to DW1000 hi-32 units; interleaved build
 * checks use the same value directly in microseconds. */
#define FINAL_TX_DELAY_US       1667u

/* ============================================================================
 *  Interleaved timing budgets
 * --------------------------------------------------------------------------
 *  Split only the configured ACTIVE slot into equally sized phases: one Poll
 *  phase, ILV_CAP response phases and one Final ('G') phase.  The configured
 *  TDMA guard is deliberately excluded and remains radio-silent.  Integer-
 *  division remainder is left unused at the end of the active slot.
 *
 *  Airtime budgets below describe the current PHY (6.8 Mbps, preamble 512).
 *  They must be reviewed if the PHY or maximum frame layouts change.
 * ========================================================================= */
#if USE_INTERLEAVED_DSTWR
#define ILV_PHASE_COUNT          (ILV_CAP + 2u)
#define ILV_ACTIVE_US            ((uint32_t)NODE_TDMA_SLOT_MS * 1000u)
#define ILV_BLOCK_US             ((uint32_t)NODE_TDMA_BLOCK_MS * 1000u)
#define ILV_GUARD_US             ((uint32_t)NODE_TDMA_GUARD_MS * 1000u)
#define ILV_SUBSLOT_US           (ILV_ACTIVE_US / ILV_PHASE_COUNT)
#define ILV_POLL_SLOT_US         ILV_SUBSLOT_US
#define ILV_G_SLOT_US            ILV_SUBSLOT_US
#define ILV_Q_WINDOW_US          (ILV_CAP * ILV_SUBSLOT_US)
#define ILV_Q_TX_OFFSET_US       1000u

/* Maximum modeled inter-node slot-boundary skew absorbed by the configured
 * silent guard.  Changing slot/block sizes is a deployment decision; the
 * compile-time contract below rejects configurations whose guard is smaller. */
#define ILV_BLOCK_SKEW_ALLOWANCE_US        1500u

/* PHY airtime budgets.  SHR is the pre-RMARKER preamble/SFD budget;
 * POST_RMARKER covers the remaining PHR/payload/FCS tail.  Both feed the
 * build-time checks below.  SHR is also used at runtime, as the RMARKER-to-
 * boundary correction in node_tdma_resync_ilv_report_from_d1().  It is an
 * upper budget, not the nominal SHR time, so if the real SHR is shorter,
 * D1-anchored nodes fire early by the difference. */
#define ILV_SHR_AIRTIME_BUDGET_US          600u
#define ILV_POST_RMARKER_AIRTIME_BUDGET_US 150u
/* Build-check/documentation-only requirement from nominal block start through
 * slot dispatch and Poll RMARKER.  Runtime allocates ILV_POLL_SLOT_US. */
#define ILV_POLL_RMARKER_REQUIRED_US        750u
#define ILV_POLL_DISPATCH_MAX_LATE_US       \
    ((ILV_POLL_SLOT_US >= ILV_POLL_RMARKER_REQUIRED_US) \
     ? (ILV_POLL_SLOT_US - ILV_POLL_RMARKER_REQUIRED_US) : 0u)

/* One report slot per node.  Unlike ranging blocks, back-to-back broadcast
 * reports do not duplicate NODE_TDMA_GUARD_MS between every sender.  It is
 * half the configured TDMA block: 5 ms in committed production (unchanged)
 * and 7 ms in committed DEBUG (15 / 2 truncates).  Performance claims based
 * on locally altered timing parameters must name those parameters. */
#define ILV_D_REPORT_SLOT_MS       (NODE_TDMA_BLOCK_MS / 2u)
/* Build-check/documentation-only budgets for constructing and transmitting
 * the maximum D frame.  Runtime scheduling uses ILV_D_REPORT_SLOT_MS only. */
#define ILV_D_PROCESSING_BUDGET_US 2000u
#define ILV_D_AIRTIME_BUDGET_US    1000u
#define ILV_D_REQUIRED_US          (ILV_D_PROCESSING_BUDGET_US + \
                                    ILV_D_AIRTIME_BUDGET_US)
#define ILV_D_REPORT_SLOT_US       ((uint32_t)ILV_D_REPORT_SLOT_MS * 1000u)
#define ILV_D_DISPATCH_MAX_LATE_US \
    ((ILV_D_REPORT_SLOT_US >= ILV_D_REQUIRED_US) \
     ? (ILV_D_REPORT_SLOT_US - ILV_D_REQUIRED_US) : 0u)

/* Timing assertions protect production by default.  Hardware experiments may
 * opt out explicitly with -DILV_ENFORCE_TIMING_ASSERTS=0; the saturated
 * runtime late-dispatch guards remain active in every configuration. */
#ifndef ILV_ENFORCE_TIMING_ASSERTS
#define ILV_ENFORCE_TIMING_ASSERTS  1u
#endif
#endif

/** @brief Maximum timer delay supported by TIM1 16-bit overflow scheduling. */
#define NODE_TIM_TOP           0xFFFFu
/** @brief TIM1 runs at 2 kHz: one scheduler tick is 0.5 ms. */
#define NODE_TIM_TICK_US       500u
#define NODE_TIM_TICKS_PER_MS  2u

/* ============================================================================
 *  Types
 * ========================================================================= */

/**
 * @brief Classification of the current TDMA slot, derived from n_dest_addr.
 *        See file header for the slot taxonomy.
 */
typedef enum
{
    NODE_TDMA_SLOT_PAIR,        /**< Initiator Poll slot — peer at n_dest_addr.   */
    NODE_TDMA_SLOT_INTERLEAVED, /**< Interleaved broadcast-Poll slot (Phase 4).   */
    NODE_TDMA_SLOT_ILV_REPORT,  /**< Interleaved 'D' distance-table report
                                 *   sub-slot after the last ranging block
                                 *   (milestone 2) — one per node per cycle.      */
    NODE_TDMA_SLOT_END,         /**< No more slots remaining in this cycle.       */
} node_tdma_slot_kind_t;

typedef enum
{
    NODE_TDMA_DELAY_OK = 0,
    NODE_TDMA_DELAY_NO_SLOT,
    NODE_TDMA_DELAY_ERROR
} node_tdma_delay_status_t;

/* ============================================================================
 *  Cycle state — owned by node_tdma.c, read-only externally
 * ========================================================================= */

/**
 * @brief TDMA cycle pointer.
 *
 *        Slot kind mapping (computed by node_tdma_current_slot_kind()):
 *          n_dest_addr in [my_addr+1 .. node_count]   → NODE_TDMA_SLOT_PAIR
 *          n_dest_addr >  node_count                  → NODE_TDMA_SLOT_END
 *
 *        Owned by node_tdma.c.  External code may read it freely; mutate
 *        only through node_tdma_start_cycle() / node_tdma_advance().
 */
extern volatile uint16_t n_dest_addr;

/* ============================================================================
 *  Public API
 * ========================================================================= */

/**
 * @brief  Initialise and validate the interleaved slot schedule.
 * @return 0 on success, or a negative schedule status on failure.
 * @details Call once after g_node_cfg is populated and before ranging starts.
 */
int node_tdma_init(void);

/**
 * @brief  Begin a fresh TDMA cycle.
 * @details Records HAL_GetTick() as the cycle start and sets n_dest_addr to
 *          my_addr + 1 (the first peer in the upper-triangle schedule).
 *          Called by node_ranging_send_beacon() on the leader side and by
 *          node_ranging_handle_beacon() on every slave.
 */
void node_tdma_start_cycle(void);

/**
 * @brief  Classify the current value of n_dest_addr.
 * @return PAIR / END.  Single source of truth used by the timer
 *         ISR (via node_ranging_run_slot()), the slot dispatcher and the
 *         delay calculator.
 */
node_tdma_slot_kind_t node_tdma_current_slot_kind(void);

/**
 * @brief  Peer address for the current PAIR slot.
 * @return n_dest_addr if the current slot kind is PAIR, otherwise 0.
 *         Convenience accessor for the Poll TX path.
 */
uint16_t node_tdma_current_pair_peer(void);

/**
 * @brief  Advance n_dest_addr to the next slot.  Called by
 *         node_ranging_run_slot() after a slot completes.
 */
void node_tdma_advance(void);

/**
 * @brief  Run deferred TDMA slot work from the main loop.
 * @details Consumes a pending timer-expiry flag posted by the TIM1 ISR,
 *          runs the current slot via node_ranging_run_slot(), then arms
 *          TIM1 for the next slot. Returns immediately when no slot is
 *          pending.
 */
void node_tdma_service(void);

/**
 * @brief  Schedule and arm TIM1 for this node's next TDMA slot.
 *
 * @retval NODE_TDMA_DELAY_OK       Timer was loaded and started successfully.
 * @retval NODE_TDMA_DELAY_NO_SLOT  Cycle complete for this node — timer left
 *                                  disarmed; the radio remains in whatever
 *                                  state the previous slot left it in.
 * @retval NODE_TDMA_DELAY_ERROR    Scheduler / configuration error (e.g.
 *                                  target slot already passed).
 *
 * @details Calculates the delay until the next slot belonging to this node,
 *          loads TIM1 so it overflows after that delay, clears any pending
 *          update flag, and starts the timer interrupt.  Safe to call from
 *          both the timer ISR and from non-ISR code (send_beacon / handle_beacon).
 */
node_tdma_delay_status_t node_tdma_start_timer(void);

#if USE_INTERLEAVED_DSTWR
/**
 * @brief Re-anchor this node's pending D-report slot to node 1's D RX time.
 * @param d1_rx_ts  DW1000 receive timestamp captured for a validated D1 frame.
 * @return 1 when TIM1 was re-armed from the new anchor; 0 when the original
 *         Beacon-based schedule was retained.
 * @details This is a one-shot operation per TDMA cycle.  It subtracts the
 *          modeled D1 SHR airtime from the RX RMARKER before applying this
 *          node's report offset, yielding an estimated report boundary.  It
 *          affects only the pending report timer; the cycle start and ranging
 *          slot schedule are never modified.
 */
uint8_t node_tdma_resync_ilv_report_from_d1(uint64_t d1_rx_ts);

/* ============================================================================
 *  Interleaved DS-TWR schedule accessors (Phase 4)
 * --------------------------------------------------------------------------
 *  Read-only views into the slot-assignment table built during startup in
 *  node_tdma.c.  Slot indices are 0-based, 0..ILV_SLOTS-1.  Node addresses
 *  are 1..NODE_COUNT (node NODE_COUNT is the sink — never an initiator).
 * ========================================================================= */

/** @brief Initiator address for interleaved slot `slot`. */
uint8_t node_tdma_ilv_initiator(uint8_t slot);

/** @brief Responder count for interleaved slot `slot` (<= ILV_CAP). */
uint8_t node_tdma_ilv_resp_count(uint8_t slot);

/** @brief Responder list for `slot` (length = node_tdma_ilv_resp_count()).
 *         The order defines each responder's sub-slot index. */
const uint8_t *node_tdma_ilv_responders(uint8_t slot);

/** @brief This node's initiator slot index, or -1 if it never initiates
 *         (the sink, highest address). */
int16_t node_tdma_ilv_my_slot(void);

/** @brief This node's sub-slot (responder) index within @p initiator's slot,
 *         or -1 if this node is not a responder for that initiator.  Used by
 *         the responder to pick its Response sub-slot and to read its own
 *         Resp[k] timestamp out of the 'G' Final. */
int16_t node_tdma_ilv_my_resp_index(uint8_t initiator);
#endif /* USE_INTERLEAVED_DSTWR */

#endif /* NODE_TDMA_H */
