/**
 * @file    node_tdma.c
 * @brief   TDMA cycle scheduler — implementation.
 * @details See node_tdma.h for the slot taxonomy.  This file owns:
 *            - The cycle pointer (n_dest_addr) and the cycle start time.
 *            - Slot index math for pair / measurement slots.
 *            - The single-source-of-truth slot classifier.
 *            - TIM1 arming + delay calculation.
 *            - The HAL_TIM_PeriodElapsedCallback ISR — it calls
 *              node_ranging_run_slot() to perform the slot's work, then
 *              node_tdma_start_timer() to schedule the next slot.
 *
 *          The ISR is the only entry point that crosses the
 *          node_tdma ↔ node_ranging boundary.  Everything else (e.g.
 *          start_cycle from send/handle_beacon) flows in one direction.
 */

#include <stdio.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "deca_device_api.h"
#include "port.h"               /* UWB_TIMTER, UWB_htim */
#include "node_main.h"          /* g_node_cfg */
#include "node_ranging.h"       /* node_ranging_run_slot */
#include "node_common.h"        /* STATIC_ASSERT */
#include "ilv_schedule.h"
#include "node_tdma.h"
#include "tim.h"

/* ============================================================================
 *  Cycle state
 * ========================================================================= */

/** @brief TDMA cycle pointer — see node_tdma.h for the slot mapping. */
volatile uint16_t n_dest_addr = 0;

/** @brief Start timestamp of the current TDMA cycle, in HAL ticks.
 *         Written by node_tdma_start_cycle(), read by node_tdma_get_next_delay(). */
static uint32_t n_tdma_cycle_start_ms = 0;
static volatile uint8_t n_tdma_slot_pending = 0u;
static volatile uint32_t n_tdma_slot_boundary_cyccnt = 0u;

#if USE_INTERLEAVED_DSTWR
static uint16_t n_ilv_late_poll_count = 0u;
static uint16_t n_ilv_late_report_count = 0u;
/* A valid D1 may replace the Beacon-derived report timer once per cycle. */
static volatile uint8_t n_ilv_d1_anchor_seen = 0u;

/* Normally fail the build rather than emit firmware whose Q/G/D traffic can
 * cross the active-slot boundary or whose configured guard cannot absorb
 * modeled skew.  Hardware timing experiments may disable these checks through
 * ILV_ENFORCE_TIMING_ASSERTS without removing the runtime late-slot guards. */
#if ILV_ENFORCE_TIMING_ASSERTS
STATIC_ASSERT(ILV_POLL_RMARKER_REQUIRED_US <= ILV_POLL_SLOT_US,
              ilv_poll_rmarker_fits_active_phase);
STATIC_ASSERT(ILV_SHR_AIRTIME_BUDGET_US <= ILV_Q_TX_OFFSET_US,
              ilv_q_preamble_fits_subslot);
STATIC_ASSERT(ILV_Q_TX_OFFSET_US + ILV_POST_RMARKER_AIRTIME_BUDGET_US
              <= ILV_SUBSLOT_US, ilv_q_tail_fits_subslot);
STATIC_ASSERT(ILV_SHR_AIRTIME_BUDGET_US <= FINAL_TX_DELAY_US,
              ilv_g_preamble_fits_subslot);
STATIC_ASSERT(FINAL_TX_DELAY_US + ILV_POST_RMARKER_AIRTIME_BUDGET_US
              <= ILV_G_SLOT_US, ilv_g_tail_fits_subslot);
STATIC_ASSERT(ILV_POLL_SLOT_US + ILV_Q_WINDOW_US + FINAL_TX_DELAY_US
              + ILV_POST_RMARKER_AIRTIME_BUDGET_US <= ILV_ACTIVE_US,
              ilv_traffic_fits_active_slot);
STATIC_ASSERT(ILV_BLOCK_SKEW_ALLOWANCE_US <= ILV_GUARD_US,
              ilv_skew_allowance_fits_guard);
STATIC_ASSERT(ILV_ACTIVE_US + ILV_GUARD_US == ILV_BLOCK_US,
              ilv_active_plus_guard_matches_block);
STATIC_ASSERT(ILV_D_REQUIRED_US <= ILV_D_REPORT_SLOT_US,
              ilv_d_fits_report_slot);
#endif

/* ============================================================================
 *  Interleaved DS-TWR schedule (Phase 4)
 * --------------------------------------------------------------------------
 *  Slot-assignment table generated and verified once during firmware startup.
 *  Each row:
 *      { initiator, responder_count, responders[ILV_CAP] (0-padded) }
 *  Node addresses are 1..NODE_COUNT; node NODE_COUNT is the sink (never an
 *  initiator).  The responder order defines each responder's sub-slot index,
 *  which indexes the 'G' Final timestamp array.
 * ========================================================================= */

/* This node runs exactly one initiator slot per cycle; set once it has been
 * dispatched so node_tdma_current_slot_kind() moves on to the report phase
 * (immediately, for the sink which never initiates). */
static volatile uint8_t n_ilv_slot_done = 0u;

/* Milestone 2: every node (initiators AND the sink) broadcasts one 'D'
 * distance-table report per cycle, in its own staggered sub-slot after the
 * last interleaved block.  Set once the report slot has been dispatched. */
static volatile uint8_t n_ilv_report_done = 0u;
static uint8_t n_ilv_schedule[ILV_SLOTS][2u + ILV_CAP];

STATIC_ASSERT(NODE_COUNT >= 2, ilv_node_count_too_small);
STATIC_ASSERT(NODE_COUNT <= MAX_NODES, ilv_node_count_exceeds_max_nodes);

uint8_t node_tdma_ilv_initiator(uint8_t slot)
{
    return n_ilv_schedule[slot][0];
}

uint8_t node_tdma_ilv_resp_count(uint8_t slot)
{
    return n_ilv_schedule[slot][1];
}

const uint8_t *node_tdma_ilv_responders(uint8_t slot)
{
    return &n_ilv_schedule[slot][2];
}

int16_t node_tdma_ilv_my_slot(void)
{
    uint8_t s;

    for (s = 0u; s < ILV_SLOTS; s++)
    {
        if (n_ilv_schedule[s][0] == g_node_cfg.my_addr)
            return (int16_t)s;
    }
    return -1;  /* sink / not an initiator */
}

int16_t node_tdma_ilv_my_resp_index(uint8_t initiator)
{
    uint8_t s, i, cnt;
    const uint8_t *resp;

    for (s = 0u; s < ILV_SLOTS; s++)
    {
        if (n_ilv_schedule[s][0] != initiator)
            continue;

        cnt  = n_ilv_schedule[s][1];
        resp = &n_ilv_schedule[s][2];
        for (i = 0u; i < cnt; i++)
        {
            if (resp[i] == (uint8_t)g_node_cfg.my_addr)
                return (int16_t)i;
        }
        return -1;  /* initiator's slot found, but I am not one of its responders */
    }
    return -1;      /* no slot has this initiator */
}
#endif /* USE_INTERLEAVED_DSTWR */

int node_tdma_init(void)
{
#if USE_INTERLEAVED_DSTWR
    uint8_t scratch[MAX_NODES * MAX_NODES];
    ilv_schedule_status_t status;

    if (g_node_cfg.node_count != NODE_COUNT
        || g_node_cfg.node_count < 2u
        || g_node_cfg.node_count > MAX_NODES)
        return -(int)ILV_SCHEDULE_INVALID_ARGUMENT;

    status = ilv_schedule_build(g_node_cfg.node_count,
                                &n_ilv_schedule[0][0],
                                sizeof(n_ilv_schedule),
                                (uint8_t)(2u + ILV_CAP),
                                scratch,
                                sizeof(scratch));
    if (status != ILV_SCHEDULE_OK)
        return -(int)status;
#endif

    return 0;
}

/* ============================================================================
 *  Forward declarations
 * ========================================================================= */
static uint16_t node_tdma_get_pair_slot(void);
static node_tdma_delay_status_t node_tdma_get_next_delay(uint16_t *delay_ms);
static void TIM1_LoadOverflowDelay(TIM_HandleTypeDef *htim, uint16_t delay_ticks);

/* ============================================================================
 *  Cycle entry / classification / mutation
 * --------------------------------------------------------------------------
 *  These three small functions are the only legitimate way to mutate the
 *  cycle state from outside this file.
 * ========================================================================= */

/**
 * @brief  Begin a fresh TDMA cycle.
 * @details Records HAL_GetTick() as the cycle start and resets n_dest_addr
 *          to my_addr + 1 (the first peer in the upper-triangle schedule).
 *          Called by node_ranging_send_beacon() on the leader side and by
 *          node_ranging_handle_beacon() on every slave so both ends share
 *          a common cycle baseline (modulo radio propagation).
 */
void node_tdma_start_cycle(void)
{
    n_tdma_cycle_start_ms = HAL_GetTick();
    n_dest_addr           = g_node_cfg.my_addr + 1;
    n_tdma_slot_pending   = 0u;
#if USE_INTERLEAVED_DSTWR
    n_ilv_slot_done       = 0u;   /* re-arm this node's single initiator slot */
    n_ilv_report_done     = 0u;   /* re-arm this node's single 'D' report slot */
    n_ilv_d1_anchor_seen  = 0u;   /* allow one D1 report-phase re-anchor       */
#endif

    node_ranging_reset_cycle_data();
}

/**
 * @brief  Classify the current value of n_dest_addr — single source of truth.
 * @return Slot kind, derived from n_dest_addr vs g_node_cfg.node_count.
 *
 * @retval NODE_TDMA_SLOT_PAIR    n_dest_addr <= node_count
 *                                — initiator Poll to peer at n_dest_addr.
 *                                  (Responder broadcasts 'M' at end of slot.)
 * @retval NODE_TDMA_SLOT_END     otherwise (past last PAIR slot) — no slot
 *                                work to do.
 *
 * @details Every consumer (timer ISR via node_ranging_run_slot(), the delay
 *          calculator, debug prints) goes through this function so the
 *          "what kind of slot is this" decision lives in exactly one place.
 */
node_tdma_slot_kind_t node_tdma_current_slot_kind(void)
{
#if USE_INTERLEAVED_DSTWR
    /* This node initiates its single assigned slot once per cycle (the sink
     * skips straight past this — it only responds to broadcast Polls), then
     * every node broadcasts its 'D' distance-table report once, in its own
     * staggered sub-slot after the last interleaved block (milestone 2). */
    if (!n_ilv_slot_done && node_tdma_ilv_my_slot() >= 0)
        return NODE_TDMA_SLOT_INTERLEAVED;
    if (!n_ilv_report_done)
        return NODE_TDMA_SLOT_ILV_REPORT;
    return NODE_TDMA_SLOT_END;
#else
    const uint8_t nc = g_node_cfg.node_count;

    if (n_dest_addr <= nc)
        return NODE_TDMA_SLOT_PAIR;
    return NODE_TDMA_SLOT_END;
#endif
}

/**
 * @brief  Peer address for the current PAIR slot.
 * @return n_dest_addr if the current slot kind is PAIR, otherwise 0.
 * @details Convenience accessor for node_ranging_send_poll() — phrases "who am I
 *          polling right now" through the same classifier that drives the
 *          slot dispatcher, so the two stay in sync by construction.
 */
uint16_t node_tdma_current_pair_peer(void)
{
    return (node_tdma_current_slot_kind() == NODE_TDMA_SLOT_PAIR)
         ? n_dest_addr : 0u;
}

/**
 * @brief  Advance n_dest_addr to the next slot.
 * @details Called by node_ranging_run_slot() at the end of every slot —
 *          the only legitimate way to move the cycle pointer forward.
 *          The next call to node_tdma_start_timer() schedules against
 *          the new value.
 */
void node_tdma_advance(void)
{
#if USE_INTERLEAVED_DSTWR
    /* Mark the phase that just ran (the done-flag is still clear here, so the
     * classifier still reports the slot kind that was dispatched). */
    switch (node_tdma_current_slot_kind())
    {
    case NODE_TDMA_SLOT_INTERLEAVED:
        n_ilv_slot_done = 1u;     /* one initiator slot per node               */
        break;
    case NODE_TDMA_SLOT_ILV_REPORT:
        n_ilv_report_done = 1u;   /* one 'D' report per node — cycle is END   */
        break;
    default:
        break;
    }
#else
    n_dest_addr++;
#endif
}

/* ============================================================================
 *  Slot index math
 * ========================================================================= */

/**
 * @brief  Return the TDMA slot assigned to this node and n_dest_addr.
 * @return Data slot index for the pair, or 0 on invalid input.
 * @details Uses:
 *          - source address      = g_node_cfg.my_addr
 *          - destination address = n_dest_addr
 *          - node count          = g_node_cfg.node_count
 *
 *          Slot 0 is reserved for beacon/future sync use.
 *          Data slots start from 1.
 *
 *          The ranging flow schedules only ordered pairs where:
 *          g_node_cfg.my_addr < n_dest_addr.
 */
static uint16_t node_tdma_get_pair_slot(void)
{
    uint32_t slot;

    slot = ((g_node_cfg.my_addr - 1u) * g_node_cfg.node_count)
         - (((g_node_cfg.my_addr - 1u) * g_node_cfg.my_addr) / 2u)
         + (n_dest_addr - g_node_cfg.my_addr);

    return (uint16_t)slot;
}



/* ============================================================================
 *  Delay calculation
 * --------------------------------------------------------------------------
 *  Every slot-kind decision goes through node_tdma_current_slot_kind() so
 *  the what-kind-of-slot logic lives in exactly one place.
 * ========================================================================= */

/**
 * @brief  Calculate delay until this node's next TDMA transmission slot.
 * @param  delay_ms  Output delay in milliseconds until the next slot.
 * @return TDMA delay calculation status.
 *
 * @retval NODE_TDMA_DELAY_OK       delay_ms contains a valid non-zero delay.
 * @retval NODE_TDMA_DELAY_NO_SLOT  Cycle complete (SLOT_END) — nothing more
 *                                  to schedule.
 * @retval NODE_TDMA_DELAY_ERROR    Invalid TDMA scheduler/configuration state
 *                                  (e.g. target slot already passed).
 *
 * @details Uses module-scope state instead of arguments:
 *          - source address      = g_node_cfg.my_addr
 *          - destination address = n_dest_addr
 *          - node count          = g_node_cfg.node_count
 *          - time source         = HAL_GetTick()
 *
 *          Slot 0 is reserved for beacon/future sync. Pairwise ranging slots
 *          start from slot 1.
 *
 *          A valid delay is returned through delay_ms only when the function
 *          returns NODE_TDMA_DELAY_OK. On every other status, delay_ms is set
 *          to 0.
 */
static node_tdma_delay_status_t node_tdma_get_next_delay(uint16_t *delay_ms)
{
    uint32_t current_time_ms;
    uint32_t elapsed_ms;
    uint16_t target_slot;
    uint32_t target_slot_start_ms;
    int32_t  delay_calc_ms;

    /* Output pointer must be valid. */
    if (delay_ms == NULL)
        return NODE_TDMA_DELAY_ERROR;

    *delay_ms = 0u;

    current_time_ms = HAL_GetTick();
    elapsed_ms      = current_time_ms - n_tdma_cycle_start_ms;

    switch (node_tdma_current_slot_kind())
    {
    case NODE_TDMA_SLOT_PAIR:
        target_slot = node_tdma_get_pair_slot();
        /* Slot-mapping must never resolve to the reserved beacon slot. */
        if (target_slot == 0u)
            return NODE_TDMA_DELAY_ERROR;
        target_slot_start_ms = (uint32_t)target_slot * NODE_TDMA_BLOCK_MS;
        break;

#if USE_INTERLEAVED_DSTWR
    case NODE_TDMA_SLOT_INTERLEAVED:
        /* Slot 0 is the beacon; interleaved table slot s occupies global slot s+1. */
        target_slot = (uint16_t)(node_tdma_ilv_my_slot() + 1);
        if (target_slot == 0u)
            return NODE_TDMA_DELAY_ERROR;
        target_slot_start_ms = (uint32_t)target_slot * NODE_TDMA_BLOCK_MS;
        break;

    case NODE_TDMA_SLOT_ILV_REPORT:
        /* 'D' report slot: right after the last interleaved block, staggered
         * per node address by the active TDMA slot duration.  The ranging
         * guard is not duplicated between these simple broadcasts. */
        target_slot_start_ms = (uint32_t)(1u + ILV_SLOTS) * NODE_TDMA_BLOCK_MS
                             + (uint32_t)(g_node_cfg.my_addr - 1u)
                               * ILV_D_REPORT_SLOT_MS;
        break;
#endif

    case NODE_TDMA_SLOT_END:
    default:
        return NODE_TDMA_DELAY_NO_SLOT;
    }

    delay_calc_ms = (int32_t)target_slot_start_ms - (int32_t)elapsed_ms;

    // printf("TDMA delay calc: current=%lu ms, elapsed=%lu ms, target_slot=%u, target_start=%lu ms, delay_calc=%ld ms\n",
    //        current_time_ms, elapsed_ms, target_slot, target_slot_start_ms, delay_calc_ms);

    /* The target slot must still be ahead in the current TDMA cycle. */
    if (delay_calc_ms <= 0)
        return NODE_TDMA_DELAY_ERROR;

    /* Timer delay must fit in the supported timer range. */
    if (delay_calc_ms * NODE_TIM_TICKS_PER_MS > NODE_TIM_TOP)
        return NODE_TDMA_DELAY_ERROR;

    *delay_ms = (uint16_t)delay_calc_ms;
    return NODE_TDMA_DELAY_OK;
}


/* ============================================================================
 *  Timer arming
 * ========================================================================= */

/**
 * @brief  Schedule and arm TIM1 for this node's next TDMA slot.
 * @return TDMA delay calculation status (see node_tdma_get_next_delay()).
 *
 * @retval NODE_TDMA_DELAY_OK       TIM1 was loaded and started successfully.
 * @retval NODE_TDMA_DELAY_NO_SLOT  Cycle complete for this node — timer left
 *                                  disarmed; the radio remains in whatever
 *                                  state the previous slot left it in.
 * @retval NODE_TDMA_DELAY_ERROR    Scheduler / configuration error (e.g.
 *                                  target slot already passed).
 *
 * @details Safe to call from both the timer ISR (typical path, at every
 *          slot boundary) and from non-ISR code — e.g.
 *          node_ranging_send_beacon() / node_ranging_handle_beacon()
 *          arming the first slot of a freshly-started cycle.
 */
node_tdma_delay_status_t node_tdma_start_timer(void)
{
    uint16_t next_delay;
    node_tdma_delay_status_t status;

    status = node_tdma_get_next_delay(&next_delay);

    // printf("Starting TDMA timer for N%d → N%d: delay=%u ms, status=%d\n",
    //        g_node_cfg.my_addr, n_dest_addr, next_delay, status);

    if (status != NODE_TDMA_DELAY_OK)
        return status;

    TIM1_LoadOverflowDelay(&UWB_htim, next_delay * NODE_TIM_TICKS_PER_MS);
    HAL_TIM_Base_Start_IT(&UWB_htim);

    return NODE_TDMA_DELAY_OK;
}

#if USE_INTERLEAVED_DSTWR
uint8_t node_tdma_resync_ilv_report_from_d1(uint64_t d1_rx_ts)
{
    uint32_t anchor_hi32;
    uint32_t target_hi32;
    uint32_t now_hi32;
    uint32_t tick_hi32;
    uint32_t target_offset_us;
    uint32_t delay_ticks;
    int32_t  remaining_hi32;

    /* Node 1 owns the anchor frame; the out-of-mesh collector only listens. */
    if (g_node_cfg.is_collector || g_node_cfg.my_addr <= 1u
        || g_node_cfg.my_addr > g_node_cfg.node_count)
        return 0u;

    /* Re-anchor only a live, not-yet-expired report timer.  Any rejection
     * deliberately preserves the original Beacon-derived schedule. */
    if (n_ilv_d1_anchor_seen || n_ilv_report_done || n_tdma_slot_pending
        || node_tdma_current_slot_kind() != NODE_TDMA_SLOT_ILV_REPORT
        || (UWB_htim.Instance->CR1 & TIM_CR1_CEN) == 0u)
        return 0u;

    target_offset_us = ((uint32_t)g_node_cfg.my_addr - 1u)
                     * ILV_D_REPORT_SLOT_US;
    anchor_hi32 = (uint32_t)(d1_rx_ts >> 8);
    /* D1 timestamps its RMARKER, not the report boundary that dispatched it.
     * Remove the modeled SHR so D1-anchored nodes remain aligned with a node
     * that retained the Beacon-derived schedule after missing D1. */
    target_hi32 = anchor_hi32 - ILV_US_TO_HI32(ILV_SHR_AIRTIME_BUDGET_US)
                 + ILV_US_TO_HI32(target_offset_us);
    now_hi32 = dwt_readsystimestamphi32();
    remaining_hi32 = (int32_t)(target_hi32 - now_hi32);
    if (remaining_hi32 <= 0)
        return 0u;

    /* Round upward so timer quantisation can never dispatch before the
     * D1-anchored boundary. */
    tick_hi32 = ILV_US_TO_HI32(NODE_TIM_TICK_US);
    delay_ticks = ((uint32_t)remaining_hi32 + tick_hi32 - 1u) / tick_hi32;
    if (delay_ticks == 0u || delay_ticks > NODE_TIM_TOP)
        return 0u;

    HAL_TIM_Base_Stop_IT(&UWB_htim);
    TIM1_LoadOverflowDelay(&UWB_htim, (uint16_t)delay_ticks);
    /* Stop_IT always leaves the handle READY, so Start_IT cannot fail here. */
    (void)HAL_TIM_Base_Start_IT(&UWB_htim);

    n_ilv_d1_anchor_seen = 1u;   /* duplicate D1 frames are ignored */
    return 1u;
}
#endif

/**
 * @brief  Run deferred TDMA slot work from the main loop.
 * @details Consumes a pending timer-expiry flag posted by the TIM1 ISR,
 *          runs the current slot via node_ranging_run_slot(), then arms
 *          TIM1 for the next slot. Returns immediately when no slot is
 *          pending.
 */
void node_tdma_service(void)
{
    node_tdma_slot_kind_t slot_kind;
    uint32_t boundary_cyccnt;
    uint32_t cycles_per_us;
    uint32_t dispatch_late_us;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();

    if (!n_tdma_slot_pending)
    {
        if (!primask)
            __enable_irq();
        return;
    }

    n_tdma_slot_pending = 0u;
    boundary_cyccnt = n_tdma_slot_boundary_cyccnt;

    if (!primask)
        __enable_irq();

    slot_kind = node_tdma_current_slot_kind();
    cycles_per_us = SystemCoreClock / 1000000u;
    dispatch_late_us = (cycles_per_us == 0u)
                     ? 0u
                     : (DWT->CYCCNT - boundary_cyccnt) / cycles_per_us;

#if USE_INTERLEAVED_DSTWR
    if (slot_kind == NODE_TDMA_SLOT_INTERLEAVED &&
        dispatch_late_us > ILV_POLL_DISPATCH_MAX_LATE_US)
    {
        n_ilv_late_poll_count++;
        printf("[N%d] skipped late ILV Poll: late=%luus count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned long)dispatch_late_us,
               (unsigned)n_ilv_late_poll_count);
        node_tdma_advance();
        (void)node_tdma_start_timer();
        return;
    }

    if (slot_kind == NODE_TDMA_SLOT_ILV_REPORT &&
        dispatch_late_us > ILV_D_DISPATCH_MAX_LATE_US)
    {
        n_ilv_late_report_count++;
        printf("[N%d] skipped late ILV D report: late=%luus count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned long)dispatch_late_us,
               (unsigned)n_ilv_late_report_count);
        node_tdma_advance();
        (void)node_tdma_start_timer();
        return;
    }
#else
    (void)slot_kind;
    (void)dispatch_late_us;
#endif

    node_ranging_run_slot();
    (void)node_tdma_start_timer();
}


/**
 * @brief  Load TIM1 counter value for the next overflow interval.
 * @param  htim         HAL timer handle.
 * @param  delay_ticks  Number of timer ticks until next overflow.
 * @details TIM1 uses a fixed ARR value. The requested interval is set by
 *          preloading CNT so that overflow occurs after delay_ticks.
 *
 * @note   The caller is responsible for stopping the timer before calling
 *         this function and restarting it afterward.
 */
static void TIM1_LoadOverflowDelay(TIM_HandleTypeDef *htim,
                                   uint16_t delay_ticks)
{
    /* Keep fixed timer overflow boundary */
    __HAL_TIM_SET_AUTORELOAD(htim, NODE_TIM_TOP);

    /* Preload CNT so overflow occurs after delay_ticks */
    __HAL_TIM_SET_COUNTER(htim,
                          (uint16_t)(NODE_TIM_TOP - delay_ticks + 1u));

    /* Clear pending update event before restart */
    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);
}

/* ============================================================================
 *  Timer ISR
 * --------------------------------------------------------------------------
 *  The ISR is intentionally tiny: stop the timer, hand off to the slot
 *  dispatcher in node_ranging.c, then schedule the next slot.  The
 *  dispatcher classifies via node_tdma_current_slot_kind() so the "what
 *  to do" decision lives in one place only.
 * ========================================================================= */

/**
 * @brief  Timer ISR callback — fires at each TDMA slot boundary.
 * @param  htim HAL timer handle. Only UWB_TIMTER is handled.
 * @details Runs the slot work via node_ranging_run_slot() and arms the next
 *          slot via node_tdma_start_timer().  If the cycle is complete,
 *          node_tdma_start_timer() returns NO_SLOT and the timer stays idle
 *          until the next beacon.
 *
 * @note   Collision back-off is intentionally not used here. TDMA owns the
 *         transmission timing.
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == UWB_TIMTER)
    {
        HAL_TIM_Base_Stop_IT(&UWB_htim);
        n_tdma_slot_boundary_cyccnt = DWT->CYCCNT;
        n_tdma_slot_pending = 1u;
    }
}
