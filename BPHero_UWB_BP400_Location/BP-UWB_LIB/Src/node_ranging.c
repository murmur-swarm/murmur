/**
 * @file    node_ranging.c
 * @brief   Mesh DS-TWR ranging — implementation.
 * @details Owns every static needed by mesh ranging:
 *            - DS-TWR timestamps (initiator + responder sides).
 *            - Per-pair Kalman states and the unified distance table.
 *            - The collector's active/export distance-matrix snapshots.
 *            - Phase 4 auto-repeat control flags.
 *
 *          The per-slot dispatcher node_ranging_run_slot() at the bottom of
 *          this file is the single entry point called by the TIM1 ISR in
 *          node_tdma.c — it branches on node_tdma_current_slot_kind() and
 *          drives the per-slot work (Poll TX, leader report).
 *
 *          Function organisation (top to bottom):
 *            1. Init.
 *            2. Forward declarations of file-local helpers.
 *            3. RX-side handlers in DS-TWR flow order:
 *                 Beacon → Poll → Ack → Final → Measurement.
 *            4. TX-side frame builders.
 *            5. Leader-only matrix helpers (update + UART export).
 *            6. Phase 4 hook.
 *            7. Slot dispatcher.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>             /* strlen for UART line emission */
#include "stm32f1xx_hal.h"
#include "deca_device_api.h"
#include "deca_regs.h"          /* SYS_STATUS_RXRFTO — ilv response-window hook */
#include "port.h"               /* UWB_USART */
#include "frame_header.h"       /* srd_msg_dsss, FINAL_MSG_* timestamp offsets */
#include "common_header.h"      /* uint64 / int64 typedefs */
#include "bphero_uwb.h"         /* msg_f_send, MAX_NODES, RESP_RX_TIMEOUT_UUS */
#include "dwm1000_timestamp.h"  /* get_rx_timestamp_u64, get_tx_timestamp_u64 */
#include "kalman.h"             /* KalmanState_t, KalMan_Init_State */
#include "node_main.h"          /* g_node_cfg */
#include "node_common.h"        /* frame-length constants, node_* helpers */
#include "node_ranging.h"
#include "node_tdma.h"          /* n_dest_addr, slot kind, start_cycle/timer */
#include "usart.h"

/* ============================================================================
 *  DS-TWR Timestamps — both initiator and responder roles
 * --------------------------------------------------------------------------
 *  Every mesh node plays both roles in turn:
 *    - Initiator: records poll_tx, resp_rx, final_tx (this node sent Poll).
 *    - Responder: records poll_rx, resp_tx, final_rx (this node received Poll).
 * ========================================================================= */

/* Initiator-side timestamps (when this node sends a Poll) */
static uint64 n_poll_tx_ts;
static uint64 n_resp_rx_ts;
static uint64 n_final_tx_ts;

/* Responder-side timestamps needed before Final arrives. */
static uint64 n_poll_rx_ts;
static uint64 n_resp_tx_ts;

typedef struct
{
    volatile uint8_t pending;
    uint64 final_rx_ts;
    uint64 poll_rx_ts;
    uint64 resp_tx_ts;
    uint8_t peer_addr;
    uint32 poll_tx_ts_32;
    uint32 resp_rx_ts_32;
    uint32 final_tx_ts_32;
} node_pending_final_t;

/* Depth-1 responder-side Final snapshot: ISR captures one pending exchange,
 * main-loop service drains it later for DS-TWR math + M broadcast.
 * A second Final arriving before the first is drained overwrites this
 * snapshot; the overwrite counters below make that otherwise-silent drop
 * visible in logs. */
static node_pending_final_t n_pending_final = {0};
static volatile uint16_t n_pending_final_overwrite_count = 0u;
static uint16_t n_pending_final_overwrite_reported = 0u;

#if USE_INTERLEAVED_DSTWR
/* Interleaved DS-TWR (Phase 4) — initiator-side response collection.
 * In its single slot per cycle this node broadcasts a Poll, gathers each
 * responder's Response RX timestamp into resp_rx_32[] indexed by the responder's
 * position in the slot's responder list (node_tdma_ilv_responders), then
 * broadcasts one 'G' Final carrying the whole array so each responder computes
 * its own distance. */
typedef struct
{
    volatile uint8_t active;        /* a Poll is out and Responses are being collected */
    uint8_t  slot;                  /* this node's interleaved slot index              */
    uint8_t  expected;              /* responder count for the slot                    */
    uint8_t  received;              /* Responses collected so far                      */
    uint16_t valid_mask;            /* bit k => resp_rx_32[k] is valid                 */
    uint32_t window_end_hi32;       /* SYS_TIME (hi-32) deadline of the response
                                     * window — past it the 'G' goes out with a
                                     * partial valid_mask instead of waiting forever */
    uint32_t resp_rx_32[ILV_CAP];   /* per-responder RX timestamp (truncated 32-bit)   */
} node_ilv_collect_t;

static node_ilv_collect_t n_ilv = {0};

typedef enum
{
    NODE_ILV_TX_NONE = 0,
    NODE_ILV_TX_RESPONSE,
    NODE_ILV_TX_FINAL
} node_ilv_tx_kind_t;

typedef struct
{
    volatile uint8_t kind;      /* published last by the IRQ-side scheduler */
    uint32_t rmarker_hi32;      /* requested delayed-TX RMARKER */
    uint32_t deadline_hi32;     /* scheduled RMARKER + tail/completion grace */
} node_ilv_tx_pending_t;

#define ILV_TX_COMPLETE_GRACE_US 500u

static volatile node_ilv_tx_pending_t n_ilv_tx = {
    NODE_ILV_TX_NONE, 0u, 0u
};
static volatile uint16_t n_stat_ilv_tx_timeout = 0u;
static uint16_t n_stat_ilv_tx_timeout_reported = 0u;

/* Partial-'G' diagnostics (initiator side), reported on change from the main
 * loop like n_pending_final_overwrite_count:
 *   partial_g    — the response-window deadline expired with SOME 'Q's missing;
 *                  the 'G' still went out and only the missing pairs were lost
 *                  (before this mechanism a single lost 'Q' killed the slot).
 *   empty_window — the deadline expired with NO 'Q' collected at all; nothing
 *                  useful to broadcast, the slot is abandoned (Poll lost to
 *                  every responder, or this initiator is deaf). */
static volatile uint16_t n_stat_ilv_partial_g = 0u;
static uint16_t n_stat_ilv_partial_g_reported = 0u;
static volatile uint16_t n_stat_ilv_empty_window = 0u;
static uint16_t n_stat_ilv_empty_window_reported = 0u;

/* Milestone 2 — responder-side row accumulation.  Bit idx set => this node
 * computed n_dist_cm[idx] as a RESPONDER this cycle.  Initiator-side updates
 * (arriving via other nodes' 'D' frames) must NOT enter this node's own row —
 * the mask keeps the two apart.  Reported once per cycle by
 * node_ranging_send_d_table() in this node's report sub-slot; reset by
 * node_ranging_reset_cycle_data() (beacon / ISR context, hence volatile). */
static volatile uint16_t n_ilv_row_mask = 0u;
/* Future-proofing for a report order in which the leader's own D row can be
 * the final missing contribution.  With the current address-ordered report
 * phase and leader address 1, the leader transmits D first, so this path is not
 * reachable today.  If report ordering changes, the sender cannot restart the
 * cycle inline because node_ranging_run_slot() still has to advance the report
 * slot; node_ranging_service() consumes the flag immediately afterwards. */
static volatile uint8_t n_ilv_cycle_complete_pending = 0u;
#endif /* USE_INTERLEAVED_DSTWR */

/* ============================================================================
 *  Ranging State
 * ========================================================================= */

#if USE_DISTANCE_FILTER
/** @brief Per-node Kalman filter states (Phase 1 per-pair filtering). */
// static KalmanState_t n_kalman_states[MAX_NODES] = {0};

#define MOVING_AVG_WINDOW_SIZE  5

typedef struct
{
    double buffer[MOVING_AVG_WINDOW_SIZE];
    uint8_t index;
    uint8_t count;
    double sum;
} MovingAvgFilter_t;

static MovingAvgFilter_t n_mavg_filters[MAX_NODES] = {0};

static void MovingAvg_Reset(MovingAvgFilter_t *f)
{
    uint8_t i;

    f->index = 0;
    f->count = 0;
    f->sum = 0.0;

    for (i = 0; i < MOVING_AVG_WINDOW_SIZE; i++)
        f->buffer[i] = 0.0;
}

static double MovingAvg_Update(MovingAvgFilter_t *f, double sample)
{
    if (f->count < MOVING_AVG_WINDOW_SIZE)
    {
        f->buffer[f->index] = sample;
        f->sum += sample;
        f->count++;
    }
    else
    {
        f->sum -= f->buffer[f->index];
        f->buffer[f->index] = sample;
        f->sum += sample;
    }

    f->index++;
    if (f->index >= MOVING_AVG_WINDOW_SIZE)
        f->index = 0;

    return f->sum / f->count;
}
#endif  /* USE_DISTANCE_FILTER */

/* Phase 4 auto-ranging control (leader only). */
volatile bool node_ranging_phase4_enabled = false;
volatile bool node_ranging_phase4_continuous = false;
volatile uint32_t node_ranging_phase4_remaining_iterations = 0;

#if DEBUG_MODE
/** @brief Debug-only gap before each leader Poll in the cycle after Beacon. */
#define NODE_RANGING_LEADER_POLL_DELAY_US 200u

/** @brief Leader is in a beacon-started cycle whose Poll TX is debug-delayed. */
static uint8_t n_leader_poll_delay_active = 0u;
#endif

/* ============================================================================
 *  Diagnostic counters — cumulative DS-TWR stage progression since boot
 * --------------------------------------------------------------------------
 *  Each node tracks its own initiator-side activity.  The values are
 *  broadcast in every M frame (see send_measurement) so the leader can
 *  observe every other node's progress without per-slave UART.  The leader
 *  also has its own counters that appear directly in the STATS line.
 *
 *  Counter semantics (initiator side):
 *    P  poll_sent      incremented after every successful Poll TX
 *    A  ack_received   incremented on entry to handle_ack
 *    F  final_sent     incremented after a successful Final TX schedule
 *    H  hpdwarn_count  incremented when DELAYED Final TX rejected (HPDWARN)
 *
 *  Drop localisation (read Python-side as deltas between STATS lines):
 *    ΔP == 0          : node didn't initiate this slot (timer didn't fire)
 *    ΔP > ΔA          : Poll sent but Ack lost on air (or responder missed
 *                       the Poll, never replied)
 *    ΔA > ΔF          : got Ack but Final TX rejected — see ΔH
 *    ΔF > 0, ΔM == 0  : Final sent but responder couldn't compute or
 *                       broadcast M was lost
 *
 *  uint16 is enough for ~65k events ≈ 1.8 h at 10 Hz with 1 event/cycle.
 *  Wrap is handled by the Python logger via (a - b) & 0xFFFF.
 * ========================================================================= */
/* Initiator-side counters (this node was the Poll sender). */
static volatile uint16_t n_stat_poll_sent       = 0;
static volatile uint16_t n_stat_ack_received    = 0;
static volatile uint16_t n_stat_final_sent      = 0;
static volatile uint16_t n_stat_hpdwarn_count   = 0;

/** @brief Beacons accepted by handle_beacon.  Leader's B stays at 0. */
static volatile uint16_t n_stat_beacon_received = 0;

/* Responder-side counters (this node was the Poll receiver).
 * Comparing initiator's TX counters against responder's RX counters across
 * the radio tells us where a drop happened on air:
 *   ΔP_init > ΔPr_resp     →  Poll lost on air (initiator→responder)
 *   ΔAs_resp > ΔA_init     →  Ack lost on air  (responder→initiator)
 *   ΔF_init > ΔFr_resp     →  Final lost on air (initiator→responder)
 *   ΔMt_resp matches leader's d_X_Y populated  →  M reached leader OK
 *   ΔMt_resp > 0 but d=0   →  M lost on air (responder→leader)
 */
static volatile uint16_t n_stat_poll_received        = 0;
static volatile uint16_t n_stat_ack_sent             = 0;
static volatile uint16_t n_stat_final_received       = 0;
static volatile uint16_t n_stat_m_broadcast_sent     = 0;
#if DEBUG_MODE
static volatile uint16_t n_stat_m_received_collector = 0;
#endif

#if DEBUG_MODE && USE_INTERLEAVED_DSTWR
/** @brief Collector-only: per-source 'D' report accounting.  Index = src-1.
 *
 *  A node's 'D' carries ONLY the pairs it measured as a responder, so a 'D'
 *  that never lands costs that node its whole row of the matrix — the
 *  dominant incomplete-cycle signature at N=6.  The aggregate
 *  n_stat_m_received_collector cannot say WHICH node's row went missing, nor
 *  separate the two ways a row can vanish:
 *
 *    d_rx    — 'D' frames received from this src.  Short vs. that src's Mt
 *              => the frame was lost on air (or never left the responder).
 *    d_empty — of those, how many arrived with count == 0.  High => the
 *              frame is fine and the src simply measured nothing that cycle
 *              (missed the 'G's, or its bit was clear in their valid_mask).
 *
 *  These counters stay live and cumulative.  A matching export-only snapshot
 *  is captured at the cycle boundary so UART output cannot mix cycle A's
 *  matrix with cycle B's diagnostics. */
static uint16_t n_stat_d_rx[MAX_NODES]    = {0};
static uint16_t n_stat_d_empty[MAX_NODES] = {0};

/** @brief Collector-only: each source's response-window health, carried in the
 *         ILV_D_STATS_EXTRA_LEN tail of its 'D'.  Index = src-1.
 *
 *    src_partial_g    — slots that node saved with a partial 'G' (deadline hit
 *                       with some 'Q's missing): the fix working, minus the
 *                       pairs that were actually lost.
 *    src_empty_window — slots it abandoned with no 'Q' at all: a Poll-delivery
 *                       problem, NOT a timing one.
 *
 *  Kept separate from node_collector_cycle_t.src_stats, whose layout mirrors
 *  node_ranging_pack_stats and is shared with the pairwise 'M' frame. */
static uint16_t n_stat_src_partial_g[MAX_NODES]    = {0};
static uint16_t n_stat_src_empty_window[MAX_NODES] = {0};

/** @brief Collector-only: each source's last hard-fault report, carried in the
 *         same 'D' tail.  fault_pc maps to a source line via the .map file;
 *         fault_count climbing across cycles means that node is reset-looping
 *         rather than recovering once.  Both zero for a node that has not
 *         faulted since power-on. */
static uint32_t n_stat_src_fault_pc[MAX_NODES]    = {0};
static uint16_t n_stat_src_fault_count[MAX_NODES] = {0};
#endif
/** @brief Column indices into node_collector_cycle_t.src_stats[] — must match payload layout
 *         written by send_measurement and parsed by handle_measurement. */
#define STAT_IDX_P   0   /* poll_sent       (initiator)  */
#define STAT_IDX_A   1   /* ack_received    (initiator)  */
#define STAT_IDX_F   2   /* final_sent      (initiator)  */
#define STAT_IDX_H   3   /* hpdwarn_count   (initiator)  */
#define STAT_IDX_B   4   /* beacon_received              */
#define STAT_IDX_PR  5   /* poll_received   (responder)  */
#define STAT_IDX_AS  6   /* ack_sent        (responder)  */
#define STAT_IDX_FR  7   /* final_received  (responder)  */
#define STAT_IDX_MT  8   /* m_broadcast_sent (responder) */

/** @brief Sentinel returned by node_ranging_addr_to_index() for invalid addresses. */
#define INVALID_NODE_IDX  MAX_NODES

/**
 * @brief  Map a node short address to an array index.
 * @param  addr  Low byte of the node's short address (1-based).
 * @return Index in [0, MAX_NODES-1], or INVALID_NODE_IDX if out of range.
 */
static uint8_t node_ranging_addr_to_index(uint8_t addr)
{
    return (addr > 0 && addr <= MAX_NODES) ? (addr - 1) : INVALID_NODE_IDX;
}

/* ============================================================================
 *  DS-TWR Final Timing (used by handle_ack to schedule a delayed TX)
 * ========================================================================= */

/**
 * @brief  Delayed TX time for Final frame, in DW1000 hi-32 DTU units.
 * @details Derived from the single FINAL_TX_DELAY_US source in node_tdma.h.
 *          Pairwise measures it from current SYS_TIME after Ack handling;
 *          interleaved measures it from the beginning of the G sub-slot.
 *          In both cases it is the lead time until the Final RMARKER.
 *          Gives the MCU enough headroom to read RX timestamp via SPI,
 *          build the Final payload (with embedded TX timestamp), and
 *          write it to the DW1000 TX buffer before the scheduled TX.
 *          DecaWave APS013 minimum is ~200 us; 1667 us is conservative.
 */
#define FINAL_TX_DELAY_DTU   ILV_US_TO_HI32(FINAL_TX_DELAY_US)

/** @brief Mask for converting hi-32 system time to full 40-bit timestamp. */
#define DW_TS_HI32_MASK      0xFFFFFFFEUL

/* ============================================================================
 *  Distance Table + Leader Matrix
 * --------------------------------------------------------------------------
 *  n_dest_addr lives in node_tdma.c (TDMA cycle pointer).
 *  It is declared `extern` in node_tdma.h and read freely from this file.
 * ========================================================================= */

/** @brief Unified distance table (cm) — updated from BOTH sides:
 *         case 'A' (initiator, j > my_addr) and case 'F' (responder, j < my_addr). */
static int n_dist_cm[MAX_NODES] = {0};

typedef struct
{
    int matrix[MAX_NODES][MAX_NODES];
    uint32_t pair_seen_mask;
    uint8_t pair_count;
    uint8_t matrix_complete;
#if DEBUG_MODE
    uint16_t src_stats[MAX_NODES][9];
    uint16_t leader_stats[10];
#endif
} node_collector_cycle_t;

#if DEBUG_MODE && USE_INTERLEAVED_DSTWR
/** @brief Export-only snapshot of cumulative Interleaved diagnostics.
 *
 * Live counters continue to accept the next cycle's 'D' frames while UART is
 * draining n_collector_export.  Capturing one copy at the same boundary as the
 * matrix keeps every STATS row consistent with the matrix being emitted without
 * doubling these arrays in both collector cycle buffers. */
typedef struct
{
    uint16_t d_rx[MAX_NODES];
    uint16_t d_empty[MAX_NODES];
    uint16_t partial_g[MAX_NODES];
    uint16_t empty_window[MAX_NODES];
    uint32_t fault_pc[MAX_NODES];
    uint16_t fault_count[MAX_NODES];
} node_interleaved_diag_snapshot_t;
#endif

/** @brief Leader-owned pair tracking for Phase 4 / incomplete-cycle logging. */
static uint32_t n_pair_seen_mask = 0u;
static uint8_t n_pair_count = 0u;

/** @brief HAL tick when the current ranging cycle started locally. */
static uint32_t n_cycle_start_tick_ms = 0u;

/** @brief Cached count of unique node pairs in the configured mesh. */
static uint8_t n_expected_pair_count = 0u;

/** @brief Cached Phase 4 timeout for one ranging cycle, in milliseconds. */
static uint32_t n_cycle_timeout_ms = 0u;

/** @brief Collector-owned active/export cycle snapshots. */
static node_collector_cycle_t n_collector_active = {0};
static node_collector_cycle_t n_collector_export = {0};

#if DEBUG_MODE && USE_INTERLEAVED_DSTWR
static node_interleaved_diag_snapshot_t n_collector_export_diag = {0};
#define NODE_D_RX(r)     n_collector_export_diag.d_rx[(r)]
#define NODE_D_EMPTY(r)  n_collector_export_diag.d_empty[(r)]
#define NODE_D_PG(r)     n_collector_export_diag.partial_g[(r)]
#define NODE_D_EW(r)     n_collector_export_diag.empty_window[(r)]
#define NODE_D_FPC(r)    n_collector_export_diag.fault_pc[(r)]
#define NODE_D_FCNT(r)   n_collector_export_diag.fault_count[(r)]
#else
#define NODE_D_RX(r)     0u
#define NODE_D_EMPTY(r)  0u
#define NODE_D_PG(r)     0u
#define NODE_D_EW(r)     0u
#define NODE_D_FPC(r)    0u
#define NODE_D_FCNT(r)   0u
#endif

/** @brief Collector flags for deferred UART export. */
static volatile uint8_t n_export_pending = 0u;
static volatile uint8_t n_uart_tx_in_progress = 0u;
static volatile uint16_t n_export_backlog_overflow_count = 0u;

/** @brief Collector: set once the first Beacon has been processed, so the
 *         cycle-classification at the next Beacon never fires a spurious
 *         EMPTY/INCOMPLETE for the (nonexistent) cycle before the first one. */
static volatile uint8_t n_collector_cycle_open = 0u;

/* ============================================================================
 *  Public API
 * ========================================================================= */

static void node_ranging_reset_collector_cycle(node_collector_cycle_t *cycle);
#if DEBUG_MODE && USE_INTERLEAVED_DSTWR
static void node_ranging_snapshot_interleaved_diag(void);
#endif

#if DEBUG_MODE
/** @brief Pack the 9 cumulative DS-TWR counters (18 bytes, uint16 BE) at d18. */
static void node_ranging_pack_stats(uint8_t *d18);
#if !USE_INTERLEAVED_DSTWR
/** @brief Leader-only self-report: broadcast own counters to the collector
 *         as an 'M' frame with src == peer == my_addr.  DEBUG_MODE only.
 *         Interleaved builds don't need it — the leader's counters ride its
 *         own 'D' report. */
static void node_ranging_send_leader_stats(void);
#endif
#endif

/**
 * @brief  Initialise the ranging module.
 * @details Resets the per-node Kalman filter states and moving-average
 *          filters used for range estimation.
 *
 *          Call once from node_main() after BPhero_UWB_Init() and before
 *          the first ranging packet is dispatched.
 */
void node_ranging_init(void)
{
#if USE_DISTANCE_FILTER
    uint8_t k;

    for (k = 0; k < MAX_NODES; k++)
    {
        // KalMan_Init_State(&n_kalman_states[k]);
        MovingAvg_Reset(&n_mavg_filters[k]);
    }
#endif

    n_expected_pair_count =
        (uint8_t)(((g_node_cfg.node_count * (g_node_cfg.node_count - 1u)) / 2u));
#if USE_INTERLEAVED_DSTWR
    /* Beacon block + N-1 interleaved blocks + the staggered 'D' report phase. */
    n_cycle_timeout_ms = ((uint32_t)(1u + ILV_SLOTS) * NODE_TDMA_BLOCK_MS)
                       + ((uint32_t)g_node_cfg.node_count
                          * ILV_D_REPORT_SLOT_MS) + 20u;
#else
    n_cycle_timeout_ms = ((uint32_t)(n_expected_pair_count + 1u) * NODE_TDMA_BLOCK_MS) + 20u;
#endif

    node_ranging_reset_collector_cycle(&n_collector_active);
    node_ranging_reset_collector_cycle(&n_collector_export);
#if DEBUG_MODE && USE_INTERLEAVED_DSTWR
    memset(&n_collector_export_diag, 0, sizeof(n_collector_export_diag));
#endif
    n_export_pending = 0u;
    n_uart_tx_in_progress = 0u;
    n_collector_cycle_open = 0u;
}

/**
 * @brief Reset ranging data for a new TDMA cycle.
 *
 * Clears the distance buffer for all nodes and, if the current node
 * is the leader, also clears the distance matrix.
 */
void node_ranging_reset_cycle_data(void)
{
    memset(n_dist_cm, 0, sizeof(n_dist_cm));
    n_cycle_start_tick_ms = HAL_GetTick();
    n_pending_final.pending = 0u;
#if USE_INTERLEAVED_DSTWR
    n_ilv_row_mask = 0u;
    n_ilv.active   = 0u;   /* a new Beacon must not leave a stale collection
                            * running into the fresh cycle's slots */
    n_ilv_tx.kind  = NODE_ILV_TX_NONE;
    n_ilv_cycle_complete_pending = 0u;
#endif

    if (!g_node_cfg.is_collector)
    {
        n_pair_seen_mask = 0u;
        n_pair_count = 0u;
    }

    /* n_stat_* are cumulative since boot — NOT reset per cycle.  The leader
     * computes per-cycle deltas in Python by diffing successive STATS lines. */
}

static void node_ranging_reset_collector_cycle(node_collector_cycle_t *cycle)
{
    if (cycle == NULL)
        return;

    memset(cycle, 0, sizeof(*cycle));
}

#if DEBUG_MODE && USE_INTERLEAVED_DSTWR
static void node_ranging_snapshot_interleaved_diag(void)
{
    memcpy(n_collector_export_diag.d_rx,
           n_stat_d_rx, sizeof(n_collector_export_diag.d_rx));
    memcpy(n_collector_export_diag.d_empty,
           n_stat_d_empty, sizeof(n_collector_export_diag.d_empty));
    memcpy(n_collector_export_diag.partial_g,
           n_stat_src_partial_g, sizeof(n_collector_export_diag.partial_g));
    memcpy(n_collector_export_diag.empty_window,
           n_stat_src_empty_window, sizeof(n_collector_export_diag.empty_window));
    memcpy(n_collector_export_diag.fault_pc,
           n_stat_src_fault_pc, sizeof(n_collector_export_diag.fault_pc));
    memcpy(n_collector_export_diag.fault_count,
           n_stat_src_fault_count, sizeof(n_collector_export_diag.fault_count));
}
#endif

static uint8_t node_ranging_pair_bit(uint8_t a, uint8_t b, uint32_t *bit)
{
    uint8_t i;
    uint8_t j;
    uint8_t idx;

    if (bit == NULL || a == b || a == 0u || b == 0u)
        return 0u;
    if (a > g_node_cfg.node_count || b > g_node_cfg.node_count)
        return 0u;

    i = (a < b) ? a : b;
    j = (a < b) ? b : a;
    idx = (uint8_t)(((i - 1u) * g_node_cfg.node_count)
                  - (((i - 1u) * i) / 2u)
                  + (j - i - 1u));
    if (idx >= 32u)
        return 0u;

    *bit = (1UL << idx);
    return 1u;
}

static uint8_t node_ranging_mark_pair_received(uint32_t *pair_seen_mask,
                                               uint8_t *pair_count,
                                               uint8_t a,
                                               uint8_t b)
{
    uint32_t bit;

    if (pair_seen_mask == NULL || pair_count == NULL)
        return 0u;
    if (!node_ranging_pair_bit(a, b, &bit))
        return 0u;

    if ((*pair_seen_mask & bit) != 0u)
        return 0u;

    *pair_seen_mask |= bit;
    (*pair_count)++;
    return 1u;
}

static void node_ranging_log_missing_pairs(void)
{
    uint8_t a;
    uint8_t b;
    uint32_t bit;
    uint8_t missing = 0u;

    printf("[N%d] PH4 timeout after %lu ms: got %u/%u pairs\r\n",
           g_node_cfg.my_addr,
           (unsigned long)(HAL_GetTick() - n_cycle_start_tick_ms),
           (unsigned)n_pair_count,
           (unsigned)n_expected_pair_count);

    for (a = 1u; a <= g_node_cfg.node_count; a++)
    {
        for (b = (uint8_t)(a + 1u); b <= g_node_cfg.node_count; b++)
        {
            if (!node_ranging_pair_bit(a, b, &bit))
                continue;

            if ((n_pair_seen_mask & bit) == 0u)
            {
                printf("[N%d] PH4 missing pair N%u-N%u\r\n",
                       g_node_cfg.my_addr,
                       (unsigned)a,
                       (unsigned)b);
                missing = 1u;
            }
        }
    }

    if (!missing)
        printf("[N%d] PH4 timeout but no missing pair was identified\r\n",
               g_node_cfg.my_addr);
}

static void node_ranging_phase4_advance_cycle(uint8_t complete)
{
    if (!node_ranging_phase4_enabled)
        return;

    if (!complete)
        node_ranging_log_missing_pairs();

#if DEBUG_MODE && !USE_INTERLEAVED_DSTWR
    /* Report the leader's own counters to the collector before the next cycle.
     * The leader is initiator-only and never sends a responder M, so this
     * self-report is the only way its STATS row and the cross-node air-loss
     * inference get real values.  Sent in the inter-cycle window (no PAIR slot
     * pending), the same TX context send_beacon uses below.
     * Interleaved milestone 2 has no such gap: EVERY node (leader included)
     * broadcasts a 'D' report carrying its counters, so this frame is redundant. */
    node_ranging_send_leader_stats();
#endif

    if (node_ranging_phase4_continuous)
    {
        node_ranging_send_beacon();
        return;
    }

    if (node_ranging_phase4_remaining_iterations > 0u)
        node_ranging_phase4_remaining_iterations--;

    if (node_ranging_phase4_remaining_iterations > 0u)
    {
        node_ranging_send_beacon();
        return;
    }

    node_ranging_phase4_enabled = false;
    node_ranging_phase4_continuous = false;
    node_ranging_phase4_remaining_iterations = 0u;
#if DEBUG_MODE
    n_leader_poll_delay_active = 0u;
#endif

    if (!complete)
        printf("[N%d] PH4 stopped after incomplete cycle\r\n",
               g_node_cfg.my_addr);
}

/* ============================================================================
 *  Forward declarations of file-local helpers
 * ========================================================================= */

static void node_ranging_send_poll(void);
#if !USE_INTERLEAVED_DSTWR
static void node_ranging_send_measurement(uint8_t idx, uint8_t peer_addr);
#else
static void node_ranging_send_d_table(void);
static void node_ilv_close_window(void);
#endif
static void node_ranging_init_measurement_frame(srd_msg_dsss *msg);
static void node_ranging_emit_matrix_block(const node_collector_cycle_t *cycle,
                                           const char *begin_tag,
                                           const char *end_tag);
static void node_ranging_export_collector_matrix(void);
static void node_ranging_export_partial_matrix(const node_collector_cycle_t *cycle);
static uint8_t node_ranging_pair_bit(uint8_t a, uint8_t b, uint32_t *bit);
static uint8_t node_ranging_mark_pair_received(uint32_t *pair_seen_mask,
                                               uint8_t *pair_count,
                                               uint8_t a,
                                               uint8_t b);
static void node_ranging_log_missing_pairs(void);
static void node_ranging_collector_handle_beacon(void);
static void node_ranging_collector_report_export_backlog_overflow(void);
static void node_ranging_reset_collector_cycle(node_collector_cycle_t *cycle);
static void node_ranging_uart_write_line(const char *line);
static void node_ranging_process_pending_final(void);

/* ============================================================================
 *  RX-side message handlers (Beacon → Poll → Ack → Final → Measurement, then D)
 * ========================================================================= */

 /**
 * @brief  RX-side handler for the Beacon ('B') message — slave entry point.
 * @param  msg  The just-received Beacon frame (unused — broadcast carries
 *              no useful payload beyond messageData[0] = 'B').
 * @details Resets the TDMA cycle pointer via node_tdma_start_cycle() and
 *          arms TIM1 for this node's first scheduled slot via
 *          node_tdma_start_timer().  The last node in the upper-triangle
 *          schedule has no PAIR slot of its own — node_tdma_start_timer()
 *          returns NO_SLOT in that case and the radio simply stays in RX
 *          (re-enabled by Node_Rx_Callback after this handler returns).
 */
void node_ranging_handle_beacon(const srd_msg_dsss *msg)
{
    (void)msg;

    n_stat_beacon_received++;

    
    if (g_node_cfg.is_collector)
    {
        node_ranging_collector_handle_beacon();
        return;
    }

    node_tdma_start_cycle();

    // printf("Received beacon, starting TDMA cycle with N%d\n", n_dest_addr);

    /* Slaves with at least one peer above them schedule their first PAIR slot.
     * The last node has only MEAS/END slots and node_tdma_start_timer() will
     * return NO_SLOT — Node_Rx_Callback re-enables RX after this handler. */
    (void)node_tdma_start_timer();
}

/**
 * @brief  RX-side handler for the Poll ('P') message.
 * @param  msg  The just-received Poll frame.
 * @details Builds and immediately transmits an Ack ('A') frame back to
 *          the Poll sender.
 *
 *          The RX callback captured @p rx_ts before the radio was taken
 *          out of RX.  This handler stores that captured Poll RX timestamp
 *          plus the just-sent Ack TX timestamp (`n_resp_tx_ts`) so the later
 *          deferred Final processing has deterministic responder-side timing
 *          state without reading timestamps after TX.
 */
void node_ranging_handle_poll(const srd_msg_dsss *msg, uint64 rx_ts)
{
    uint8_t idx = node_ranging_addr_to_index(msg_f_send.destAddr[0]);

    (void)msg;   /* dispatcher already populated msg_f_send.destAddr from sourceAddr */

    if (idx == INVALID_NODE_IDX)
        return;

    n_stat_poll_received++;

    msg_f_send.messageData[0] = 'A';  /* Ack */

    /* Transmit Ack immediately */
    dwt_forcetrxoff();
    dwt_writetxdata(ACK_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(ACK_FRAME_LEN, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
    n_stat_ack_sent++;

    n_poll_rx_ts = rx_ts;
    n_resp_tx_ts = get_tx_timestamp_u64();
}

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
void node_ranging_handle_ack(const srd_msg_dsss *msg, uint64 rx_ts)
{
    uint32 final_tx_time;
    int     rc;

    (void)msg;

    n_stat_ack_received++;

    n_resp_rx_ts = rx_ts;

    /* Schedule delayed Final TX */
    final_tx_time = dwt_readsystimestamphi32() + FINAL_TX_DELAY_DTU;
    dwt_setdelayedtrxtime(final_tx_time);
    n_final_tx_ts = (((uint64)(final_tx_time & DW_TS_HI32_MASK)) << 8);

    /* Build Final message with three embedded timestamps */
    msg_f_send.messageData[0] = 'F';
    final_msg_set_ts(&msg_f_send.messageData[FINAL_MSG_POLL_TX_TS_IDX],  n_poll_tx_ts);
    final_msg_set_ts(&msg_f_send.messageData[FINAL_MSG_RESP_RX_TS_IDX],  n_resp_rx_ts);
    final_msg_set_ts(&msg_f_send.messageData[FINAL_MSG_FINAL_TX_TS_IDX], n_final_tx_ts);

    /* Transmit Final (delayed).  rc != 0 means the system clock has already
     * passed final_tx_time (HPDWARN) — DW1000 auto-aborts the TX. We must
     * skip the poll_tx_complete (would otherwise time out on the safety
     * timeout) and abandon this exchange; the next Poll restarts ranging. */
    dwt_forcetrxoff();
    dwt_writetxdata(FINAL_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(FINAL_FRAME_LEN, 0);
    rc = dwt_starttx(DWT_START_TX_DELAYED);

    if (rc != DWT_SUCCESS)
    {
        n_stat_hpdwarn_count++;
        node_rx_reenable(0);
        return;   /* late TX — bail out without polling */
    }

    n_stat_final_sent++;
    (void)node_wait_tx_done();
    node_rx_reenable(0);
}

/**
 * @brief  Handle Final ('F') — capture responder state for deferred compute.
 * @details This node is the Responder: it sent the Ack and now receives the
 *          Final containing the Initiator's three timestamps.  The callback
 *          path snapshots the Final RX timestamp, the responder-side timing
 *          state already captured during Poll/Ack handling, and the payload's
 *          initiator timestamps.  It then defers the floating-point
 *          DS-TWR computation plus Measurement broadcast to
 *          node_ranging_service().  The snapshot is depth-1; if a second
 *          Final arrives before the first is drained, an overwrite counter
 *          records that event for diagnostics.
 */
void node_ranging_handle_final(const srd_msg_dsss *msg, uint64 rx_ts)
{
    n_stat_final_received++;

    if (n_pending_final.pending)
        n_pending_final_overwrite_count++;

    n_pending_final.final_rx_ts = rx_ts;
    n_pending_final.poll_rx_ts  = n_poll_rx_ts;
    n_pending_final.resp_tx_ts  = n_resp_tx_ts;
    n_pending_final.peer_addr   = msg_f_send.destAddr[0];

    final_msg_get_ts(&msg->messageData[FINAL_MSG_POLL_TX_TS_IDX],
                     &n_pending_final.poll_tx_ts_32);
    final_msg_get_ts(&msg->messageData[FINAL_MSG_RESP_RX_TS_IDX],
                     &n_pending_final.resp_rx_ts_32);
    final_msg_get_ts(&msg->messageData[FINAL_MSG_FINAL_TX_TS_IDX],
                     &n_pending_final.final_tx_ts_32);

    n_pending_final.pending = 1u;
}

/**
 * @brief  Handle Measurement ('M') — broadcast result of a PAIR exchange.
 * @details The responder broadcasts this frame at the end of every PAIR slot
 *          so every listener can observe the measurement.  Each receiver
 *          decides what to do based on its role in the exchange:
 *
 *            - If peer == my_addr → this node was the initiator of the
 *              exchange.  Update the local distance table n_dist_cm[src].
 *            - If is_collector   → collector fills the active matrix in
 *              both directions for the next cycle-boundary snapshot.
 *            - Otherwise         → broadcast is unrelated to this node; ignore.
 *
 *          A leader that was also the initiator hits both branches and
 *          gets both its n_dist_cm row and its matrix row populated.
 *
 * Message format (see node_common.h MEAS_PAYLOAD_LEN):
 *   [0]   'M'
 *   [1]   src  = responder address (sender)
 *   [2]   peer = initiator address (target of the original Poll)
 *   [3-4] distance in cm                       (uint16 BE)
 *   [5-12] sender's cumulative P/A/F/H counters (4 × uint16 BE)
 */
void node_ranging_handle_measurement(const srd_msg_dsss *msg)
{
    uint8_t src      = msg->messageData[1];
    uint8_t peer     = msg->messageData[2];
    uint8_t src_idx  = node_ranging_addr_to_index(src);
    uint8_t peer_idx = node_ranging_addr_to_index(peer);
    uint16_t dist_cm;

    if (src_idx == INVALID_NODE_IDX || peer_idx == INVALID_NODE_IDX)
        return;

    dist_cm = ((uint16_t)msg->messageData[3] << 8)
            |  (uint16_t)msg->messageData[4];

#if DEBUG_MODE
    /* Collector-only: stash sender's counters so export_collector_matrix can
     * emit a STATS line for this slave.  The collector is the sole STATS sink
     * (export is is_collector-gated), so a non-collector leader has no reason
     * to touch the collector snapshot — it would write but never read it.
     * In a Star setup where leader == collector, is_collector still covers it. */
    if (g_node_cfg.is_collector)
    {
        n_collector_active.src_stats[src_idx][STAT_IDX_P] =
            ((uint16_t)msg->messageData[5]  << 8) |  (uint16_t)msg->messageData[6];
        n_collector_active.src_stats[src_idx][STAT_IDX_A] =
            ((uint16_t)msg->messageData[7]  << 8) |  (uint16_t)msg->messageData[8];
        n_collector_active.src_stats[src_idx][STAT_IDX_F] =
            ((uint16_t)msg->messageData[9]  << 8) |  (uint16_t)msg->messageData[10];
        n_collector_active.src_stats[src_idx][STAT_IDX_H] =
            ((uint16_t)msg->messageData[11] << 8) |  (uint16_t)msg->messageData[12];
        n_collector_active.src_stats[src_idx][STAT_IDX_B] =
            ((uint16_t)msg->messageData[13] << 8) |  (uint16_t)msg->messageData[14];
        n_collector_active.src_stats[src_idx][STAT_IDX_PR] =
            ((uint16_t)msg->messageData[15] << 8) |  (uint16_t)msg->messageData[16];
        n_collector_active.src_stats[src_idx][STAT_IDX_AS] =
            ((uint16_t)msg->messageData[17] << 8) |  (uint16_t)msg->messageData[18];
        n_collector_active.src_stats[src_idx][STAT_IDX_FR] =
            ((uint16_t)msg->messageData[19] << 8) |  (uint16_t)msg->messageData[20];
        n_collector_active.src_stats[src_idx][STAT_IDX_MT] =
            ((uint16_t)msg->messageData[21] << 8) |  (uint16_t)msg->messageData[22];
    }

    /* Leader self-report frame (src == peer == leader): the counters were just
     * stashed above; it carries no real pair measurement, so skip the
     * distance/matrix logic below. */
    if (src == peer)
        return;
#endif  /* DEBUG_MODE */

#if DEBUG_MODE
    if (g_node_cfg.is_collector)
        n_stat_m_received_collector++;
#endif

    // printf("Received measurement: src=N%d peer=N%d dist=%dcm\n", src, peer, dist_cm);

    /* Initiator side: update local distance table. */
    if (peer == (uint8_t)g_node_cfg.my_addr)
    {
        n_dist_cm[src_idx]  = (int)dist_cm;
    }

    if (g_node_cfg.is_collector)
    {
        n_collector_active.matrix[src_idx][peer_idx] = (int)dist_cm;
        n_collector_active.matrix[peer_idx][src_idx] = (int)dist_cm;

        if (node_ranging_mark_pair_received(&n_collector_active.pair_seen_mask,
                                            &n_collector_active.pair_count,
                                            src, peer) &&
            n_collector_active.pair_count >= n_expected_pair_count)
            n_collector_active.matrix_complete = 1u;
        return;
    }

    if (g_node_cfg.is_leader &&
        node_ranging_phase4_enabled &&
        node_ranging_mark_pair_received(&n_pair_seen_mask, &n_pair_count, src, peer) &&
        n_pair_count >= n_expected_pair_count)
    {
        node_ranging_phase4_advance_cycle(1u);
    }
}

/* ============================================================================
 *  TX-side frame builders
 * ========================================================================= */

 /**
 * @brief  Broadcast the TDMA synchronization Beacon ('B') — leader entry point.
 * @details Drives the leader-side start-of-cycle sequence:
 *            1. Build a broadcast 'B' frame (destAddr = 0xFFFF).
 *            2. dwt_forcetrxoff() — the radio is currently in RX (from the
 *               'T' trigger handling); without this the TX request is
 *               silently dropped by the DW1000.
 *            3. Transmit the Beacon TWICE back-to-back (~5.3 ms total air).
 *               Empirical 3-node static tests show ~2 % per-slave Beacon
 *               miss rate; sending two copies drives the both-missed
 *               probability to ~0.04 %, a 50x improvement.  Slaves'
 *               handle_beacon overwrites cycle_start on every received
 *               copy, so a slave that gets both ends up aligned with
 *               the leader and a slave that gets only the first runs
 *               with at most ~2.55 ms of slot-time skew (still well
 *               within the 10 ms guard band).
 *            4. Reset the local TDMA cycle via node_tdma_start_cycle()
 *               AFTER both copies — the leader's cycle_start is then
 *               aligned with slaves who received the second copy.
 *            5. Arm TIM1 for the leader's first PAIR slot via
 *               node_tdma_start_timer().
 *
 * @note   If the topology ever degenerates to a single-node "mesh"
 *         node_tdma_start_timer() returns NO_SLOT and we drop straight
 *         back into continuous RX so the leader can still receive any
 *         later frames.
 */
void node_ranging_send_beacon(void)
{
    msg_f_send.destAddr[0] = 0xFF;  /* broadcast */
    msg_f_send.destAddr[1] = 0xFF;
    msg_f_send.seqNum      = node_next_seqnum();

    msg_f_send.messageData[0] = 'B';

    dwt_forcetrxoff();

    /* Copy 1 */
    dwt_writetxdata(BEACON_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(BEACON_FRAME_LEN, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();

    /* Inter-Beacon gap.  After Beacon 1 RXFCG the slave's DW1000 is in IDLE
     * for ~300 us while Node_Rx_Callback runs (clear buffer, read frame,
     * handle_beacon, restore filter, dwt_rxenable).  Without a gap the
     * second Beacon's preamble arrives ~65 us after the first ends — well
     * inside that 300 us window — and the chip misses preamble lock.
     * Empirically: an initial double-Beacon with no gap left idle/bcn-miss
     * unchanged because slaves only ever locked the FIRST copy.  1 ms is
     * the smallest robust value that gives every slave's dispatcher time
     * to re-enable RX before Beacon 2 starts.
     *
     * Why busy-wait, not HAL_Delay: beacon restart can be triggered from
     * interrupt context on the TIM1-driven slot/phase dispatcher path.
     * SysTick (priority 15) cannot preempt TIM1 (priority 1), so
     * HAL_GetTick() freezes and HAL_Delay() deadlocks.  node_busywait_us()
     * polls DWT->CYCCNT, which keeps counting regardless of interrupt
     * context. */
    // node_busywait_us(1000);

    // /* Copy 2 — same payload (seqNum unchanged; slaves dedup by
    //  * handle_beacon being idempotent: it just resets cycle_start). */
    // dwt_writetxdata(BEACON_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    // dwt_writetxfctrl(BEACON_FRAME_LEN, 0);
    // dwt_starttx(DWT_START_TX_IMMEDIATE);
    // node_wait_tx_done();

    if (g_node_cfg.is_collector)
        node_ranging_collector_handle_beacon();

    node_tdma_start_cycle();

#if DEBUG_MODE
    n_leader_poll_delay_active = 1u;
#endif

    /* Leader always has at least one PAIR slot (it polls every other node);
     * if the topology ever degenerates to a single-node "mesh" then
     * node_tdma_start_timer() returns NO_SLOT and we drop straight to RX. */
    if (node_tdma_start_timer() != NODE_TDMA_DELAY_OK)
    {
#if DEBUG_MODE
        n_leader_poll_delay_active = 0u;
#endif
        node_rx_reenable(0);
    }
}

/* ============================================================================
 *  Mesh Ranging — Poll Transmission (initiator side)
 * ========================================================================= */

/**
 * @brief  Send a Poll ('P') to the node at n_dest_addr.
 * @details Skips self-address. Immediate TX, then enables RX with timeout.
 */
static void node_ranging_send_poll(void)
{
    /* Skip self */
    if (n_dest_addr == g_node_cfg.my_addr)
        return;

    msg_f_send.destAddr[0] = (n_dest_addr) & 0xFF;
    msg_f_send.destAddr[1] = ((n_dest_addr) >> 8) & 0xFF;
    msg_f_send.seqNum      = node_next_seqnum();
    msg_f_send.messageData[0] = 'P';

    dwt_writetxdata(POLL_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(POLL_FRAME_LEN, 0);

    // printf("Sending Poll to N%d\r\n", n_dest_addr);

    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
    n_stat_poll_sent++;

    /* Record Poll TX timestamp */
    n_poll_tx_ts = get_tx_timestamp_u64();

    node_clear_rx_buffer();
    node_rx_reenable(RESP_RX_TIMEOUT_UUS * 10);
}

/**
 * @brief  Broadcast the fresh measured distance for this PAIR exchange.
 * @param  idx        Peer index in n_dist_cm[] (the initiator).
 * @param  peer_addr  Short address of the initiator (peer of this exchange).
 * @details Sent by the responder at the end of every PAIR slot, immediately
 *          after the DS-TWR result is computed in handle_final().
 *
 *          Broadcast (destAddr = 0xFFFF) so every listener — including the
 *          leader and any future IoT logger — can observe the measurement
 *          without a dedicated D-broadcast slot.  The initiator identifies
 *          itself by matching peer_addr against its own address; the leader
 *          uses (src, peer) to fill the active collector matrix symmetrically.
 *
 * Message format (see node_common.h MEAS_PAYLOAD_LEN for the layout):
 *   [0]   'M'
 *   [1]   responder address (this node)
 *   [2]   initiator address (peer of the exchange)
 *   [3-4] distance in cm                       (uint16 BE)
 *   [5-6] sender's cumulative poll_sent        (uint16 BE)
 *   [7-8] sender's cumulative ack_received     (uint16 BE)
 *   [9-10] sender's cumulative final_sent      (uint16 BE)
 *   [11-12] sender's cumulative hpdwarn_count  (uint16 BE)
 *
 * The four counters give the leader visibility into every slave's
 * initiator-side DS-TWR progression — see n_stat_* declarations.
 *
 * This deferred TX path uses a dedicated local frame buffer so it cannot race
 * with the ISR-side Ack/Final builders that still use the shared msg_f_send.
 *
 * Pairwise builds only — interleaved milestone 2 replaces the per-slot 'M'
 * with the once-per-cycle 'D' table (node_ranging_send_d_table).
 */
#if !USE_INTERLEAVED_DSTWR
static void node_ranging_send_measurement(uint8_t idx, uint8_t peer_addr)
{
    uint16_t dist_cm;
    int      dist_raw;
    srd_msg_dsss meas_msg;

    if (idx == INVALID_NODE_IDX)
        return;

    /* DS-TWR can yield small negative estimates at close range (antenna-delay
     * bias, noise); casting straight to uint16 wraps them to ~65000 cm and a
     * single such value poisons the collector matrix and the MDS solve on the
     * host. Clamp to [0, 0xFFFF]. */
    dist_raw = n_dist_cm[idx];
    if (dist_raw < 0)
        dist_raw = 0;
    if (dist_raw > 0xFFFF)
        dist_raw = 0xFFFF;
    dist_cm = (uint16_t)dist_raw;

    node_ranging_init_measurement_frame(&meas_msg);
    meas_msg.destAddr[0] = 0xFF;  /* broadcast */
    meas_msg.destAddr[1] = 0xFF;
    meas_msg.seqNum      = node_next_seqnum();

    meas_msg.messageData[0] = 'M';
    meas_msg.messageData[1] = (uint8_t)g_node_cfg.my_addr;
    meas_msg.messageData[2] = peer_addr;
    meas_msg.messageData[3] = (uint8_t)((dist_cm >> 8) & 0xFF);
    meas_msg.messageData[4] = (uint8_t)(dist_cm & 0xFF);

#if DEBUG_MODE
    /* Embed this node's cumulative counters so the collector can attribute
     * per-stage progression to the sender without a dedicated UART link.
     * mt is sampled before TX (it is bumped at the end of this function), so
     * Python sees "what was true before this M". */
    node_ranging_pack_stats(&meas_msg.messageData[5]);
#endif  /* DEBUG_MODE */

    dwt_forcetrxoff();
    dwt_writetxdata(MEAS_FRAME_LEN, (uint8 *)&meas_msg, 0);
    dwt_writetxfctrl(MEAS_FRAME_LEN, 0);

    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
    n_stat_m_broadcast_sent++;

    node_rx_reenable(0);
}
#endif  /* !USE_INTERLEAVED_DSTWR */

static void node_ranging_init_measurement_frame(srd_msg_dsss *msg)
{
    if (msg == NULL)
        return;

    memset(msg, 0, sizeof(*msg));
    msg->frameCtrl[0] = 0x1u | 0x40u | 0x20u;
    msg->frameCtrl[1] = 0x8u | 0x80u;
    msg->panID[0] = (uint8_t)(NET_PANID & 0xFFu);
    msg->panID[1] = (uint8_t)((NET_PANID >> 8) & 0xFFu);
    msg->sourceAddr[0] = (uint8_t)(g_node_cfg.my_addr & 0xFFu);
    msg->sourceAddr[1] = (uint8_t)((g_node_cfg.my_addr >> 8) & 0xFFu);
}

#if DEBUG_MODE
/**
 * @brief  Pack this node's 9 cumulative DS-TWR counters into 18 bytes.
 * @param  d18  Destination — 18 bytes written as uint16 big-endian each, in
 *              the order P A F H B Pr As Fr Mt (matches MEAS payload [5..22]
 *              and the collector's handle_measurement parser).
 * @details Shared by the responder M frame (send_measurement) and the leader
 *          self-report (send_leader_stats) so the layout lives in one place.
 */
static void node_ranging_pack_stats(uint8_t *d18)
{
    uint16_t v[9];
    uint8_t  i;

    v[0] = n_stat_poll_sent;
    v[1] = n_stat_ack_received;
    v[2] = n_stat_final_sent;
    v[3] = n_stat_hpdwarn_count;
    v[4] = n_stat_beacon_received;
    v[5] = n_stat_poll_received;
    v[6] = n_stat_ack_sent;
    v[7] = n_stat_final_received;
    v[8] = n_stat_m_broadcast_sent;

    for (i = 0u; i < 9u; i++)
    {
        d18[2u * i]      = (uint8_t)((v[i] >> 8) & 0xFFu);
        d18[2u * i + 1u] = (uint8_t)(v[i] & 0xFFu);
    }
}

#if !USE_INTERLEAVED_DSTWR
/**
 * @brief  Leader-only: broadcast its own counters as a self-report 'M' frame.
 * @details The leader is initiator-only in the upper-triangle schedule, so it
 *          never sends a normal (responder) M and its counters would otherwise
 *          never reach the collector — its STATS row reads zero and the
 *          cross-node air-loss inference goes negative.  This frame fills the
 *          gap.  DEBUG_MODE only.
 *
 *          Marked as a self-report by src == peer == my_addr.  On the collector,
 *          handle_measurement stashes the counters, then the src == peer guard
 *          skips the distance/pair logic (node_ranging_pair_bit also rejects
 *          a == b defensively).  dist is 0 and n_stat_m_broadcast_sent is NOT
 *          bumped — this is not a responder measurement.
 *
 *          Reuses the shared msg_f_send buffer (like send_beacon) and is only
 *          ever called from phase4_advance_cycle in the inter-cycle window,
 *          immediately before send_beacon overwrites it — so there is no race.
 */
static void node_ranging_send_leader_stats(void)
{
    msg_f_send.destAddr[0] = 0xFF;  /* broadcast */
    msg_f_send.destAddr[1] = 0xFF;
    msg_f_send.seqNum      = node_next_seqnum();

    msg_f_send.messageData[0] = 'M';
    msg_f_send.messageData[1] = (uint8_t)g_node_cfg.my_addr;  /* src           */
    msg_f_send.messageData[2] = (uint8_t)g_node_cfg.my_addr;  /* peer == src   */
    msg_f_send.messageData[3] = 0u;                           /* dist hi (unused) */
    msg_f_send.messageData[4] = 0u;                           /* dist lo (unused) */

    node_ranging_pack_stats(&msg_f_send.messageData[5]);

    dwt_forcetrxoff();
    dwt_writetxdata(MEAS_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(MEAS_FRAME_LEN, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
}
#endif  /* !USE_INTERLEAVED_DSTWR */
#endif  /* DEBUG_MODE */

static void node_ranging_uart_write_line(const char *line)
{
    static const uint8_t newline[2] = {'\r', '\n'};
    if (line == NULL)
        return;
    (void)uart_tx_enqueue((const uint8_t *)line, (uint16_t)strlen(line));
    (void)uart_tx_enqueue(newline, 2u);
}

/** @brief Collector: export distance matrix in a machine-readable UART protocol.
 *
 *  Canonical contract: uart_protocol/UART_PROTOCOL.md (shared by this firmware, the
 *  Python logger, and the Android client). Keep this emitter in sync with it.
 *
 *  Output (one line per command):
 *    BEGIN_MATRIX,N
 *    D,r,c,dist        (upper triangle, N*(N-1)/2 lines)
 *    END_MATRIX
 *    STATS,P=p,A=a,F=f,H=h
 *
 *  STATS reports leader-side DS-TWR stage counters for the cycle that just
 *  finished — see n_stat_* declarations.  Counters are reset by
 *  node_ranging_reset_cycle_data() at the next start_cycle. */
#if DEBUG_MODE
/**
 * @brief  Append the interleaved-only Dr/De/Pg/Ew/Fp/Fn fields to a STATS line.
 * @param  buf, cap  The line and its buffer size.
 * @param  d_rx      'D' frames the collector received from this node.
 * @param  d_empty   How many of them carried an empty row (count == 0).
 * @param  pg        Slots that node saved with a partial 'G'.
 * @param  ew        Slots it abandoned with no 'Q' collected at all.
 * @param  fpc       Faulting PC of that node's last recovered hard fault (0=none).
 * @param  fcnt      Hard faults that node has recovered from since power-on.
 * @details No-op in pairwise builds, which have no 'D' phase — the STATS
 *          format there stays byte-identical.  The host regex treats the
 *          fields as optional, so old and new lines parse either way.
 */
static void node_ranging_append_d_fields(char *buf, size_t cap,
                                         uint16_t d_rx, uint16_t d_empty,
                                         uint16_t pg, uint16_t ew,
                                         uint32_t fpc, uint16_t fcnt)
{
#if USE_INTERLEAVED_DSTWR && DEBUG_MODE
    size_t len = strlen(buf);

    snprintf(buf + len, cap - len, ",Dr=%u,De=%u,Pg=%u,Ew=%u,Fp=%lu,Fn=%u",
             (unsigned)d_rx, (unsigned)d_empty, (unsigned)pg, (unsigned)ew,
             (unsigned long)fpc, (unsigned)fcnt);
#else
    (void)buf; (void)cap; (void)d_rx; (void)d_empty; (void)pg; (void)ew;
    (void)fpc; (void)fcnt;
#endif
}
#endif  /* DEBUG_MODE */

static void node_ranging_export_collector_matrix(void)
{
#if DEBUG_MODE
    /* STATS line: 10 uint16 fields reach ~96 chars, plus the interleaved tail
     * ",Dr=..,De=..,Pg=..,Ew=..,Fp=4294967295,Fn=65535" (~60 chars). */
    char buf[176];
#endif  /* DEBUG_MODE */

    if (!g_node_cfg.is_collector)
        return;

    node_ranging_emit_matrix_block(&n_collector_export, "BEGIN_MATRIX", "END_MATRIX");

    n_export_pending = 0u;
    n_uart_tx_in_progress = 1u;

#if DEBUG_MODE
    uint8_t r;

    /* Leader emits its own STATS row first, then one per slave seen so far.
     * Counters are cumulative since boot; Python computes per-cycle deltas.
     * Initiator-side: P A F H B.  Responder-side: Pr As Fr Mt.
     * The leader never receives its own Beacon, so leader's B always reads 0. */
    snprintf(buf, sizeof(buf),
             "STATS,N=%d,P=%u,A=%u,F=%u,H=%u,B=%u,Pr=%u,As=%u,Fr=%u,Mt=%u,Mr=%u",
             g_node_cfg.my_addr,
             (unsigned)n_collector_export.leader_stats[0],
             (unsigned)n_collector_export.leader_stats[1],
             (unsigned)n_collector_export.leader_stats[2],
             (unsigned)n_collector_export.leader_stats[3],
             (unsigned)n_collector_export.leader_stats[4],
             (unsigned)n_collector_export.leader_stats[5],
             (unsigned)n_collector_export.leader_stats[6],
             (unsigned)n_collector_export.leader_stats[7],
             (unsigned)n_collector_export.leader_stats[8],
             (unsigned)n_collector_export.leader_stats[9]);
    /* The collector broadcasts no 'D' of its own and owns no interleaved slot,
     * so its row is a truthful zero rather than an index into n_stat_d_rx
     * (my_addr 255 has no slot in the per-source arrays). */
    node_ranging_append_d_fields(buf, sizeof(buf), 0u, 0u, 0u, 0u, 0u, 0u);
    node_ranging_uart_write_line(buf);

    for (r = 0; r < g_node_cfg.node_count; r++)
    {
        if ((uint8_t)(r + 1) == (uint8_t)g_node_cfg.my_addr)
            continue;   /* skip self — already emitted above */

        snprintf(buf, sizeof(buf),
                 "STATS,N=%d,P=%u,A=%u,F=%u,H=%u,B=%u,Pr=%u,As=%u,Fr=%u,Mt=%u,Mr=%u",
                 r + 1,
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_P],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_A],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_F],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_H],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_B],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_PR],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_AS],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_FR],
                 (unsigned)n_collector_export.src_stats[r][STAT_IDX_MT],
                 0u);
        node_ranging_append_d_fields(buf, sizeof(buf),
                                     NODE_D_RX(r), NODE_D_EMPTY(r),
                                     NODE_D_PG(r), NODE_D_EW(r),
                                     NODE_D_FPC(r), NODE_D_FCNT(r));
        node_ranging_uart_write_line(buf);
    }
#endif  /* DEBUG_MODE */
}

static void node_ranging_emit_matrix_block(const node_collector_cycle_t *cycle,
                                           const char *begin_tag,
                                           const char *end_tag)
{
    uint8_t r, c;
    char buf[112];

    if (cycle == NULL || begin_tag == NULL || end_tag == NULL)
        return;

    snprintf(buf, sizeof(buf), "%s,%d", begin_tag, g_node_cfg.node_count);
    node_ranging_uart_write_line(buf);

    for (r = 0; r < g_node_cfg.node_count; r++)
    {
        for (c = r + 1; c < g_node_cfg.node_count; c++)
        {
            snprintf(buf, sizeof(buf), "D,%d,%d,%d", r + 1, c + 1, cycle->matrix[r][c]);
            node_ranging_uart_write_line(buf);
        }
    }

    node_ranging_uart_write_line(end_tag);
}

static void node_ranging_export_partial_matrix(const node_collector_cycle_t *cycle)
{
    if (!g_node_cfg.is_collector)
        return;

    node_ranging_emit_matrix_block(cycle, "BEGIN_PARTIAL_MATRIX", "END_PARTIAL_MATRIX");
}

/* Emit "ERR_MATRIX_INCOMPLETE,missing=a-b;c-d" listing the pairs the collector
 * did NOT receive this cycle.  Mirrors the leader-side printf in
 * node_ranging_log_missing_pairs(), but as a single machine-readable UART line
 * so the host log can attribute the loss to a specific pair. */
static void node_ranging_collector_report_incomplete(const node_collector_cycle_t *cycle)
{
    char buf[128];
    int  n;
    uint8_t a, b;
    uint32_t bit;

    if (cycle == NULL)
        return;

    n = snprintf(buf, sizeof(buf), "ERR_MATRIX_INCOMPLETE,missing=");

    for (a = 1u; a <= g_node_cfg.node_count; a++)
    {
        for (b = (uint8_t)(a + 1u); b <= g_node_cfg.node_count; b++)
        {
            if (!node_ranging_pair_bit(a, b, &bit))
                continue;
            if ((cycle->pair_seen_mask & bit) != 0u)
                continue;                      /* this pair WAS received */
            if (n >= 0 && n < (int)sizeof(buf))
                n += snprintf(buf + n, sizeof(buf) - (size_t)n,
                              "%u-%u;", (unsigned)a, (unsigned)b);
        }
    }

    node_ranging_uart_write_line(buf);
}

static void node_ranging_collector_report_export_backlog_overflow(void)
{
    char buf[72];

    snprintf(buf, sizeof(buf),
             "ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=%u",
             (unsigned)n_export_backlog_overflow_count);
    node_ranging_uart_write_line(buf);
}

static void node_ranging_collector_handle_beacon(void)
{
    /* Classify the cycle that just ended.  n_collector_cycle_open is false only
     * before the very first Beacon, so no spurious miss is reported at start.
     *   0 pairs        -> EMPTY      (the only failure mode possible with 2 nodes)
     *   1..expected-1  -> INCOMPLETE (partial; lists the missing pairs) */
    if (!n_collector_cycle_open)
    {
        n_collector_cycle_open = 1u;
        node_ranging_reset_collector_cycle(&n_collector_active);
        return;
    }

    if (n_uart_tx_in_progress || n_export_pending)
    {
        n_export_backlog_overflow_count++;
        node_ranging_collector_report_export_backlog_overflow();
        node_ranging_reset_collector_cycle(&n_collector_active);
        return;
    }

#if DEBUG_MODE
    n_collector_active.leader_stats[0] = n_stat_poll_sent;
    n_collector_active.leader_stats[1] = n_stat_ack_received;
    n_collector_active.leader_stats[2] = n_stat_final_sent;
    n_collector_active.leader_stats[3] = n_stat_hpdwarn_count;
    n_collector_active.leader_stats[4] = n_stat_beacon_received;
    n_collector_active.leader_stats[5] = n_stat_poll_received;
    n_collector_active.leader_stats[6] = n_stat_ack_sent;
    n_collector_active.leader_stats[7] = n_stat_final_received;
    n_collector_active.leader_stats[8] = n_stat_m_broadcast_sent;
    n_collector_active.leader_stats[9] = n_stat_m_received_collector;
#endif

    if (!n_collector_active.matrix_complete)
    {
        node_ranging_export_partial_matrix(&n_collector_active);

        if (n_collector_active.pair_count == 0u)
            node_ranging_uart_write_line("ERR_MATRIX_EMPTY");
        else
            node_ranging_collector_report_incomplete(&n_collector_active);

        node_ranging_reset_collector_cycle(&n_collector_active);
        return;
    }

    n_collector_export = n_collector_active;
#if DEBUG_MODE && USE_INTERLEAVED_DSTWR
    node_ranging_snapshot_interleaved_diag();
#endif
    /* Publish only after both snapshots are complete, so the main loop can
     * never observe a matrix paired with partially copied diagnostics. */
    n_export_pending = 1u;
    node_ranging_reset_collector_cycle(&n_collector_active);
}

static void node_ranging_process_pending_final(void)
{
    node_pending_final_t pending_final;
    uint32 poll_rx_ts_32;
    uint32 resp_tx_ts_32;
    uint32 final_rx_ts_32;
    double Ra, Rb, Da, Db;
    int64  tof_dtu;
    double tof;
    double distance_temp;
#if USE_DISTANCE_FILTER
    double filtered_distance_m;
#endif
    uint8_t idx;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();

    if (!n_pending_final.pending)
    {
        if (!primask)
            __enable_irq();
        return;
    }

    pending_final = n_pending_final;
    n_pending_final.pending = 0u;

    if (!primask)
        __enable_irq();

    poll_rx_ts_32  = (uint32)pending_final.poll_rx_ts;
    resp_tx_ts_32  = (uint32)pending_final.resp_tx_ts;
    final_rx_ts_32 = (uint32)pending_final.final_rx_ts;

    Ra = (double)(pending_final.resp_rx_ts_32 - pending_final.poll_tx_ts_32);
    Rb = (double)(final_rx_ts_32 - resp_tx_ts_32);
    Da = (double)(pending_final.final_tx_ts_32 - pending_final.resp_rx_ts_32);
    Db = (double)(resp_tx_ts_32 - poll_rx_ts_32);

    tof_dtu       = (int64)((Ra * Rb - Da * Db) / (Ra + Rb + Da + Db));
    tof           = tof_dtu * DWT_TIME_UNITS;
    distance_temp = tof * SPEED_OF_LIGHT;

    idx = node_ranging_addr_to_index(pending_final.peer_addr);
    if (idx == INVALID_NODE_IDX)
        return;

#if USE_DISTANCE_FILTER
    filtered_distance_m = distance_temp;
    filtered_distance_m = MovingAvg_Update(&n_mavg_filters[idx], distance_temp);
    n_dist_cm[idx] = (int)(filtered_distance_m * 100.0);
#else
    n_dist_cm[idx] = (int)(distance_temp * 100);
#endif

#if USE_INTERLEAVED_DSTWR
    /* Milestone 2: no per-slot report — accumulate into this cycle's row.
     * The whole row goes out in ONE 'D' broadcast in this node's report
     * sub-slot (node_ranging_send_d_table), which replaces the staggered
     * per-responder 'M' of milestone 1 and its collision losses. */
    n_ilv_row_mask |= (uint16_t)(1u << idx);
#else
    node_ranging_send_measurement(idx, pending_final.peer_addr);
#endif
}

#if USE_INTERLEAVED_DSTWR
static void node_ranging_service_ilv_tx(void)
{
    uint8_t kind = n_ilv_tx.kind;
    uint32_t status_reg;

    if (kind == NODE_ILV_TX_NONE)
        return;

    status_reg = dwt_read32bitreg(SYS_STATUS_ID);
    if (status_reg & SYS_STATUS_TXFRS)
    {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
        n_ilv_tx.kind = NODE_ILV_TX_NONE;

        if (kind == NODE_ILV_TX_RESPONSE)
        {
            n_resp_tx_ts = get_tx_timestamp_u64();
            n_stat_ack_sent++;   /* Response ('Q') completed on air */
        }
        else
        {
            n_stat_final_sent++; /* interleaved Final ('G') completed on air */
            n_ilv.active = 0u;
        }

        node_rx_reenable(0);
        return;
    }

    if ((int32_t)(n_ilv_tx.deadline_hi32 - dwt_readsystimestamphi32()) <= 0)
    {
        n_stat_ilv_tx_timeout++;
        n_ilv_tx.kind = NODE_ILV_TX_NONE;
        if (kind == NODE_ILV_TX_FINAL)
            n_ilv.active = 0u;
        node_rx_reenable(0);
    }
}
#endif

void node_ranging_service(void)
{
#if USE_INTERLEAVED_DSTWR
    node_ranging_service_ilv_tx();
#endif
    node_ranging_process_pending_final();

    /* Report pending-Final overwrites on change only, mirroring the RX queue
     * overflow pattern without mixing this distinct failure mode into STATS
     * or the RX queue log line. */
    if (n_pending_final_overwrite_reported != n_pending_final_overwrite_count)
    {
        n_pending_final_overwrite_reported = n_pending_final_overwrite_count;
        printf("[N%d] pending Final overwrite count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned)n_pending_final_overwrite_reported);
    }

#if USE_INTERLEAVED_DSTWR
    /* A local D report may provide the leader's last unseen pairs.  Complete
     * only after node_tdma_service() has advanced the report slot that set the
     * flag, avoiding a fresh Beacon reset in the middle of run_slot(). */
    if (n_ilv_cycle_complete_pending)
    {
        n_ilv_cycle_complete_pending = 0u;
        node_ranging_phase4_advance_cycle(1u);
    }

    /* Response-window diagnostics, on change only: partial 'G' = the deadline
     * saved the slot minus the missing pairs; empty window = the whole slot
     * was lost anyway (no 'Q' at all — a Poll-delivery problem, not timing). */
    if (n_stat_ilv_partial_g_reported != n_stat_ilv_partial_g)
    {
        n_stat_ilv_partial_g_reported = n_stat_ilv_partial_g;
        printf("[N%d] ilv partial-G count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned)n_stat_ilv_partial_g_reported);
    }
    if (n_stat_ilv_empty_window_reported != n_stat_ilv_empty_window)
    {
        n_stat_ilv_empty_window_reported = n_stat_ilv_empty_window;
        printf("[N%d] ilv empty-window count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned)n_stat_ilv_empty_window_reported);
    }
    if (n_stat_ilv_tx_timeout_reported != n_stat_ilv_tx_timeout)
    {
        n_stat_ilv_tx_timeout_reported = n_stat_ilv_tx_timeout;
        printf("[N%d] ilv TX completion timeout count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned)n_stat_ilv_tx_timeout_reported);
    }
#endif

    /* Report, on change only, M's the collector dropped because it was still
     * draining the previous matrix over UART when the next cycle's Beacon
     * arrived — attributes incomplete cycles to UART-export overlap vs. on-air
     * M loss. */
    if (g_node_cfg.is_leader &&
        node_ranging_phase4_enabled &&
        n_pair_count < n_expected_pair_count &&
        (HAL_GetTick() - n_cycle_start_tick_ms) > n_cycle_timeout_ms)
    {
        node_ranging_phase4_advance_cycle(0u);
    }

    if (!g_node_cfg.is_collector)
        return;

    if (n_export_pending && !n_uart_tx_in_progress)
        node_ranging_export_collector_matrix();

    if (n_uart_tx_in_progress && uart_tx_is_idle())
    {
        n_uart_tx_in_progress = 0u;
        node_ranging_reset_collector_cycle(&n_collector_export);
    }
}

#if USE_INTERLEAVED_DSTWR
/* ============================================================================
 *  Interleaved DS-TWR — initiator side (Phase 4)
 * --------------------------------------------------------------------------
 *  One slot per cycle: broadcast Poll -> collect N-i Responses in sub-slots ->
 *  broadcast one 'G' Final.  Responders compute their own distance from it.
 *  Reuses the pairwise timestamp helpers (final_msg_set_ts, get_tx_timestamp_u64)
 *  and the delayed-Final HPDWARN pattern from node_ranging_handle_ack().
 * ========================================================================= */

/**
 * @brief  Sub-slot index of a responder within this initiator's slot.
 * @return 0..expected-1 if @p addr is a responder of the current slot, else -1.
 */
static int node_ilv_resp_index(uint8_t addr)
{
    const uint8_t *resp = node_tdma_ilv_responders(n_ilv.slot);
    uint8_t k;

    for (k = 0u; k < n_ilv.expected; k++)
    {
        if (resp[k] == addr)
            return (int)k;
    }
    return -1;
}

/**
 * @brief  Time left in the response window, in dwt_setrxtimeout() units (uus).
 * @return Remaining uus clamped to uint16, or 0 if the deadline has passed.
 * @details Wrap-aware hi-32 subtraction against the deadline recorded at Poll
 *          TX.  Used to RE-ARM the RX timeout after every event during the
 *          collection: arming the full window again on each 'Q' would let the
 *          deadline creep later and push the 'G' into the inter-slot guard.
 */
static uint16_t node_ilv_remaining_uus(void)
{
    int32_t remaining_hi32 =
        (int32_t)(n_ilv.window_end_hi32 - dwt_readsystimestamphi32());

    if (remaining_hi32 <= 0)
        return 0u;

    remaining_hi32 = (int32_t)ILV_HI32_TO_UUS(remaining_hi32);
    return (remaining_hi32 > 0xFFFF) ? 0xFFFFu : (uint16_t)remaining_hi32;
}

/**
 * @brief  Build and broadcast the interleaved Final ('G').
 * @details Carries Poll_Tx, the per-sub-slot Response RX-timestamp array,
 *          Final_Tx and the valid mask.  Delayed TX gives precise Final_Tx;
 *          on HPDWARN the exchange is abandoned (the next cycle retries).
 */
static void node_ranging_build_interleaved_final(void)
{
    uint32 final_tx_time;
    uint8_t k;
    int rc;

    /* Keep G inside its final, equal-sized phase even when all Q responses
     * arrive early.  Both the full and partial paths share this Poll-anchored
     * target, so handler latency cannot slide G into the next TDMA block. */
    final_tx_time = (uint32)(n_poll_tx_ts >> 8)
                  + ILV_US_TO_HI32(ILV_Q_WINDOW_US)
                  + FINAL_TX_DELAY_DTU;
    dwt_setdelayedtrxtime(final_tx_time);
    n_final_tx_ts = (((uint64)(final_tx_time & DW_TS_HI32_MASK)) << 8);

    msg_f_send.destAddr[0] = 0xFFu;   /* broadcast */
    msg_f_send.destAddr[1] = 0xFFu;
    msg_f_send.seqNum      = node_next_seqnum();
    msg_f_send.messageData[0] = 'G';
    msg_f_send.messageData[1] = (uint8_t)g_node_cfg.my_addr;
    msg_f_send.messageData[2] = (uint8_t)(n_ilv.valid_mask & 0xFFu);
    msg_f_send.messageData[3] = n_ilv.expected;

    final_msg_set_ts(&msg_f_send.messageData[ILV_FIN_POLLTX_IDX], n_poll_tx_ts);
    for (k = 0u; k < ILV_CAP; k++)
        final_msg_set_ts(&msg_f_send.messageData[ILV_FIN_RESP0_IDX + FINAL_MSG_TS_LEN * k],
                         (uint64)n_ilv.resp_rx_32[k]);
    final_msg_set_ts(&msg_f_send.messageData[ILV_FIN_FINALTX_IDX], n_final_tx_ts);

    dwt_forcetrxoff();
    dwt_writetxdata(ILV_FINAL_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(ILV_FINAL_FRAME_LEN, 0);
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
    rc = dwt_starttx(DWT_START_TX_DELAYED);

    if (rc != DWT_SUCCESS)
    {
        n_stat_hpdwarn_count++;
        n_ilv.active = 0u;
        node_rx_reenable(0);
        return;   /* late TX — abandon; next cycle retries */
    }

    n_ilv_tx.rmarker_hi32 = final_tx_time;
    n_ilv_tx.deadline_hi32 = n_ilv_tx.rmarker_hi32
        + ILV_US_TO_HI32(ILV_POST_RMARKER_AIRTIME_BUDGET_US
                         + ILV_TX_COMPLETE_GRACE_US);
    __DMB();
    n_ilv_tx.kind = NODE_ILV_TX_FINAL;
}

/**
 * @brief  Broadcast the interleaved Poll ('P' to 0xFFFF) for this node's slot.
 * @details Resets the collection state, records Poll_Tx, and opens RX to gather
 *          each responder's Response.  Responders identify their sub-slot from
 *          the schedule table keyed by this initiator's source address.
 */
static void node_ranging_send_interleaved_poll(void)
{
    int16_t slot = node_tdma_ilv_my_slot();

    if (slot < 0)
        return;   /* sink — never initiates */

    n_ilv.active     = 1u;
    n_ilv.slot       = (uint8_t)slot;
    n_ilv.expected   = node_tdma_ilv_resp_count((uint8_t)slot);
    n_ilv.received   = 0u;
    n_ilv.valid_mask = 0u;
    memset(n_ilv.resp_rx_32, 0, sizeof(n_ilv.resp_rx_32));

    msg_f_send.destAddr[0] = 0xFFu;   /* broadcast Poll */
    msg_f_send.destAddr[1] = 0xFFu;
    msg_f_send.seqNum      = node_next_seqnum();
    msg_f_send.messageData[0] = 'P';

    dwt_writetxdata(POLL_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(POLL_FRAME_LEN, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
    n_stat_poll_sent++;

    n_poll_tx_ts = get_tx_timestamp_u64();

    /* Partial-'G' deadline is the boundary between the ILV_CAP equal Q
     * sub-slots and the equally sized G sub-slot. */
    n_ilv.window_end_hi32 = (uint32)(n_poll_tx_ts >> 8)
                          + ILV_US_TO_HI32(ILV_Q_WINDOW_US);

    node_clear_rx_buffer();
    node_rx_reenable(
        (uint16_t)ILV_HI32_TO_UUS(ILV_US_TO_HI32(ILV_Q_WINDOW_US)));
}

uint8_t node_ranging_handle_interleaved_response(const srd_msg_dsss *msg, uint64 rx_ts)
{
    int k;

    if (!n_ilv.active)
        return 0u;

    k = node_ilv_resp_index(msg->sourceAddr[0]);
    if (k < 0)
    {
        uint16_t remaining = node_ilv_remaining_uus();
        if (remaining == 0u)
            node_ilv_close_window();
        else
            node_rx_reenable(remaining);
        return 1u;   /* collection still owns RX despite the stray Q */
    }

    if (!(n_ilv.valid_mask & (uint16_t)(1u << k)))
    {
        n_ilv.resp_rx_32[k] = (uint32)rx_ts;
        n_ilv.valid_mask   |= (uint16_t)(1u << k);
        n_ilv.received++;
        n_stat_ack_received++;   /* initiator collected one Response ('Q') —
                                  * keeps the A counter meaningful for interleaved */
    }

    if (n_ilv.received >= n_ilv.expected)
    {
        node_ranging_build_interleaved_final();  /* all in — broadcast Final */
    }
    else
    {
        /* Keep waiting, but only until the window deadline (re-armed with the
         * REMAINING time so the deadline never creeps).  A deadline that
         * already passed means the missing 'Q's are not coming — go partial. */
        uint16_t remaining = node_ilv_remaining_uus();

        if (remaining == 0u)
            node_ilv_close_window();
        else
            node_rx_reenable(remaining);
    }
    return 1u;
}

/**
 * @brief  Close the response window: 'G' with the partial mask, or abandon.
 * @details With at least one 'Q' collected the 'G' is worth its airtime — the
 *          responders that DID answer still get their measurement.  With
 *          nothing collected there is no information to broadcast; abandon
 *          the slot (next cycle retries) and count it separately.
 */
static void node_ilv_close_window(void)
{
    if (n_ilv.received > 0u)
    {
        n_stat_ilv_partial_g++;
        node_ranging_build_interleaved_final();  /* partial valid_mask */
    }
    else
    {
        n_stat_ilv_empty_window++;
        n_ilv.active = 0u;
        node_rx_reenable(0);
    }
}

/**
 * @brief  Initiator-side RX-event hook for the response-collection window.
 * @param  status_reg  SYS_STATUS snapshot taken by Node_Rx_Callback (before
 *                     the status bits were cleared).
 * @return 1 if the event belonged to an active collection and was handled
 *         (RX already re-armed / 'G' sent); 0 when no collection is active —
 *         the caller falls back to its default error handling.
 * @details Called from the RX-error branch of Node_Rx_Callback:
 *            - RXRFTO (window deadline expired): broadcast the 'G' with the
 *              partial valid_mask collected so far — one lost 'Q' then costs
 *              one pair instead of the whole slot.  With nothing collected at
 *              all there is no information worth an airtime slot; abandon.
 *            - Any other RX error (e.g. a corrupted 'Q', RXFCE): re-arm with
 *              the REMAINING window.  Without this, one CRC error would drop
 *              the timeout (the generic path re-arms with 0) and the slot
 *              would be back to waiting forever.
 */
uint8_t node_ranging_handle_ilv_rx_event(uint32 status_reg)
{
    uint16_t remaining;

    if (!n_ilv.active)
        return 0u;

    if (status_reg & SYS_STATUS_RXRFTO)
    {
        node_ilv_close_window();   /* window deadline expired */
        return 1u;
    }

    /* Some other RX error (e.g. a corrupted 'Q') — keep the deadline alive. */
    remaining = node_ilv_remaining_uus();
    if (remaining == 0u)
        node_ilv_close_window();
    else
        node_rx_reenable(remaining);
    return 1u;
}

/* ----------------------------------------------------------------------------
 *  Interleaved DS-TWR — responder side (Phase 4)
 * ------------------------------------------------------------------------- */

/**
 * @brief  Responder handler for a broadcast interleaved Poll.
 * @details Schedules a delayed Response ('Q') in this node's sub-slot so the
 *          N-i responders reply staggered without colliding.  Records the
 *          responder-side timing (poll_rx, resp_tx) the later 'G' Final needs.
 */
uint8_t node_ranging_handle_interleaved_poll(const srd_msg_dsss *msg, uint64 rx_ts)
{
    uint8_t init_addr = msg->sourceAddr[0];
    int16_t k         = node_tdma_ilv_my_resp_index(init_addr);
    uint32  resp_tx_time;
    int     rc;

    if (k < 0)
        return 0u;   /* not a responder for this initiator */

    n_stat_poll_received++;
    n_poll_rx_ts = rx_ts;

    /* Anchor every response to the captured Poll RX timestamp.  The fixed
     * offset gives the ISR/SPI path time to prepare Q inside its sub-slot;
     * handler latency therefore cannot shift later responders toward G. */
    resp_tx_time = (uint32)(rx_ts >> 8)
                 + ILV_US_TO_HI32((uint32)k * ILV_SUBSLOT_US
                                  + ILV_Q_TX_OFFSET_US);
    dwt_setdelayedtrxtime(resp_tx_time);

    msg_f_send.destAddr[0]    = msg->sourceAddr[0];   /* back to initiator */
    msg_f_send.destAddr[1]    = msg->sourceAddr[1];
    msg_f_send.seqNum         = node_next_seqnum();
    msg_f_send.messageData[0] = 'Q';

    dwt_forcetrxoff();
    dwt_writetxdata(ILV_RESP_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(ILV_RESP_FRAME_LEN, 0);
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
    rc = dwt_starttx(DWT_START_TX_DELAYED);

    if (rc != DWT_SUCCESS)
    {
        n_stat_hpdwarn_count++;
        return 0u;   /* late TX — caller re-arms RX */
    }

    n_ilv_tx.rmarker_hi32 = resp_tx_time;
    n_ilv_tx.deadline_hi32 = n_ilv_tx.rmarker_hi32
        + ILV_US_TO_HI32(ILV_POST_RMARKER_AIRTIME_BUDGET_US
                         + ILV_TX_COMPLETE_GRACE_US);
    __DMB();
    n_ilv_tx.kind = NODE_ILV_TX_RESPONSE;
    return 1u;   /* deferred completion owns RX re-arm */
}

/**
 * @brief  Responder handler for the interleaved Final — capture for deferred compute.
 * @details Reads this responder's own Resp[k] RX timestamp (the initiator's
 *          reception instant of our Response) plus the shared Poll_Tx / Final_Tx,
 *          then reuses the pairwise n_pending_final snapshot so
 *          node_ranging_process_pending_final() runs the identical DS-TWR math
 *          and broadcasts 'M'.  The valid-mask bit doubles as the "did the
 *          initiator hear my Response" guard (also covers a missed Poll).
 */
void node_ranging_handle_interleaved_final(const srd_msg_dsss *msg, uint64 rx_ts)
{
    uint8_t init_addr  = msg->messageData[1];
    uint8_t valid_mask = msg->messageData[2];
    int16_t k          = node_tdma_ilv_my_resp_index(init_addr);

    n_stat_final_received++;

    if (k < 0)
        return;                                   /* not my exchange */
    if (!(valid_mask & (uint8_t)(1u << (uint8_t)k)))
        return;                                   /* initiator did not hear my Response */

    if (n_pending_final.pending)
        n_pending_final_overwrite_count++;

    n_pending_final.final_rx_ts = rx_ts;
    n_pending_final.poll_rx_ts  = n_poll_rx_ts;
    n_pending_final.resp_tx_ts  = n_resp_tx_ts;
    n_pending_final.peer_addr   = init_addr;

    final_msg_get_ts(&msg->messageData[ILV_FIN_POLLTX_IDX],
                     &n_pending_final.poll_tx_ts_32);
    final_msg_get_ts(&msg->messageData[ILV_FIN_RESP0_IDX + FINAL_MSG_TS_LEN * (uint8_t)k],
                     &n_pending_final.resp_rx_ts_32);
    final_msg_get_ts(&msg->messageData[ILV_FIN_FINALTX_IDX],
                     &n_pending_final.final_tx_ts_32);

    n_pending_final.pending = 1u;
}

/* ----------------------------------------------------------------------------
 *  Interleaved DS-TWR — 'D' distance-table report (milestone 2)
 * ------------------------------------------------------------------------- */

/**
 * @brief  Broadcast this node's distance row as one 'D' frame.
 * @details Runs in this node's ILV_REPORT sub-slot (TIM1-scheduled after the
 *          last interleaved block).  Emits every distance this node computed
 *          as a responder this cycle, then (DEBUG_MODE) the cumulative
 *          counters — so the collector gets a STATS row from EVERY node, and
 *          an empty row (count=0, e.g. a pure initiator) is still sent.
 *
 *          Layout (see node_common.h): 'D', src, count,
 *          count x {peer, dist_hi, dist_lo}, [DEBUG: 18 counter bytes].
 *
 *          Uses a local frame buffer like send_measurement did, so it cannot
 *          race the ISR-side builders sharing msg_f_send.
 */
static void node_ranging_send_d_table(void)
{
    srd_msg_dsss d_msg;
    uint16_t frame_len;
    uint16_t dist_cm;
    int      dist_raw;
    int      rc;
    uint8_t  count = 0u;
    uint8_t  idx;
    uint8_t  off;

    /* Drain a still-pending Final first so the last slot's measurement makes
     * this cycle's row instead of leaking into the next one. */
    node_ranging_process_pending_final();

    node_ranging_init_measurement_frame(&d_msg);
    d_msg.destAddr[0] = 0xFFu;  /* broadcast */
    d_msg.destAddr[1] = 0xFFu;
    d_msg.seqNum      = node_next_seqnum();

    d_msg.messageData[0] = 'D';
    d_msg.messageData[1] = (uint8_t)g_node_cfg.my_addr;

    for (idx = 0u; idx < g_node_cfg.node_count; idx++)
    {
        if (!(n_ilv_row_mask & (uint16_t)(1u << idx)))
            continue;

        /* Same negative/overflow clamp as the pairwise 'M' path — one wrapped
         * value would poison the collector matrix and the host MDS solve. */
        dist_raw = n_dist_cm[idx];
        if (dist_raw < 0)
            dist_raw = 0;
        if (dist_raw > 0xFFFF)
            dist_raw = 0xFFFF;
        dist_cm = (uint16_t)dist_raw;

        off = (uint8_t)(ILV_D_HDR_LEN + ILV_D_ENTRY_LEN * count);
        d_msg.messageData[off]      = (uint8_t)(idx + 1u);  /* peer address */
        d_msg.messageData[off + 1u] = (uint8_t)((dist_cm >> 8) & 0xFFu);
        d_msg.messageData[off + 2u] = (uint8_t)(dist_cm & 0xFFu);
        count++;
    }

    d_msg.messageData[2] = count;

#if DEBUG_MODE
    {
        uint8_t *st = &d_msg.messageData[ILV_D_HDR_LEN
                                         + ILV_D_ENTRY_LEN * count];

        node_ranging_pack_stats(st);

        /* Response-window health + last-fault report, BE — the ordering and
         * widths here define ILV_D_STATS_EXTRA_LEN (see node_common.h). */
        st[ILV_D_STATS_LEN + 0u] = (uint8_t)((n_stat_ilv_partial_g >> 8) & 0xFFu);
        st[ILV_D_STATS_LEN + 1u] = (uint8_t)(n_stat_ilv_partial_g & 0xFFu);
        st[ILV_D_STATS_LEN + 2u] = (uint8_t)((n_stat_ilv_empty_window >> 8) & 0xFFu);
        st[ILV_D_STATS_LEN + 3u] = (uint8_t)(n_stat_ilv_empty_window & 0xFFu);
        st[ILV_D_STATS_LEN + 4u] = (uint8_t)((g_fault_pc >> 24) & 0xFFu);
        st[ILV_D_STATS_LEN + 5u] = (uint8_t)((g_fault_pc >> 16) & 0xFFu);
        st[ILV_D_STATS_LEN + 6u] = (uint8_t)((g_fault_pc >> 8) & 0xFFu);
        st[ILV_D_STATS_LEN + 7u] = (uint8_t)(g_fault_pc & 0xFFu);
        st[ILV_D_STATS_LEN + 8u] = (uint8_t)((g_fault_count >> 8) & 0xFFu);
        st[ILV_D_STATS_LEN + 9u] = (uint8_t)(g_fault_count & 0xFFu);
    }
#endif

    /* Variable frame length — FRAME_LEN keeps the mandatory +2 FCS bytes. */
    frame_len = (uint16_t)FRAME_LEN(ILV_D_HDR_LEN + ILV_D_ENTRY_LEN * count
                                    + ILV_D_STATS_LEN + ILV_D_STATS_EXTRA_LEN);

    dwt_forcetrxoff();
    dwt_writetxdata(frame_len, (uint8 *)&d_msg, 0);
    dwt_writetxfctrl(frame_len, 0);
    rc = dwt_starttx(DWT_START_TX_IMMEDIATE);
    if (rc != DWT_SUCCESS)
    {
        node_rx_reenable(0);
        return;
    }

    if (!node_wait_tx_done())
    {
        node_rx_reenable(0);
        return;
    }
    n_stat_m_broadcast_sent++;   /* 'Mt' counts 'D' reports in interleaved builds */

    /* The DW1000 does not receive its own broadcast.  Account for the
     * leader-owned row locally, but only after D was transmitted successfully,
     * so its completeness state matches the reports put on air. */
    if (g_node_cfg.is_leader &&
        !g_node_cfg.is_collector &&
        node_ranging_phase4_enabled)
    {
        for (idx = 0u; idx < g_node_cfg.node_count; idx++)
        {
            if (!(n_ilv_row_mask & (uint16_t)(1u << idx)))
                continue;

            (void)node_ranging_mark_pair_received(
                &n_pair_seen_mask,
                &n_pair_count,
                (uint8_t)g_node_cfg.my_addr,
                (uint8_t)(idx + 1u));
        }

        if (n_pair_count >= n_expected_pair_count)
            n_ilv_cycle_complete_pending = 1u;
    }

    node_rx_reenable(0);
}

/**
 * @brief  Handle a 'D' distance-table broadcast (milestone 2).
 * @param  msg        The received 'D' frame.
 * @param  frame_len  On-air frame length reported by the DW1000 — guards the
 *                    variable-length payload before any byte past the header
 *                    is trusted.
 * @details Per-receiver roles, mirroring handle_measurement:
 *            - entry peer == my_addr → this node initiated that exchange;
 *              update its local distance table.
 *            - collector → fill n_collector_active symmetrically and track
 *              completeness; the next Beacon freezes it for UART export.
 *            - leader (non-collector) → track completeness and advance the
 *              Phase-4 cycle once every pair has been reported.
 *          DEBUG_MODE: the sender's counters ride after the entries and are
 *          stashed for the collector's STATS lines (replaces both the 'M'
 *          counter piggyback and the leader self-report frame).
 */
void node_ranging_handle_d_table(const srd_msg_dsss *msg, uint16_t frame_len)
{
    uint8_t  src       = msg->messageData[1];
    uint8_t  count     = msg->messageData[2];
    uint8_t  src_idx   = node_ranging_addr_to_index(src);
    uint8_t  completed = 0u;
    uint8_t  e;
    uint8_t  off;
    uint8_t  peer;
    uint8_t  peer_idx;
    uint16_t dist_cm;

    if (src_idx == INVALID_NODE_IDX || count > ILV_ROW_MAX)
        return;

    /* Length guard (mirrors the 'M' guard in node_main): a frame shorter than
     * its count byte implies would parse garbage bytes as entries/counters. */
    if (frame_len < (uint16_t)FRAME_LEN(ILV_D_HDR_LEN + ILV_D_ENTRY_LEN * count
                                        + ILV_D_STATS_LEN
                                        + ILV_D_STATS_EXTRA_LEN))
        return;

#if DEBUG_MODE
    if (g_node_cfg.is_collector)
    {
        const uint8_t *s = &msg->messageData[ILV_D_HDR_LEN
                                             + ILV_D_ENTRY_LEN * count];
        uint8_t i;

        /* Same order as node_ranging_pack_stats: P A F H B Pr As Fr Mt. */
        for (i = 0u; i < 9u; i++)
            n_collector_active.src_stats[src_idx][i] =
                ((uint16_t)s[2u * i] << 8) | (uint16_t)s[2u * i + 1u];

        n_stat_m_received_collector++;

        /* Per-source row accounting — see n_stat_d_rx.  Counted after the
         * length/count guards above, so only a well-formed 'D' lands here. */
        n_stat_d_rx[src_idx]++;
        if (count == 0u)
            n_stat_d_empty[src_idx]++;

        /* Response-window health tail — see ILV_D_STATS_EXTRA_LEN. */
        n_stat_src_partial_g[src_idx] =
            ((uint16_t)s[ILV_D_STATS_LEN + 0u] << 8)
            | (uint16_t)s[ILV_D_STATS_LEN + 1u];
        n_stat_src_empty_window[src_idx] =
            ((uint16_t)s[ILV_D_STATS_LEN + 2u] << 8)
            | (uint16_t)s[ILV_D_STATS_LEN + 3u];
        n_stat_src_fault_pc[src_idx] =
            ((uint32_t)s[ILV_D_STATS_LEN + 4u] << 24)
            | ((uint32_t)s[ILV_D_STATS_LEN + 5u] << 16)
            | ((uint32_t)s[ILV_D_STATS_LEN + 6u] << 8)
            | (uint32_t)s[ILV_D_STATS_LEN + 7u];
        n_stat_src_fault_count[src_idx] =
            ((uint16_t)s[ILV_D_STATS_LEN + 8u] << 8)
            | (uint16_t)s[ILV_D_STATS_LEN + 9u];
    }
#endif  /* DEBUG_MODE */

    for (e = 0u; e < count; e++)
    {
        off      = (uint8_t)(ILV_D_HDR_LEN + ILV_D_ENTRY_LEN * e);
        peer     = msg->messageData[off];
        peer_idx = node_ranging_addr_to_index(peer);

        if (peer_idx == INVALID_NODE_IDX || peer == src)
            continue;

        dist_cm = ((uint16_t)msg->messageData[off + 1u] << 8)
                |  (uint16_t)msg->messageData[off + 2u];

        /* Initiator side of that exchange: update the local distance table. */
        if (peer == (uint8_t)g_node_cfg.my_addr)
            n_dist_cm[src_idx] = (int)dist_cm;

        if (g_node_cfg.is_collector)
        {
            n_collector_active.matrix[src_idx][peer_idx] = (int)dist_cm;
            n_collector_active.matrix[peer_idx][src_idx] = (int)dist_cm;

            if (node_ranging_mark_pair_received(
                    &n_collector_active.pair_seen_mask,
                    &n_collector_active.pair_count,
                    src, peer) &&
                n_collector_active.pair_count >= n_expected_pair_count)
                n_collector_active.matrix_complete = 1u;
        }
        else if (g_node_cfg.is_leader && node_ranging_phase4_enabled)
        {
            if (node_ranging_mark_pair_received(
                    &n_pair_seen_mask, &n_pair_count, src, peer) &&
                n_pair_count >= n_expected_pair_count)
                completed = 1u;
        }
    }

    /* Advance after the loop — phase4_advance_cycle beacons the next cycle
     * and resets the pair state, so it must not run mid-parse. */
    if (completed)
        node_ranging_phase4_advance_cycle(1u);
}
#endif /* USE_INTERLEAVED_DSTWR */

/* ============================================================================
 *  Mesh Ranging — Cycle Orchestration
 * ========================================================================= */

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
 */
void node_ranging_run_slot(void)
{
#if USE_INTERLEAVED_DSTWR
    /* A deferred 'Q'/'G' completion the main loop has not consumed yet must
     * not survive into this slot: node_wait_tx_done() after the immediate TX
     * below would latch the stale TXFRS (previous frame's timestamp), and
     * service_ilv_tx would later mis-consume the new frame's TXFRS under the
     * stale kind.  Consume a finished TX properly first, then drop whatever
     * remains — dwt_forcetrxoff() in the senders cancels a still-scheduled
     * delayed TX anyway. */
    node_ranging_service_ilv_tx();
    if (n_ilv_tx.kind != NODE_ILV_TX_NONE)
    {
        if (n_ilv_tx.kind == NODE_ILV_TX_FINAL)
            n_ilv.active = 0u;
        n_ilv_tx.kind = NODE_ILV_TX_NONE;
        n_stat_ilv_tx_timeout++;
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
    }
#endif

    switch (node_tdma_current_slot_kind())
    {
    case NODE_TDMA_SLOT_PAIR:
        dwt_forcetrxoff();
#if DEBUG_MODE
        /* Deliberately blocks this TIM ISR for 200 us in diagnostics builds.
         * The higher-priority DW1000 EXTI interrupt can still preempt it. */
        if (g_node_cfg.is_leader && n_leader_poll_delay_active)
            node_busywait_us(NODE_RANGING_LEADER_POLL_DELAY_US);
#endif
        node_ranging_send_poll();
        break;

#if USE_INTERLEAVED_DSTWR
    case NODE_TDMA_SLOT_INTERLEAVED:
        dwt_forcetrxoff();
        node_ranging_send_interleaved_poll();
        break;

    case NODE_TDMA_SLOT_ILV_REPORT:
        node_ranging_send_d_table();   /* forcetrxoff happens inside, after the
                                        * pending-Final drain */
        break;
#endif

    case NODE_TDMA_SLOT_END:
    default:
        break;
    }

    node_tdma_advance();
}

/* TDMA Pairwise Scheduler — moved to node_tdma.c.
 * Slot math, delay calculation, TIM1 arming and HAL_TIM_PeriodElapsedCallback
 * now live there.  The slot dispatcher above (node_ranging_run_slot) is the
 * only entry point that crosses the node_ranging ↔ node_tdma boundary. */
