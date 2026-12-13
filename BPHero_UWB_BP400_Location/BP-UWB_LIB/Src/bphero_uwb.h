/**
 * @file    bphero_uwb.h
 * @brief   BPHero UWB system configuration and public API header.
 * @details Central configuration header for the BPHero UWB positioning system
 *          based on the DecaWave DW1000 transceiver. This file defines:
 *          - Network parameters (PAN ID, short addresses).
 *          - Physical constants and timing parameters for DS-TWR ranging.
 *          - Shared global variable declarations used across the node_*
 *            mesh modules and bphero_uwb.c.
 *          - Public function prototypes for UWB initialisation and diagnostics.
 *
 * @note    Mesh-only firmware.  The legacy Star-mode files (tx_main.c,
 *          rx_main.c) were removed — recover from git history if ever
 *          needed.
 *
 * @version 2.0  (Mesh-only)
 */

#ifndef BPHERO_UWB_H
#define BPHERO_UWB_H

/* ============================================================================
 *  Includes
 * ========================================================================= */
#include "frame_header.h"
#include "common_header.h"

/* ============================================================================
 *  Debug Mode
 * --------------------------------------------------------------------------
 *  Controls whether the M broadcast carries per-node DS-TWR stage counters
 *  (P/A/F/H/B + responder-side Pr/As/Fr/Mt) and whether the leader emits a
 *  STATS UART line after each matrix.
 *
 *    DEBUG_MODE = 0  (production / lean):
 *      - MEAS_PAYLOAD_LEN = 5  (just distance) — M frame 16 B airtime ≈ 2.9 ms
 *      - No STATS UART line — only BEGIN_MATRIX / D / END_MATRIX
 *      - Counter increments still execute but values are not surfaced
 *      - More margin in the slot (lower drop risk in dense traffic)
 *
 *    DEBUG_MODE = 1  (diagnostics):
 *      - MEAS_PAYLOAD_LEN = 23 (distance + 9 counters) — M frame 34 B ≈ 4.2 ms
 *      - STATS UART line emitted after every matrix
 *      - Use for RF analysis, slot-timing tuning, regression hunting
 *      - Eats ~1.3 ms of per-slot margin — needs BLOCK ≥ 40 ms for 6 nodes
 *
 *  >>> Python BX_test_logger.py has a matching DEBUG_MODE constant that
 *      must be set to the same value before parsing.
 * ========================================================================= */
#define DEBUG_MODE 1

/* ============================================================================
 *  Distance Filter
 * --------------------------------------------------------------------------
 *  Controls whether responder-side DS-TWR distances are stored raw or passed
 *  through the moving-average filter in node_ranging.c.
 *
 *    USE_DISTANCE_FILTER = 0:
 *      - Store the raw distance estimate directly in n_dist_cm[]
 *
 *    USE_DISTANCE_FILTER = 1:
 *      - Filter the distance estimate with a moving-average window of 5
 *        samples before storing it in n_dist_cm[]
 * ========================================================================= */
#ifndef USE_DISTANCE_FILTER
#define USE_DISTANCE_FILTER 0
#endif

/* ============================================================================
 *  Network Sizing
 * ========================================================================= */

/** @brief Active node count in the mesh.  Drives the per-cycle timer
 *         period and the ping iteration loop in node_phase1_run.
 *         build_all.py / flash_all.py read this to enumerate boards (1..N + collector). */
#define NODE_COUNT 6

/** @brief Maximum supported nodes — bounds per-pair Kalman / distance arrays. */
#define MAX_NODES  7

/** @brief Reserved short address for the passive collector / PC bridge. */
#define COLLECTOR_ADDR  0x00FFu

/* ============================================================================
 *  Node Short Address — CHANGE PER BOARD BEFORE FLASHING!
 * --------------------------------------------------------------------------
 *  ╔═══════════╦════════════════════╦═══════════════╗
 *  ║  Board    ║  SHORT_ADDR        ║  Role         ║
 *  ╠═══════════╬════════════════════╬═══════════════╣
 *  ║  Node 1   ║  0x0001            ║  Leader       ║
 *  ║  Node 2   ║  0x0002            ║  Slave        ║
 *  ║  Node 3   ║  0x0003            ║  Slave        ║
 *  ║  ...      ║  ...               ║  Slave        ║
 *  ║  Node 255 ║  0x00FF            ║  Collector    ║
 *  ╚═══════════╩════════════════════╩═══════════════╝
 *
 *  >>> FLASH CHECKLIST:
 *  >>> 1. Set SHORT_ADDR below to match the board number
 *  >>> 2. Build (F7)
 *  >>> 3. Flash (F8)
 *  >>> 4. Repeat for next board
 * ========================================================================= */

#ifdef NODE_SHORT_ADDR
    #define SHORT_ADDR NODE_SHORT_ADDR
    #if defined(NODE_LCD_ENABLE) && (NODE_LCD_ENABLE)
        #define LCD_ENABLE
    #endif
#else
    //#define SHORT_ADDR  0x0001     /* <<< CHANGE: 0x0001 / 0x0002 / 0x0003 / ... */
    //#define SHORT_ADDR  0x0002
    #define SHORT_ADDR  0x0003
    //#define LCD_ENABLE             /* enable OLED display (comment out if no screen) */

    /* Build-time guard: better to fail loudly here than to let a silent
     * fallback ship a wrong-address firmware.  If you see this error,
     * uncomment exactly one of the SHORT_ADDR lines above. */
    #ifndef SHORT_ADDR
        #error "SHORT_ADDR must be defined! Uncomment exactly one line above."
    #endif
#endif

/* ============================================================================
 *  Network Configuration
 * ========================================================================= */

/** @brief IEEE 802.15.4 PAN ID — used to separate independent UWB networks. */
#define NET_PANID 0xF0F2

/* ============================================================================
 *  Physical Constants
 * ========================================================================= */

/** @brief Speed of light in air (m/s), used for TOF-to-distance conversion. */
#ifndef SPEED_OF_LIGHT
#define SPEED_OF_LIGHT (299702547.0)
#endif

/* ============================================================================
 *  Frame / Protocol Constants
 * ========================================================================= */

/** @brief Maximum IEEE 802.15.4 frame payload length (bytes). */
#ifndef FRAME_LEN_MAX
#define FRAME_LEN_MAX 127
#endif

/** @brief Byte offset of Poll-TX   timestamp inside the Final message payload. */
#define FINAL_MSG_POLL_TX_TS_IDX   2
/** @brief Byte offset of Resp-RX   timestamp inside the Final message payload. */
#define FINAL_MSG_RESP_RX_TS_IDX   6
/** @brief Byte offset of Final-TX  timestamp inside the Final message payload. */
#define FINAL_MSG_FINAL_TX_TS_IDX  10
/** @brief Length (bytes) of each embedded timestamp field. */
#define FINAL_MSG_TS_LEN           4

/* ============================================================================
 *  Interleaved DS-TWR (N+2) — Phase 4   [feature-gated, OFF by default]
 * --------------------------------------------------------------------------
 *  Uniform balanced slot scheme: the N(N-1)/2 upper-triangle measurements are
 *  spread over N-1 slots, each carrying at most ILV_CAP = ceil(N/2) of them.
 *  The slot-assignment table (who initiates / who responds) is generated and
 *  verified once during firmware startup, before ranging begins.
 *
 *    USE_INTERLEAVED_DSTWR = 0 : firmware identical to today (pairwise DS-TWR);
 *                                all Interleaved code is dropped by --gc-sections.
 *    USE_INTERLEAVED_DSTWR = 1 : INTERLEAVED slot kind active (see node_tdma).
 * ========================================================================= */
#ifndef USE_INTERLEAVED_DSTWR
#define USE_INTERLEAVED_DSTWR 1
#endif

/** @brief Max responders per Interleaved slot = ceil(NODE_COUNT/2). */
#define ILV_CAP    ((NODE_COUNT + 1) / 2)
/** @brief Interleaved slots per cycle = N-1 (one per initiator; node N is sink). */
#define ILV_SLOTS  (NODE_COUNT - 1)

/* Interleaved Final ('G') payload layout.  Per-responder RX timestamps are
 * stored as an array indexed by sub-slot position (NOT by address: the balanced
 * scheme lets an initiator have a lower-addressed responder).  Each timestamp is
 * FINAL_MSG_TS_LEN (4) bytes, truncated-32, LSB-first — reuses final_msg_set_ts.
 *
 *   [0]                   'G'
 *   [1]                   initiator_addr  (key into the schedule table)
 *   [2]                   valid_mask      (bit k => Resp[k] valid)
 *   [3]                   resp_count      (responders this slot, <= ILV_CAP)
 *   [ILV_FIN_POLLTX_IDX]  Poll_TxTime               (4B, shared)
 *   [ILV_FIN_RESP0_IDX]   Resp[0..ILV_CAP-1]_RxTime (ILV_CAP * 4B)
 *   [ILV_FIN_FINALTX_IDX] Final_TxTime              (4B, shared)
 */
#define ILV_FIN_HDR_LEN       4
#define ILV_FIN_POLLTX_IDX    (ILV_FIN_HDR_LEN)                          /* 4  */
#define ILV_FIN_RESP0_IDX     (ILV_FIN_POLLTX_IDX + FINAL_MSG_TS_LEN)    /* 8  */
#define ILV_FIN_FINALTX_IDX   (ILV_FIN_RESP0_IDX + FINAL_MSG_TS_LEN * ILV_CAP)

/* Interleaved Q/G and 'D' report timing is derived from the TDMA slot sizes
 * in node_tdma.h.  Keeping those budgets next to NODE_TDMA_BLOCK_MS prevents
 * an independently edited response window from crossing a block boundary. */
/** @brief Max entries in one 'D' row — the sink responds to all its edges. */
#define ILV_ROW_MAX         (NODE_COUNT - 1)

/** @brief Convert a sub-slot delay (microseconds) to DW1000 delayed-TX hi-32
 *         ticks.  Hi-32 domain: 100 ms = 0x17CDC00 ticks → 249.6 ticks/µs =
 *         2496/10 (consistent with FINAL_TX_DELAY_DTU in node_ranging.c). */
#define ILV_US_TO_HI32(us)  (((uint32)(us) * 2496u) / 10u)

/** @brief Convert a hi-32 tick span to dwt_setrxtimeout() units (uus).
 *         1 uus = 1.0256 µs × 249.6 hi-32 ticks/µs = exactly 256 ticks. */
#define ILV_HI32_TO_UUS(x)  ((x) >> 8)

/* ============================================================================
 *  DW1000 Timing Constants
 * ========================================================================= */

/** @brief UWB-microsecond (uus) to Device Time Unit (DTU) conversion factor.
 *         1 uus = 512 / 499.2 us ;  1 us = 499.2 * 128 DTU. */
#define UUS_TO_DWT_TIME 65536

/** @brief RX response timeout in UWB microseconds.
 *         After transmitting a Poll, the Tag waits this long for an Ack. */
#define RESP_RX_TIMEOUT_UUS 5700

/* ============================================================================
 *  Shared Global Variables (defined in bphero_uwb.c)
 * ========================================================================= */

/** @brief PSDU length calculated during message initialisation. */
extern int psduLength;

/** @brief Pre-built ranging message frame with 16-bit addresses.
 *         Shared across TX and RX modules for outgoing transmissions. */
extern srd_msg_dsss msg_f_send;

/** @brief Receive buffer — filled by DW1000 on frame reception. */
extern uint8 rx_buffer[FRAME_LEN_MAX];

/* ============================================================================
 *  Public Function Prototypes
 * ========================================================================= */

/**
 * @brief  Initialise the UWB message frame structure.
 * @details Populates frame control, PAN ID, source / destination addresses,
 *          and calculates the PSDU length for the ranging protocol.
 */
extern void BPhero_UWB_Message_Init(void);

/**
 * @brief  Initialise the DW1000 UWB transceiver hardware.
 * @details Performs a hardware reset, configures SPI, loads microcode,
 *          sets radio parameters (channel, PRF, data-rate, preamble),
 *          configures TX power, antenna delays, PAN ID, short address,
 *          and enables relevant interrupts.
 */
extern void BPhero_UWB_Init(void);

/**
 * @brief  Read the received signal power from the DW1000 diagnostics.
 * @return Estimated first-path power level in dBm.
 */
extern float dwGetReceivePower(void);

#endif /* BPHERO_UWB_H */
