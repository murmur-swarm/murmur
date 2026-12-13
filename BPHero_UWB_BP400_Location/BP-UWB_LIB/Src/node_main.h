/**
 * @file    node_main.h
 * @brief   Mesh-mode node entry point and shared configuration types.
 * @details Public surface of the unified mesh node firmware.  Each module
 *          under BP-UWB_LIB/Src/ named `node_*` contributes one slice of
 *          the Mesh behaviour and is documented in its own header:
 *
 *              node_common      — DW1000 utility primitives + frame consts.
 *              node_link_test   — boot-time peer ping ('L' frame).
 *              node_test        — leader-driven test framework (T/R frames).
 *              node_test_phases — per-phase implementations (phase1..N).
 *              node_ranging     — full mesh DS-TWR (currently dormant).
 *
 * @note    Mesh-only firmware.  Star-mode (tx_main / rx_main) was removed.
 */
#ifndef NODE_MAIN_H
#define NODE_MAIN_H

#include <stdint.h>

/* ============================================================================
 *  Node Configuration
 * ========================================================================= */

/**
 * @brief  Runtime node configuration — derived from SHORT_ADDR at boot.
 * @details The leader role is implicit: the lowest active address (0x0001)
 *          is the leader.  Forward-compatible with TDMA (Phase 3).
 */
typedef struct {
    uint16_t my_addr;       /**< This node's short address (from SHORT_ADDR). */
    uint8_t  node_count;    /**< Total active nodes in the mesh.              */
    uint8_t  is_leader;     /**< 1 = leader (sends SYNC/TRIGGER), 0 = slave.  */
    uint8_t  is_collector;  /**< 1 = passive collector / PC bridge.           */
} node_config_t;

/** @brief Global node configuration — defined in main.c, populated by node_init(). */
extern node_config_t g_node_cfg;

/* ============================================================================
 *  Node Initialisation
 * ========================================================================= */

/**
 * @brief  Initialise g_node_cfg from compile-time SHORT_ADDR.
 * @details Implemented in main.c; called once after the MCU peripherals are
 *          ready and before the early OLED splash or UWB initialisation.
 */
void node_init(void);

#ifdef LCD_ENABLE
/** @brief Show the early boot splash. */
void node_oled_show_splash(void);
#endif

/* ============================================================================
 *  Mesh Mode API
 * ========================================================================= */

/**
 * @brief  Unified DW1000 RX callback — mixes synchronous and deferred dispatch.
 * @details Implemented in node_main.c.  Timing-critical ranging frames
 *          (`B`/`P`/`A`/`F`) are handled directly from the callback using
 *          the captured RX timestamp, while slower/non-critical frames are
 *          copied into a lock-free single-producer/single-consumer software
 *          queue for @ref node_process_pending_rx.  One queue slot is kept
 *          empty to distinguish full from empty.
 */
void Node_Rx_Callback(void);

/**
 * @brief  Drain deferred DW1000 RX work from the main loop.
 * @details Dequeues non-timing-critical frames posted by
 *          @ref Node_Rx_Callback from the lock-free SPSC queue, rebuilds the
 *          reply context in msg_f_send, and dispatches them to the appropriate
 *          module outside interrupt context.
 */
void node_process_pending_rx(void);

/**
 * @brief  Mesh mode entry point — boot-time link test then test framework.
 * @return Does not return.
 */
int node_main(void);

#endif /* NODE_MAIN_H */
