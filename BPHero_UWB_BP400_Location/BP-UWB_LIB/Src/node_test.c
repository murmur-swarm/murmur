/**
 * @file    node_test.c
 * @brief   Implementation of the leader-driven test framework.
 * @details See node_test.h for the public contract.  This file owns:
 *            - 'T' (TRIGGER) frame TX, with 5x retransmission to mask
 *              single-frame loss, and RX-side dedup via trigger_seq.
 *            - 'R' (RESULT) frame TX (mesh node → collector) and the
 *              collector-side UART formatter that ingests relayed events.
 *            - 'C' (CONTROL) frame TX (collector → leader) carrying the
 *              ASCII command received from the PC.
 *            - The listener loop owning the main idle loop after node_main()
 *              hands off control.  Three responsibilities: UART command
 *              parsing, pending-trigger handling and an RX-stuck watchdog.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "port.h"
#include "frame_header.h"       /* srd_msg_dsss */
#include "bphero_uwb.h"         /* msg_f_send */
#include "usart.h"              /* uart_rx_get_command */
#include "node_main.h"          /* g_node_cfg */
#include "node_common.h"        /* node_next_seqnum, node_wait_tx_done, ... */
#include "node_test.h"
#include "node_test_phases.h"   /* node_phase1_run */
#include "node_ranging.h"      /* node_ranging_send_beacon */
#include "node_tdma.h"         /* node_tdma_service */

/* ============================================================================
 *  Frame layouts
 * ========================================================================= */

/** TRIGGER frame ('T') sent by leader to broadcast (destAddr = 0xFFFF):
 *    [0]='T'  [1]=phase_id  [2]=trigger_seq  [3]=peer_arg  [4..]=unused
 *  Length convention matches POLL/ACK/FINAL: includes the 2-byte FCS that
 *  DW1000 appends, so payload_bytes = LEN - 9 (MAC) - 2 (FCS). */
#define TRIGGER_FRAME_LEN     16   /* 9 MAC + 5 payload + 2 FCS */

/** RESULT frame ('R') sent by slave to leader (destAddr = 0x0001):
 *    [0]='R'  [1]=src_addr  [2]=event_type  [3]=peer_addr
 *    [4]=phase_id  [5]=value_hi  [6]=value_lo */
#define RESULT_FRAME_LEN      18   /* 9 MAC + 7 payload + 2 FCS */

/** CONTROL frame ('C') sent by collector to leader (destAddr = 0x0001):
 *    [0]='C'  [1..16]=ASCII command incl. trailing NUL if present */
#define CONTROL_FRAME_LEN     28   /* 9 MAC + 17 payload + 2 FCS */

/** @brief Number of TRIGGER retransmissions per command. */
#define TRIGGER_RETRANSMITS    2

/** @brief Spacing between TRIGGER retransmissions (ms). */
#define TRIGGER_RETRY_GAP_MS  10

/* ============================================================================
 *  Slave timing (stagger between slaves' 'R' transmissions)
 * ========================================================================= */

/** Per-addr stagger between slave 'R' transmissions (ms). */
#define TEST_R_STAGGER_MS    30

/** Base wait before any slave sends 'R' (ms).  Must exceed the leader's
 *  full retransmission window: 5 retries × (3.9 ms airtime + 30 ms gap)
 *  ≈ 170 ms. */
#define TEST_R_BASE_WAIT_MS  (TRIGGER_RETRANSMITS * (4 + TRIGGER_RETRY_GAP_MS) + 20)
/** No-RX-activity threshold before the listener forces a soft RX refresh. */
#define TEST_RX_WATCHDOG_MS  10000

/** @brief Size of the leader's UART scratch buffer for event lines. */
#define TEST_LOG_BUF_SIZE     64

/** @brief Size of the leader's UART command buffer (for "tN\n" lines). */
#define TEST_CMD_BUF_SIZE     16

/* ============================================================================
 *  Module state — protocol scaffolding only
 * ========================================================================= */

/** Last-seen TRIGGER sequence number — dedup retransmissions. */
static volatile uint8_t s_last_seq = 0xFF;

/** Pending TRIGGER snapshot — ISR sets, listener consumes. */
static volatile uint8_t s_pending     = 0;
static volatile uint8_t s_pend_phase  = 0;
static volatile uint8_t s_pend_seq    = 0;
static volatile uint8_t s_pend_peer   = 0;
static volatile uint8_t s_cmd_pending = 0;
static char s_cmd_buf[TEST_CMD_BUF_SIZE];

/** Outgoing trigger seq counter (leader only). */
static uint8_t s_tx_seq = 0;

/** HAL_GetTick() of the most recent DW1000 RX event (any frame, any error). */
static volatile uint32_t s_last_rx_tick = 0;

/* ============================================================================
 *  Forward declarations of file-local helpers
 * ========================================================================= */
static void node_test_send_trigger(uint8_t phase, uint8_t peer_arg);
static void node_test_send_control(const char *cmd);
static void node_test_print_event(uint8_t src, uint8_t evt, uint8_t peer,
                                  uint8_t phase, uint16_t value);
static void node_test_rx_refresh(void);
static uint8_t node_test_command_is_supported(const char *cmd);
static uint8_t node_test_execute_command(const char *cmd);

/* ============================================================================
 *  TX — TRIGGER (leader broadcasts to all peers)
 * ========================================================================= */

/**
 * @brief  Leader broadcasts a TRIGGER frame.
 * @param  phase     Phase id (1..9).
 * @param  peer_arg  Optional per-peer parameter, or TRIGGER_PEER_ALL.
 * @details Sends @ref TRIGGER_RETRANSMITS copies spaced
 *          @ref TRIGGER_RETRY_GAP_MS apart so single-frame loss is masked.
 *          All retransmissions share the same trigger_seq — receivers dedup.
 */
static void node_test_send_trigger(uint8_t phase, uint8_t peer_arg)
{
    uint8_t retry;
    uint8_t seq = s_tx_seq++;

    msg_f_send.destAddr[0] = 0xFF;
    msg_f_send.destAddr[1] = 0xFF;
    msg_f_send.seqNum      = node_next_seqnum();
    msg_f_send.messageData[0] = 'T';
    msg_f_send.messageData[1] = phase;
    msg_f_send.messageData[2] = seq;
    msg_f_send.messageData[3] = peer_arg;
    msg_f_send.messageData[4] = 0;

    for (retry = 0; retry < TRIGGER_RETRANSMITS; retry++)
    {
        dwt_forcetrxoff();
        dwt_writetxdata(TRIGGER_FRAME_LEN, (uint8 *)&msg_f_send, 0);
        dwt_writetxfctrl(TRIGGER_FRAME_LEN, 0);
        dwt_starttx(DWT_START_TX_IMMEDIATE);
        (void)node_wait_tx_done();
        node_rx_reenable(0);
        if (retry < (TRIGGER_RETRANSMITS - 1))
            HAL_Delay(TRIGGER_RETRY_GAP_MS);
    }

    printf("[N%d] TRIG phase=%d seq=%d peer=%d (%dx)\r\n",
           g_node_cfg.my_addr, phase, seq, peer_arg, TRIGGER_RETRANSMITS);
}

static void node_test_send_control(const char *cmd)
{
    uint8_t i;

    if (cmd == NULL)
        return;

    dwt_forcetrxoff();
    msg_f_send.destAddr[0] = 0x01;
    msg_f_send.destAddr[1] = 0x00;
    msg_f_send.seqNum      = node_next_seqnum();
    msg_f_send.messageData[0] = 'C';

    for (i = 0; i < (TEST_CMD_BUF_SIZE - 1u); i++)
    {
        msg_f_send.messageData[1u + i] = (uint8_t)cmd[i];
        if (cmd[i] == '\0')
            break;
    }

    if (i == (TEST_CMD_BUF_SIZE - 1u))
        msg_f_send.messageData[TEST_CMD_BUF_SIZE] = '\0';

    dwt_writetxdata(CONTROL_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(CONTROL_FRAME_LEN, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
    node_rx_reenable(0);
}

/* ============================================================================
 *  TX — RESULT (mesh node → collector)
 * ========================================================================= */

void node_test_send_result(uint8_t evt, uint8_t peer,
                           uint8_t phase, uint16_t value)
{
    if (g_node_cfg.is_collector)
    {
        node_test_print_event(g_node_cfg.my_addr, evt, peer, phase, value);
        return;
    }

    msg_f_send.destAddr[0] = (uint8_t)(COLLECTOR_ADDR & 0xFFu);
    msg_f_send.destAddr[1] = (uint8_t)((COLLECTOR_ADDR >> 8) & 0xFFu);
    msg_f_send.seqNum      = node_next_seqnum();
    msg_f_send.messageData[0] = 'R';
    msg_f_send.messageData[1] = (uint8_t)g_node_cfg.my_addr;
    msg_f_send.messageData[2] = evt;
    msg_f_send.messageData[3] = peer;
    msg_f_send.messageData[4] = phase;
    msg_f_send.messageData[5] = (uint8_t)((value >> 8) & 0xFF);
    msg_f_send.messageData[6] = (uint8_t)(value & 0xFF);

    dwt_forcetrxoff();
    dwt_writetxdata(RESULT_FRAME_LEN, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(RESULT_FRAME_LEN, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
    node_rx_reenable(0);
}

/* ============================================================================
 *  RX dispatch hooks — called from Node_Rx_Callback
 * ========================================================================= */

void node_test_handle_trigger(const srd_msg_dsss *msg)
{
    uint8_t seq = msg->messageData[2];

    if (g_node_cfg.is_collector)
        return;

    if (seq == s_last_seq)
        return;   /* duplicate retransmission — already processed */
    s_last_seq = seq;

    s_pend_phase = msg->messageData[1];
    s_pend_seq   = seq;
    s_pend_peer  = msg->messageData[3];
    s_pending    = 1;
}

void node_test_handle_control(const srd_msg_dsss *msg)
{
    uint8_t i;

    if (!g_node_cfg.is_leader)
        return;

    for (i = 0; i < TEST_CMD_BUF_SIZE - 1u; i++)
    {
        s_cmd_buf[i] = (char)msg->messageData[1u + i];
        if (s_cmd_buf[i] == '\0')
            break;
    }
    s_cmd_buf[TEST_CMD_BUF_SIZE - 1u] = '\0';
    s_cmd_pending = 1u;
}

void node_test_handle_result(const srd_msg_dsss *msg)
{
    if (!g_node_cfg.is_collector)
        return;

    uint8_t  src   = msg->messageData[1];
    uint8_t  evt   = msg->messageData[2];
    uint8_t  peer  = msg->messageData[3];
    uint8_t  phase = msg->messageData[4];
    uint16_t value = ((uint16_t)msg->messageData[5] << 8)
                   |  (uint16_t)msg->messageData[6];

    node_test_print_event(src, evt, peer, phase, value);
}

void node_test_kick_watchdog(void)
{
    s_last_rx_tick = HAL_GetTick();
}

/* ============================================================================
 *  UART formatting — single canonical event-line format
 * --------------------------------------------------------------------------
 *  Consumed by BX_test_logger.py — keep these strings stable.
 * ========================================================================= */

static void node_test_print_event(uint8_t src, uint8_t evt, uint8_t peer,
                                  uint8_t phase, uint16_t value)
{
    char buf[TEST_LOG_BUF_SIZE];
    int  n;

    switch (evt)
    {
    case EVT_PING_OK:
        n = snprintf(buf, sizeof(buf),
            "[N%d] PING N%d OK rtt=%ums phase=%d\r\n",
            src, peer, value, phase);
        break;
    case EVT_PING_FAIL:
        n = snprintf(buf, sizeof(buf),
            "[N%d] PING N%d FAIL phase=%d\r\n",
            src, peer, phase);
        break;
    case EVT_MEAS_OK:
        n = snprintf(buf, sizeof(buf),
            "[N%d] MEAS N%d %ucm phase=%d\r\n",
            src, peer, value, phase);
        break;
    case EVT_MEAS_FAIL:
        n = snprintf(buf, sizeof(buf),
            "[N%d] MEAS N%d FAIL phase=%d\r\n",
            src, peer, phase);
        break;
    case EVT_PHASE_ENTERED:
        n = snprintf(buf, sizeof(buf),
            "[N%d] PHASE %d ENTERED\r\n", src, phase);
        break;
    case EVT_PHASE_DONE:
        n = snprintf(buf, sizeof(buf),
            "[N%d] PHASE %d DONE\r\n", src, phase);
        break;
    case EVT_UNKNOWN_PHASE:
        n = snprintf(buf, sizeof(buf),
            "[N%d] UNKNOWN PHASE %d\r\n", src, phase);
        break;
    default:
        n = snprintf(buf, sizeof(buf),
            "[N%d] EVT %d peer=%d phase=%d val=%u\r\n",
            src, evt, peer, phase, value);
        break;
    }

    if (n > 0)
        (void)uart_tx_enqueue((const uint8_t *)buf, (uint16_t)n);
}

static uint8_t node_test_command_is_supported(const char *cmd)
{
    uint8_t idx;
    uint32_t iterations = 0u;

    if (cmd == NULL)
        return 0u;

    if ((strcmp(cmd, "stop") == 0) ||
        (cmd[0] == 't' && cmd[1] == '0' && cmd[2] == '\0'))
        return 1u;

    if (cmd[0] != 't' || cmd[1] < '1' || cmd[1] > '4')
        return 0u;

    if (cmd[1] == '1' || cmd[1] == '2')
        return ((cmd[2] == '\0') ||
                (cmd[2] >= '1' && cmd[2] <= '9' && cmd[3] == '\0')) ? 1u : 0u;

    if (cmd[1] == '3')
        return (cmd[2] == '\0') ? 1u : 0u;

    if (cmd[2] == '\0')
        return 1u;
    if ((cmd[2] == 'c' || cmd[2] == 'C') && cmd[3] == '\0')
        return 1u;

    idx = 2u;
    while (cmd[idx] >= '0' && cmd[idx] <= '9')
    {
        iterations = (iterations * 10u) + (uint32_t)(cmd[idx] - '0');
        idx++;
    }

    return (idx > 2u && cmd[idx] == '\0' && iterations > 0u) ? 1u : 0u;
}

static uint8_t node_test_execute_command(const char *cmd)
{
    uint8_t bad_cmd = 0;

    if ((strcmp(cmd, "stop") == 0) ||
        (cmd[0] == 't' && cmd[1] == '0' && cmd[2] == '\0'))
    {
        node_ranging_phase4_enabled = false;
        node_ranging_phase4_continuous = false;
        node_ranging_phase4_remaining_iterations = 0u;
        return 1u;
    }

    if (cmd[0] == 't' && cmd[1] >= '1' && cmd[1] <= '9')
    {
        uint8_t phase = (uint8_t)(cmd[1] - '0');
        uint8_t peer  = TRIGGER_PEER_ALL;

        if (phase == 4)
        {
            uint32_t iterations = 0u;
            uint8_t idx = 2;
            uint8_t digits = 0;
            uint8_t continuous = 0;

            if (cmd[idx] == '\0')
            {
                continuous = 1;
            }
            else if (cmd[idx] == 'c' || cmd[idx] == 'C')
            {
                if (cmd[idx + 1] == '\0')
                    continuous = 1;
                else
                    bad_cmd = 1;
            }
            else if (cmd[idx] >= '0' && cmd[idx] <= '9')
            {
                while (cmd[idx] >= '0' && cmd[idx] <= '9')
                {
                    iterations = (iterations * 10u)
                               + (uint32_t)(cmd[idx] - '0');
                    idx++;
                    digits++;
                }
                if (cmd[idx] != '\0' || digits == 0 || iterations == 0u)
                    bad_cmd = 1;
            }
            else
            {
                bad_cmd = 1;
            }

            if (!bad_cmd)
            {
                node_ranging_phase4_enabled = true;
                node_ranging_phase4_continuous = (continuous != 0u);
                node_ranging_phase4_remaining_iterations =
                    node_ranging_phase4_continuous ? 0u : iterations;
            }
        }
        else
        {
            if (cmd[2] >= '1' && cmd[2] <= '9' && cmd[3] == '\0')
                peer = (uint8_t)(cmd[2] - '0');
            else if (cmd[2] != '\0')
                bad_cmd = 1;
        }

        if (!bad_cmd)
        {
            if (phase != 3 && phase != 4)
            {
                node_test_send_trigger(phase, peer);
                s_last_seq = (uint8_t)(s_tx_seq - 1u);
            }

            s_pend_phase = phase;
            s_pend_seq   = s_last_seq;
            s_pend_peer  = peer;
            s_pending    = 1u;
            return 1u;
        }
    }

    return 0u;
}

/* ============================================================================
 *  Cancellable wait — phase code calls this between sub-steps
 * ========================================================================= */

uint8_t node_test_wait_cancellable(uint32_t ms)
{
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < ms)
    {
        if (s_pending)
            return 1;
    }
    return 0;
}

/* ============================================================================
 *  Soft RX refresh — used by the watchdog to recover a stuck radio
 * ========================================================================= */

/**
 * @brief  Force the radio off, then re-arm RX.
 * @details Brief (~µs) blackout — accepts a tiny chance of dropping an
 *          inbound frame in exchange for recovering from a stuck-RX state.
 *          Also resets s_last_seq to 0xFF so a freshly-rebooted leader
 *          (whose s_tx_seq restarts at 0) can re-trigger this slave even
 *          though its previously-seen seq was also 0.
 */
static void node_test_rx_refresh(void)
{
    dwt_forcetrxoff();
    node_rx_reenable(0);
    s_last_rx_tick = HAL_GetTick();
    s_last_seq     = 0xFF;
}

/* ============================================================================
 *  Listener loop — replaces the idle while(1) in node_main()
 * ========================================================================= */

void node_test_listen(void)
{
    char cmd[TEST_CMD_BUF_SIZE];

    s_last_rx_tick = HAL_GetTick();
    printf("[N%d] LISTEN — ready for triggers\r\n", g_node_cfg.my_addr);

    while (1)
    {
        node_process_pending_rx();
        node_tdma_service();
        node_ranging_service();

        /* --- (1) Collector: process PC commands, Leader: process forwarded commands --- */
        if (g_node_cfg.is_collector && uart_rx_get_command(cmd))
        {
            if (node_test_command_is_supported(cmd))
                node_test_send_control(cmd);
            else
            {
                printf("[N%d] BAD CMD: %s\r\n", g_node_cfg.my_addr, cmd);
            }
        }
        else if (g_node_cfg.is_leader && s_cmd_pending)
        {
            __disable_irq();
            memcpy(cmd, s_cmd_buf, sizeof(cmd));
            s_cmd_pending = 0u;
            __enable_irq();

            if (!node_test_execute_command(cmd))
                printf("[N%d] BAD CMD: %s\r\n", g_node_cfg.my_addr, cmd);
        }

        /* --- (2) Act on a pending trigger --- */
        if (s_pending)
        {
            uint8_t phase, peer;
            __disable_irq();
            phase = s_pend_phase;
            peer  = s_pend_peer;
            s_pending = 0;
            __enable_irq();

            (void)peer;   /* unused at Block 0a */

            /* Slaves wait for the trigger retransmission storm to end + a
             * per-addr stagger to avoid colliding with each other.  Leader
             * doesn't need either (its main loop only runs after its own
             * send_trigger() returned).  */
            if (!g_node_cfg.is_leader && !g_node_cfg.is_collector)
            {
                uint32_t wait_ms = TEST_R_BASE_WAIT_MS +
                    (uint32_t)(g_node_cfg.my_addr - 1) * TEST_R_STAGGER_MS;
                if (node_test_wait_cancellable(wait_ms))
                    continue;   /* new trigger arrived — restart loop */
            }
            
            if (phase != 3 && phase != 4)   /* Phase 3/4 run ranging without custom phase code */
                node_test_send_result(EVT_PHASE_ENTERED, 0, phase, 0);

            /* Phase dispatch */
            switch (phase)
            {
            case 1:
                node_phase1_run(phase);
                /* Slaves: pause briefly so the leader's UART can drain the
                 * last PING result before our PHASE_DONE 'R' arrives — it
                 * would otherwise hit the radio while Node_Rx_Callback is
                 * still busy printing and be silently dropped. */
                if (!g_node_cfg.is_leader)
                {
                    if (node_test_wait_cancellable(50))
                        continue;
                }
                node_test_send_result(EVT_PHASE_DONE, 0, phase, 0);
                break;

            case 2:
                /* Zero the printf-queue stats so PHASE_DONE reports only
                 * what this run produced — not residue from boot (where
                 * the DW1000 register dump alone overflows the queue). */
                if (g_node_cfg.is_leader)
                    uart_tx_get_stats(NULL, NULL);
                /* 10× phase-1 on a fixed period — see node_phase2_run. */
                node_phase2_run(phase);
                if (!g_node_cfg.is_leader)
                {
                    if (node_test_wait_cancellable(50))
                        continue;
                }
                node_test_send_result(EVT_PHASE_DONE, 0, phase, 0);
                /* Diagnostic: how close did the printf TX queue come to
                 * overflowing during this run, and did we drop anything?
                 * Counters reset after this read. */
                if (g_node_cfg.is_leader)
                {
                    uint16_t hi = 0, dropped = 0;
                    uart_tx_get_stats(&hi, &dropped);
                    printf("[N%d] UART TX hi_water=%u dropped=%u\r\n",
                           g_node_cfg.my_addr, (unsigned)hi, (unsigned)dropped);
                }
                break;

            case 3:
                if (g_node_cfg.is_leader)
                {
                    node_ranging_send_beacon();
                    // node_test_send_result(EVT_PHASE_DONE, 0, phase, 0);
                }
                break;

            case 4:
                if (g_node_cfg.is_leader)
                {
                    node_ranging_send_beacon();
                }
                break;

            default:
                /* Unknown phase — keep the Block 0a roundtrip behavior so
                 * t9, t8, etc. continue to act as connectivity smoke tests. */
                if (node_test_wait_cancellable(20))
                    continue;
                node_test_send_result(EVT_UNKNOWN_PHASE, 0, phase, phase);
                break;
            }
            continue;   /* return to top to recheck UART / pending */
        }

        /* --- (3) RX-stuck watchdog (only when truly idle) --- */
        if ((HAL_GetTick() - s_last_rx_tick) > TEST_RX_WATCHDOG_MS)
        {
            printf("[N%d] RX watchdog — refreshing radio\r\n",
                   g_node_cfg.my_addr);
            node_test_rx_refresh();
        }
    }
}
