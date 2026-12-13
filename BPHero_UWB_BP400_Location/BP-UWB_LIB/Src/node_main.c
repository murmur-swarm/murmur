/**
 * @file    node_main.c
 * @brief   Mesh mode entry point + unified DW1000 RX dispatcher.
 * @details This file owns only two responsibilities:
 *            1. node_main() — boot-time wiring: Kalman init, RX arm,
 *               button wait, boot-time link test, hand-off to the test
 *               framework's listener loop.
 *            2. Node_Rx_Callback() — one-shot DW1000 RX dispatcher.
 *               Reads the frame and routes by messageData[0] to the
 *               appropriate module:
 *
 *                  'B'           → node_ranging_handle_beacon  (TDMA cycle start)
 *                  'P'/'A'/'F'/'M' → node_ranging (DS-TWR exchange)
 *                  'L'           → node_link_test_print_remote
 *                  'T'/'R'/'C'   → node_test_handle_trigger / _result / _control
 *
 *          All mesh ranging state, all link-test state and all test
 *          framework state live in their own modules.  This file holds
 *          no static state of its own.
 *
 * @note    Mesh-only firmware.  Star mode (tx_main / rx_main) was removed.
 *
 * @version 2.0  (post-split)
 */

/* ============================================================================
 *  Includes
 * ========================================================================= */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "deca_device_api.h"
#include "deca_regs.h"
#include "port.h"
#include "frame_header.h"
#include "common_header.h"
#include "bphero_uwb.h"
#include "node_main.h"
#include "node_common.h"
#include "node_link_test.h"
#include "node_ranging.h"
#include "node_tdma.h"
#include "node_test.h"
#include "dwm1000_timestamp.h"
#include "main.h"
#include "usart.h"

#ifdef LCD_ENABLE
#include "lcd_oled.h"
#endif

/* ============================================================================
 *  node_main() Entry-Point Constants
 * ========================================================================= */

/** @brief Button-wait timeout before auto-starting mesh (ms). */
#define BTN_WAIT_TIMEOUT_MS   10000

/** @brief LED blink period during button-wait (ms). */
#define LED_BLINK_MS          500

/* ============================================================================
 *  Deferred DW1000 RX Queue
 * ========================================================================= */

/** @brief Fixed-size lock-free SPSC queue for deferred RX processing.
 *  One slot is reserved to distinguish full from empty, so with LEN=4 the
 *  effective deferred depth is 3 frames. */
#define NODE_RX_QUEUE_LEN  4u

typedef struct
{
    uint16 frame_len;
    uint64 rx_ts;
    uint8  frame[FRAME_LEN_MAX];
} node_rx_event_t;

/* Single producer: DW1000 RX callback. Single consumer: main loop.
 * head is ISR-owned, tail is main-loop-owned. */
static volatile uint8_t s_rx_queue_head = 0u;
static volatile uint8_t s_rx_queue_tail = 0u;
static volatile uint16_t s_rx_queue_overflow_count = 0u;
static uint16_t s_rx_queue_overflow_reported = 0u;
/* RXFCE receptions (CRC / frame-check fail): a full frame arrived but was
 * corrupted — the over-the-air collision signature. Counting these tells apart
 * air-collision M-loss (countable here) from frames the radio missed entirely
 * while not listening (no RX event at all — uncountable). Deliberately excludes
 * SFD-timeout / PHY-header errors, which fire on background noise and would
 * swamp the count. */
static volatile uint16_t s_rx_error_count = 0u;
static uint16_t s_rx_error_reported = 0u;
static node_rx_event_t s_rx_queue[NODE_RX_QUEUE_LEN];

static uint8_t node_dispatch_rx_event(const node_rx_event_t *evt);
static uint8_t node_rx_is_synchronous(uint8_t msg_type);
#if USE_INTERLEAVED_DSTWR
static uint8_t node_rx_is_valid_d1_anchor(const srd_msg_dsss *msg,
                                           uint16_t frame_len)
{
    uint8_t count;
    uint16_t required_len;

    if (frame_len < (uint16_t)FRAME_LEN(ILV_D_HDR_LEN)
        || msg->messageData[0] != 'D'
        || msg->sourceAddr[0] != 1u || msg->sourceAddr[1] != 0u
        || msg->messageData[1] != 1u)
        return 0u;

    count = msg->messageData[2];
    if (count > ILV_ROW_MAX)
        return 0u;

    required_len = (uint16_t)FRAME_LEN(ILV_D_HDR_LEN
                                        + ILV_D_ENTRY_LEN * count
                                        + ILV_D_STATS_LEN
                                        + ILV_D_STATS_EXTRA_LEN);
    return (frame_len >= required_len) ? 1u : 0u;
}
#endif

void Node_Rx_Callback(void)
{
    uint32 status_reg;
    uint16_t rx_len;
    uint64 rx_ts;

    dwt_enableframefilter(DWT_FF_NOTYPE_EN);
    status_reg = dwt_read32bitreg(SYS_STATUS_ID);

    /* Any RX event (frame or error) counts as "radio is alive" — kicks the
     * LISTEN-mode watchdog so it doesn't fire while traffic is flowing. */
    node_test_kick_watchdog();

    if (status_reg & SYS_STATUS_RXFCG)
    {
        rx_len = (uint16_t)(dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023);

        if (rx_len <= FRAME_LEN_MAX)
        {
            dwt_readrxdata(rx_buffer, rx_len, 0);
            rx_ts = get_rx_timestamp_u64();

            dwt_write32bitreg(SYS_STATUS_ID, (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR));

#if USE_INTERLEAVED_DSTWR
            /* D parsing remains deferred, but D1 must re-anchor TIM1 before
             * main-loop latency can consume the shortened report spacing. */
            if (node_rx_is_valid_d1_anchor((const srd_msg_dsss *)rx_buffer,
                                            rx_len))
                (void)node_tdma_resync_ilv_report_from_d1(rx_ts);
#endif

            if (rx_len > FRAME_CRTL_AND_ADDRESS_S &&
                node_rx_is_synchronous(rx_buffer[FRAME_CRTL_AND_ADDRESS_S]))
            {
                node_rx_event_t evt;
                uint8_t handler_owns_radio;

                memcpy(evt.frame, rx_buffer, rx_len);
                evt.frame_len = rx_len;
                evt.rx_ts = rx_ts;
                handler_owns_radio = node_dispatch_rx_event(&evt);

                /* Timing-critical handlers explicitly retain radio ownership
                 * while a delayed TX or response window is pending. */
                if (!handler_owns_radio)
                    node_rx_reenable(0);
            }
            else
            {
                uint8_t next_head =
                    (uint8_t)((s_rx_queue_head + 1u) % NODE_RX_QUEUE_LEN);

                if (next_head != s_rx_queue_tail)
                {
                    node_rx_event_t *evt = &s_rx_queue[s_rx_queue_head];

                    memcpy(evt->frame, rx_buffer, rx_len);
                    evt->frame_len  = rx_len;
                    evt->rx_ts      = rx_ts;
                    __DMB();   /* Publish slot contents before moving head. */
                    s_rx_queue_head = next_head;
                }
                else
                {
                    s_rx_queue_overflow_count++;
                }

                node_rx_reenable(0);
            }
        }
        else
        {
            dwt_write32bitreg(SYS_STATUS_ID, (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR));
            node_rx_reenable(0);
        }
    }
    else
    {
        /* RX error path. Count ONLY RXFCE (CRC / frame-check fail): a full
         * frame was received but corrupted — the over-the-air collision
         * signature that can lose an 'M'. The other RX errors (RXSFDTO SFD
         * timeout, RXPHE PHY-header error, RXRFSL RS fail) fire constantly on
         * noise / stray preamble while RX is armed and would swamp the count
         * (thousands/session) without ever indicating a lost frame.
         * Clear status and re-arm RX. */
        if (status_reg & SYS_STATUS_RXFCE)
            s_rx_error_count++;
        dwt_write32bitreg(SYS_STATUS_ID, (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR));

#if USE_INTERLEAVED_DSTWR
        /* An initiator mid-collection owns its RX events: RXRFTO is the
         * response-window deadline (broadcast the partial 'G'), any other
         * error must re-arm with the REMAINING window so the deadline
         * survives.  Outside a collection this returns 0 and the default
         * re-arm below runs as always. */
        if (node_ranging_handle_ilv_rx_event(status_reg))
            return;
#endif

        node_rx_reenable(0);
    }
}

static uint8_t node_rx_is_synchronous(uint8_t msg_type)
{
    switch (msg_type)
    {
    case 'B':
    case 'P':
    case 'A':
    case 'F':
#if USE_INTERLEAVED_DSTWR
    case 'Q':   /* interleaved Response — initiator collects with its rx_ts */
    case 'G':   /* interleaved Final    — responder captures with its rx_ts */
#endif
        return 1u;

    default:
        return 0u;
    }
}

static uint8_t node_dispatch_rx_event(const node_rx_event_t *evt)
{
    const srd_msg_dsss *msg = (const srd_msg_dsss *)evt->frame;
    uint8_t handler_owns_radio = 0u;

    msg_f_send.destAddr[0] = msg->sourceAddr[0];
    msg_f_send.destAddr[1] = msg->sourceAddr[1];
    msg_f_send.seqNum      = msg->seqNum;

    switch (msg->messageData[0])
    {
    case 'P':
#if USE_INTERLEAVED_DSTWR
        /* Broadcast Poll (destAddr 0xFFFF) is an interleaved Poll; a unicast
         * Poll is the legacy pairwise path (kept as fallback). */
        if (msg->destAddr[0] == 0xFFu && msg->destAddr[1] == 0xFFu)
            handler_owns_radio =
                node_ranging_handle_interleaved_poll(msg, evt->rx_ts);
        else
            node_ranging_handle_poll(msg, evt->rx_ts);
#else
        node_ranging_handle_poll(msg, evt->rx_ts);
#endif
        break;

    case 'A':
        node_ranging_handle_ack(msg, evt->rx_ts);
        handler_owns_radio = 1u;
        break;

    case 'F':
        node_ranging_handle_final(msg, evt->rx_ts);
        break;

#if USE_INTERLEAVED_DSTWR
    case 'Q':   /* interleaved Response — initiator side */
        handler_owns_radio =
            node_ranging_handle_interleaved_response(msg, evt->rx_ts);
        break;

    case 'G':   /* interleaved Final — responder side */
        node_ranging_handle_interleaved_final(msg, evt->rx_ts);
        break;

    case 'D':   /* interleaved distance-table report (milestone 2).  The frame
                 * is variable-length; the handler validates frame_len against
                 * its count byte before parsing (like the 'M' guard below). */
        node_ranging_handle_d_table(msg, evt->frame_len);
        break;
#endif

    case 'B':
        node_ranging_handle_beacon(msg);
        break;

    case 'M':
        /* Reject short frames (e.g. a DEBUG_MODE=0 build's 16-byte M reaching
         * a DEBUG_MODE=1 collector): handle_measurement reads counter bytes at
         * fixed offsets and would otherwise parse stale RX-buffer content into
         * the STATS diagnostics. Mixed builds lose the measurement instead. */
        if (evt->frame_len >= MEAS_FRAME_LEN)
            node_ranging_handle_measurement(msg);
        break;

    case 'L':
        if (g_node_cfg.is_leader && evt->frame_len >= 11u)
            node_link_test_print_remote(msg->messageData, (uint8_t)(evt->frame_len - 11u));
        break;

    case 'T':
        node_test_handle_trigger(msg);
        break;

    case 'C':
        node_test_handle_control(msg);
        break;

    case 'R':
        node_test_handle_result(msg);
        break;

    default:
        break;
    }

    return handler_owns_radio;
}

void node_process_pending_rx(void)
{
    node_rx_event_t evt;

    if (s_rx_queue_overflow_reported != s_rx_queue_overflow_count)
    {
        s_rx_queue_overflow_reported = s_rx_queue_overflow_count;
        printf("[N%d] RX queue overflow count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned)s_rx_queue_overflow_reported);
    }

    if (s_rx_error_reported != s_rx_error_count)
    {
        s_rx_error_reported = s_rx_error_count;
        printf("[N%d] RX error count=%u\r\n",
               g_node_cfg.my_addr,
               (unsigned)s_rx_error_reported);
    }

    while (s_rx_queue_head != s_rx_queue_tail)
    {
        evt = s_rx_queue[s_rx_queue_tail];
        s_rx_queue_tail = (uint8_t)((s_rx_queue_tail + 1u) % NODE_RX_QUEUE_LEN);
        (void)node_dispatch_rx_event(&evt);
    }
}

/* ============================================================================
 *  Mesh Entry Point
 * ========================================================================= */

#ifdef LCD_ENABLE
/** @brief Show the boot splash. */
void node_oled_show_splash(void)
{
    char tmp[22];
    OLED_ShowString(0, 0, (uint8_t *)"     Murmur");
    snprintf(tmp, sizeof(tmp), " Mesh Node %d", g_node_cfg.my_addr);
    OLED_ShowString(0, 2, (uint8_t *)tmp);
}

/** @brief Show the final mesh-ready message. */
static void show_oled_ready(void)
{
    OLED_Clear();
    // OLED_ShowString(0, 0, (uint8_t *)" Mesh active");
    OLED_ShowString(0, 0, (uint8_t *)" Mesh smiling :)");
}
#endif

int node_main(void)
{
    int tdma_init_status;

    printf("Mesh mode: addr=0x%04X nodes=%d leader=%d collector=%d\r\n",
           g_node_cfg.my_addr,
           g_node_cfg.node_count,
           g_node_cfg.is_leader,
           g_node_cfg.is_collector);

    tdma_init_status = node_tdma_init();
    if (tdma_init_status != 0)
    {
        printf("TDMA init failed: status=%d nodes=%u configured=%u\r\n",
               tdma_init_status,
               (unsigned int)g_node_cfg.node_count,
               (unsigned int)NODE_COUNT);
#ifdef LCD_ENABLE
        OLED_Clear();
        OLED_ShowString(0, 0, (uint8_t *)" TDMA INIT ERROR");
#endif
        for (;;)
        {
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
            HAL_Delay(100u);
        }
    }

    /* UART RX interrupt chain (collector receives PC commands here). */
    uart_rx_start();

    /* Initialise the ranging module — per-pair Kalman states. */
    node_ranging_init();

    /* Continuous RX so peers can poll us during the boot link test. */
    node_rx_reenable(0);

    /* Boot-time link test — verify Poll→Ack to each peer before handing
     * over to the test framework. */
    if (!g_node_cfg.is_collector)
        node_link_test_run();

    /* Hand off to the test-framework listener — it owns the main loop forever.
     *   Collector: parses UART commands and forwards CONTROL frames.
     *   Leader: executes forwarded commands and starts ranging via beacon.
     *   Slaves: respond to TRIGGERs with RESULT frames; TDMA scheduling is
     *           driven by Beacon RX → node_tdma_start_cycle() + TIM1 ISR.
     * RX + DW1000 ISR are still enabled (re-armed by node_link_test_run). */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
#ifdef LCD_ENABLE
    show_oled_ready();
#endif
    node_test_listen();   /* does not return */
    return 0;
}
