/**
 * @file    node_link_test.c
 * @brief   Implementation of the boot-time mesh link test.
 * @details Self-contained module.  Drives the DW1000 in SYS_STATUS-polled
 *          mode so a clean retry/timeout loop is possible; restores
 *          ISR-driven RX before returning.
 *
 * @note    Each Poll attempt times out at LINK_TEST_TIMEOUT_MS; up to
 *          LINK_TEST_RETRIES attempts per peer.  The whole test stretches
 *          (node_count - 1) × LINK_TEST_STAGGER_MS so nodes do not all
 *          transmit at once on power-up.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "port.h"               /* UWB_USART */
#include "frame_header.h"       /* srd_msg_dsss */
#include "bphero_uwb.h"         /* msg_f_send, rx_buffer, RESP_RX_TIMEOUT_UUS */
#include "usart.h"
#include "node_main.h"          /* g_node_cfg */
#include "node_common.h"        /* POLL_FRAME_LEN, LINK_TEST_*, DW_IRQ_MASK,
                                   UART_TX_TIMEOUT, node_next_seqnum, ... */
#include "node_link_test.h"

/* ============================================================================
 *  Module-private types and constants
 * ========================================================================= */

/** @brief Per-peer result captured during the test (kept on the stack). */
typedef struct {
    uint8_t peer_addr;
    uint8_t ok;           /**< 1 = at least one Ack received.  */
    uint8_t rtt_ms;       /**< HAL_GetTick RTT, capped at 255. */
} link_result_t;

/** @brief Size of the local UART scratch buffer for log lines. */
#define LINK_LOG_BUF_SIZE   64

/* ============================================================================
 *  'L' frame TX (slave → leader)
 * ========================================================================= */

/**
 * @brief  Send an 'L' (link-result) frame to the leader (addr=0x0001).
 * @param  results  Per-peer outcomes captured by the caller.
 * @param  count    Number of valid entries in @p results.
 * @details Leader nodes never send 'L' — they print directly in @ref
 *          node_link_test_run.  The frame length follows the standard
 *          DW1000 convention: 9 MAC + payload + 2 FCS.
 */
static void link_test_send_results(const link_result_t *results, uint8_t count)
{
    uint8_t i, off = 3;

    if (g_node_cfg.is_leader)
        return;

    dwt_forcetrxoff();
    msg_f_send.destAddr[0] = 0x01;  /* Leader address */
    msg_f_send.destAddr[1] = 0x00;
    msg_f_send.seqNum      = node_next_seqnum();
    msg_f_send.messageData[0] = 'L';
    msg_f_send.messageData[1] = (uint8_t)g_node_cfg.my_addr;
    msg_f_send.messageData[2] = count;

    for (i = 0; i < count && off + 3 <= 100; i++)
    {
        msg_f_send.messageData[off++] = results[i].peer_addr;
        msg_f_send.messageData[off++] = results[i].ok;
        msg_f_send.messageData[off++] = results[i].rtt_ms;
    }

    /* DW1000 length = 9 (MAC) + payload + 2 (FCS placeholder). */
    dwt_writetxdata(11 + off, (uint8 *)&msg_f_send, 0);
    dwt_writetxfctrl(11 + off, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    (void)node_wait_tx_done();
}

/* ============================================================================
 *  'L' frame RX (leader prints results from a remote slave)
 * ========================================================================= */

void node_link_test_print_remote(const uint8_t *data, uint16_t data_len)
{
    uint8_t src_addr = data[1];
    uint8_t count    = data[2];
    uint8_t i, off = 3;
    char buf[LINK_LOG_BUF_SIZE];

    for (i = 0; i < count && (off + 3) <= data_len; i++)
    {
        uint8_t peer = data[off];
        uint8_t ok   = data[off + 1];
        uint8_t rtt  = data[off + 2];
        off += 3;

        if (ok)
            snprintf(buf, sizeof(buf),
                "PING: N%d->N%d OK  RTT=%dms\r\n", src_addr, peer, rtt);
        else
            snprintf(buf, sizeof(buf),
                "PING: N%d->N%d FAIL\r\n", src_addr, peer);
        HAL_UART_Transmit(&UWB_USART, (uint8_t *)buf,
                          strlen(buf), UART_TX_TIMEOUT);
    }
}

/* ============================================================================
 *  Single-peer ping helper (one Poll, up to LINK_TEST_RETRIES retries)
 * ========================================================================= */

/**
 * @brief  Ping one peer with retry semantics.
 * @param  peer    Peer short-address low byte (1..node_count).
 * @param  out     Result slot to populate (peer_addr / ok / rtt_ms).
 * @details Logs each attempt to UART so the user sees retry behaviour
 *          even when the final outcome is success.  Caller is responsible
 *          for muting the DW1000 ISR around the whole test.
 */
static void link_test_ping_peer(uint8_t peer, link_result_t *out)
{
    char buf[LINK_LOG_BUF_SIZE];
    uint8_t  attempt;
    uint16_t len;

    out->peer_addr = peer;
    out->ok        = 0;
    out->rtt_ms    = 0;

    for (attempt = 1; attempt <= LINK_TEST_RETRIES; attempt++)
    {
        uint32_t t0, rtt, status;

        /* --- Send Poll --- */
        dwt_forcetrxoff();
        msg_f_send.destAddr[0] = peer;
        msg_f_send.destAddr[1] = 0;
        msg_f_send.seqNum      = node_next_seqnum();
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
        rtt = HAL_GetTick() - t0;

        if (status & SYS_STATUS_RXFCG)
        {
            /* RX'd a frame — verify it's an Ack ('A') */
            len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023;
            if (len <= FRAME_LEN_MAX)
                dwt_readrxdata(rx_buffer, len, 0);

            dwt_write32bitreg(SYS_STATUS_ID,
                SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR);

            if (rx_buffer[9] == 'A')   /* messageData[0] at offset 9 */
            {
                out->ok     = 1;
                out->rtt_ms = (rtt > 255) ? 255 : (uint8_t)rtt;

                snprintf(buf, sizeof(buf),
                    "PING: N%d->N%d OK  RTT=%lums\r\n",
                    g_node_cfg.my_addr, peer, rtt);
                HAL_UART_Transmit(&UWB_USART, (uint8_t *)buf,
                                  strlen(buf), UART_TX_TIMEOUT);
                return;   /* success — stop retrying */
            }
        }

        /* Clear any error flags before the next attempt */
        dwt_write32bitreg(SYS_STATUS_ID,
            SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_ERR);

        snprintf(buf, sizeof(buf),
            "PING: N%d->N%d FAIL (%d/%d)\r\n",
            g_node_cfg.my_addr, peer, attempt, LINK_TEST_RETRIES);
        HAL_UART_Transmit(&UWB_USART, (uint8_t *)buf,
                          strlen(buf), UART_TX_TIMEOUT);
    }
}

/* ============================================================================
 *  Public entry point
 * ========================================================================= */

void node_link_test_run(void)
{
    uint8_t peer, total = 0;
    link_result_t results[MAX_NODES];
    char buf[LINK_LOG_BUF_SIZE];

    /* --- Stagger nodes by addr so they don't all hit the radio at once.
     *     During the wait the DW1000 ISR is still active, so we still
     *     respond to Polls from the nodes that started earlier. --- */
    {
        uint16_t wait = (uint16_t)((g_node_cfg.my_addr - 1) * LINK_TEST_STAGGER_MS);
        if (wait > 0)
        {
            snprintf(buf, sizeof(buf),
                "LINK: N%d waiting %dms...\r\n", g_node_cfg.my_addr, wait);
            HAL_UART_Transmit(&UWB_USART, (uint8_t *)buf,
                              strlen(buf), UART_TX_TIMEOUT);
            HAL_Delay(wait);
        }
    }

    snprintf(buf, sizeof(buf),
        "LINK: N%d starting test\r\n", g_node_cfg.my_addr);
    HAL_UART_Transmit(&UWB_USART, (uint8_t *)buf,
                      strlen(buf), UART_TX_TIMEOUT);

    /* --- Mute DW1000 ISR — we busy-poll SYS_STATUS for each Ack. --- */
    dwt_setinterrupt(DW_IRQ_MASK, 0);

    for (peer = 1; peer <= g_node_cfg.node_count; peer++)
    {
        if (peer == g_node_cfg.my_addr)
            continue;

        link_test_ping_peer(peer, &results[total]);
        total++;
    }

    /* --- Restore ISR-driven RX. --- */
    dwt_setinterrupt(DW_IRQ_MASK, 1);

    /* --- Local one-line summary. --- */
    {
        uint8_t ok_count = 0, i;
        for (i = 0; i < total; i++)
            if (results[i].ok) ok_count++;

        snprintf(buf, sizeof(buf),
            "--- N%d link test: %d/%d peers OK ---\r\n",
            g_node_cfg.my_addr, ok_count, total);
        HAL_UART_Transmit(&UWB_USART, (uint8_t *)buf,
                          strlen(buf), UART_TX_TIMEOUT);
    }

    /* Non-leaders relay results to the leader via an 'L' frame. */
    link_test_send_results(results, total);

    /* Re-enable continuous RX so the leader can collect 'L' frames. */
    node_rx_reenable(0);

    /* Give the slowest node enough time to finish + send its 'L' frame. */
    HAL_Delay(LINK_TEST_STAGGER_MS * g_node_cfg.node_count);
}
