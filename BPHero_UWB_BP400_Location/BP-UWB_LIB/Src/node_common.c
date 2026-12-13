/**
 * @file    node_common.c
 * @brief   Implementation of the shared mesh-node primitives.
 * @details See node_common.h for the contract.  This unit has no module
 *          state of its own beyond the rolling sequence number — every
 *          other static lives with the module that owns it.
 */

#include <string.h>
#include <stdio.h>          /* printf — local fault report at boot */
#include "stm32f1xx_hal.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "bphero_uwb.h"     /* rx_buffer, FRAME_LEN_MAX */
#include "node_common.h"

/* ============================================================================
 *  RX buffer / radio house-keeping
 * ========================================================================= */

void node_clear_rx_buffer(void)
{
    memset(rx_buffer, 0, FRAME_LEN_MAX);
}

uint8_t node_wait_tx_done(void)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t timeout_cycles = (SystemCoreClock / 1000u) * DWT_TX_TIMEOUT_MS;

    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS))
    {
        if ((DWT->CYCCNT - start) > timeout_cycles)
        {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
            return 0u;   /* TX did not complete within the safety window */
        }
    }

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
    return 1u;
}

void node_rx_reenable(uint16_t timeout)
{
    dwt_forcetrxoff();
    dwt_enableframefilter(DWT_FF_DATA_EN);
    dwt_setrxtimeout(timeout);
    dwt_rxenable(0);
}

/* ============================================================================
 *  Rolling sequence number
 * ========================================================================= */

uint8_t node_next_seqnum(void)
{
    static uint8_t s_seqnum = 0;
    return s_seqnum++;   /* uint8_t naturally wraps 255 → 0 */
}

/* ============================================================================
 *  ISR-safe busy-wait via DWT cycle counter
 * --------------------------------------------------------------------------
 *  HAL_Delay() polls HAL_GetTick(), which is incremented by the SysTick ISR.
 *  SysTick has priority 15 (lowest) on this project, while TIM1 (the TDMA
 *  slot timer) has priority 1 — so SysTick cannot preempt TIM1.  Calling
 *  HAL_Delay() from inside the TIM1 ISR therefore deadlocks the CPU.
 *
 *  DWT->CYCCNT is a free-running 32-bit core cycle counter that advances
 *  independently of any interrupt.  Polling it gives us a busy-wait that
 *  is safe to call from any context.
 * ========================================================================= */

void node_dwt_init(void)
{
    /* Enable DWT trace and the cycle counter.  Idempotent — bits are
     * sticky, calling twice is harmless. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT       = 0u;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
}

void node_busywait_us(uint32_t us)
{
    /* SystemCoreClock is in Hz; for 72 MHz this gives 72 cycles/us. */
    uint32_t cycles_per_us = SystemCoreClock / 1000000u;
    uint32_t target        = us * cycles_per_us;
    uint32_t start         = DWT->CYCCNT;

    /* Unsigned subtraction handles 32-bit wrap-around correctly. */
    while ((DWT->CYCCNT - start) < target)
    {
        /* spin */
    }
}

/* ============================================================================
 *  Hard-fault survive-reset capture  (see node_common.h)
 *
 *  BKP register map (each holds a 16-bit half; the backup domain is unlocked
 *  once in node_faultlog_init and left writable so the handler needs no clock
 *  work in fault context):
 *    DR1 magic  DR2/DR3 PC lo/hi  DR4/DR5 CFSR lo/hi  DR6/DR7 LR lo/hi  DR8 count
 * ========================================================================= */

volatile uint32_t g_fault_pc    = 0u;
volatile uint32_t g_fault_cfsr  = 0u;
volatile uint16_t g_fault_count = 0u;

void node_faultlog_capture(uint32_t *stack)
{
    /* Cortex-M3 stacks {R0-R3,R12,LR,PC,xPSR}; PC is word 6, LR word 5. */
    uint32_t pc   = stack[6];
    uint32_t lr   = stack[5];
    uint32_t cfsr = SCB->CFSR;
    uint16_t count;

    /* Accumulate across resets so a climbing count exposes a reset loop; a
     * missing magic means this is the first fault since a cold power-on. */
    count = ((BKP->DR1 & 0xFFFFu) == FAULTLOG_MAGIC)
          ? (uint16_t)(BKP->DR8 & 0xFFFFu)
          : 0u;
    count++;

    BKP->DR1 = FAULTLOG_MAGIC;
    BKP->DR2 = pc & 0xFFFFu;
    BKP->DR3 = (pc >> 16) & 0xFFFFu;
    BKP->DR4 = cfsr & 0xFFFFu;
    BKP->DR5 = (cfsr >> 16) & 0xFFFFu;
    BKP->DR6 = lr & 0xFFFFu;
    BKP->DR7 = (lr >> 16) & 0xFFFFu;
    BKP->DR8 = count;

    NVIC_SystemReset();   /* does not return */
}

void node_faultlog_init(void)
{
    uint8_t soft_reset;

    /* Only NVIC_SystemReset (the fault handler's exit) sets SFTRSTF, so it
     * distinguishes a fault-induced reboot from a power-on, NRST press, or
     * a fresh re-flash — which would otherwise surface a stale BKP fault from
     * a previous session.  Clear the reset flags after reading. */
    soft_reset = (RCC->CSR & RCC_CSR_SFTRSTF) ? 1u : 0u;
    RCC->CSR |= RCC_CSR_RMVF;

    /* Unlock the backup domain: the fault handler writes BKP with no time to
     * fiddle clocks, so enabling access here (and leaving it on) is what makes
     * the capture possible at all. */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_BKP_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();

    if (!soft_reset || (BKP->DR1 & 0xFFFFu) != FAULTLOG_MAGIC)
        return;   /* clean boot (or manual/power reset) — nothing to surface */

    g_fault_pc    = ((uint32_t)(BKP->DR3 & 0xFFFFu) << 16) | (BKP->DR2 & 0xFFFFu);
    g_fault_cfsr  = ((uint32_t)(BKP->DR5 & 0xFFFFu) << 16) | (BKP->DR4 & 0xFFFFu);
    g_fault_count = (uint16_t)(BKP->DR8 & 0xFFFFu);

    /* Local echo for anyone on this node's own UART; the host sees it via the
     * Fp/Fn fields send_d_table adds to this node's 'D'. */
    printf("[FAULT] recovered: pc=0x%08lX cfsr=0x%08lX count=%u\r\n",
           (unsigned long)g_fault_pc, (unsigned long)g_fault_cfsr,
           (unsigned)g_fault_count);
}
