/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2022 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#include <stdio.h>
#include "bphero_uwb.h"
#include "stm32f1xx.h"   /* USART1, USART_SR_TXE, USART_CR1_TXEIE */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

/* ============================================================================
 *  UART TX — non-blocking ring buffer + raw TXE servicing
 * --------------------------------------------------------------------------
 *  The original fputc called HAL_UART_Transmit, which holds __HAL_LOCK for the
 *  full byte send.  When the DW1000 EXTI0 ISR (prio 0) preempted a main-thread
 *  printf, the ISR's own printf hit HAL_BUSY and the line was silently lost.
 *
 *  Producer (fputc): enqueues char.  If TX idle, writes the first byte
 *  directly to USART1->DR and enables TXEIE.  Drops newest char on overflow.
 *
 *  Consumer (uart_tx_isr, chained ahead of HAL_UART_IRQHandler in
 *  stm32f1xx_it.c): drains the queue byte-by-byte on each TXE event.  When
 *  empty, clears TXEIE so the IRQ stops firing.
 *
 *  Bypasses HAL on the TX path entirely (HAL_UART_Transmit_IT also takes
 *  __HAL_LOCK).  RX path stays on HAL_UART_IRQHandler — untouched.
 * ========================================================================= */

/* 2 KB — 20% of RAM.  Sized to swallow the DW1000 register dump at boot
 * (~2 KB in <30 ms, faster than the wire can drain) and the per-iter PING
 * burst on the leader during Phase 2.  At MAX_NODES=7, the collector's
 * DEBUG matrix + seven worst-case STATS lines enqueue at most ~1,092 B,
 * below the ring's 2,047-byte usable capacity.  Recalculate that bound if
 * MAX_NODES or either UART format changes.  uart_tx_get_stats() keeps the
 * actual high-water and overflow counts observable. */
#define UART_TX_BUF_SIZE  2048u                         /* power of 2 */
#define UART_TX_BUF_MASK  (UART_TX_BUF_SIZE - 1u)

static volatile uint8_t  s_tx_buf[UART_TX_BUF_SIZE];    /* BSS, 2,048 B  */
static volatile uint16_t s_tx_head;     /* producer index (fputc)      */
static volatile uint16_t s_tx_tail;     /* consumer index (TXE ISR)    */
static volatile uint8_t  s_tx_busy;     /* HW TX in flight             */
static volatile uint16_t s_tx_dropped;  /* overflow counter            */
static volatile uint16_t s_tx_hi_water; /* peak occupancy              */

static uint8_t uart_tx_push_byte(uint8_t ch);

static uint8_t uart_tx_push_byte(uint8_t ch)
{
    uint16_t next = (uint16_t)((s_tx_head + 1u) & UART_TX_BUF_MASK);

    if (next == s_tx_tail)
    {
        s_tx_dropped++;
        return 0;
    }

    s_tx_buf[s_tx_head] = ch;
    s_tx_head = next;

    {
        uint16_t occ = (uint16_t)((s_tx_head - s_tx_tail) & UART_TX_BUF_MASK);
        if (occ > s_tx_hi_water)
            s_tx_hi_water = occ;
    }

    if (!s_tx_busy)
    {
        s_tx_busy = 1;
        USART1->DR = s_tx_buf[s_tx_tail];
        s_tx_tail = (uint16_t)((s_tx_tail + 1u) & UART_TX_BUF_MASK);
        USART1->CR1 |= USART_CR1_TXEIE;
    }

    return 1;
}

PUTCHAR_PROTOTYPE
{
    /* Enable printf UART TX for diagnostics builds and always for the collector. */
#if DEBUG_MODE || (SHORT_ADDR == COLLECTOR_ADDR)
    /* Boot guard: fputc may be called before MX_USART1_UART_Init runs. */
    if (huart1.Instance == NULL)
        return ch;

    uint32_t pmask = __get_PRIMASK();
    __disable_irq();
    (void)uart_tx_push_byte((uint8_t)ch);

    if (!pmask)
        __enable_irq();
#endif
    return ch;
}

/* USER CODE END 0 */

UART_HandleTypeDef huart1;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN USART1_MspInit 1 */
    /* Enable USART1 NVIC IRQ — priority 6 (lower than DW1000=0, button=5) */
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE END USART1_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* ============================================================================
 *  UART TX — IRQ-side consumer for the ring buffer declared above.
 *  Chained ahead of HAL_UART_IRQHandler from USART1_IRQHandler so the RX path
 *  (HAL_UART_RxCpltCallback) is unaffected.
 * ========================================================================= */

/**
 * @brief Service TXE for USART1.  Drains one byte from the ring buffer per
 *        call, or disables TXEIE when the queue is empty.
 * @note  Called from USART1_IRQHandler (ISR context, prio 6).  Briefly masks
 *        IRQs because DW1000 EXTI0 (prio 0) can preempt and push between an
 *        empty-check and the busy-clear, otherwise stranding data with TXEIE
 *        off.
 */
void uart_tx_isr(void)
{
    uint32_t sr  = USART1->SR;
    uint32_t cr1 = USART1->CR1;

    if (!((sr & USART_SR_TXE) && (cr1 & USART_CR1_TXEIE)))
        return;

    uint32_t pmask = __get_PRIMASK();
    __disable_irq();

    if (s_tx_head == s_tx_tail)
    {
        USART1->CR1 &= ~USART_CR1_TXEIE;
        s_tx_busy = 0;
    }
    else
    {
        USART1->DR = s_tx_buf[s_tx_tail];
        s_tx_tail = (uint16_t)((s_tx_tail + 1u) & UART_TX_BUF_MASK);
    }

    if (!pmask)
        __enable_irq();
}

/**
 * @brief Read and reset the TX queue diagnostic counters.
 * @param hi       [out] peak ring-buffer occupancy since last call (bytes).
 * @param dropped  [out] characters dropped on overflow since last call.
 * @note  Both counters are cleared atomically after read.
 */
void uart_tx_get_stats(uint16_t *hi, uint16_t *dropped)
{
    uint32_t pmask = __get_PRIMASK();
    __disable_irq();
    if (hi)      *hi      = s_tx_hi_water;
    if (dropped) *dropped = s_tx_dropped;
    s_tx_hi_water = 0;
    s_tx_dropped  = 0;
    if (!pmask)
        __enable_irq();
}

uint16_t uart_tx_enqueue(const uint8_t *data, uint16_t len)
{
    uint16_t i;
    uint16_t accepted = 0;
    uint32_t pmask;

    if (data == NULL || len == 0u || huart1.Instance == NULL)
        return 0u;

    pmask = __get_PRIMASK();
    __disable_irq();

    for (i = 0; i < len; i++)
    {
        if (!uart_tx_push_byte(data[i]))
            break;
        accepted++;
    }

    if (!pmask)
        __enable_irq();

    return accepted;
}

uint8_t uart_tx_is_idle(void)
{
    uint8_t idle;
    uint32_t pmask = __get_PRIMASK();
    __disable_irq();
    idle = (s_tx_head == s_tx_tail && s_tx_busy == 0u) ? 1u : 0u;
    if (!pmask)
        __enable_irq();
    return idle;
}

/* ============================================================================
 *  UART RX — line-buffered command channel (PC ←→ collector)
 * --------------------------------------------------------------------------
 *  Receives one byte at a time via HAL_UART_Receive_IT.  Bytes accumulate in
 *  a small ring buffer; when a newline is seen, a complete line is parked
 *  in a separate "pending command" buffer for the main loop to consume via
 *  uart_rx_get_command().  Overlong lines are silently truncated.
 *
 *  Wiring:
 *    - HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1) starts the RX chain
 *    - HAL_UART_RxCpltCallback fires on each byte → buffer/finalize logic
 *    - USART1_IRQHandler (in stm32f1xx_it.c) routes IRQs to HAL_UART_IRQHandler
 * ========================================================================= */

#define UART_CMD_MAX_LEN  16

static volatile uint8_t  uart_rx_byte;             /* HAL single-byte slot   */
static          char     uart_line_buf[UART_CMD_MAX_LEN];
static volatile uint8_t  uart_line_len = 0;
static          char     uart_cmd_pending[UART_CMD_MAX_LEN];
static volatile uint8_t  uart_cmd_ready = 0;       /* 1 = full line waiting  */

/**
 * @brief Start the RX interrupt chain — call once during startup.
 */
void uart_rx_start(void)
{
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1);
}

/**
 * @brief Per-byte callback invoked from HAL upon RX completion.
 * @details Accumulates bytes into uart_line_buf until '\n' or '\r'.
 *          On terminator, snapshot to uart_cmd_pending and raise ready flag.
 *          Re-arms RX for the next byte.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char c = (char)uart_rx_byte;

        if (c == '\n' || c == '\r')
        {
            if (uart_line_len > 0 && !uart_cmd_ready)
            {
                /* Snapshot — main loop owns uart_cmd_pending until clear */
                uint8_t i;
                for (i = 0; i < uart_line_len && i < UART_CMD_MAX_LEN - 1; i++)
                    uart_cmd_pending[i] = uart_line_buf[i];
                uart_cmd_pending[i] = '\0';
                uart_cmd_ready = 1;
            }
            uart_line_len = 0;
        }
        else if (uart_line_len < UART_CMD_MAX_LEN - 1)
        {
            uart_line_buf[uart_line_len++] = c;
        }
        /* else: silently drop — overlong */

        /* Re-arm */
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1);
    }
}

/**
 * @brief Poll for a pending command line (main loop usage).
 * @param  out      Destination buffer (must be at least UART_CMD_MAX_LEN bytes).
 * @return 1 if a command was copied out (and the slot was cleared), 0 if none.
 */
uint8_t uart_rx_get_command(char *out)
{
    if (!uart_cmd_ready)
        return 0;

    uint8_t i;
    for (i = 0; i < UART_CMD_MAX_LEN; i++)
    {
        out[i] = uart_cmd_pending[i];
        if (uart_cmd_pending[i] == '\0')
            break;
    }
    out[UART_CMD_MAX_LEN - 1] = '\0';
    uart_cmd_ready = 0;
    return 1;
}

/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
