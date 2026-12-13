/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);

/* USER CODE BEGIN Prototypes */
/**
 * @brief Start UART1 RX interrupt chain.  Must be called once during startup.
 */
void uart_rx_start(void);

/**
 * @brief Poll for a pending command line received over UART1.
 * @param  out  Destination buffer (must hold at least 16 bytes incl. NUL).
 * @return 1 if a complete line was copied out, 0 if none pending.
 * @note  Lines are terminated by '\n' or '\r'.  Overlong lines are truncated.
 */
uint8_t uart_rx_get_command(char *out);

/**
 * @brief TXE servicing for the printf ring buffer.
 * @note  Must be called from USART1_IRQHandler before HAL_UART_IRQHandler.
 */
void uart_tx_isr(void);

/**
 * @brief Read and reset the printf TX queue diagnostic counters.
 * @param hi       [out] peak occupancy since last call (bytes).
 * @param dropped  [out] characters lost to overflow since last call.
 */
void uart_tx_get_stats(uint16_t *hi, uint16_t *dropped);

/**
 * @brief Enqueue a raw byte span onto the shared UART TX ring buffer.
 * @param data  Source buffer.
 * @param len   Number of bytes to enqueue.
 * @return Number of bytes accepted by the queue.
 */
uint16_t uart_tx_enqueue(const uint8_t *data, uint16_t len);

/**
 * @brief Report whether the shared UART TX path is fully idle.
 * @return 1 when no queued bytes remain and no HW TX is in flight, else 0.
 */
uint8_t uart_tx_is_idle(void);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
