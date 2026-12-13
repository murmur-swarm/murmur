/*! ----------------------------------------------------------------------------
 * @file	port.h
 * @brief	HW specific definitions and functions for portability
 *
 * @attention
 *
 * Copyright 2013 (c) DecaWave Ltd, Dublin, Ireland.
 *
 * All rights reserved.
 *
 * @author DecaWave
 */


#ifndef PORT_H_
#define PORT_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include "usart.h"	
#include "tim.h"
/* Define our wanted value of CLOCKS_PER_SEC so that we have a millisecond
 * tick timer. */
#undef CLOCKS_PER_SEC
#define CLOCKS_PER_SEC 1000

//void printf2(const char *format, ...);

extern int writetospi_serial(uint16_t headerLength,
                             const uint8_t *headerBuffer,
                             uint32_t bodylength,
                             const uint8_t *bodyBuffer);

extern int readfromspi_serial(uint16_t	headerLength,
                              const uint8_t *headerBuffer,
                              uint32_t readlength,
                              uint8_t *readBuffer );

#define writetospi  writetospi_serial
#define readfromspi readfromspi_serial
#define  UWB_TIM_Init MX_TIM1_Init 
#define UWB_TIMTER  TIM1
#define UWB_htim htim1
#define UWB_USART huart1

// Antenna delay values calibrated for the Murmur's dw1000 within 8.14 m. was callibrated at 04/06/2026 by Yishay Bar-Gad
#ifndef RX_ANT_DLY
#define RX_ANT_DLY 33024
#endif

// TX antenna delay: it can simply be set to 0;
// using only the RX antenna delay is sufficient.
#ifndef TX_ANT_DLY
#define TX_ANT_DLY 0
#endif
#ifdef __cplusplus
}
#endif

#endif /* PORT_H_ */
