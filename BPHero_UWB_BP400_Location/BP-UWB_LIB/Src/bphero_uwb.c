/**
 * @file    bphero_uwb.c
 * @brief   BPHero UWB core implementation — message init, DW1000 setup, RSSI.
 * @details Implements the shared infrastructure used by both TX (Tag) and
 *          RX (Anchor) firmware paths:
 *          - UWB message frame initialisation (IEEE 802.15.4 fields).
 *          - DW1000 hardware reset, SPI bring-up, radio configuration,
 *            TX power, antenna delays, PAN/address, and interrupt setup.
 *          - RSSI / first-path power estimation helpers.
 *
 * @version 1.0
 */

/* ============================================================================
 *  Includes
 * ========================================================================= */
#include "bphero_uwb.h"
#include "node_common.h"        /* node_dwt_init for ISR-safe busy-waits */
#include "port.h"
#include "spi.h"
#include <math.h>
#include <stdio.h>

/* ============================================================================
 *  Shared Global Variables (declared extern in bphero_uwb.h)
 * ========================================================================= */

/** @brief PSDU length — set once during message initialisation. */
int psduLength = 0;

/** @brief Pre-built ranging message frame with 16-bit short addresses. */
srd_msg_dsss msg_f_send;

/** @brief DW1000 receive buffer (max IEEE 802.15.4 frame size). */
uint8 rx_buffer[FRAME_LEN_MAX];

/* ============================================================================
 *  Message Initialisation
 * ========================================================================= */

/**
 * @brief  Initialise the UWB message frame structure.
 * @details Populates the IEEE 802.15.4-style frame control, PAN ID,
 *          source address (this node's SHORT_ADDR), and a default
 *          destination address.  Also calculates the PSDU length used
 *          for frame control by the DW1000 driver.
 */
void BPhero_UWB_Message_Init(void)
{
    /* Frame Control byte 0: Data frame | PAN-ID compression | ACK request */
    msg_f_send.frameCtrl[0] = 0x1 | 0x40 | 0x20;

    /* Frame Control byte 1: 16-bit destination + 16-bit source addressing */
    msg_f_send.frameCtrl[1] = 0x8 | 0x80;

    /* PAN ID (little-endian) */
    msg_f_send.panID[0] = NET_PANID & 0xFF;
    msg_f_send.panID[1] = (NET_PANID >> 8) & 0xFF;

    /* Sequence number — incremented per-message by the caller */
    msg_f_send.seqNum = 0;

    /* Total PSDU length for DW1000 frame-control register */
    psduLength = (TAG_POLL_MSG_LEN + FRAME_CRTL_AND_ADDRESS_S + FRAME_CRC);

    /* Source address = this node's short address (little-endian) */
    msg_f_send.sourceAddr[0] = SHORT_ADDR & 0xFF;
    msg_f_send.sourceAddr[1] = (SHORT_ADDR >> 8) & 0xFF;

    /* Default destination (overwritten before each TX in ranging) */
    msg_f_send.destAddr[0] = 0x01;
    msg_f_send.destAddr[1] = 0x01;
}

/* ============================================================================
 *  DW1000 Radio Configuration
 * ========================================================================= */

/**
 * @brief Default DW1000 radio configuration structure.
 * @details Channel 2, 64 MHz PRF, 512-symbol preamble, 6.8 Mbps data-rate.
 *          These settings provide maximum range at the cost of throughput.
 */
dwt_config_t config =
{
    2,               /* Channel number                                       */
    DWT_PRF_64M,     /* Pulse repetition frequency                           */
    DWT_PLEN_512,   /* Preamble length (symbols)                             */
    DWT_PAC16,       /* Preamble acquisition chunk size (RX only)            */
    9,               /* TX preamble code                                     */
    9,               /* RX preamble code                                     */
    1,               /* Non-standard SFD (Boolean)                           */
    // DWT_BR_110K,     /* Data rate — 110 kbps (SFD_len = 32)                  */
    // DWT_BR_850K,     /* Data rate — 850 kbps (SFD_len = 16)                  */
    DWT_BR_6M8,     /* Data rate — 6.8 Mbps (SFD_len = 8)                    */
    DWT_PHRMODE_STD, /* PHY header mode                                      */
    (512 + 1 + 8 - 16) /* SFD timeout = preamble_len + 1 + SFD_len - PAC_size */
};

/* ============================================================================
 *  DW1000 Hardware Reset
 * ========================================================================= */

/**
 * @brief  Perform a hardware reset of the DW1000 via the STM32 GPIO pin.
 * @details Drives the RESET line HIGH → LOW → HIGH with 20 ms delays to
 *          ensure a clean power-on state before SPI communication begins.
 */
static void reset_DW1000(void)
{
    HAL_GPIO_WritePin(UWB_RESET_GPIO_Port, UWB_RESET_Pin, GPIO_PIN_SET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(UWB_RESET_GPIO_Port, UWB_RESET_Pin, GPIO_PIN_RESET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(UWB_RESET_GPIO_Port, UWB_RESET_Pin, GPIO_PIN_SET);
}

/* External helpers provided by the platform / driver layer */
extern void dwt_enable_pa(void);
extern void dwt_SetTxPower(dwt_config_t *config);

/* ============================================================================
 *  DW1000 Full Initialisation
 * ========================================================================= */

/**
 * @brief  Initialise the DW1000 UWB transceiver.
 * @details Execution sequence:
 *          1. Hardware-reset DW1000 via GPIO.
 *          2. Initialise SPI at low speed (required by DW1000 boot).
 *          3. Load DW1000 microcode (dwt_initialise).
 *          4. Switch SPI to high speed.
 *          5. Apply radio configuration (channel, PRF, preamble, data-rate).
 *          6. Enable LED indicators.
 *          7. Set TX power for the configured channel.
 *          8. Program PAN ID and short address.
 *          9. Set calibrated RX / TX antenna delays.
 *         10. Enable RX/TX interrupts and external PA.
 */
void BPhero_UWB_Init(void)
{
    /* Step 0: Enable the Cortex-M3 DWT cycle counter so node_busywait_us()
     * is available before any ISR-context delay (e.g. the inter-Beacon gap
     * in send_beacon, which runs inside the TIM1 ISR during phase 4). */
    node_dwt_init();

    /* Step 1: Hardware reset */
    reset_DW1000();

    /* Step 2: SPI at low speed for initial boot sequence */
    MX_SPI1_Init();
    printf("hello dwm1000!\r\n");

    /* Step 3: DW1000 API initialisation — load microcode */
    if (dwt_initialise(DWT_LOADUCODE) == DWT_ERROR)
    {
        printf("dwm1000 init fail!\r\n");
    }
    printf("init pass!\r\n");

    /* Step 4: Switch to fast SPI after boot */
    MX_SPI1_Init_Fast();

    /* Step 5: Apply radio configuration */
    dwt_configure(&config);

    /* Step 5a: Double RX buffer — DISABLED for now.
     * Requires Node_Rx_Callback() to toggle host buffer pointer after each
     * read (HSRBTOGGLE), which the current code does not do.
     * TODO: integrate properly before enabling.
     * dwt_setdblrxbuffmode(1); */

    /* Step 6: Enable RX/TX status LEDs on the DW1000 module */
    dwt_setleds(1);

    /* Step 7: Configure TX power for the selected channel / PRF */
    dwt_SetTxPower(&config);

    /* Step 8: Program PAN ID and 16-bit short address */
    dwt_setpanid(NET_PANID);
    dwt_setaddress16(SHORT_ADDR);

    /* Step 9: Calibrated antenna delays (defined in port / calibration header) */
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);

    /* Step 10: Enable relevant DW1000 interrupts and external PA */
    dwt_setinterrupt(DWT_INT_RFCG  | DWT_INT_ARFE | DWT_INT_RFSL |
                     DWT_INT_SFDT  | DWT_INT_RPHE | DWT_INT_RFCE |
                     DWT_INT_RFTO, 1);
    dwt_enable_pa();
}

/* ============================================================================
 *  RSSI / First-Path Power Estimation
 * ========================================================================= */

/**
 * @brief  Calculate first-path power from DW1000 diagnostic counters.
 * @param  base            Channel Impulse Response power (CIR) accumulation.
 * @param  N               Preamble accumulation count.
 * @param  pulseFrequency  PRF setting — DWT_PRF_16M or DWT_PRF_64M.
 * @return Estimated first-path power in dBm, with the correction factor
 *         from DW1000 User Manual Figure 22 applied when > −88 dBm.
 */
static float calculatePower(float base, float N, uint8_t pulseFrequency)
{
    float A, corrFac;

    if (DWT_PRF_16M == pulseFrequency)
    {
        A       = 115.72f;
        corrFac = 2.3334f;
    }
    else
    {
        A       = 121.74f;
        corrFac = 1.1667f;
    }

    float estFpPwr = 10.0f * log10(base / (N * N)) - A;

    if (estFpPwr <= -88.0f)
    {
        return estFpPwr;
    }

    /* Correction per DW1000 User Manual, Fig. 22 */
    estFpPwr += (estFpPwr + 88.0f) * corrFac;
    return estFpPwr;
}

/**
 * @brief  Read the received signal power from DW1000 diagnostics.
 * @return Estimated first-path power in dBm.
 * @note   Must be called while the most recent RX diagnostics are still
 *         valid (i.e. before the next reception overwrites them).
 */
float dwGetReceivePower(void)
{
    dwt_rxdiag_t diagnostics;
    dwt_readdiagnostics(&diagnostics);

    float C = (&diagnostics.stdNoise)[3];   /* CIR power level register */
    float N = diagnostics.rxPreamCount;      /* Preamble accumulation    */

    float twoPower17 = 131072.0f;
    return calculatePower(C * twoPower17, N, config.prf);
}
