/**
 * @file    mavlink_bridge.c
 * @brief   Minimal MAVLink 1 transmitter for ARMCC / STM32F103.
 *
 * @details Implements HEARTBEAT (ID 0) and DISTANCE_SENSOR (ID 132)
 *          without using the official c_library_v2, which is not
 *          compatible with ARMCC v5.
 *
 *          MAVLink 1 frame layout:
 *          [0xFE][LEN][SEQ][SYSID][COMPID][MSGID][PAYLOAD x LEN][CRC_LO][CRC_HI]
 *
 *          CRC = CRC-16/MCRF4XX over bytes 1..(5+LEN), then one extra
 *          byte (CRC_EXTRA, unique per message ID) appended to the CRC.
 */

#include "mavlink_bridge.h"
#include <string.h>

/* ═══════════════════════════════════════════════════════════════════════
 *  Internal constants
 * ═══════════════════════════════════════════════════════════════════════ */

#define MAVLINK_STX                  0xFE
#define MAVLINK_HDR_LEN              6      /* STX+LEN+SEQ+SYSID+COMPID+MSGID */
#define MAVLINK_CRC_LEN              2

/* Message IDs */
#define MSGID_HEARTBEAT              0
#define MSGID_DISTANCE_SENSOR        132

/* CRC_EXTRA — one magic byte per message, defined in MAVLink XML */
#define CRC_EXTRA_HEARTBEAT          50
#define CRC_EXTRA_DISTANCE_SENSOR    85

/* Payload lengths (MAVLink 1 wire format, fields sorted largest-first) */
#define PAYLOAD_LEN_HEARTBEAT        9
#define PAYLOAD_LEN_DISTANCE_SENSOR  14

/* ═══════════════════════════════════════════════════════════════════════
 *  State
 * ═══════════════════════════════════════════════════════════════════════ */

static uint8_t seq = 0;

/* ═══════════════════════════════════════════════════════════════════════
 *  CRC-16 / MCRF4XX
 * ═══════════════════════════════════════════════════════════════════════ */

static uint16_t crc_accumulate(uint8_t data, uint16_t crc)
{
    uint8_t tmp = data ^ (uint8_t)(crc & 0xFF);
    tmp ^= (uint8_t)(tmp << 4);
    crc  = (crc >> 8)
         ^ ((uint16_t)tmp << 8)
         ^ ((uint16_t)tmp << 3)
         ^ ((uint16_t)tmp >> 4);
    return crc;
}

static uint16_t crc_calculate(const uint8_t *buf, uint8_t len)
{
    uint16_t crc = 0xFFFF;
    while (len--)
        crc = crc_accumulate(*buf++, crc);
    return crc;
}

/* ═══════════════════════════════════════════════════════════════════════
 *  Frame builder
 * ═══════════════════════════════════════════════════════════════════════ */

static void send_frame(uint8_t        msgid,
                       const uint8_t *payload,
                       uint8_t        payload_len,
                       uint8_t        crc_extra)
{
    /* Max frame: 6 header + 255 payload + 2 CRC = 263 bytes */
    uint8_t  frame[263];
    uint16_t crc;
    uint8_t  total;

    /* Header */
    frame[0] = MAVLINK_STX;
    frame[1] = payload_len;
    frame[2] = seq++;
    frame[3] = MAVLINK_SYS_ID;
    frame[4] = MAVLINK_COMP_ID;
    frame[5] = msgid;

    /* Payload */
    memcpy(&frame[6], payload, payload_len);

    /* CRC over bytes [1 .. 5+payload_len], then append CRC_EXTRA */
    crc = crc_calculate(&frame[1], (uint8_t)(5u + payload_len));
    crc = crc_accumulate(crc_extra, crc);

    frame[6 + payload_len]     = (uint8_t)(crc & 0xFF);
    frame[6 + payload_len + 1] = (uint8_t)(crc >> 8);

    total = (uint8_t)(MAVLINK_HDR_LEN + payload_len + MAVLINK_CRC_LEN);
    HAL_UART_Transmit(&MAVLINK_UART, frame, total, 10);
}

/* ═══════════════════════════════════════════════════════════════════════
 *  Public API
 * ═══════════════════════════════════════════════════════════════════════ */

void mavlink_bridge_init(void)
{
    seq = 0;
}

/* -----------------------------------------------------------------------
 *  HEARTBEAT  (ID 0, CRC_EXTRA 50)
 *
 *  Wire layout (9 bytes):
 *    [0..3] custom_mode      uint32  = 0
 *    [4]    type             uint8   = 18  (MAV_TYPE_ONBOARD_CONTROLLER)
 *    [5]    autopilot        uint8   = 8   (MAV_AUTOPILOT_INVALID)
 *    [6]    base_mode        uint8   = 0
 *    [7]    system_status    uint8   = 4   (MAV_STATE_ACTIVE)
 *    [8]    mavlink_version  uint8   = 3   (always 3 for MAVLink 1)
 * --------------------------------------------------------------------- */
void mavlink_bridge_send_heartbeat(void)
{
    uint8_t payload[PAYLOAD_LEN_HEARTBEAT] = {0};

    /* custom_mode = 0 (bytes 0-3 already zeroed) */

    payload[4] = 18;  /* MAV_TYPE_ONBOARD_CONTROLLER */
    payload[5] = 8;   /* MAV_AUTOPILOT_INVALID       */
    payload[6] = 0;   /* base_mode                   */
    payload[7] = 4;   /* MAV_STATE_ACTIVE             */
    payload[8] = 3;   /* mavlink_version              */

    send_frame(MSGID_HEARTBEAT,
               payload,
               PAYLOAD_LEN_HEARTBEAT,
               CRC_EXTRA_HEARTBEAT);
}

/* -----------------------------------------------------------------------
 *  DISTANCE_SENSOR  (ID 132, CRC_EXTRA 85)
 *
 *  Wire layout (14 bytes):
 *    [0..3]  time_boot_ms      uint32  ms since boot
 *    [4..5]  min_distance      uint16  20 cm
 *    [6..7]  max_distance      uint16  5000 cm (50 m)
 *    [8..9]  current_distance  uint16  measured distance
 *    [10]    type              uint8   3 = MAV_DISTANCE_SENSOR_RADAR
 *    [11]    id                uint8   sensor_id
 *    [12]    orientation       uint8   MAV_SENSOR_ORIENTATION
 *    [13]    covariance        uint8   0 = unknown
 * --------------------------------------------------------------------- */
void mavlink_bridge_send_distance(uint8_t  sensor_id,
                                  uint16_t distance_cm,
                                  uint8_t  orientation)
{
    uint8_t  payload[PAYLOAD_LEN_DISTANCE_SENSOR] = {0};
    uint32_t t = HAL_GetTick();

    /* time_boot_ms */
    payload[0] = (uint8_t)(t);
    payload[1] = (uint8_t)(t >> 8);
    payload[2] = (uint8_t)(t >> 16);
    payload[3] = (uint8_t)(t >> 24);

    /* min_distance = 20 cm */
    payload[4] = 20;
    payload[5] = 0;

    /* max_distance = 5000 cm */
    payload[6] = (uint8_t)(5000u & 0xFF);
    payload[7] = (uint8_t)(5000u >> 8);

    /* current_distance */
    payload[8] = (uint8_t)(distance_cm & 0xFF);
    payload[9] = (uint8_t)(distance_cm >> 8);

    /* type = MAV_DISTANCE_SENSOR_RADAR (closest to UWB ToF) */
    payload[10] = 3;

    /* id */
    payload[11] = sensor_id;

    /* orientation */
    payload[12] = orientation;

    /* covariance = 0 (unknown) */
    payload[13] = 0;

    send_frame(MSGID_DISTANCE_SENSOR,
               payload,
               PAYLOAD_LEN_DISTANCE_SENSOR,
               CRC_EXTRA_DISTANCE_SENSOR);
}
