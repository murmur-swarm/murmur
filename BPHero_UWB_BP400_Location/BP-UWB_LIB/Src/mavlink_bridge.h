#ifndef MAVLINK_BRIDGE_H
#define MAVLINK_BRIDGE_H

#include <stdint.h>
#include "usart.h"

/* ── Identity ─────────────────────────────────────────────────────────────
 *  sysid  = same as flight controller (1)
 *  compid = 250 → MAV_COMP_ID_PERIPHERAL
 * ──────────────────────────────────────────────────────────────────────── */
#define MAVLINK_SYS_ID    1
#define MAVLINK_COMP_ID   250

/* ── UART handle — change to huart1 if needed ────────────────────────── */
#define MAVLINK_UART      huart1

/* ── MAV_SENSOR_ORIENTATION shortcuts ───────────────────────────────────
 *  Pass one of these to mavlink_bridge_send_distance().
 *  0   = MAV_SENSOR_ROTATION_NONE  (forward / no fixed direction)
 *  255 = MAV_SENSOR_ROTATION_CUSTOM
 * ──────────────────────────────────────────────────────────────────────── */
#define MAV_ORIENT_NONE    0
#define MAV_ORIENT_CUSTOM  255

/* ── Public API ──────────────────────────────────────────────────────── */

/**
 * @brief Reset the MAVLink sequence counter. Call once at startup.
 */
void mavlink_bridge_init(void);

/**
 * @brief Transmit a HEARTBEAT frame. Must be called once per second.
 */
void mavlink_bridge_send_heartbeat(void);

/**
 * @brief Transmit a DISTANCE_SENSOR frame for one UWB peer.
 *
 * @param sensor_id    Peer index (0-based, unique per node).
 * @param distance_cm  Measured distance in centimetres.
 * @param orientation  MAV_SENSOR_ORIENTATION value (use MAV_ORIENT_NONE
 *                     when direction is not fixed).
 */
void mavlink_bridge_send_distance(uint8_t  sensor_id,
                                  uint16_t distance_cm,
                                  uint8_t  orientation);

#endif /* MAVLINK_BRIDGE_H */
