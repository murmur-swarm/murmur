/**
 * @file  vdw_wire.h
 * @brief Wire format between the virtual DW1000 (firmware, SITL) and the
 *        radio medium (simulator plugin sim/crazysim/uwb_medium.py).
 *
 * Carried as "device data" on the CrazySim lockstep link
 * (crazyflie-firmware/sitl_make/LOCKSTEP.md).  All values little endian.
 * DW1000 times are 40-bit device time units (1/(499.2 MHz * 128) = 15.65 ps)
 * in the node's own clock, stored in 64-bit fields.
 *
 * STEP device data (medium -> firmware, every tick):
 *   u64 now                        DW1000 system time at this tick
 *
 * EVT device data (medium -> firmware, at the event's exact time):
 *   u64 now, u8 kind, then by kind:
 *   VDW_EVT_RX_OK   u64 rx_stamp, u16 len (incl. 2 FCS bytes), len bytes,
 *                   f32 rsl_dbm, f32 fp_dbm, u16 rx_preamble_count
 *   VDW_EVT_RX_ERR  u32 SYS_STATUS bits to set (e.g. RXFCE, AFFREJ)
 *   VDW_EVT_RX_TO   -                (sets RXRFTO)
 *   VDW_EVT_TX_DONE u64 tx_stamp     (sets TXFRB|TXPRS|TXPHS|TXFRS)
 *   VDW_EVT_ALARM   -                (radio-time alarm, see VDW_CMD_ALARM)
 *
 * Device output (firmware -> medium, in DONE / EVT_DONE): commands in the
 * order the firmware issued them, each as u8 type, u16 len, len bytes:
 *   VDW_CMD_CONFIG  u8 chan, u8 prf, u16 preamble_symbols, u8 rate, u8 nsSFD,
 *                   u16 tx_ant_dly, u16 rx_ant_dly, u16 pan_id, u16 addr16,
 *                   u16 frame_filter (0 = off, else DWT_FF_* bits)
 *   VDW_CMD_TX      u8 flags (bit0 delayed), u32 dx_hi32,
 *                   u16 frame_len (incl. FCS), frame_len - 2 data bytes
 *   VDW_CMD_RXEN    u8 flags (bit0 delayed), u32 dx_hi32, u16 timeout_uus
 *   VDW_CMD_TRXOFF  -
 *   VDW_CMD_ALARM   u8 flags (bit0 cancel), u64 dw_time: one-shot alarm when
 *                   the node's DW1000 clock reaches dw_time (40 bits; a time
 *                   in the past fires at once).  Stands in for an MCU timer
 *                   synchronised to the radio clock.  A new alarm replaces the
 *                   pending one.
 * A command takes effect at the time of the tick or event that was being
 * processed when the firmware issued it.
 */
#ifndef VDW_WIRE_H
#define VDW_WIRE_H

#define VDW_EVT_RX_OK    1
#define VDW_EVT_RX_ERR   2
#define VDW_EVT_RX_TO    3
#define VDW_EVT_TX_DONE  4
#define VDW_EVT_ALARM    5

#define VDW_CMD_CONFIG   1
#define VDW_CMD_TX       2
#define VDW_CMD_RXEN     3
#define VDW_CMD_TRXOFF   4
#define VDW_CMD_ALARM    5

#define VDW_FLAG_DELAYED 0x01
#define VDW_FLAG_CANCEL  0x01

#endif /* VDW_WIRE_H */
