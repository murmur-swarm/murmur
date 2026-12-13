/**
 * @file  mu_platform.h
 * @brief What the Murmur UWB core needs from the platform, besides the
 *        DW1000 driver API.  Implemented once per platform:
 *          - SITL: firmware/sitl/murmur_node (virtual DW1000, CrazySim)
 *          - Crazyflie + Loco deck: to do (Phase F)
 */
#ifndef MU_PLATFORM_H
#define MU_PLATFORM_H

#include <stddef.h>
#include <stdint.h>

/**
 * One-shot alarm at a DW1000 system time (40 bits, this node's clock).  When
 * the radio clock reaches @p dw_time the platform calls mu_on_alarm() from
 * the protocol task.  A new alarm replaces the pending one; a time in the
 * past fires at once.  The core only uses it to wake up tx_prep_lead_us
 * before a delayed transmission, so an accuracy of some 10 us suffices.
 */
void mu_plat_alarm_at(uint64_t dw_time);

/** Cancel a pending alarm. */
void mu_plat_alarm_cancel(void);

/** snprintf used by the core and the app to build log lines. The Crazyflie
 *  build maps it to a small reentrant formatter (newlib's pulls in stdio
 *  syscalls the firmware does not provide). */
#ifndef MU_SNPRINTF
#define MU_SNPRINTF snprintf
#endif
int mu_snprintf(char *buf, size_t cap, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

/** printf-style, one line per call (no trailing newline needed). */
void mu_plat_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif /* MU_PLATFORM_H */
