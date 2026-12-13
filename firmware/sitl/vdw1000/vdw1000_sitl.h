/**
 * @file  vdw1000_sitl.h
 * @brief Virtual DW1000 for the Crazyflie SITL (CrazySim lockstep).
 *
 * vdw1000.c implements the subset of the Decawave DW1000 driver API
 * (deca_device_api.h, driver 0x030001 as used by the Murmur firmware) that
 * the ranging code calls, on top of a radio medium that runs in the
 * simulator.  Code written against deca_device_api.h runs unchanged.
 *
 * What is modelled: registers SYS_STATUS (write-1-to-clear), SYS_MASK,
 * RX_FINFO, SYS_TIME; RX/TX buffers and timestamps; delayed TX with the
 * driver's late refusal (DWT_ERROR + TRXOFF) and delayed RX with its
 * immediate fallback; RX frame-wait timeout; frame filtering (in the
 * medium); RX diagnostics consistent with the medium's received level; the
 * IRQ line (rising edge of SYS_STATUS & SYS_MASK).
 *
 * Firmware code runs in zero simulated time: during one tick or event the
 * system time is constant.  Busy-waits on SYS_STATUS therefore never end and
 * must be replaced by waiting for the interrupt (see the Murmur port notes).
 */
#ifndef VDW1000_SITL_H
#define VDW1000_SITL_H

#include <stdint.h>

/* Register the virtual DW1000 as the SITL device (call from sitlExtInit). */
void vdwSitlInit(void);

/* Interrupt handler for the DW1000 IRQ line, called in interrupt context on
 * each rising edge (use FromISR APIs only, e.g. give a semaphore). */
void vdwSitlSetIrqHandler(void (*handler)(void));

/* Current DW1000 system time (40 bits) of this node. */
uint64_t vdwSitlNow(void);

/* Radio-time alarm: call @p handler (interrupt context) once when this node's
 * DW1000 clock reaches @p dwTime (40 bits).  Replaces a pending alarm.
 * Stands in for an MCU timer kept in step with the radio clock. */
void vdwSitlSetAlarmHandler(void (*handler)(void));
void vdwSitlAlarmAt(uint64_t dwTime);
void vdwSitlAlarmCancel(void);

/* Counters for tests and logs. */
typedef struct {
  uint32_t txStarted;
  uint32_t txLate;          /* delayed TX refused (DWT_ERROR) */
  uint32_t rxEnabled;
  uint32_t rxLate;          /* delayed RX started immediately (DWT_ERROR) */
  uint32_t rxGood;
  uint32_t rxErrors;
  uint32_t rxTimeouts;
  uint32_t txDone;
  uint32_t irqs;
  uint32_t unsupported;     /* calls or registers not modelled */
} vdwSitlStats_t;

const vdwSitlStats_t *vdwSitlStats(void);

#endif /* VDW1000_SITL_H */
