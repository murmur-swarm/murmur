/*! ----------------------------------------------------------------------------
 * @file	deca_mutex.c
 * @brief	IRQ interface / mutex implementation
 *
 * @attention
 *
 * Copyright 2013 (c) DecaWave Ltd, Dublin, Ireland.
 *
 * All rights reserved.
 *
 */

#include "deca_device_api.h"
#include "main.h"
// ---------------------------------------------------------------------------
//
// NB: The purpose of this file is to provide for microprocessor interrupt enable/disable, this is used for
//     controlling mutual exclusion from critical sections in the code where interrupts and background
//     processing may interact.  The code using this is kept to a minimum and the disabling time is also
//     kept to a minimum, so blanket interrupt disable may be the easiest way to provide this.  But at a
//     minimum those interrupts coming from the decawave device should be disabled/re-enabled by this activity.
//
//     In porting this to a particular microprocessor, the implementer may choose to use #defines in the
//     deca_irq.h include file to map these calls transparently to the target system.  Alternatively the
//     appropriate code may be embedded in the functions provided below.
//
//     This mutex dependent on HW port.
//	   If HW port uses EXT_IRQ line to receive ready/busy status from DW1000 then mutex should use this signal
//     If HW port not use EXT_IRQ line (i.e. SW polling) then no necessary for decamutex(on/off)
//
//	   For critical section use this mutex instead
//	   __save_intstate()
//     __restore_intstate()
// ---------------------------------------------------------------------------


/*! ------------------------------------------------------------------------------------------------------------------
 * Function: decamutexon()
 *
 * Description: Disable the DW1000 external interrupt at the start of a foreground driver critical section.
 * Calls made while the DW1000 IRQ is already active need no exclusion and return without touching the NVIC.
 * Otherwise, the function returns the previous IRQ enable state so decamutexoff() can restore it exactly.
 *
 * Note: The body of this function is defined in deca_mutex.c and is platform specific
 *
 * input parameters:
 *
 * output parameters
 *
 * returns the state of the DW1000 interrupt
 */
decaIrqStatus_t decamutexon(void)
{
    decaIrqStatus_t s;

    /* The active EXTI handler cannot preempt itself. Avoid repeated NVIC
     * disable/enable barriers on every SPI access in the timing-sensitive
     * DW1000 RX path. */
    if (NVIC_GetActive(UWB_Interrupt_EXTI_IRQn) != 0u)
    {
        return 0;
    }

    s = (decaIrqStatus_t)NVIC_GetEnableIRQ(UWB_Interrupt_EXTI_IRQn);

    /* Correctness assumes EXTI0 is the only interrupt-context DW1000
     * accessor. Any new ISR that calls dwt_* must be included in this
     * exclusion scheme or use a broader critical section. */
    if (s != 0)
    {
        /* Prevent the DW1000 ISR from preempting foreground SPI/register
         * critical sections. An outer section may already have masked it. */
        NVIC_DisableIRQ(UWB_Interrupt_EXTI_IRQn);
    }

    return s; /* Restore this exact enable state in decamutexoff(). */
}

/*! ------------------------------------------------------------------------------------------------------------------
 * Function: decamutexoff()
 *
 * Description: Restore the DW1000 external interrupt state saved by decamutexon().
 * This is called at the end of a driver critical section.
 *
 * Note: The body of this function is defined in deca_mutex.c and is platform specific
 *
 * input parameters:
 * @param s - the state of the DW1000 interrupt as returned by decamutexon
 *
 * output parameters
 *
 * returns the state of the DW1000 interrupt
 */
void decamutexoff(decaIrqStatus_t s)
{
    if (s != 0)
    {
        NVIC_EnableIRQ(UWB_Interrupt_EXTI_IRQn);
    }
}
