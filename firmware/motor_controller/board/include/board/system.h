/**
 * @file system.h
 * @brief Reset cause, the .noinit fault record, watchdog, cycle counter and the
 *        system-level break/clock protections.
 */
#ifndef BOARD_SYSTEM_H
#define BOARD_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Early init: DWT cycle counter, debugger freeze of the IWDG, TIM1 system
 * break sources (CPU lockup, SRAM parity, flash ECC), clock security system,
 * and the reset cause (then the RCC reset flags are cleared).
 */
void board_system_init(void);

/** ZC_RESET_* bits for this boot. */
uint8_t board_system_reset_cause(void);

/**
 * Fault code to boot into: the code saved in .noinit before a software reset
 * (HardFault, NMI, or any latched fault followed by a watchdog), else
 * WATCHDOG if the IWDG reset us, else 0.
 */
uint32_t board_system_boot_fault(void);

/** Save a fault code in .noinit (survives a reset, not a power cycle). */
void board_system_store_fault(uint32_t code);

/** Forget the saved fault (before a CLEAR reboot). */
void board_system_clear_fault(void);

/** Clear the saved fault and reset the MCU. */
void board_system_reboot(void) __attribute__((noreturn));

/* Independent watchdog, LSI 32 kHz (RM0440 Chapter 35). */
void board_iwdg_start(void);  /**< 5 ms timeout */
void board_iwdg_kick(void);
void board_iwdg_long(void);   /**< ~1 s, around flash erase/program */
void board_iwdg_normal(void); /**< back to 5 ms */

/** DWT cycle counter (170 MHz). */
static inline uint32_t board_cycles(void)
{
    return *(volatile uint32_t *)0xE0001004UL; /* DWT_CYCCNT */
}

/** Busy-wait n CPU cycles (short delays only). */
static inline void board_delay_cycles(uint32_t n)
{
    const uint32_t t0 = board_cycles();
    while (board_cycles() - t0 < n)
    {
    }
}

#endif /* BOARD_SYSTEM_H */
