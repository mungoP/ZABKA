/**
 * @file app.h
 * @brief Application entry points. main.c and the CubeMX interrupt file call
 *        only these (from USER CODE blocks).
 *
 * Contexts and NVIC priorities (NVIC_PRIORITYGROUP_4, lower = more urgent):
 *   0  TIM1_BRK_TIM15   gate-driver nFAULT / system break  -> FAULT
 *   1  ADC1_2           20 kHz control ISR (end of injected sequence)
 *   2  FDCAN1_IT0       CAN commands, replies
 *   15 SysTick          1 kHz safety tick, watchdog, LED
 *   -  main loop        gate-driver I2C, flash writes, reboot
 */
#ifndef APP_APP_H
#define APP_APP_H

#include <stdint.h>

/** Called once after all MX_*_Init() peripheral setup. */
void app_init(void);

/** Called repeatedly from the main superloop. Must not block for long. */
void app_loop(void);

/** SysTick_Handler, after HAL_IncTick(). */
void app_tick_1khz(void);

/** Kill all six gates, latch the first fault, keep it across resets.
 *  Safe from any context. */
void app_fault_trip(uint32_t code);

/** HardFault (and escalated MemManage/BusFault/UsageFault): never returns. */
void app_hardfault(void) __attribute__((noreturn));

/** NMI: flash ECC on the config pages returns; anything else resets into FAULT. */
void app_nmi(void);

#endif /* APP_APP_H */
