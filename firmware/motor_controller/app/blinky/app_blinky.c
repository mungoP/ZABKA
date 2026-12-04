/**
 * @file app_blinky.c
 * @brief Bring-up image: hold all six gate inputs low and blink the status LED
 *        at 1 Hz (500 ms on, 500 ms off). Nothing else runs: no gate-driver
 *        I2C, no ADC or control ISR, no CAN, no watchdog.
 *
 *   pio run -e blinky -t upload
 *
 * env:blinky builds this file instead of app/src/ (platformio.ini), so it
 * provides the same entry points (app/app.h) and shares main.c, the CubeMX
 * init and the board/ drivers with the real firmware. The CubeMX init enables
 * no interrupts; only the board/ functions that app.c calls do, and none of
 * them run here.
 */
#include "app/app.h"

#include <stdbool.h>

#include "board/led.h"
#include "board/pwm.h"
#include "main.h"

/* SysTick runs from HAL_Init(), before app_init(): the tick waits for this. */
static volatile bool s_ready;

void app_init(void)
{
    /* MOE = 0 with CCxE = CCxNE = 1 and OSSI = 1: TIM1 drives all six gate
     * inputs to their inactive (low) level, as in the real firmware's IDLE.
     * The gate driver itself is never configured over I2C. */
    board_pwm_init();
    s_ready = true;
}

void app_loop(void)
{
}

void app_tick_1khz(void)
{
    static uint32_t ms;
    if (!s_ready)
    {
        return;
    }
    ms = (ms + 1U) % 1000U;
    board_led_set(ms < 500U); /* ignored during the boot signature */
}

void app_fault_trip(uint32_t code)
{
    (void)code;
    board_pwm_kill();
}

void app_hardfault(void)
{
    board_pwm_kill();
    NVIC_SystemReset(); /* a crash loop shows as the boot signature repeating */
    for (;;)
    {
    }
}

void app_nmi(void)
{
    board_pwm_kill();
    NVIC_SystemReset();
}
