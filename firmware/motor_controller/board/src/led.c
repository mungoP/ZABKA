#include "board/led.h"

#include <stdint.h>

#include "main.h"

/* PD2 is configured as a push-pull output by MX_GPIO_Init(). */
#define STATUS_LED_PORT GPIOD
#define STATUS_LED_PIN  GPIO_PIN_2

/* Boot signature: BOOT_FLASHES x BOOT_ON_MS on, BOOT_PERIOD_MS apart, then dark
 * until BOOT_TOTAL_MS, so it reads as its own pattern before the image's. */
#define BOOT_FLASHES   3U
#define BOOT_ON_MS     100U
#define BOOT_PERIOD_MS 250U
#define BOOT_TOTAL_MS  1250U

/* Both written in main context (start) and SysTick (tick). */
static volatile bool s_boot_playing;
static volatile uint32_t s_boot_ms;

static void led_write(bool on)
{
    HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void board_led_set(bool on)
{
    if (!s_boot_playing)
    {
        led_write(on);
    }
}

void board_led_toggle(void)
{
    if (!s_boot_playing)
    {
        HAL_GPIO_TogglePin(STATUS_LED_PORT, STATUS_LED_PIN);
    }
}

void board_led_boot_signature_start(void)
{
    s_boot_ms = 0U;
    s_boot_playing = true; /* volatile store after the volatile s_boot_ms one */
    led_write(true);
}

void board_led_boot_signature_tick(void)
{
    if (!s_boot_playing)
    {
        return;
    }
    const uint32_t t = ++s_boot_ms;
    if (t >= BOOT_TOTAL_MS)
    {
        led_write(false);
        s_boot_playing = false; /* the application owns the LED from here */
        return;
    }
    led_write(t < BOOT_FLASHES * BOOT_PERIOD_MS && (t % BOOT_PERIOD_MS) < BOOT_ON_MS);
}

/* Busy-wait on the SysTick counter: COUNTFLAG sets at every wrap (1 ms, set up
 * by HAL_Init()/HAL_RCC_ClockConfig() for whichever clock is running) and
 * clears when CTRL is read, and the counter keeps running with interrupts
 * masked (Cortex-M4 SysTick CTRL register). So the rate is the same on HSI
 * 16 MHz or PLL 170 MHz. */
static void panic_wait_ms(uint32_t ms)
{
    while (ms > 0U)
    {
        if ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) != 0U)
        {
            ms--;
        }
    }
}

void board_led_panic(void)
{
    /* Error_Handler() can run before MX_GPIO_Init() (SystemClock_Config()
     * fails if the 25 MHz HSE does not start), so set PD2 up here. GPIOD clock
     * on: RCC_AHB2ENR.GPIODEN, bit 3 (RM0440 Section 7.4.15); the HAL macro
     * reads it back for the 2-cycle delay before the port may be accessed
     * (Section 7.2.17). MODE2[1:0] = 01 general-purpose output; OTYPER resets
     * to push-pull (Sections 9.4.1-9.4.2). */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIOD->MODER = (GPIOD->MODER & ~GPIO_MODER_MODE2) | GPIO_MODER_MODE2_0;
    for (;;)
    {
        GPIOD->BSRR = GPIO_BSRR_BS2; /* Section 9.4.7: BS2 sets, BR2 resets */
        panic_wait_ms(25U);
        GPIOD->BSRR = GPIO_BSRR_BR2;
        panic_wait_ms(25U);
    }
}
