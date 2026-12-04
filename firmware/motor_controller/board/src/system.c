#include "board/system.h"

#include "control/mc_faults.h"
#include "main.h"
#include "zabka/can_protocol.h"

/* ---- .noinit fault record ------------------------------------------------
 * Lives in RAM that the startup code does not zero (.noinit, see the linker
 * script), so a fault code survives NVIC_SystemReset and the watchdog.
 * Invalid after power-on/brown-out, when RAM content is undefined. */
#define NOINIT_MAGIC 0x5A42464BUL /* "ZBFK" */

typedef struct
{
    uint32_t magic;
    uint32_t code;
    uint32_t check; /* ~code */
} noinit_t;

static volatile noinit_t s_noinit __attribute__((section(".noinit")));
static uint8_t s_reset_cause;
static uint32_t s_boot_fault;

/* IWDG: LSI 32 kHz nominal. PR = /4 (000), RLR = 39 -> 4 * 40 / 32 kHz = 5 ms.
 * Long: PR = /64 (100), RLR = 499 -> 1 s. (RM0440 Sections 35.3, 35.4.2-35.4.3) */
#define IWDG_KEY_START  0xCCCCU
#define IWDG_KEY_RELOAD 0xAAAAU
#define IWDG_KEY_ACCESS 0x5555U

static void iwdg_set(uint32_t pr, uint32_t rlr)
{
    IWDG->KR = IWDG_KEY_RELOAD;
    IWDG->KR = IWDG_KEY_ACCESS;
    IWDG->PR = pr;
    IWDG->RLR = rlr;
    /* PVU/RVU clear when the values reach the LSI domain (Section 35.4.4). */
    for (uint32_t n = 0; n < 100000U && (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U; n++)
    {
    }
    IWDG->KR = IWDG_KEY_RELOAD;
}

void board_iwdg_start(void)
{
    IWDG->KR = IWDG_KEY_START;
    iwdg_set(0U, 39U);
}

void board_iwdg_kick(void)
{
    IWDG->KR = IWDG_KEY_RELOAD;
}

void board_iwdg_long(void)
{
    iwdg_set(4U, 499U);
}

void board_iwdg_normal(void)
{
    iwdg_set(0U, 39U);
}

void board_system_init(void)
{
    /* DWT cycle counter for ISR timing (ARMv7-M ARM C1.8). */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* Freeze the IWDG while the debugger halts the core (RM0440 Section 47.16.2). */
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;

    /* Route CPU lockup and SRAM parity errors to the TIM1 system break
     * (RM0440 Section 10.2.8, Table 271). Write-once until reset. CSS is always
     * connected. Flash double-ECC (ECCL) is deliberately NOT routed: a
     * half-written config page (power cut during a save) must not fault the
     * board when it is read. ECC errors still raise an NMI (Section 5.3.2), and
     * app_nmi() resets into FAULT for any address outside the config pages. */
    SYSCFG->CFGR2 |= SYSCFG_CFGR2_CLL | SYSCFG_CFGR2_SPL;

    /* Clock security system on the 25 MHz HSE: a failure switches SYSCLK to
     * HSI, raises an NMI and breaks TIM1 (RM0440 Section 7.2.9, Table 271). */
    HAL_RCC_EnableCSS();

    /* Reset cause (RCC_CSR, RM0440 Section 7.4.28), then clear the flags. */
    const uint32_t csr = RCC->CSR;
    uint8_t cause = 0U;
    cause |= (csr & RCC_CSR_BORRSTF) ? ZC_RESET_POWER : 0U;
    cause |= (csr & RCC_CSR_PINRSTF) ? ZC_RESET_PIN : 0U;
    cause |= (csr & RCC_CSR_SFTRSTF) ? ZC_RESET_SOFTWARE : 0U;
    cause |= (csr & RCC_CSR_IWDGRSTF) ? ZC_RESET_IWDG : 0U;
    cause |= (csr & RCC_CSR_WWDGRSTF) ? ZC_RESET_WWDG : 0U;
    cause |= (csr & RCC_CSR_LPWRRSTF) ? ZC_RESET_LOWPOWER : 0U;
    cause |= (csr & RCC_CSR_OBLRSTF) ? ZC_RESET_OPTION : 0U;
    RCC->CSR |= RCC_CSR_RMVF;

    const bool record_valid = (cause & ZC_RESET_POWER) == 0U && s_noinit.magic == NOINIT_MAGIC &&
                              s_noinit.check == ~s_noinit.code && s_noinit.code != 0U &&
                              s_noinit.code < (uint32_t)MC_FAULT_COUNT;
    if (record_valid)
    {
        s_boot_fault = s_noinit.code;
        cause |= ZC_RESET_FAULT;
    }
    else if ((cause & ZC_RESET_IWDG) != 0U)
    {
        s_boot_fault = (uint32_t)MC_FAULT_WATCHDOG;
    }
    else
    {
        s_boot_fault = 0U;
        board_system_clear_fault();
    }
    s_reset_cause = cause;
}

uint8_t board_system_reset_cause(void)
{
    return s_reset_cause;
}

uint32_t board_system_boot_fault(void)
{
    return s_boot_fault;
}

void board_system_store_fault(uint32_t code)
{
    s_noinit.code = code;
    s_noinit.check = ~code;
    s_noinit.magic = NOINIT_MAGIC;
}

void board_system_clear_fault(void)
{
    s_noinit.magic = 0U;
    s_noinit.code = 0U;
    s_noinit.check = 0U;
}

void board_system_reboot(void)
{
    board_system_clear_fault();
    NVIC_SystemReset();
}
