#include "board/pwm.h"

#include "control/mc_board.h"
#include "main.h"

/*
 * ADC trigger: TIM1 TRGO2 = OC4REF (CR2.MMS2 = 0111, RM0440 Rev 9 Section 29.6.2)
 * and the ADCs trigger on its falling edge. CH4 is PWM mode 1, so OC4REF falls
 * as the counter passes CCR4 on the way up, ADVANCE timer ticks (5.9 ns each)
 * before the counter peak, where all three low sides conduct. 75 ticks = 0.44 us
 * centres the U/V and then W conversions on the peak. Tune on the scope.
 */
#define ADC_TRIGGER_ADVANCE 75U

#define CCER_PHASES                                                                                        \
    (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE)

void board_pwm_init(void)
{
    /* Halting the core in the debugger stops TIM1 and disables its outputs
     * "as if MOE was reset" (RM0440 Section 29.3.34). */
    DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_TIM1_STOP;

    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->DIER &= ~TIM_DIER_BIE;
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
    TIM1->CCR4 = MC_PWM_ARR - ADC_TRIGGER_ADVANCE;
    /* CCxE = CCxNE = 1 with MOE = 0, OSSI = 1, OISx = OISxN = 0: the timer
     * drives all six pins to their inactive level (RM0440 Table 282). With the
     * enables at 0 they would float, held only by the driver's 500 kOhm
     * pull-downs (DS13630 Table 15). CCPC = 0, so these bits act at once. */
    TIM1->CCER |= CCER_PHASES;
    TIM1->EGR = TIM_EGR_UG; /* load the CCR preload registers */
    TIM1->SR = 0U;
    TIM1->CR1 |= TIM_CR1_CEN; /* counter runs from now on: ADC triggers in every state */
}

void board_pwm_apply(mc_pwm_mode_t mode, const float duty[3])
{
    if (mode == MC_PWM_OFF)
    {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        /* Park the preloads at 0 so the shadow registers hold 0 by the next
         * update event (every half period, RCR = 0). When MOE is set again, the
         * first ~25 us before the next update then turns the low sides on (the
         * phase short / precharge pattern), never a stale high-side duty
         * (RM0440 Section 29.3.8). Harmless while MOE = 0: OSSI forces the
         * idle level (Table 282). */
        TIM1->CCR1 = 0U;
        TIM1->CCR2 = 0U;
        TIM1->CCR3 = 0U;
        return;
    }
    uint32_t ccr[3] = {0U, 0U, 0U}; /* LOW_SIDES: CCR = 0, so OCxREF = 0: high off, low on */
    if (mode == MC_PWM_ACTIVE)
    {
        for (int k = 0; k < 3; k++)
        {
            float c = duty[k] * (float)MC_PWM_ARR + 0.5f;
            c = c < 0.0f ? 0.0f : (c > (float)MC_PWM_ARR ? (float)MC_PWM_ARR : c);
            ccr[k] = (uint32_t)c;
        }
    }
    /* Preloaded (OCxPE = 1): take effect at the next update event. */
    TIM1->CCR1 = ccr[0];
    TIM1->CCR2 = ccr[1];
    TIM1->CCR3 = ccr[2];
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U)
    {
        /* Has no effect while a break input is active (RM0440 Section 29.3.18). */
        TIM1->BDTR |= TIM_BDTR_MOE;
    }
}

void board_pwm_kill(void)
{
    /* EGR.BG: software break; MOE is cleared asynchronously and the outputs
     * go to their idle level, low (RM0440 Sections 29.6.6, 29.3.18). Then clear
     * MOE as well, in case the break function were ever disabled. Never set
     * CCR = 0 to stop: with PWM mode 1 that turns all low sides ON. */
    TIM1->EGR = TIM_EGR_BG;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
}

bool board_pwm_nfault_low(void)
{
    return (GPIOE->IDR & GPIO_IDR_ID15) == 0U;
}

bool board_pwm_arm_break_irq(void)
{
    if (board_pwm_nfault_low())
    {
        return false;
    }
    /* BIF/SBIF cannot be cleared while a break source is active (Section 29.3.18). */
    TIM1->SR = ~(TIM_SR_BIF | TIM_SR_SBIF);
    if ((TIM1->SR & (TIM_SR_BIF | TIM_SR_SBIF)) != 0U)
    {
        return false;
    }
    NVIC_SetPriority(TIM1_BRK_TIM15_IRQn, 0U);
    NVIC_EnableIRQ(TIM1_BRK_TIM15_IRQn);
    TIM1->DIER |= TIM_DIER_BIE;
    return true;
}
