#include "board/analog.h"

#include "main.h"

#define WAIT_LIMIT 200000UL

static uint16_t s_motor_raw = 4095U;
static uint16_t s_vrefint_raw;
static uint16_t s_fet_raw = 2048U;
static bool s_vrefint_turn;

static bool wait_clear(volatile uint32_t *reg, uint32_t mask)
{
    for (uint32_t n = 0; n < WAIT_LIMIT; n++)
    {
        if ((*reg & mask) == 0U)
        {
            return true;
        }
    }
    return false;
}

static bool wait_set(volatile uint32_t *reg, uint32_t mask)
{
    for (uint32_t n = 0; n < WAIT_LIMIT; n++)
    {
        if ((*reg & mask) != 0U)
        {
            return true;
        }
    }
    return false;
}

/* Single-ended calibration, then enable (RM0440 Sections 21.4.8 "Calibration"
 * and 21.4.9 "ADC on-off control"). MX_ADCx_Init already left deep power-down
 * and started the voltage regulator. */
static bool calibrate_and_enable(ADC_TypeDef *adc)
{
    LL_ADC_StartCalibration(adc, LL_ADC_SINGLE_ENDED);
    if (!wait_clear(&adc->CR, ADC_CR_ADCAL))
    {
        return false;
    }
    for (volatile uint32_t n = 0; n < 64U * LL_ADC_DELAY_CALIB_ENABLE_ADC_CYCLES; n++)
    {
    }
    adc->ISR = ADC_ISR_ADRDY;
    LL_ADC_Enable(adc);
    return wait_set(&adc->ISR, ADC_ISR_ADRDY);
}

bool board_analog_init(void)
{
    /* The op-amps are configured by MX_OPAMPx_Init but not enabled. Factory
     * trim only: no self-calibration (README, ST forum note on OPAMP trim). */
    LL_OPAMP_Enable(OPAMP1);
    LL_OPAMP_Enable(OPAMP2);
    LL_OPAMP_Enable(OPAMP3);

    /* VREFINT path for ADC1 channel 18 (RM0440 Section 21.4.33). */
    LL_ADC_SetCommonPathInternalCh(ADC12_COMMON, LL_ADC_PATH_INTERNAL_VREFINT);

    if (!calibrate_and_enable(ADC1) || !calibrate_and_enable(ADC2))
    {
        return false;
    }

    /* Regular groups: one channel per conversion, chosen at each start.
     * (Runtime override of the CubeMX 2-rank ADC1 sequence; see README.) */
    LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_6);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_VREFINT, LL_ADC_SAMPLINGTIME_247CYCLES_5);

    /* Injected groups, hardware trigger TIM1_TRGO2 (JEXTSEL = 01000, RM0440
     * Table 167), falling edge (JEXTEN = 10, Table 165). Equal conversion
     * lengths are not needed: the ISR runs on ADC2, the longer sequence. */
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_3, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_12, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_3, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_1, LL_ADC_SAMPLINGTIME_24CYCLES_5);
    LL_ADC_SetChannelSingleDiff(ADC1, LL_ADC_CHANNEL_3, LL_ADC_SINGLE_ENDED);
    LL_ADC_SetChannelSingleDiff(ADC1, LL_ADC_CHANNEL_12, LL_ADC_SINGLE_ENDED);
    LL_ADC_SetChannelSingleDiff(ADC2, LL_ADC_CHANNEL_3, LL_ADC_SINGLE_ENDED);
    LL_ADC_SetChannelSingleDiff(ADC2, LL_ADC_CHANNEL_1, LL_ADC_SINGLE_ENDED);
    LL_ADC_INJ_ConfigQueueContext(ADC1, LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2, LL_ADC_INJ_TRIG_EXT_FALLING,
                                  LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS, LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_12,
                                  LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_3);
    LL_ADC_INJ_ConfigQueueContext(ADC2, LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2, LL_ADC_INJ_TRIG_EXT_FALLING,
                                  LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS, LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_1,
                                  LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_3);
    LL_ADC_INJ_StartConversion(ADC1); /* JADSTART: wait for the hardware trigger */
    LL_ADC_INJ_StartConversion(ADC2);

    LL_ADC_REG_StartConversion(ADC1);
    LL_ADC_REG_StartConversion(ADC2);
    return true;
}

void board_analog_start_isr(void)
{
    ADC2->ISR = ADC_ISR_JEOS;
    LL_ADC_EnableIT_JEOS(ADC2);
    NVIC_SetPriority(ADC1_2_IRQn, 1U);
    NVIC_EnableIRQ(ADC1_2_IRQn);
}

void board_analog_read_injected(uint16_t i_raw[3], uint16_t *vbus_raw)
{
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    i_raw[0] = (uint16_t)ADC1->JDR1; /* U */
    i_raw[1] = (uint16_t)ADC2->JDR1; /* V */
    i_raw[2] = (uint16_t)ADC1->JDR2; /* W */
    *vbus_raw = (uint16_t)ADC2->JDR2;
}

bool board_analog_overrun(void)
{
    return (ADC2->ISR & ADC_ISR_JEOS) != 0U;
}

void board_analog_slow(mc_slow_in_t *out)
{
    /* Each regular conversion takes ~6 us; a millisecond later it is done. */
    if ((ADC1->ISR & ADC_ISR_EOC) != 0U)
    {
        const uint16_t v = (uint16_t)ADC1->DR;
        if (s_vrefint_turn)
        {
            s_vrefint_raw = v;
        }
        else
        {
            s_motor_raw = v;
        }
        s_vrefint_turn = !s_vrefint_turn;
        LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1,
                                     s_vrefint_turn ? LL_ADC_CHANNEL_VREFINT : LL_ADC_CHANNEL_6);
        LL_ADC_REG_StartConversion(ADC1);
    }
    if ((ADC2->ISR & ADC_ISR_EOC) != 0U)
    {
        s_fet_raw = (uint16_t)ADC2->DR;
        LL_ADC_REG_StartConversion(ADC2);
    }
    out->fet_raw = s_fet_raw;
    out->motor_raw = s_motor_raw;
    out->vrefint_raw = s_vrefint_raw;
    out->vrefint_cal = *VREFINT_CAL_ADDR;
}
