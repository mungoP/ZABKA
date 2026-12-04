#include "control/as5047p.h"

#include "control/mc_board.h"
#include "control/mc_math.h"

bool as5047p_parity_even(uint16_t word)
{
    word ^= (uint16_t)(word >> 8);
    word ^= (uint16_t)(word >> 4);
    word ^= (uint16_t)(word >> 2);
    word ^= (uint16_t)(word >> 1);
    return (word & 1U) == 0U;
}

uint16_t as5047p_read_command(uint16_t addr)
{
    uint16_t cmd = (uint16_t)(AS5047P_READ | (addr & AS5047P_DATA_MASK));
    /* PARC makes the parity of the whole frame even (Figure 13). */
    if (!as5047p_parity_even(cmd))
    {
        cmd |= AS5047P_PARITY;
    }
    return cmd;
}

void mc_encoder_init(mc_encoder_t *enc)
{
    enc->answer_reg = AS5047P_REG_NOP;
    enc->sent_reg = AS5047P_REG_NOP;
    enc->answer_valid = false;
    enc->errfl_pending = false;
    enc->diag_countdown = AS5047P_DIAG_PERIOD;
    enc->raw = 0U;
    enc->turns = 0;
    enc->have_angle = false;
    enc->consecutive_bad = 0U;
    enc->bad_rate = 0.0f;
    enc->bad_total = 0U;
    enc->frames = 0U;
    enc->last_diag = 0U;
    enc->last_errfl = 0U;
    enc->diag_bad_count = 0U;
}

uint16_t mc_encoder_next_command(mc_encoder_t *enc)
{
    uint16_t reg = AS5047P_REG_ANGLECOM;
    if (enc->errfl_pending)
    {
        reg = AS5047P_REG_ERRFL;
        enc->errfl_pending = false;
    }
    else if (enc->diag_countdown == 0U)
    {
        reg = AS5047P_REG_DIAAGC;
        enc->diag_countdown = AS5047P_DIAG_PERIOD;
    }
    else
    {
        enc->diag_countdown--;
    }
    enc->sent_reg = reg;
    return as5047p_read_command(reg);
}

static void count_frame(mc_encoder_t *enc, bool bad)
{
    enc->frames++;
    enc->bad_rate += ((bad ? 1.0f : 0.0f) - enc->bad_rate) * (1.0f / 256.0f);
    if (bad)
    {
        enc->bad_total++;
        enc->consecutive_bad++;
    }
    else
    {
        enc->consecutive_bad = 0U;
    }
}

static void take_angle(mc_encoder_t *enc, uint16_t raw)
{
    if (enc->have_angle)
    {
        /* Less than half a turn between frames: 1257 rad/s (240KV at 50 V)
         * moves 0.063 rad per 50 us, and 10 missed frames 0.63 rad < pi. */
        const int32_t delta = (int32_t)raw - (int32_t)enc->raw;
        if (delta > (int32_t)(MC_ENC_CPR / 2U))
        {
            enc->turns--;
        }
        else if (delta < -(int32_t)(MC_ENC_CPR / 2U))
        {
            enc->turns++;
        }
    }
    enc->raw = raw;
    enc->have_angle = true;
}

bool mc_encoder_on_frame(mc_encoder_t *enc, uint16_t frame, bool xfer_ok)
{
    const uint16_t answer_reg = enc->answer_reg;
    const bool answer_valid = enc->answer_valid;
    enc->answer_reg = enc->sent_reg;
    enc->answer_valid = true;

    if (!answer_valid)
    {
        /* First transfer after init: MISO carries whatever the previous
         * command was, which we never sent. Discard it, uncounted. */
        return false;
    }
    if (!xfer_ok || !as5047p_parity_even(frame))
    {
        count_frame(enc, true);
        return false;
    }
    if ((frame & AS5047P_EF) != 0U)
    {
        /* The chip saw an error in an earlier command; ERRFL stays set until
         * read, so read it next (which clears it). */
        enc->errfl_pending = true;
        count_frame(enc, true);
        return false;
    }

    count_frame(enc, false);
    const uint16_t data = (uint16_t)(frame & AS5047P_DATA_MASK);
    switch (answer_reg)
    {
    case AS5047P_REG_ANGLECOM:
        take_angle(enc, data);
        return true;
    case AS5047P_REG_DIAAGC:
        enc->last_diag = data;
        if ((data & (AS5047P_DIAAGC_COF | AS5047P_DIAAGC_MAGL)) != 0U)
        {
            enc->diag_bad_count++;
        }
        else
        {
            enc->diag_bad_count = 0U;
        }
        return false;
    case AS5047P_REG_ERRFL:
        enc->last_errfl = data;
        return false;
    default:
        return false;
    }
}

bool mc_encoder_failed(const mc_encoder_t *enc)
{
    return enc->consecutive_bad >= AS5047P_MAX_CONSECUTIVE_BAD || enc->bad_rate > AS5047P_MAX_BAD_RATE ||
           enc->diag_bad_count >= AS5047P_MAX_DIAG_BAD;
}

float mc_encoder_angle(const mc_encoder_t *enc)
{
    return (float)enc->raw * (MC_2PI / (float)MC_ENC_CPR);
}

float mc_encoder_position(const mc_encoder_t *enc)
{
    return (float)enc->turns * MC_2PI + mc_encoder_angle(enc);
}
