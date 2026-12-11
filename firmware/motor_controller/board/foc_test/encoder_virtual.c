/**
 * @file encoder_virtual.c
 * @brief FOC-test stand-in for board/src/encoder.c: answers like a healthy
 *        AS5047P with an angle that follows foc_test_set_speed(). SPI3 and the
 *        real sensor are never touched.
 *
 * Protocol mirrored from control/include/control/as5047p.h (AS5047P datasheet
 * v2-00, Figures 13-15 and 21): the reply to a read command arrives in the
 * NEXT frame; read data frames carry bit 15 = even parity over bits 14:0,
 * bit 14 = EF (0 here), bits 13:0 = data.
 */
#include <math.h>

#include "board/encoder.h"
#include "control/as5047p.h"
#include "control/mc_board.h"
#include "foc_test.h"

#define TWO_PI 6.28318530718f

/* DIAAGC: LF = 1 (offset compensation finished), AGC = 0x80 mid-range, no
 * MAGH/MAGL/COF, so the core's magnet-field checks pass. */
#define VIRTUAL_DIAAGC (AS5047P_DIAAGC_LF | 0x0080U)

static volatile float s_speed; /* rad/s, written by the script (thread) */
static volatile float s_angle; /* rad, written only here (control ISR) */
static uint16_t s_prev_reg = AS5047P_REG_NOP;

void foc_test_set_speed(float rad_s)
{
    s_speed = rad_s; /* single 32-bit store: atomic on Cortex-M4 */
}

float foc_test_angle(void)
{
    return s_angle;
}

void board_encoder_init(void)
{
    s_angle = 0.0f;
    s_prev_reg = AS5047P_REG_NOP;
}

uint16_t board_encoder_xfer(uint16_t cmd, bool *ok)
{
    /* One call per control period (MC_TS, 50 us): advance the virtual rotor. */
    float a = s_angle + s_speed * MC_TS;
    a = fmodf(a, TWO_PI);
    if (a < 0.0f)
    {
        a += TWO_PI;
    }
    s_angle = a;

    uint16_t data;
    switch (s_prev_reg)
    {
    case AS5047P_REG_ANGLECOM:
    case AS5047P_REG_ANGLEUNC: {
        uint32_t raw = (uint32_t)(a * ((float)MC_ENC_CPR / TWO_PI));
        data = (uint16_t)(raw & AS5047P_DATA_MASK);
        break;
    }
    case AS5047P_REG_DIAAGC:
        data = (uint16_t)VIRTUAL_DIAAGC;
        break;
    default: /* NOP, ERRFL (no errors), MAG */
        data = 0U;
        break;
    }
    s_prev_reg = (uint16_t)(cmd & AS5047P_DATA_MASK);

    uint16_t frame = data; /* EF = 0 */
    if (!as5047p_parity_even(frame))
    {
        frame |= AS5047P_PARITY;
    }
    *ok = true;
    return frame;
}
