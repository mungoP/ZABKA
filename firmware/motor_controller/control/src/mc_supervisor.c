#include "control/mc_supervisor.h"

static zc_ack_t arm_ready(const mc_conditions_t *c)
{
    if (c->fault)
    {
        return ZC_ACK_FAULT;
    }
    if (!c->configured)
    {
        return ZC_ACK_NOT_CONFIGURED;
    }
    if (!c->calibrated)
    {
        return ZC_ACK_NOT_CALIBRATED;
    }
    if (!c->zeroed)
    {
        return ZC_ACK_NOT_ZEROED;
    }
    if (!c->driver_ready)
    {
        return ZC_ACK_DRIVER_NOT_READY;
    }
    if (!c->offsets_ok || !c->encoder_ok)
    {
        return ZC_ACK_SENSOR_NOT_READY;
    }
    if (!c->vbus_ok)
    {
        return ZC_ACK_VBUS_RANGE;
    }
    return ZC_ACK_OK;
}

zc_ack_t mc_sup_check_enable(zc_state_t state, const mc_conditions_t *c)
{
    switch (state)
    {
    case ZC_STATE_IDLE:
    case ZC_STATE_DAMPING:
    case ZC_STATE_ARMED:
        return arm_ready(c);
    case ZC_STATE_FAULT:
        return ZC_ACK_FAULT;
    default:
        return ZC_ACK_BAD_STATE;
    }
}

zc_ack_t mc_sup_check_calibrate(zc_state_t state, const mc_conditions_t *c)
{
    if (state == ZC_STATE_FAULT || c->fault)
    {
        return ZC_ACK_FAULT;
    }
    if (state != ZC_STATE_IDLE)
    {
        return ZC_ACK_BAD_STATE;
    }
    if (!c->configured)
    {
        return ZC_ACK_NOT_CONFIGURED;
    }
    if (!c->driver_ready)
    {
        return ZC_ACK_DRIVER_NOT_READY;
    }
    if (!c->offsets_ok || !c->encoder_ok)
    {
        return ZC_ACK_SENSOR_NOT_READY;
    }
    if (!c->vbus_ok)
    {
        return ZC_ACK_VBUS_RANGE;
    }
    return ZC_ACK_OK;
}

zc_ack_t mc_sup_check_zero(zc_state_t state, const mc_conditions_t *c)
{
    /* Moving the zero under an active position loop would make the joint jump. */
    if (state == ZC_STATE_ARMED || state == ZC_STATE_CALIBRATING || state == ZC_STATE_BOOT)
    {
        return ZC_ACK_BAD_STATE;
    }
    return c->encoder_ok ? ZC_ACK_OK : ZC_ACK_SENSOR_NOT_READY;
}

zc_ack_t mc_sup_check_clear(zc_state_t state, bool phase_short)
{
    /* CLEAR reboots, and the gates are off for the whole boot. Refuse it while
     * the power stage holds the joint (ARMED, DAMPING, CALIBRATING), and in
     * FAULT while the over-voltage phase short is on. A broadcast CLEAR
     * therefore only restarts boards that are idle or faulted. */
    if (state == ZC_STATE_ARMED || state == ZC_STATE_DAMPING || state == ZC_STATE_CALIBRATING || phase_short)
    {
        return ZC_ACK_BAD_STATE;
    }
    return ZC_ACK_OK;
}

zc_ack_t mc_sup_check_config(zc_state_t state)
{
    if (state == ZC_STATE_FAULT)
    {
        return ZC_ACK_FAULT;
    }
    return state == ZC_STATE_IDLE ? ZC_ACK_OK : ZC_ACK_BAD_STATE;
}

mc_transition_t mc_sup_next(zc_state_t state, uint32_t requests, const mc_conditions_t *c, bool calib_finished)
{
    mc_transition_t t = {.next = state};

    if (state == ZC_STATE_BOOT)
    {
        return t; /* mc_ctrl_init() leaves BOOT; nothing else does */
    }
    if (c->fault)
    {
        t.abort_calibration = (state == ZC_STATE_CALIBRATING);
        t.next = ZC_STATE_FAULT;
        return t;
    }

    const bool disable = (requests & (MC_REQ_DISABLE | MC_REQ_TIMEOUT)) != 0U;
    const bool enable = (requests & MC_REQ_ENABLE) != 0U;
    const bool calibrate = (requests & MC_REQ_CALIBRATE) != 0U;

    switch (state)
    {
    case ZC_STATE_IDLE:
        if (disable)
        {
            break; /* already off */
        }
        if (enable && mc_sup_check_enable(state, c) == ZC_ACK_OK)
        {
            t.next = ZC_STATE_ARMED;
            t.start_precharge = true;
            t.reset_command = true;
        }
        else if (calibrate && mc_sup_check_calibrate(state, c) == ZC_ACK_OK)
        {
            t.next = ZC_STATE_CALIBRATING;
            t.start_precharge = true;
            t.start_calibration = true;
        }
        break;
    case ZC_STATE_ARMED:
        if (disable)
        {
            t.next = ZC_STATE_DAMPING;
        }
        break;
    case ZC_STATE_DAMPING:
        if (!disable && enable && mc_sup_check_enable(state, c) == ZC_ACK_OK)
        {
            t.next = ZC_STATE_ARMED; /* PWM is already running: no pre-charge */
            t.reset_command = true;
        }
        break;
    case ZC_STATE_CALIBRATING:
        if (disable)
        {
            t.abort_calibration = true;
            t.next = ZC_STATE_IDLE;
        }
        else if (calib_finished)
        {
            t.next = ZC_STATE_IDLE;
        }
        break;
    default: /* FAULT stays FAULT */
        break;
    }
    return t;
}
