#include "app/app.h"

#include <string.h>

#include "board/analog.h"
#include "board/can.h"
#include "board/encoder.h"
#include "board/flash_config.h"
#include "board/gate_driver.h"
#include "board/led.h"
#include "board/pwm.h"
#include "board/system.h"
#include "control/control.h"
#include "control/mc_board.h"
#include "control/mc_ctrl.h"
#include "main.h"
#include "zabka/can_protocol.h"

/* ---- Shared state ------------------------------------------------------------ */

static mc_ctrl_t g_ctrl;
static mc_fault_latch_t g_latch;

/* Control ISR bookkeeping. */
#define OFFSET_SKIP    64U   /* let the op-amps settle */
#define OFFSET_SAMPLES 1024U /* 51 ms at 20 kHz */
#define ISR_PERIOD_CYCLES (2U * MC_PWM_ARR)
static volatile uint32_t g_isr_count;
static volatile uint32_t g_isr_max_cycles;
static uint32_t g_offset_n;
static uint32_t g_offset_acc[3];

/* Main-loop liveness for the watchdog. */
static volatile uint32_t g_main_beat;

/* Gate driver, owned by the main loop. */
static volatile uint8_t g_driver_status;
static uint32_t g_driver_fail;
static bool g_driver_forced_low;
static bool g_driver_short_ready;

/* SysTick starts in HAL_Init(), before app_init(): the tick waits for this. */
static volatile bool g_app_ready;

/* Requests from the CAN ISR to the main loop. */
static volatile bool g_reboot_request;
static volatile bool g_config_pending;
static zc_config_t g_config_request;

/* ---- Faults ------------------------------------------------------------------ */

void app_fault_trip(uint32_t code)
{
    /* The control core latches its own faults before reporting them, so this
     * is often not the first setter: act on the latched (first) code. */
    (void)mc_fault_latch_set(&g_latch, (mc_fault_t)code);
    /* The over-voltage phase short owns the outputs; a later fault must not
     * undo it. Otherwise always break, even if already in FAULT. */
    if (!g_ctrl.ps.active)
    {
        board_pwm_kill();
    }
    /* Idempotent: survives NRST, soft reset and the watchdog (.noinit). */
    board_system_store_fault((uint32_t)mc_fault_latch_get(&g_latch));
}

void app_hardfault(void)
{
    board_pwm_kill();
    board_system_store_fault((uint32_t)MC_FAULT_HARDFAULT);
    NVIC_SystemReset();
    for (;;)
    {
    }
}

void app_nmi(void)
{
    if (board_flash_config_nmi())
    {
        return; /* half-written config double word: the loader rejects that page */
    }
    board_pwm_kill();
    board_system_store_fault((uint32_t)MC_FAULT_SYSTEM);
    RCC->CICR = RCC_CICR_CSSC; /* clock failure NMI must be acknowledged */
    NVIC_SystemReset();
}

/* TIM1 break: nFAULT from the gate driver (BKIN), or the system break
 * (lockup, SRAM parity, flash ECC, clock failure). The hardware has already
 * cleared MOE asynchronously (RM0440 Section 29.3.18). */
void TIM1_BRK_TIM15_IRQHandler(void)
{
    const uint32_t sr = TIM1->SR;
    /* BIF cannot be cleared while nFAULT stays low, so take this interrupt
     * once only; FAULT is latched until reboot anyway. */
    TIM1->DIER &= ~TIM_DIER_BIE;
    TIM1->SR = ~(TIM_SR_BIF | TIM_SR_SBIF);
    app_fault_trip((sr & TIM_SR_SBIF) != 0U ? (uint32_t)MC_FAULT_SYSTEM : (uint32_t)MC_FAULT_DRIVER_NFAULT);
}

/* ---- 20 kHz control ISR ---------------------------------------------------------- */

static void offsets_step(const uint16_t raw[3], mc_pwm_mode_t mode)
{
    if (g_offset_n >= OFFSET_SKIP + OFFSET_SAMPLES || mode != MC_PWM_OFF)
    {
        return;
    }
    if (++g_offset_n <= OFFSET_SKIP)
    {
        return;
    }
    for (int k = 0; k < 3; k++)
    {
        g_offset_acc[k] += raw[k];
    }
    if (g_offset_n == OFFSET_SKIP + OFFSET_SAMPLES)
    {
        float off[3];
        for (int k = 0; k < 3; k++)
        {
            off[k] = (float)g_offset_acc[k] / (float)OFFSET_SAMPLES;
        }
        const mc_fault_t f = mc_ctrl_set_offsets(&g_ctrl, off);
        if (f != MC_FAULT_NONE)
        {
            app_fault_trip((uint32_t)f);
        }
    }
}

void ADC1_2_IRQHandler(void)
{
    const uint32_t t0 = board_cycles();
    mc_fast_in_t in;
    board_analog_read_injected(in.i_raw, &in.vbus_raw);
    const uint16_t cmd = mc_ctrl_encoder_command(&g_ctrl);
    bool ok = false;
    in.enc_frame = board_encoder_xfer(cmd, &ok);
    in.enc_xfer_ok = ok;

    mc_fast_out_t out;
    mc_ctrl_fast(&g_ctrl, &in, &out);
    if (out.trip != MC_FAULT_NONE)
    {
        app_fault_trip((uint32_t)out.trip);
    }
    mc_pwm_mode_t mode = out.mode;
    /* Belt and braces: with a fault latched, only FAULT's phase short may drive. */
    if (mc_fault_latch_get(&g_latch) != MC_FAULT_NONE && g_ctrl.state != ZC_STATE_FAULT)
    {
        mode = MC_PWM_OFF;
    }
    board_pwm_apply(mode, out.duty);
    /* The break IRQ (priority 0) may have latched a fault and cleared MOE
     * between the check above and the MOE set in board_pwm_apply. */
    if (mode != MC_PWM_OFF && mc_fault_latch_get(&g_latch) != MC_FAULT_NONE && g_ctrl.state != ZC_STATE_FAULT)
    {
        board_pwm_kill();
    }
    offsets_step(in.i_raw, mode);

    g_isr_count++;
    const uint32_t dt = board_cycles() - t0;
    if (dt > g_isr_max_cycles)
    {
        g_isr_max_cycles = dt;
    }
    /* Only with the power stage on: the first ISR after a flash stall (IDLE
     * only) may legitimately see the next sample already waiting. */
    const zc_state_t st = g_ctrl.state;
    const bool power = st == ZC_STATE_ARMED || st == ZC_STATE_DAMPING || st == ZC_STATE_CALIBRATING;
    if (power && board_analog_overrun())
    {
        app_fault_trip((uint32_t)MC_FAULT_ISR_OVERRUN); /* next sample landed before we finished */
    }
}

/* ---- CAN ---------------------------------------------------------------------------- */

static uint8_t my_node(void)
{
    return g_ctrl.cfg.configured ? g_ctrl.cfg.node_id : (uint8_t)ZC_NODE_SETUP;
}

static void send_ack(uint8_t fn, zc_ack_t result)
{
    uint8_t d[8];
    zc_pack_ack(fn, result, g_ctrl.state, (uint8_t)mc_fault_latch_get(&g_latch), d);
    (void)board_can_send(ZC_ID(ZC_FN_ACK, my_node()), d, ZC_ACK_DLC);
}

static void send_info(uint8_t page)
{
    uint8_t d[8];
    const mc_config_t *cfg = &g_ctrl.cfg;
    zc_state_reply_t st;
    mc_ctrl_state_reply(&g_ctrl, &st);
    switch (page)
    {
    case ZC_PAGE_IDENTITY: {
        const uint16_t v = control_version();
        const zc_info_identity_t i = {
            .node_id = my_node(),
            .variant = cfg->variant,
            .gear_x100 = (uint16_t)(cfg->gear_ratio * 100.0f + 0.5f),
            .config_flags = cfg->motor_ntc_fitted ? ZC_CFG_FLAG_MOTOR_NTC : 0U,
            .state_flags = st.flags,
            .fw_version = (uint8_t)(((v >> 8) & 0xFU) << 4 | (v & 0xFU)),
        };
        zc_pack_info_identity(&i, d);
        break;
    }
    case ZC_PAGE_CALIB: {
        const zc_info_calib_t c = {
            .pole_pairs = cfg->pole_pairs,
            .direction = cfg->enc_dir,
            .r_phase_x10_mohm = (uint16_t)mc_clampf(cfg->r_phase_ohm * 10000.0f + 0.5f, 0.0f, 65535.0f),
            .l_phase_x10_uh = (uint16_t)mc_clampf(cfg->l_phase_h * 1.0e7f + 0.5f, 0.0f, 65535.0f),
            .result = g_ctrl.cal_result,
        };
        zc_pack_info_calib(&c, d);
        break;
    }
    case ZC_PAGE_TELEMETRY: {
        const zc_info_telemetry_t t = {
            .vbus_x100 = (uint16_t)mc_clampf(g_ctrl.vbus * 100.0f + 0.5f, 0.0f, 65535.0f),
            .fet_temp = zc_pack_temp(g_ctrl.fet_c),
            .motor_temp = cfg->motor_ntc_fitted ? zc_pack_temp(g_ctrl.motor_c) : 0xFFU,
            .i2t_percent = (uint8_t)mc_clampf(g_ctrl.i2t_frac * 100.0f + 0.5f, 0.0f, 255.0f),
            .state = st.state,
            .fault = st.fault,
        };
        zc_pack_info_telemetry(&t, d);
        break;
    }
    default: {
        const zc_info_fault_t f = {
            .fault = st.fault,
            .driver_status = g_driver_status,
            .reset_cause = board_system_reset_cause(),
            .isr_load_percent = (uint8_t)mc_minf(100.0f * (float)g_isr_max_cycles / (float)ISR_PERIOD_CYCLES, 255.0f),
            .enc_error_x10_percent = (uint8_t)mc_clampf(g_ctrl.enc.bad_rate * 1000.0f + 0.5f, 0.0f, 255.0f),
            .enc_diag = (uint8_t)(g_ctrl.enc.last_diag >> 8),
        };
        zc_pack_info_fault(&f, d);
        break;
    }
    }
    (void)board_can_send(ZC_ID(ZC_FN_INFO, my_node()), d, ZC_INFO_DLC);
}

static void on_can_rx(uint16_t id, const uint8_t *data, uint8_t dlc)
{
    const uint8_t fn = ZC_ID_FN(id);
    const uint8_t node = ZC_ID_NODE(id);
    const bool broadcast_ok = fn == ZC_FN_DISABLE || fn == ZC_FN_CLEAR || fn == ZC_FN_QUERY;
    if (node != my_node() && !(node == ZC_NODE_BROADCAST && broadcast_ok))
    {
        return;
    }
    const zc_state_t state = g_ctrl.state;
    const mc_conditions_t cond = mc_ctrl_conditions(&g_ctrl);
    zc_ack_t ack = ZC_ACK_OK;

    switch (fn)
    {
    case ZC_FN_COMMAND: {
        if (dlc != ZC_COMMAND_DLC)
        {
            return; /* not a valid command: does not feed the timeout */
        }
        zc_command_t c;
        zc_unpack_command(data, &c);
        mc_ctrl_post_command(&g_ctrl, &c);
        zc_state_reply_t r;
        mc_ctrl_state_reply(&g_ctrl, &r);
        uint8_t d[8];
        zc_pack_state(&r, d);
        (void)board_can_send(ZC_ID(ZC_FN_STATE, my_node()), d, ZC_STATE_DLC);
        return;
    }
    case ZC_FN_DISABLE:
        mc_ctrl_post(&g_ctrl, MC_REQ_DISABLE);
        break;
    case ZC_FN_ENABLE:
        ack = mc_sup_check_enable(state, &cond);
        if (ack == ZC_ACK_OK)
        {
            mc_ctrl_post(&g_ctrl, MC_REQ_ENABLE);
        }
        break;
    case ZC_FN_ZERO:
        ack = (dlc == 0U || dlc == 4U) ? mc_sup_check_zero(state, &cond) : ZC_ACK_BAD_ARGS;
        if (ack == ZC_ACK_OK)
        {
            mc_ctrl_post_zero(&g_ctrl, dlc == 4U ? zc_get_f32(data) : 0.0f);
        }
        break;
    case ZC_FN_CLEAR:
        ack = mc_sup_check_clear(state, g_ctrl.ps.active);
        if (ack == ZC_ACK_OK)
        {
            g_reboot_request = true;
        }
        break;
    case ZC_FN_CALIBRATE:
        ack = (dlc >= 1U && data[0] == ZC_CALIBRATE_KEY) ? mc_sup_check_calibrate(state, &cond) : ZC_ACK_BAD_ARGS;
        if (ack == ZC_ACK_OK)
        {
            mc_ctrl_post(&g_ctrl, MC_REQ_CALIBRATE);
        }
        break;
    case ZC_FN_CONFIG: {
        zc_config_t req;
        if (dlc != ZC_CONFIG_DLC || !zc_unpack_config(data, &req))
        {
            ack = ZC_ACK_BAD_ARGS;
            break;
        }
        ack = mc_sup_check_config(state);
        if (ack == ZC_ACK_OK && g_config_pending)
        {
            ack = ZC_ACK_BAD_STATE; /* the previous CONFIG is still being written */
        }
        if (ack == ZC_ACK_OK)
        {
            g_config_request = req; /* main loop reads it only after the flag */
            __DMB();                 /* also a compiler barrier: request before flag */
            g_config_pending = true; /* main loop writes flash, then ACKs */
            return;
        }
        break;
    }
    case ZC_FN_QUERY:
        if (dlc >= 1U && data[0] <= ZC_PAGE_FAULT)
        {
            send_info(data[0]);
        }
        return;
    default:
        return;
    }
    send_ack(fn, ack);
}

/* ---- 1 kHz safety tick --------------------------------------------------------------------- */

static void led_update(uint32_t ms)
{
    const zc_state_t s = g_ctrl.state;
    bool on;
    if (s == ZC_STATE_FAULT)
    {
        /* Fault code N: N flashes (150 ms on, 250 ms off), then 1.5 s dark. */
        const uint32_t n = (uint32_t)mc_fault_latch_get(&g_latch);
        const uint32_t cycle = n * 400U + 1500U;
        const uint32_t t = ms % cycle;
        on = t < n * 400U && (t % 400U) < 150U;
    }
    else if (s == ZC_STATE_ARMED)
    {
        on = true;
    }
    else if (s == ZC_STATE_DAMPING)
    {
        on = (ms % 250U) < 125U;
    }
    else if (s == ZC_STATE_CALIBRATING)
    {
        on = (ms % 100U) < 50U;
    }
    else if (!g_ctrl.cfg.configured || !g_ctrl.cfg.calibrated)
    {
        on = (ms % 1000U) < 100U || ((ms % 1000U) >= 200U && (ms % 1000U) < 300U); /* double blink */
    }
    else
    {
        on = (ms % 1000U) < 100U; /* IDLE heartbeat */
    }
    board_led_set(on);
}

void app_tick_1khz(void)
{
    static uint32_t ms;
    static uint32_t last_isr;
    static uint32_t last_beat;
    static uint32_t beat_age;
    if (!g_app_ready)
    {
        return;
    }
    ms++;

    mc_slow_in_t in;
    board_analog_slow(&in);
    const mc_fault_t f = mc_ctrl_slow(&g_ctrl, &in);
    if (f != MC_FAULT_NONE)
    {
        app_fault_trip((uint32_t)f);
    }

    /* Watchdog: kick only if the control ISR ran (about 20 times since the
     * last tick) and the main loop has been round within 200 ms. */
    const uint32_t isr = g_isr_count;
    const uint32_t beat = g_main_beat;
    beat_age = (beat != last_beat) ? 0U : beat_age + 1U;
    last_beat = beat;
    if (isr - last_isr >= 10U && beat_age < 200U)
    {
        board_iwdg_kick();
    }
    last_isr = isr;

    led_update(ms);
}

/* ---- Main loop ------------------------------------------------------------------------------- */

/* Flash writes stall the CPU: refuse ENABLE/CALIBRATE meanwhile by marking
 * the driver not ready (they report DRIVER_NOT_READY), and only in IDLE. */
static bool save_config(mc_config_t *cfg)
{
    if (g_ctrl.state != ZC_STATE_IDLE)
    {
        return false;
    }
    const bool was_ready = mc_ctrl_conditions(&g_ctrl).driver_ready;
    mc_ctrl_set_driver_ready(&g_ctrl, false);
    bool ok = false;
    if (g_ctrl.state == ZC_STATE_IDLE)
    {
        ok = mc_config_save(&board_flash_config_ops, cfg);
    }
    if (ok)
    {
        mc_ctrl_apply_config(&g_ctrl, cfg); /* before ENABLE can be accepted again */
    }
    mc_ctrl_set_driver_ready(&g_ctrl, was_ready && g_ctrl.state == ZC_STATE_IDLE);
    return ok;
}

static void handle_config_request(void)
{
    if (!g_config_pending)
    {
        return;
    }
    __DMB(); /* flag before request */
    const zc_config_t req = g_config_request;
    mc_config_t cfg = g_ctrl.cfg;
    zc_ack_t ack = mc_sup_check_config(g_ctrl.state);
    if (ack == ZC_ACK_OK)
    {
        if (cfg.variant != req.variant)
        {
            cfg.calibrated = false; /* a different motor needs a new calibration */
        }
        cfg.configured = true;
        cfg.node_id = req.node_id;
        cfg.variant = req.variant;
        cfg.gear_ratio = (float)req.gear_x100 / 100.0f;
        cfg.motor_ntc_fitted = (req.flags & ZC_CFG_FLAG_MOTOR_NTC) != 0U;
        if (!save_config(&cfg))
        {
            ack = ZC_ACK_FLASH_ERROR;
        }
    }
    g_config_pending = false;
    send_ack(ZC_FN_CONFIG, ack); /* from the new ID on success */
    if (ack == ZC_ACK_OK)
    {
        send_info(ZC_PAGE_IDENTITY);
    }
}

static void handle_calibration_result(void)
{
    mc_config_t cfg = g_ctrl.cfg;
    mc_cal_result_t res;
    if (!mc_ctrl_take_calibration(&g_ctrl, &cfg, &res))
    {
        return;
    }
    if (res == MC_CAL_OK)
    {
        if (!save_config(&cfg))
        {
            g_ctrl.cal_result = (uint8_t)MC_CAL_ERR_ABORTED;
        }
    }
    send_info(ZC_PAGE_CALIB);
}

static void gate_driver_task(uint32_t now)
{
    static uint32_t next;
    static bool was_fault;
    static bool was_short;
    const stspin_bus_t *bus = &board_gate_driver_bus;
    const zc_state_t s = g_ctrl.state;
    const bool fault = s == ZC_STATE_FAULT;
    const bool shorted = fault && g_ctrl.ps.active;
    if (fault != was_fault || shorted != was_short)
    {
        next = now; /* apply the second layer at once, not at the next poll */
    }
    was_fault = fault;
    was_short = shorted;
    if ((int32_t)(now - next) < 0)
    {
        return;
    }
    const bool ready = mc_ctrl_conditions(&g_ctrl).driver_ready;
    uint8_t st = 0U;

    if (fault)
    {
        next = now + (shorted ? 5U : 20U);
        mc_ctrl_set_driver_ready(&g_ctrl, false);
        if (shorted)
        {
            /* Over-voltage phase short: the driver must follow its inputs. */
            g_driver_forced_low = false;
            if (!g_driver_short_ready || board_pwm_nfault_low())
            {
                g_driver_short_ready = stspin_lock(bus) == STSPIN_OK && stspin_clear_faults(bus, &st) == STSPIN_OK;
            }
        }
        else
        {
            /* Second, independent "all gates low": unlocked registers force
             * every gate output low (DS13630 Table 23). */
            g_driver_short_ready = false;
            if (!g_driver_forced_low)
            {
                g_driver_forced_low = stspin_force_outputs_low(bus) == STSPIN_OK;
            }
        }
        if (stspin_read_status(bus, &st) == STSPIN_OK)
        {
            g_driver_status = st;
            /* A driver power-on reset comes back locked (Section 5.4): redo
             * whichever layer the state needs at the next poll. */
            const bool locked = (st & STSPIN_STATUS_LOCK) != 0U;
            if (locked)
            {
                g_driver_forced_low = false;
            }
            else
            {
                g_driver_short_ready = false;
            }
        }
        return;
    }

    if (!ready)
    {
        next = now + 500U;
        if (s != ZC_STATE_IDLE)
        {
            return;
        }
        if (stspin_init(bus, &st) == STSPIN_OK && board_pwm_arm_break_irq())
        {
            /* The ISR may have latched FAULT during the ~10 ms of I2C: the
             * FAULT branch re-unlocks on the next pass, never mark it ready. */
            if (g_ctrl.state == ZC_STATE_IDLE)
            {
                g_driver_fail = 0U;
                mc_ctrl_set_driver_ready(&g_ctrl, true);
            }
        }
        g_driver_status = st;
        return;
    }

    /* Ready: poll STATUS every 10 ms. */
    next = now + 10U;
    const bool active = s == ZC_STATE_ARMED || s == ZC_STATE_DAMPING || s == ZC_STATE_CALIBRATING;
    if (stspin_read_status(bus, &st) != STSPIN_OK)
    {
        if (++g_driver_fail >= 3U)
        {
            if (active)
            {
                app_fault_trip((uint32_t)MC_FAULT_DRIVER_I2C);
            }
            mc_ctrl_set_driver_ready(&g_ctrl, false);
        }
        return;
    }
    g_driver_fail = 0U;
    g_driver_status = st;
    if (!stspin_status_healthy(st))
    {
        if (active)
        {
            app_fault_trip((uint32_t)MC_FAULT_DRIVER_STATUS);
        }
        mc_ctrl_set_driver_ready(&g_ctrl, false);
    }
}

void app_init(void)
{
    board_system_init();
    board_pwm_init(); /* first: all six gate inputs actively low */
    board_led_set(false);

    mc_fault_latch_init(&g_latch);
    mc_config_t cfg;
    (void)mc_config_load(&board_flash_config_ops, &cfg);
    const uint32_t boot_fault = board_system_boot_fault();
    mc_ctrl_init(&g_ctrl, &cfg, &g_latch, (mc_fault_t)boot_fault);
    if (boot_fault != 0U)
    {
        board_system_store_fault(boot_fault); /* stays FAULT across resets until CLEAR */
    }

    board_encoder_init();
    if (!board_analog_init())
    {
        app_fault_trip((uint32_t)MC_FAULT_CURRENT_SENSE);
    }
    board_analog_start_isr();
    if (!board_can_init(on_can_rx))
    {
        app_fault_trip((uint32_t)MC_FAULT_INTERNAL);
    }
    gate_driver_task(HAL_GetTick());
    g_app_ready = true;
    board_iwdg_start();
}

void app_loop(void)
{
    static uint32_t reboot_at;
    const uint32_t now = HAL_GetTick();
    g_main_beat++;

    board_can_poll();
    gate_driver_task(now);
    handle_config_request();
    handle_calibration_result();

    if (g_reboot_request)
    {
        if (reboot_at == 0U)
        {
            reboot_at = now + 5U; /* let the ACK leave the TX FIFO */
        }
        else if ((int32_t)(now - reboot_at) >= 0)
        {
            board_pwm_kill();
            board_system_reboot();
        }
    }
}
