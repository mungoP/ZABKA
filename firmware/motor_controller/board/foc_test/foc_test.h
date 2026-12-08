/**
 * @file foc_test.h
 * @brief FOC-test image (env:FOC-test): the full motor firmware with three
 *        board/ files swapped for test doubles, so the motor turns with no
 *        encoder magnet and no CAN bus:
 *
 *   board/src/can.c          -> can_script.c          plays a fixed motion script
 *   board/src/encoder.c      -> encoder_virtual.c     a made-up rotor angle
 *   board/src/flash_config.c -> flash_config_preset.c "configured + calibrated"
 *
 * app/, control/ and every fault check are the real ones. The script commands
 * a fixed q-axis current (Kp = Kd = 0) while the virtual angle turns at the
 * scripted speed. The current loop holds that current on the virtual angle, so
 * the field rotates and the unloaded rotor follows it like a stepper motor
 * (open-loop "I/f" drive).
 *
 * NEVER fit this image to an actuator: it ignores the real encoder.
 */
#ifndef BOARD_FOC_TEST_H
#define BOARD_FOC_TEST_H

#include <stdint.h>

/* Preset in flash_config_preset.c; the script addresses this node. */
#define FOC_TEST_NODE 1U

/** Virtual rotor speed, motor side, rad/s. Thread context; read by the 20 kHz ISR. */
void foc_test_set_speed(float rad_s);

/** Virtual rotor angle, motor side, rad in [0, 2*pi). */
float foc_test_angle(void);

/* Script progress, for reading over SWD (e.g. `mdw &g_foc_test`). */
typedef enum
{
    FOC_TEST_WAIT = 0,    /**< 5 s after boot: step back from the motor */
    FOC_TEST_ZERO = 1,    /**< sending ZERO until ACK OK */
    FOC_TEST_ENABLE = 2,  /**< sending ENABLE until ACK OK */
    FOC_TEST_RUN = 3,     /**< streaming COMMAND through the profile */
    FOC_TEST_DONE = 4,    /**< commands stopped -> DAMPING (timeout), then reboot into IDLE */
    FOC_TEST_FAILED = 5,  /**< a step was refused too often, or the board faulted */
} foc_test_phase_t;

typedef struct
{
    uint32_t phase;           /**< foc_test_phase_t */
    uint32_t segment;         /**< index into the profile while RUN */
    uint32_t attempts;        /**< ZERO/ENABLE tries in the current phase */
    uint32_t commands_sent;
    uint32_t states_received;
    uint32_t last_ack_fn;     /**< ZC_FN_* of the last ACK */
    uint32_t last_ack_result; /**< zc_ack_t */
    uint32_t board_state;     /**< zc_state_t from the last ACK/STATE */
    uint32_t board_fault;     /**< fault code from the last ACK/STATE */
    uint32_t current_ma;      /**< q-axis (peak phase) current commanded, mA */
} foc_test_status_t;

extern volatile foc_test_status_t g_foc_test;

#endif /* BOARD_FOC_TEST_H */
