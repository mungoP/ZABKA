/**
 * @file lsm6dsv.h
 * @brief ST LSM6DSV 6-axis IMU: register map, the init sequence, raw sample
 *        decoding and the sensor -> body axis map.
 *
 * No ESP-IDF in here: the I2C transfers live in src/imu.c, and the host tests
 * (test/test_lsm6dsv) check everything in this file.
 *
 * Every address, bit and scale below is from the LSM6DSV datasheet, DS13476
 * Rev 5, August 2023 (docs/datasheets/LSM6DSV_datasheet.pdf), with its section
 * or table. This is the LSM6DSV (WHO_AM_I 0x70), NOT the LSM6DSO/LSM6DSOX: the
 * control registers differ (gyro full scale in CTRL6, accel full scale in
 * CTRL8, operating mode in the top bits of CTRL1/CTRL2), so do not port
 * settings from those parts.
 *
 * Configuration: accel +-16 g and gyro +-2000 dps, both high-performance at
 * 480 Hz, BDU on. The bridge burst-reads the 12 output bytes once per 5 ms
 * cycle, so each read sees a sample at most 1/480 s (2.1 ms) old.
 */
#ifndef BRIDGE_LSM6DSV_H
#define BRIDGE_LSM6DSV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- I2C address (section 5.1.2, Table 11): SAD = 110101x, x = the SDO/SA0 pin ---- */

#define LSM6DSV_ADDR_SA0_LOW  0x6AU /**< SDO/SA0 tied to GND */
#define LSM6DSV_ADDR_SA0_HIGH 0x6BU /**< SDO/SA0 tied to Vdd_IO */

/* ---- Registers (section 8, Table 23) ------------------------------------------------- */

#define LSM6DSV_REG_WHO_AM_I 0x0FU
#define LSM6DSV_REG_CTRL1    0x10U /**< accel operating mode + ODR (Table 49) */
#define LSM6DSV_REG_CTRL2    0x11U /**< gyro operating mode + ODR (Table 52) */
#define LSM6DSV_REG_CTRL3    0x12U /**< BOOT, BDU, IF_INC, SW_RESET (Table 55) */
#define LSM6DSV_REG_CTRL6    0x15U /**< gyro LPF1 bandwidth + full scale (Table 61) */
#define LSM6DSV_REG_CTRL7    0x16U /**< gyro LPF1 enable (Table 64) */
#define LSM6DSV_REG_CTRL8    0x17U /**< accel LPF2 bandwidth + full scale (Table 66) */
#define LSM6DSV_REG_CTRL9    0x18U /**< accel filter path (Table 69) */
#define LSM6DSV_REG_STATUS   0x1EU /**< data-ready flags (Table 81) */
#define LSM6DSV_REG_OUTX_L_G 0x22U /**< first output byte, see LSM6DSV_OUT_LEN */

/** WHO_AM_I is fixed at 70h (section 9.13, Table 48). */
#define LSM6DSV_WHO_AM_I_VALUE 0x70U

/**
 * One burst from OUTX_L_G (22h) to OUTZ_H_A (2Dh): gyro X, Y, Z then accel X,
 * Y, Z. Table 23 puts the two blocks back to back, so one read with IF_INC
 * gets both. Each axis is a 16-bit two's complement word, low byte first
 * (sections 9.30 to 9.35, Tables 86 to 103).
 */
#define LSM6DSV_OUT_LEN 12U

/* ---- CTRL1 (10h) / CTRL2 (11h): bit 7 must be 0, OP_MODE [6:4], ODR [3:0] ---------- */

#define LSM6DSV_OP_MODE_MASK 0x70U
#define LSM6DSV_OP_MODE_HP   0x00U /**< 000: high-performance (Tables 50 and 53) */
#define LSM6DSV_ODR_MASK     0x0FU
#define LSM6DSV_ODR_480HZ    0x08U /**< 1000: 480 Hz, accel and gyro alike (Tables 51 and 54) */

/* ---- CTRL3 (12h): BOOT BDU 0 0 0 IF_INC 0 SW_RESET (Tables 55 and 56) -------------- */

#define LSM6DSV_CTRL3_BDU      0x40U /**< outputs held until both bytes are read */
#define LSM6DSV_CTRL3_IF_INC   0x04U /**< address auto-increment in a burst */
#define LSM6DSV_CTRL3_SW_RESET 0x01U /**< control registers to default; clears itself */

/* ---- CTRL6 (15h): 0, LPF1_G_BW [6:4], FS_G [3:0] (Tables 61 to 63) ------------------ */

#define LSM6DSV_CTRL6_LPF1_G_BW_MASK 0x70U
#define LSM6DSV_LPF1_G_BW_100        0x40U /**< 100: LPF1 + LPF2 = 94 Hz at 480 Hz ODR (Table 63) */
#define LSM6DSV_CTRL6_FS_G_MASK      0x0FU
#define LSM6DSV_FS_G_2000DPS         0x04U /**< 0100: +-2000 dps (Table 62) */

/* ---- CTRL7 (16h): bits 7..1 must be 0, LPF1_G_EN (Tables 64 and 65) ---------------- */

#define LSM6DSV_CTRL7_LPF1_G_EN 0x01U

/* ---- CTRL8 (17h): HP_LPF2_XL_BW [7:5], 0, XL_DualC_EN, 0, FS_XL [1:0] (Tables 66 to 68) */

#define LSM6DSV_CTRL8_HP_LPF2_XL_BW_MASK 0xE0U
#define LSM6DSV_HP_LPF2_XL_BW_ODR_10     0x20U /**< 001: LPF2 at ODR/10 = 48 Hz (Table 68) */
#define LSM6DSV_CTRL8_FS_XL_MASK         0x03U
#define LSM6DSV_FS_XL_16G                0x03U /**< 11: +-16 g (Table 67) */

/* ---- CTRL9 (18h): 0, HP_REF_MODE_XL, XL_FASTSETTL_MODE, HP_SLOPE_XL_EN, LPF2_XL_EN, 0,
 *      USR_OFF_W, USR_OFF_ON_OUT (Tables 69 and 70) ---------------------------------- */

#define LSM6DSV_CTRL9_HP_SLOPE_XL_EN 0x10U /**< 1 = high-pass path; we want 0, low-pass */
#define LSM6DSV_CTRL9_LPF2_XL_EN     0x08U /**< take the output after LPF2 */

/* ---- STATUS_REG (1Eh): TIMESTAMP_ENDCOUNT 0 OIS_DRDY GDA_EIS 0 TDA GDA XLDA (Tables 81, 82) */

#define LSM6DSV_STATUS_GDA  0x02U /**< a new gyro sample is in the output registers */
#define LSM6DSV_STATUS_XLDA 0x01U /**< a new accel sample is in the output registers */

/**
 * True when both sensors have a sample the bridge has not read yet. The flags
 * clear when the output's high bytes are read (Table 220 says so for the OIS
 * copy of this register; the UI one behaves the same). At 480 Hz ODR and a
 * read every 5 ms both are always set, so a clear flag means the chip has
 * stopped converting (reset into power-down, or hung) and the output
 * registers hold a frozen sample.
 */
static inline bool lsm6dsv_new_sample(uint8_t status)
{
    const uint8_t both = (uint8_t)(LSM6DSV_STATUS_GDA | LSM6DSV_STATUS_XLDA);
    return (status & both) == both;
}

/* ---- Scales and timing ----------------------------------------------------------------- */

#define LSM6DSV_GYRO_MDPS_PER_LSB 70.0f  /**< G_So at +-2000 dps (Table 3) */
#define LSM6DSV_ACCEL_MG_PER_LSB  0.488f /**< LA_So at +-16 g (Table 3) */
#define LSM6DSV_STANDARD_G        9.80665f
/** Gyro turn-on time Ton (Table 4): output is not valid until this long after the ODR is set. */
#define LSM6DSV_TURN_ON_MS 30U

/* ---- Init sequence ----------------------------------------------------------------------- */

typedef struct
{
    uint8_t reg;
    uint8_t value;
} lsm6dsv_reg_t;

#define LSM6DSV_INIT_LEN 7U

/**
 * Written in this order after the software reset, then each one read back to
 * verify. The ODRs come last, so both sensors leave power-down with their full
 * scale and filters already set.
 */
extern const lsm6dsv_reg_t lsm6dsv_init[LSM6DSV_INIT_LEN];

/* ---- Axis map ---------------------------------------------------------------------------- */

/**
 * Sensor -> body frame. Body axis i reads sensor axis axis[i] (0 = X, 1 = Y,
 * 2 = Z, as Figure 4 draws them from the pin 1 mark; breakouts usually print
 * them on the silkscreen) times sign[i]. It applies to the gyro and the accel
 * alike.
 */
typedef struct
{
    uint8_t axis[3]; /**< sensor axis for body x, y, z */
    int8_t sign[3];  /**< +1, or -1 where the body axis points the other way */
} lsm6dsv_axes_t;

/** How the IMU is mounted on this robot (lsm6dsv.c). */
extern const lsm6dsv_axes_t lsm6dsv_body_axes;

/**
 * @return true if a is a rotation: each sensor axis used exactly once, every
 *         sign +1 or -1, and determinant +1 (a right-handed sensor frame maps
 *         onto a right-handed body frame; a mirror would also flip the sense
 *         of every rotation the gyro reports).
 */
bool lsm6dsv_axes_valid(const lsm6dsv_axes_t *a);

/**
 * Turn one LSM6DSV_OUT_LEN burst into the body frame.
 * @param axes   a valid axis map (lsm6dsv_axes_valid)
 * @param gyro   rad/s, positive by the right-hand rule about each axis (the
 *               chip's convention, Figure 4)
 * @param accel  m/s^2. This is specific force: at rest the axis pointing up
 *               reads about +9.81.
 */
void lsm6dsv_decode(const uint8_t raw[LSM6DSV_OUT_LEN], const lsm6dsv_axes_t *axes, float gyro[3], float accel[3]);

#ifdef __cplusplus
}
#endif

#endif /* BRIDGE_LSM6DSV_H */
