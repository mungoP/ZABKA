/**
 * @file mc_config.h
 * @brief Board configuration and motor calibration, stored in flash.
 *
 * Layout: the last two 2 KB pages of the 128 KB single-bank flash
 * (RM0440 Rev 9 Section 5.3.1, Table 28: pages 62 and 63 at 0x0801F000 and
 * 0x0801F800), removed from the FLASH region in STM32G431xx_FLASH.ld.
 *
 * Each save writes ONE record to the page that does not hold the newest valid
 * record, with seq = newest + 1. A record is valid only if magic, version,
 * size, CRC-32 and every field range check out. A power cut during erase or
 * programming can only damage the page being written, so the other page still
 * holds the previous record (RM0440 Section 5.3.5: contents are not guaranteed
 * if a reset occurs during a flash operation). If a half-written double word
 * fails ECC, the read reports it and the page counts as invalid.
 *
 * The joint zero is NOT stored: the encoder is single-turn on the motor side of
 * a 20:1 gearbox, so after a power cycle the joint angle is ambiguous across
 * 20 motor turns. It is set at every power-up with the ZERO command.
 */
#ifndef CONTROL_MC_CONFIG_H
#define CONTROL_MC_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "zabka/can_protocol.h"

#define MC_CFG_MAGIC   0x434B425AUL /**< "ZBKC" little endian */
#define MC_CFG_VERSION 1U
#define MC_CFG_PAGES   2U
#define MC_CFG_RECORD_SIZE 48U /**< multiple of 8: flash programs 64-bit double words */

/** The RAM copy used at run time. */
typedef struct
{
    uint32_t seq; /**< sequence number of the record this came from (0 = none) */

    /* Set by the CONFIG command. */
    bool configured;        /**< node ID and variant have been set */
    uint8_t node_id;        /**< ZC_NODE_MIN..ZC_NODE_MAX, or ZC_NODE_SETUP if unconfigured */
    zc_variant_t variant;   /**< 170KV or 240KV */
    float gear_ratio;       /**< motor turns per joint turn, default 20 */
    bool motor_ntc_fitted;  /**< default false: I2t alone protects the motor */

    /* Set by calibration. */
    bool calibrated;
    uint8_t pole_pairs;
    int8_t enc_dir;         /**< +1: encoder counts up as the electrical angle advances */
    float enc_offset_rad;   /**< electrical angle = dir * pp * mech - offset */
    float r_phase_ohm;      /**< phase resistance (line-to-line / 2) */
    float l_phase_h;        /**< phase (synchronous) inductance */
} mc_config_t;

/** Defaults for a blank board: unconfigured, uncalibrated, setup node ID. */
void mc_config_defaults(mc_config_t *cfg);

/** Range checks shared by load and save. */
bool mc_config_valid(const mc_config_t *cfg);

/** CRC-32 (IEEE 802.3, reflected, poly 0xEDB88320, init/xorout 0xFFFFFFFF). */
uint32_t mc_crc32(const void *data, uint32_t len);

/** Serialise to / parse from the on-flash record. parse checks magic, version,
 *  size, CRC and ranges. */
void mc_config_serialize(const mc_config_t *cfg, uint32_t seq, uint8_t out[MC_CFG_RECORD_SIZE]);
bool mc_config_parse(const uint8_t in[MC_CFG_RECORD_SIZE], mc_config_t *cfg);

/** Flash access supplied by board/ (or a fake in the tests). */
typedef struct
{
    /** Read len bytes at offset of a config page. false on ECC error or bad args. */
    bool (*read)(void *ctx, uint32_t page, uint32_t offset, void *buf, uint32_t len);
    /** Erase a config page (all bytes 0xFF). */
    bool (*erase)(void *ctx, uint32_t page);
    /** Program len bytes (multiple of 8, 8-byte aligned offset) into an erased area. */
    bool (*program)(void *ctx, uint32_t page, uint32_t offset, const void *buf, uint32_t len);
    void *ctx;
} mc_flash_ops_t;

/**
 * Load the newest valid record into cfg. If neither page holds one, cfg gets
 * mc_config_defaults() and the function returns false.
 */
bool mc_config_load(const mc_flash_ops_t *ops, mc_config_t *cfg);

/**
 * Save cfg as a new record (seq + 1) on the other page, then read it back and
 * compare. On success cfg->seq is updated. Must only be called while the power
 * stage is off: erase and program stall the CPU (RM0440 Section 5.3.5).
 */
bool mc_config_save(const mc_flash_ops_t *ops, mc_config_t *cfg);

#endif /* CONTROL_MC_CONFIG_H */
