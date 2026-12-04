/**
 * @file as5047p.h
 * @brief AS5047P magnetic encoder: SPI frame encoding/decoding, command
 *        pipelining, error handling and multi-turn counting. No hardware access;
 *        board/ moves the 16-bit frames over SPI3.
 *
 * All references: ams AS5047P datasheet v2-00 (2021-Jul-22), docs/datasheets/.
 *  - SPI mode 1 (CPOL = 0, CPHA = 1), up to 10 MHz, 16-bit frames, MSB first
 *    ("SPI Interface", Figure 11).
 *  - Command frame: bit 15 PARC (even parity of bits 14:0), bit 14 R/W
 *    (1 = read), bits 13:0 address (Figure 13).
 *  - Read data frame: bit 15 PARD (even parity of bits 14:0), bit 14 EF (error
 *    in the previous command frame), bits 13:0 data (Figure 14).
 *  - The data for a read command arrives in the NEXT frame (Figure 15), so the
 *    driver keeps track of which register each received frame belongs to.
 *  - ERRFL (0x0001) is cleared by reading it (Figure 19).
 */
#ifndef CONTROL_AS5047P_H
#define CONTROL_AS5047P_H

#include <stdbool.h>
#include <stdint.h>

/* Volatile registers (Figure 18). */
#define AS5047P_REG_NOP      0x0000U
#define AS5047P_REG_ERRFL    0x0001U
#define AS5047P_REG_DIAAGC   0x3FFCU
#define AS5047P_REG_MAG      0x3FFDU
#define AS5047P_REG_ANGLEUNC 0x3FFEU
#define AS5047P_REG_ANGLECOM 0x3FFFU

/* Frame fields (Figures 13 and 14). */
#define AS5047P_PARITY    0x8000U
#define AS5047P_READ      0x4000U /**< command frame R/W bit */
#define AS5047P_EF        0x4000U /**< read data frame error flag */
#define AS5047P_DATA_MASK 0x3FFFU

/* ERRFL bits (Figure 19). */
#define AS5047P_ERRFL_PARERR  0x0004U
#define AS5047P_ERRFL_INVCOMM 0x0002U
#define AS5047P_ERRFL_FRERR   0x0001U

/* DIAAGC bits (Figure 21). */
#define AS5047P_DIAAGC_MAGL 0x0800U /**< field too weak */
#define AS5047P_DIAAGC_MAGH 0x0400U /**< field too strong */
#define AS5047P_DIAAGC_COF  0x0200U /**< CORDIC overflow */
#define AS5047P_DIAAGC_LF   0x0100U /**< offset compensation finished */

/** Bad frames in a row before the encoder counts as failed (0.5 ms at 20 kHz). */
#define AS5047P_MAX_CONSECUTIVE_BAD 10U
/** Filtered bad-frame fraction above which the encoder counts as failed (5 %). */
#define AS5047P_MAX_BAD_RATE 0.05f
/** Read DIAAGC instead of the angle once every this many frames (50 ms). */
#define AS5047P_DIAG_PERIOD 1000U
/** COF or MAGL on this many DIAAGC reads in a row counts as failed. */
#define AS5047P_MAX_DIAG_BAD 3U

/** @return true if the 16-bit word has an even number of 1 bits. */
bool as5047p_parity_even(uint16_t word);

/** Read command for a register, with PARC set so the frame has even parity. */
uint16_t as5047p_read_command(uint16_t addr);

typedef struct
{
    /* Pipeline: which register the next received frame answers. */
    uint16_t answer_reg;  /**< register asked for by the previous command */
    uint16_t sent_reg;    /**< register asked for by the command just sent */
    bool answer_valid;    /**< false until one command has been sent */
    bool errfl_pending;   /**< an EF was seen: read ERRFL to clear it */
    uint32_t diag_countdown;

    /* Angle. */
    uint16_t raw;   /**< last good ANGLECOM, 0..16383 */
    int32_t turns;  /**< whole mechanical turns since init */
    bool have_angle;

    /* Diagnostics. */
    uint32_t consecutive_bad;
    float bad_rate; /**< low-pass of the bad-frame fraction, tau = 256 frames */
    uint32_t bad_total;
    uint32_t frames;
    uint16_t last_diag;
    uint16_t last_errfl;
    uint32_t diag_bad_count;
} mc_encoder_t;

void mc_encoder_init(mc_encoder_t *enc);

/** The command word to send in the next transfer. Call exactly once per transfer. */
uint16_t mc_encoder_next_command(mc_encoder_t *enc);

/**
 * Feed the frame received during that transfer.
 * @param xfer_ok false if the SPI transfer itself timed out.
 * @return true if this frame carried a new, valid angle (enc->raw updated).
 */
bool mc_encoder_on_frame(mc_encoder_t *enc, uint16_t frame, bool xfer_ok);

/** Encoder no longer trustworthy: too many bad frames or bad diagnostics. */
bool mc_encoder_failed(const mc_encoder_t *enc);

/** Mechanical angle of the last good frame, rad in [0, 2*pi). */
float mc_encoder_angle(const mc_encoder_t *enc);

/** Multi-turn mechanical position: turns * 2*pi + angle (rad). */
float mc_encoder_position(const mc_encoder_t *enc);

#endif /* CONTROL_AS5047P_H */
