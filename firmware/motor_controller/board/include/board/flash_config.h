/**
 * @file flash_config.h
 * @brief The two config pages (62 and 63, 0x0801F000) as mc_flash_ops_t.
 */
#ifndef BOARD_FLASH_CONFIG_H
#define BOARD_FLASH_CONFIG_H

#include <stdbool.h>

#include "control/mc_config.h"

extern const mc_flash_ops_t board_flash_config_ops;

/** From NMI_Handler: if the NMI is a flash double-ECC error inside the config
 *  pages, clear it, mark the read as failed and return true. */
bool board_flash_config_nmi(void);

#endif /* BOARD_FLASH_CONFIG_H */
