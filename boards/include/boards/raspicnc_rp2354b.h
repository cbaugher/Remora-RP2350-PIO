/*
 * pico-sdk board header for RasPiCNC controller boards built on the RP2354B
 * (RP2350B 80-pin package with 2 MB of in-package flash, no external QSPI
 * flash): RP23-SV-P, RP23-PP2-E.
 *
 * Board-specific pins (SPI, LED, ...) live in boards/<board>/board.cmake;
 * this header only describes the chip.  No default UART/I2C/SPI/LED pins are
 * defined on purpose — every GPIO is in use on these boards.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

// -----------------------------------------------------
// NOTE: THIS HEADER IS ALSO INCLUDED BY ASSEMBLER SO
//       SHOULD ONLY CONSIST OF PREPROCESSOR DIRECTIVES
// -----------------------------------------------------

#ifndef _BOARDS_RASPICNC_RP2354B_H
#define _BOARDS_RASPICNC_RP2354B_H

pico_board_cmake_set(PICO_PLATFORM, rp2350)

#define RASPICNC_RP2354B

// RP2350B package (48 GPIOs)
#define PICO_RP2350A 0

// --- FLASH (in-package, 2 MB) ---
#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1

#ifndef PICO_FLASH_SPI_CLKDIV
#define PICO_FLASH_SPI_CLKDIV 2
#endif

pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (2 * 1024 * 1024))
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024)
#endif

pico_board_cmake_set_default(PICO_RP2350_A2_SUPPORTED, 1)
#ifndef PICO_RP2350_A2_SUPPORTED
#define PICO_RP2350_A2_SUPPORTED 1
#endif

#endif
