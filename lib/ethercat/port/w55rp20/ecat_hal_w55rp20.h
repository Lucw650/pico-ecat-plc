/*
 * ecat_hal_w55rp20.h - HAL for the WIZnet W55RP20 (RP2040 + W5500 in one SiP).
 *
 * The internal W5500 is connected to GPIOs that do not map to the hardware SPI
 * of the RP2040; hence a small PIO SPI. On top of it the generic
 * W5500 MACRAW driver (ecat_hal_w5500.c, in this folder) is used.
 *
 * Internal connections (WIZnet-PICO-C, wizchip_spi.h):
 *   CS = GPIO20, SCK = GPIO21, MISO = GPIO22, MOSI = GPIO23,
 *   INT = GPIO24 (not used), RST = GPIO25
 *
 * Requires pico-sdk. Tested on hardware with 1 axis (16-12-2026).
 */
#ifndef ECAT_HAL_W55RP20_H
#define ECAT_HAL_W55RP20_H

#include <stdint.h>
#include "ecat_hal.h"
#include "ecat_hal_w5500.h"

/* Default: the W55RP20. For an external W5500 on another RP2040/RP2350 board the
 * build defines all of them; W55RP20_PIN_INT -1 = not connected (not used). */
#ifndef W55RP20_PIN_CS
#define W55RP20_PIN_CS    20
#define W55RP20_PIN_SCK   21
#define W55RP20_PIN_MISO  22
#define W55RP20_PIN_MOSI  23
#define W55RP20_PIN_INT   24
#define W55RP20_PIN_RST   25
#endif

/* Reset the W5500, start the PIO SPI (spi_hz, e.g. 15625000; the actual clock
 * is clk_sys / (4 * n) and never higher than requested), open the MACRAW socket.
 * The MAC address is derived from the unique ID of the flash (locally
 * administered). Return 0 = ok, <0 = error. */
int ecat_hal_w55rp20_open(ecat_hal_t *hal, uint32_t spi_hz);

/* Actual SPI clock in Hz              */
uint32_t ecat_hal_w55rp20_spi_hz(void);

/* Diagnostics after a failed open (-2); do not use the HAL any further after it.
 * probe: reads VERSIONR at spi_hz and gives the 4 received bytes; a W5500
 * answers 01 02 03 04. Return: actual clock in Hz.
 * miso_floating: 1 = MISO follows the pull-up/pull-down with CS active, so no
 * chip drives that pin.        */
uint32_t ecat_hal_w55rp20_probe(uint32_t spi_hz, uint8_t rx[4]);
int ecat_hal_w55rp20_miso_floating(void);

/* W5500 context, for diagnostics (ecat_hal_w5500_phy, _memtest, stat_*) */
ecat_w5500_ctx_t *ecat_hal_w55rp20_ctx(void);

/* 1 = Ethernet link up */
int ecat_hal_w55rp20_link(void);

#endif
