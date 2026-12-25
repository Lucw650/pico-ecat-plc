/*
 * ecat_hal_w6300_pico.h - PIO QSPI glue for the W6300-EVB-Pico2 (RP2350 + W6300).
 *
 * Connections on the board (docs.wiznet.io, w6300-evb-pico2):
 *   INT = GPIO15 (not used), CS = GPIO16, SCLK = GPIO17,
 *   IO0..IO3 = GPIO18..21, RST = GPIO22
 *
 * Requires pico-sdk. NOT yet tested on hardware.
 */
#ifndef ECAT_HAL_W6300_PICO_H
#define ECAT_HAL_W6300_PICO_H

#include <stdint.h>
#include "ecat_hal.h"
#include "ecat_hal_w6300.h"

#define W6300_PIN_INT   15
#define W6300_PIN_CS    16
#define W6300_PIN_SCLK  17
#define W6300_PIN_IO0   18      /* IO1..IO3 on the next 3 GPIOs */
#define W6300_PIN_RST   22

/* Reset the W6300, start the PIO QSPI (the actual clock is clk_sys / (4 * n) and
 * never higher than requested), open the MACRAW socket.
 * Return 0 = ok, <0 = error, see ecat_hal_w6300_open. */
int ecat_hal_w6300_pico_open(ecat_hal_t *hal, uint32_t sclk_hz);

/* Actual QSPI clock in Hz */
uint32_t ecat_hal_w6300_pico_hz(void);

/* W6300 context, for diagnostics */
ecat_w6300_ctx_t *ecat_hal_w6300_pico_ctx(void);

#endif
