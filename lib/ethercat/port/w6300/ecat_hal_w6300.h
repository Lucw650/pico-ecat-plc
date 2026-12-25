/*
 * ecat_hal_w6300.h - HAL for the WIZnet W6300 in MACRAW mode (socket 0).
 *
 * Chip driver only; ecat_hal_w6300_pico.c provides the QSPI and the time
 * through w6300_io_t.
 */
#ifndef ECAT_HAL_W6300_H
#define ECAT_HAL_W6300_H

#include <stdint.h>
#include "ecat_hal.h"

typedef struct {
    void    *user;
    /* One QSPI frame, chip select included: instruction (without the mode
     * bits), address, dummy byte, then n > 0 data bytes. Exactly one of tx and
     * rx is not NULL.   */
    void     (*xfer)(void *user, uint8_t instr, uint16_t addr,
                     const uint8_t *tx, uint8_t *rx, uint16_t n);
    uint32_t (*time_us)(void *user);
    void     (*delay_us)(void *user, uint32_t us);
} w6300_io_t;

typedef struct {
    w6300_io_t io;
    /* diagnostics */
    uint32_t stat_tx;       /* transmitted frames (SENDOK)      */
    uint32_t stat_rx;       /* received frames, also foreign    */
} ecat_w6300_ctx_t;

/* Reset and initialise the W6300, open socket 0 in MACRAW.
 * Return 0 = ok, -1 = reset, -2 = no W6300, -3 = socket not open. */
int ecat_hal_w6300_open(ecat_hal_t *hal, ecat_w6300_ctx_t *ctx,
                        const w6300_io_t *io, const uint8_t mac[6]);

/* PHYSR: bit 0 link; with link: bit 1 = 10 Mbit, bit 2 = half duplex
 * (the opposite of the W5500) */
uint8_t ecat_hal_w6300_phy(ecat_w6300_ctx_t *c);

/* Writes and reads 1514 bytes in the TX buffer; only use right after open.
 * Return: number of bad bytes over 1000 rounds. */
uint32_t ecat_hal_w6300_memtest(ecat_w6300_ctx_t *c);

#endif
