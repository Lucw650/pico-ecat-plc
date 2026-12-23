/*
 * ecat_hal_w5500.h - HAL for the WIZnet W5500 in MACRAW mode (socket 0).
 *
 * Internal driver of the W55RP20 port: ecat_hal_w55rp20.c provides the PIO SPI,
 * chip select and time through w5500_io_t.
 */
#ifndef ECAT_HAL_W5500_H
#define ECAT_HAL_W5500_H

#include <stdint.h>
#include "ecat_hal.h"

typedef struct {
    void    *user;
    void     (*cs)(void *user, int active);                 /* 1 = CS low (select)  */
    void     (*spi_write)(void *user, const uint8_t *d, uint16_t n);
    void     (*spi_read)(void *user, uint8_t *d, uint16_t n);
    uint32_t (*time_us)(void *user);
    void     (*delay_us)(void *user, uint32_t us);          /* may be NULL */
} w5500_io_t;

typedef struct {
    w5500_io_t io;
    /* diagnostics */
    uint32_t stat_tx;       /* transmitted frames (SENDOK)      */
    uint32_t stat_rx;       /* received frames, also foreign    */
    uint16_t last_type;     /* ethertype of the last frame      */
} ecat_w5500_ctx_t;

/* Reset and initialise the W5500, open socket 0 in MACRAW.
 * mac: MAC address used as source.
 * Return 0 = ok, <0 = error (no chip / socket not open).   */
int ecat_hal_w5500_open(ecat_hal_t *hal, ecat_w5500_ctx_t *ctx,
                        const w5500_io_t *io, const uint8_t mac[6]);

/* 1 = link up (PHYCFGR) */
int ecat_hal_w5500_link(ecat_w5500_ctx_t *ctx);

/* PHYCFGR: bit 0 link, bit 1 100 Mbit, bit 2 full duplex */
uint8_t ecat_hal_w5500_phy(ecat_w5500_ctx_t *c);

/* Writes and reads 1514 bytes in the TX buffer; only use right after open.
 * Return: number of bad bytes over 1000 rounds (1 to 2 s). */
uint32_t ecat_hal_w5500_memtest(ecat_w5500_ctx_t *c);

#endif
