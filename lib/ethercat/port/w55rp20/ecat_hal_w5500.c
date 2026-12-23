/*
 * ecat_hal_w5500.c - W5500 MACRAW implementation of ecat_hal_t.
 *
 * MACRAW is only available on socket 0. All 16 KB of TX/RX buffer
 * is given to socket 0. The MAC filter (MFEN) is off so that the
 * returning broadcast frames are received. The W5500 does not return its
 * own transmitted frames, so no extra filtering is needed.
 *
 * Tested on a W55RP20 with 1 axis (shuttle test, 16-12-2026).
 */
#include <string.h>
#include "ecat_hal_w5500.h"

/* SPI control byte: BSB[7:3] RWB[2] OM[1:0] (00 = variable length)  */
#define BSB_COMMON   0x00
#define BSB_S0_REG   0x01
#define BSB_S0_TX    0x02
#define BSB_S0_RX    0x03
#define RWB_WRITE    0x04

/* common registers */
#define W_MR         0x0000
#define W_SHAR       0x0009
#define W_PHYCFGR    0x002E
#define W_VERSIONR   0x0039

/* socket registers */
#define Sn_MR        0x0000
#define Sn_CR        0x0001
#define Sn_IR        0x0002
#define Sn_SR        0x0003
#define Sn_RXBUF     0x001E
#define Sn_TXBUF     0x001F
#define Sn_TX_FSR    0x0020
#define Sn_TX_WR     0x0024
#define Sn_RX_RSR    0x0026
#define Sn_RX_RD     0x0028

#define MR_RST       0x80
#define SN_MR_MACRAW 0x04
#define SN_CR_OPEN   0x01
#define SN_CR_CLOSE  0x10
#define SN_CR_SEND   0x20
#define SN_CR_RECV   0x40
#define SN_SR_MACRAW 0x42
#define SN_IR_SENDOK 0x10

/* ---------------- low level SPI ---------------- */

static void w_xfer(ecat_w5500_ctx_t *c, uint16_t addr, uint8_t bsb, int write,
                   uint8_t *data, uint16_t n)
{
    uint8_t hdr[3];
    hdr[0] = (uint8_t)(addr >> 8);
    hdr[1] = (uint8_t)addr;
    hdr[2] = (uint8_t)((bsb << 3) | (write ? RWB_WRITE : 0));
    c->io.cs(c->io.user, 1);
    c->io.spi_write(c->io.user, hdr, 3);
    if (write) c->io.spi_write(c->io.user, data, n);
    else       c->io.spi_read(c->io.user, data, n);
    c->io.cs(c->io.user, 0);
}

static uint8_t rd8(ecat_w5500_ctx_t *c, uint8_t bsb, uint16_t a)
{ uint8_t v; w_xfer(c, a, bsb, 0, &v, 1); return v; }

static void wr8(ecat_w5500_ctx_t *c, uint8_t bsb, uint16_t a, uint8_t v)
{ w_xfer(c, a, bsb, 1, &v, 1); }

static uint16_t rd16(ecat_w5500_ctx_t *c, uint8_t bsb, uint16_t a)
{ uint8_t b[2]; w_xfer(c, a, bsb, 0, b, 2); return (uint16_t)((b[0] << 8) | b[1]); }

static void wr16(ecat_w5500_ctx_t *c, uint8_t bsb, uint16_t a, uint16_t v)
{ uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v }; w_xfer(c, a, bsb, 1, b, 2); }

/* FSR/RSR can change while being read: read until twice the same        */
static uint16_t rd16_stable(ecat_w5500_ctx_t *c, uint16_t a)
{
    uint16_t v1, v2 = rd16(c, BSB_S0_REG, a);
    do { v1 = v2; v2 = rd16(c, BSB_S0_REG, a); } while (v1 != v2);
    return v1;
}

static void sock_cmd(ecat_w5500_ctx_t *c, uint8_t cmd)
{
    wr8(c, BSB_S0_REG, Sn_CR, cmd);
    while (rd8(c, BSB_S0_REG, Sn_CR) != 0)
        ;
}

/* ---------------- HAL functions ---------------- */

static int w_send(void *vc, const uint8_t *frame, uint16_t len)
{
    ecat_w5500_ctx_t *c = (ecat_w5500_ctx_t *)vc;
    uint32_t t0 = c->io.time_us(c->io.user);
    uint16_t ptr;

    while (rd16_stable(c, Sn_TX_FSR) < len) {
        if ((uint32_t)(c->io.time_us(c->io.user) - t0) > 10000u)
            return -1;
    }
    ptr = rd16(c, BSB_S0_REG, Sn_TX_WR);
    /* address wraps automatically within the TX buffer */
    w_xfer(c, ptr, BSB_S0_TX, 1, (uint8_t *)frame, len);
    wr16(c, BSB_S0_REG, Sn_TX_WR, (uint16_t)(ptr + len));
    sock_cmd(c, SN_CR_SEND);

    t0 = c->io.time_us(c->io.user);
    while (!(rd8(c, BSB_S0_REG, Sn_IR) & SN_IR_SENDOK)) {
        if ((uint32_t)(c->io.time_us(c->io.user) - t0) > 10000u)
            return -1;
    }
    wr8(c, BSB_S0_REG, Sn_IR, SN_IR_SENDOK);
    c->stat_tx++;
    return 0;
}

static int w_recv(void *vc, uint8_t *buf, uint16_t maxlen, uint32_t timeout_us)
{
    ecat_w5500_ctx_t *c = (ecat_w5500_ctx_t *)vc;
    uint32_t t0 = c->io.time_us(c->io.user);
    uint16_t ptr, plen, dlen;
    uint8_t hdr[2];

    while (rd16_stable(c, Sn_RX_RSR) == 0) {
        if ((uint32_t)(c->io.time_us(c->io.user) - t0) >= timeout_us)
            return 0;
    }

    ptr = rd16(c, BSB_S0_REG, Sn_RX_RD);
    w_xfer(c, ptr, BSB_S0_RX, 0, hdr, 2);           /* MACRAW: 2 byte length */
    plen = (uint16_t)((hdr[0] << 8) | hdr[1]);      /* including these 2 bytes */
    if (plen < 2) {
        /* corrupt: restart the socket */
        sock_cmd(c, SN_CR_CLOSE);
        wr8(c, BSB_S0_REG, Sn_MR, SN_MR_MACRAW);
        sock_cmd(c, SN_CR_OPEN);
        return 0;
    }
    dlen = (uint16_t)(plen - 2);
    if (dlen <= maxlen)
        w_xfer(c, (uint16_t)(ptr + 2), BSB_S0_RX, 0, buf, dlen);
    c->stat_rx++;
    if (dlen >= 14 && dlen <= maxlen)
        c->last_type = (uint16_t)((buf[12] << 8) | buf[13]);

    wr16(c, BSB_S0_REG, Sn_RX_RD, (uint16_t)(ptr + plen));
    sock_cmd(c, SN_CR_RECV);
    return (dlen <= maxlen) ? (int)dlen : 0;        /* too large: discard  */
}

static uint32_t w_time_us(void *vc)
{
    ecat_w5500_ctx_t *c = (ecat_w5500_ctx_t *)vc;
    return c->io.time_us(c->io.user);
}

static void w_delay_us(void *vc, uint32_t us)
{
    ecat_w5500_ctx_t *c = (ecat_w5500_ctx_t *)vc;
    if (c->io.delay_us) c->io.delay_us(c->io.user, us);
}

int ecat_hal_w5500_link(ecat_w5500_ctx_t *c)
{
    return rd8(c, BSB_COMMON, W_PHYCFGR) & 0x01;
}

uint8_t ecat_hal_w5500_phy(ecat_w5500_ctx_t *c)
{
    return rd8(c, BSB_COMMON, W_PHYCFGR);
}

uint32_t ecat_hal_w5500_memtest(ecat_w5500_ctx_t *c)
{
    static uint8_t b[1514];
    uint32_t bad = 0, x;
    unsigned round, i;

    for (round = 0; round < 1000; round++) {
        x = 0x12345678u + round;
        for (i = 0; i < sizeof(b); i++) { x = x * 1664525u + 1013904223u; b[i] = (uint8_t)(x >> 24); }
        w_xfer(c, 0, BSB_S0_TX, 1, b, sizeof(b));
        memset(b, 0, sizeof(b));
        w_xfer(c, 0, BSB_S0_TX, 0, b, sizeof(b));
        x = 0x12345678u + round;
        for (i = 0; i < sizeof(b); i++) { x = x * 1664525u + 1013904223u; bad += b[i] != (uint8_t)(x >> 24); }
    }
    return bad;
}

int ecat_hal_w5500_open(ecat_hal_t *hal, ecat_w5500_ctx_t *c,
                        const w5500_io_t *io, const uint8_t mac[6])
{
    uint32_t t0;
    int s;

    memset(hal, 0, sizeof(*hal));
    memset(c, 0, sizeof(*c));
    c->io = *io;
    c->io.cs(c->io.user, 0);

    wr8(c, BSB_COMMON, W_MR, MR_RST);
    w_delay_us(c, 5000);            /* the registers are not valid during the reset   */
    t0 = io->time_us(io->user);
    while (rd8(c, BSB_COMMON, W_MR) & MR_RST)
        if ((uint32_t)(io->time_us(io->user) - t0) > 100000u)
            return -1;

    t0 = io->time_us(io->user);
    while (rd8(c, BSB_COMMON, W_VERSIONR) != 0x04)
        if ((uint32_t)(io->time_us(io->user) - t0) > 100000u)
            return -2;                               /* no W5500   */

    w_xfer(c, W_SHAR, BSB_COMMON, 1, (uint8_t *)mac, 6);

    /* 16 KB for socket 0, 0 for the rest  */
    for (s = 0; s < 8; s++) {
        uint8_t bsb = (uint8_t)((s << 2) + 1);
        wr8(c, bsb, Sn_RXBUF, s == 0 ? 16 : 0);
        wr8(c, bsb, Sn_TXBUF, s == 0 ? 16 : 0);
    }

    wr8(c, BSB_S0_REG, Sn_MR, SN_MR_MACRAW);         /* MFEN=0: receive everything */
    sock_cmd(c, SN_CR_OPEN);
    if (rd8(c, BSB_S0_REG, Sn_SR) != SN_SR_MACRAW)
        return -3;

    memcpy(hal->mac, mac, 6);
    /* Source MAC of the frames different from SHAR. The first ESC sets bit 1 of
     * the first byte; with 02:... the address stays the same and the reply
     * comes back with the W5500's own address as source. Then nothing came in
     * on the hardware; with another address it did.   */
    hal->mac[0] ^= 0x04;
    hal->ctx      = c;
    hal->send     = w_send;
    hal->recv     = w_recv;
    hal->time_us  = w_time_us;
    hal->delay_us = w_delay_us;
    return 0;
}
