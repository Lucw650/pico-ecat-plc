/*
 * ecat_hal_w6300.c - W6300 MACRAW implementation of ecat_hal_t.
 *
 * Same approach as ecat_hal_w5500.c: MACRAW on socket 0, MAC filter off so that
 * the returning frames are received. Other registers, another SPI frame, and
 * the network settings are locked after a reset.
 * Registers: W6300 datasheet V1.0.2, checked against WIZnet's ioLibrary.
 *
 * NOT yet tested on hardware.
 */
#include <string.h>
#include "ecat_hal_w6300.h"

/* instruction: MOD[7:6] (added by the io layer) RWB[5] BSB[4:0] */
#define BSB_COMMON   0x00
#define BSB_SREG(s)  ((uint8_t)(((s) << 2) + 1))
#define BSB_S0_REG   BSB_SREG(0)
#define BSB_S0_TX    0x02
#define BSB_S0_RX    0x03
#define RWB_WRITE    0x20

/* common registers */
#define W_CIDR0      0x0000     /* 0x61 */
#define W_CIDR2      0x0004     /* 0x11 = W6300 */
#define W_SYCR0      0x2004     /* 0x00 = software reset */
#define W_PHYSR      0x3000
#define W_SHAR       0x4120
#define W_CHPLCKR    0x41F4
#define W_NETLCKR    0x41F5
#define CHPLCKR_UNLOCK 0xCE
#define NETLCKR_UNLOCK 0x3A

/* socket registers */
#define Sn_MR        0x0000
#define Sn_CR        0x0010
#define Sn_IR        0x0020     /* read only, clear through Sn_IRCLR */
#define Sn_IRCLR     0x0028
#define Sn_SR        0x0030
#define Sn_TX_BSR    0x0200
#define Sn_TX_FSR    0x0204
#define Sn_TX_WR     0x020C
#define Sn_RX_BSR    0x0220
#define Sn_RX_RSR    0x0224
#define Sn_RX_RD     0x0228

#define SN_MR_MACRAW 0x07
#define SN_CR_OPEN   0x01
#define SN_CR_CLOSE  0x10
#define SN_CR_SEND   0x20
#define SN_CR_RECV   0x40
#define SN_SR_MACRAW 0x42
#define SN_IR_SENDOK 0x10

#define TIMEOUT_US   10000u

/* ---------------- low level ---------------- */

static void rd(ecat_w6300_ctx_t *c, uint8_t bsb, uint16_t a, uint8_t *d, uint16_t n)
{ c->io.xfer(c->io.user, bsb, a, NULL, d, n); }

static void wr(ecat_w6300_ctx_t *c, uint8_t bsb, uint16_t a, const uint8_t *d, uint16_t n)
{ c->io.xfer(c->io.user, bsb | RWB_WRITE, a, d, NULL, n); }

static uint8_t rd8(ecat_w6300_ctx_t *c, uint8_t bsb, uint16_t a)
{ uint8_t v; rd(c, bsb, a, &v, 1); return v; }

static void wr8(ecat_w6300_ctx_t *c, uint8_t bsb, uint16_t a, uint8_t v)
{ wr(c, bsb, a, &v, 1); }

static uint16_t rd16(ecat_w6300_ctx_t *c, uint16_t a)
{ uint8_t b[2]; rd(c, BSB_S0_REG, a, b, 2); return (uint16_t)((b[0] << 8) | b[1]); }

static void wr16(ecat_w6300_ctx_t *c, uint16_t a, uint16_t v)
{ uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v }; wr(c, BSB_S0_REG, a, b, 2); }

/* FSR/RSR can change while being read: read until twice the same        */
static uint16_t rd16_stable(ecat_w6300_ctx_t *c, uint16_t a)
{
    uint16_t v1, v2 = rd16(c, a);
    do { v1 = v2; v2 = rd16(c, a); } while (v1 != v2);
    return v1;
}

static uint32_t now(ecat_w6300_ctx_t *c) { return c->io.time_us(c->io.user); }

/* Return 0 = ok, -1 = the chip does not accept the command */
static int sock_cmd(ecat_w6300_ctx_t *c, uint8_t cmd)
{
    uint32_t t0 = now(c);
    wr8(c, BSB_S0_REG, Sn_CR, cmd);
    while (rd8(c, BSB_S0_REG, Sn_CR) != 0)
        if ((uint32_t)(now(c) - t0) > TIMEOUT_US)
            return -1;
    return 0;
}

static int sock_open(ecat_w6300_ctx_t *c)
{
    wr8(c, BSB_S0_REG, Sn_MR, SN_MR_MACRAW);         /* MF=0: receive everything */
    if (sock_cmd(c, SN_CR_OPEN) < 0)
        return -1;
    return rd8(c, BSB_S0_REG, Sn_SR) == SN_SR_MACRAW ? 0 : -1;
}

/* ---------------- HAL functions ---------------- */

static int w_send(void *vc, const uint8_t *frame, uint16_t len)
{
    ecat_w6300_ctx_t *c = (ecat_w6300_ctx_t *)vc;
    uint32_t t0 = now(c);
    uint16_t ptr;

    while (rd16_stable(c, Sn_TX_FSR) < len)
        if ((uint32_t)(now(c) - t0) > TIMEOUT_US)
            return -1;
    ptr = rd16(c, Sn_TX_WR);
    /* address wraps automatically within the TX buffer */
    wr(c, BSB_S0_TX, ptr, frame, len);
    wr16(c, Sn_TX_WR, (uint16_t)(ptr + len));
    if (sock_cmd(c, SN_CR_SEND) < 0)
        return -1;

    t0 = now(c);
    while (!(rd8(c, BSB_S0_REG, Sn_IR) & SN_IR_SENDOK))
        if ((uint32_t)(now(c) - t0) > TIMEOUT_US)
            return -1;
    wr8(c, BSB_S0_REG, Sn_IRCLR, SN_IR_SENDOK);
    c->stat_tx++;
    return 0;
}

static int w_recv(void *vc, uint8_t *buf, uint16_t maxlen, uint32_t timeout_us)
{
    ecat_w6300_ctx_t *c = (ecat_w6300_ctx_t *)vc;
    uint32_t t0 = now(c);
    uint16_t ptr, plen, dlen;
    uint8_t hdr[2];

    while (rd16_stable(c, Sn_RX_RSR) == 0)
        if ((uint32_t)(now(c) - t0) >= timeout_us)
            return 0;

    ptr = rd16(c, Sn_RX_RD);
    rd(c, BSB_S0_RX, ptr, hdr, 2);                  /* MACRAW: 2 byte length */
    plen = (uint16_t)((hdr[0] << 8) | hdr[1]);      /* including these 2 bytes */
    if (plen <= 2) {
        /* corrupt: restart the socket */
        if (sock_cmd(c, SN_CR_CLOSE) < 0 || sock_open(c) < 0)
            return -1;
        return 0;
    }
    dlen = (uint16_t)(plen - 2);
    if (dlen <= maxlen)
        rd(c, BSB_S0_RX, (uint16_t)(ptr + 2), buf, dlen);
    c->stat_rx++;

    wr16(c, Sn_RX_RD, (uint16_t)(ptr + plen));
    if (sock_cmd(c, SN_CR_RECV) < 0)
        return -1;
    return (dlen <= maxlen) ? (int)dlen : 0;        /* too large: discard  */
}

static uint32_t w_time_us(void *vc) { return now((ecat_w6300_ctx_t *)vc); }

static void w_delay_us(void *vc, uint32_t us)
{
    ecat_w6300_ctx_t *c = (ecat_w6300_ctx_t *)vc;
    c->io.delay_us(c->io.user, us);
}

uint8_t ecat_hal_w6300_phy(ecat_w6300_ctx_t *c)
{
    return rd8(c, BSB_COMMON, W_PHYSR);
}

uint32_t ecat_hal_w6300_memtest(ecat_w6300_ctx_t *c)
{
    static uint8_t b[1514];
    uint32_t bad = 0, x;
    unsigned round, i;

    for (round = 0; round < 1000; round++) {
        x = 0x12345678u + round;
        for (i = 0; i < sizeof(b); i++) { x = x * 1664525u + 1013904223u; b[i] = (uint8_t)(x >> 24); }
        wr(c, BSB_S0_TX, 0, b, sizeof(b));
        memset(b, 0, sizeof(b));
        rd(c, BSB_S0_TX, 0, b, sizeof(b));
        x = 0x12345678u + round;
        for (i = 0; i < sizeof(b); i++) { x = x * 1664525u + 1013904223u; bad += b[i] != (uint8_t)(x >> 24); }
    }
    return bad;
}

static int chip_present(ecat_w6300_ctx_t *c)
{
    return rd8(c, BSB_COMMON, W_CIDR0) == 0x61 && rd8(c, BSB_COMMON, W_CIDR2) == 0x11;
}

static int wait_chip(ecat_w6300_ctx_t *c)
{
    uint32_t t0 = now(c);
    while (!chip_present(c))
        if ((uint32_t)(now(c) - t0) > 100000u)
            return -1;
    return 0;
}

int ecat_hal_w6300_open(ecat_hal_t *hal, ecat_w6300_ctx_t *c,
                        const w6300_io_t *io, const uint8_t mac[6])
{
    uint8_t chk[6];
    int s;

    memset(hal, 0, sizeof(*hal));
    memset(c, 0, sizeof(*c));
    c->io = *io;

    if (wait_chip(c) < 0)
        return -2;                                   /* no W6300   */
    wr8(c, BSB_COMMON, W_CHPLCKR, CHPLCKR_UNLOCK);
    wr8(c, BSB_COMMON, W_SYCR0, 0x00);
    w_delay_us(c, 65000);                            /* stable after at most 60.3 ms */
    if (wait_chip(c) < 0)
        return -1;

    wr8(c, BSB_COMMON, W_NETLCKR, NETLCKR_UNLOCK);
    wr(c, BSB_COMMON, W_SHAR, mac, 6);
    rd(c, BSB_COMMON, W_SHAR, chk, 6);
    if (memcmp(chk, mac, 6) != 0)
        return -1;                                   /* writing does not work */

    /* 16 KB for socket 0. The chip has 32 KB, but the datasheet contradicts
     * itself about more than 16 KB RX; this is plenty. First the others to 0:
     * the total may never be too large. */
    for (s = 7; s >= 0; s--) {
        wr8(c, BSB_SREG(s), Sn_RX_BSR, s == 0 ? 16 : 0);
        wr8(c, BSB_SREG(s), Sn_TX_BSR, s == 0 ? 16 : 0);
    }
    if (sock_open(c) < 0)
        return -3;

    memcpy(hal->mac, mac, 6);
    /* Source MAC of the frames different from SHAR, see ecat_hal_w5500.c. */
    hal->mac[0] ^= 0x04;
    hal->ctx      = c;
    hal->send     = w_send;
    hal->recv     = w_recv;
    hal->time_us  = w_time_us;
    hal->delay_us = w_delay_us;
    return 0;
}
