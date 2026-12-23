/*
 * ecat_frame.c - datagram layer.
 */
#include <string.h>
#include "ecat_frame.h"

#define ETH_HDR   14
#define ECAT_HDR  2
#define DG_HDR    10
#define DG_WKC    2
#define ETH_MIN   60

int ecat_link_init(ecat_link_t *l, const ecat_hal_t *hal)
{
    if (!l || !hal || !hal->send || !hal->recv || !hal->time_us)
        return ECAT_ERR_PARAM;
    memset(l, 0, sizeof(*l));
    l->hal = hal;
    l->rx_timeout_us = ECAT_RX_TIMEOUT_US;
    return ECAT_OK;
}

/* Build a frame with n datagrams. Return: frame length, or 0 if too large. */
static uint16_t build_frame(ecat_link_t *l, uint8_t idx, const ecat_dgreq_t *r, int n)
{
    uint8_t *f = l->tx;
    uint16_t pos = ETH_HDR + ECAT_HDR, total;
    int i;

    memset(f, 0xFF, 6);                         /* dst: broadcast */
    memcpy(f + 6, l->hal->mac, 6);              /* src            */
    f[12] = ECAT_ETHERTYPE >> 8;
    f[13] = ECAT_ETHERTYPE & 0xFF;

    for (i = 0; i < n; i++) {
        uint8_t *d = f + pos;
        if (pos + DG_HDR + r[i].len + DG_WKC > ECAT_FRAME_MAX)
            return 0;
        d[0] = r[i].cmd;
        d[1] = idx;
        ecat_put32(d + 2, r[i].addr);
        /* bit 15 = "more": another datagram follows  */
        ecat_put16(d + 6, (uint16_t)((r[i].len & 0x07FF) | (i < n - 1 ? 0x8000 : 0)));
        ecat_put16(d + 8, 0);                    /* IRQ */
        if (r[i].data && r[i].len)
            memcpy(d + DG_HDR, r[i].data, r[i].len);
        else
            memset(d + DG_HDR, 0, r[i].len);
        ecat_put16(d + DG_HDR + r[i].len, 0);    /* WKC */
        pos = (uint16_t)(pos + DG_HDR + r[i].len + DG_WKC);
    }
    ecat_put16(f + ETH_HDR, (uint16_t)((pos - ETH_HDR - ECAT_HDR) | (1u << 12)));

    total = pos;
    if (total < ETH_MIN) {
        memset(f + total, 0, ETH_MIN - total);
        total = ETH_MIN;
    }
    return total;
}

/* Check whether the received frame is the reply and copy the data back       */
/* idx0..idx0+nidx-1: indexes of all attempts of this request. A reply
 * to an earlier attempt is just as valid (same datagrams).   */
static int parse_frame(ecat_link_t *l, int rlen, uint8_t idx0, int nidx, ecat_dgreq_t *r, int n)
{
    const uint8_t *f = l->rx;
    int pos = ETH_HDR + ECAT_HDR, i;

    if (rlen < ETH_HDR + ECAT_HDR + DG_HDR + DG_WKC)
        return 0;
    if (f[12] != (ECAT_ETHERTYPE >> 8) || f[13] != (ECAT_ETHERTYPE & 0xFF))
        return 0;
    /* validate everything first, only then copy  */
    for (i = 0; i < n; i++) {
        const uint8_t *d = f + pos;
        if (pos + DG_HDR + r[i].len + DG_WKC > rlen) return 0;
        if (d[0] != r[i].cmd || (uint8_t)(d[1] - idx0) >= nidx) return 0;
        if ((ecat_get16(d + 6) & 0x07FF) != r[i].len) return 0;
        pos += DG_HDR + r[i].len + DG_WKC;
    }
    pos = ETH_HDR + ECAT_HDR;
    for (i = 0; i < n; i++) {
        const uint8_t *d = f + pos;
        if (r[i].data && r[i].len)
            memcpy(r[i].data, d + DG_HDR, r[i].len);
        r[i].wkc = ecat_get16(d + DG_HDR + r[i].len);
        pos += DG_HDR + r[i].len + DG_WKC;
    }
    return 1;
}

int ecat_dg_multi(ecat_link_t *l, ecat_dgreq_t *r, int n)
{
    const ecat_hal_t *h = l->hal;
    int attempt;

    if (n < 1) return ECAT_ERR_PARAM;

    uint8_t idx0 = l->idx;

    for (attempt = 0; attempt < ECAT_RETRIES; attempt++) {
        uint8_t idx = l->idx++;
        uint16_t len = build_frame(l, idx, r, n);
        uint32_t t0;

        if (!len)
            return ECAT_ERR_SIZE;
        l->t_send_us = h->time_us(h->ctx);
        l->t_sent[idx & 7] = l->t_send_us;
        if (h->send(h->ctx, l->tx, len) < 0)
            return ECAT_ERR_HAL;
        l->stat_tx++;
        t0 = h->time_us(h->ctx);

        for (;;) {
            uint32_t el = h->time_us(h->ctx) - t0;
            int rl;
            if (el >= l->rx_timeout_us)
                break;
            rl = h->recv(h->ctx, l->rx, sizeof(l->rx), l->rx_timeout_us - el);
            if (rl < 0)
                return ECAT_ERR_HAL;
            if (rl > 0 && parse_frame(l, rl, idx0, attempt + 1, r, n)) {
                uint32_t rtt = h->time_us(h->ctx) - l->t_send_us;
                static const uint32_t lim[5] = { 100, 250, 500, 1000, 2000 };
                int b = 0;
                while (b < 5 && rtt >= lim[b]) b++;
                l->rtt_hist[b]++;
                if (rtt > l->rtt_max_us) l->rtt_max_us = rtt;
                return ECAT_OK;
            }
            /* EtherCAT reply with an older index: came too late    */
            if (rl > ETH_HDR + ECAT_HDR + 1 && l->rx[12] == (ECAT_ETHERTYPE >> 8) &&
                l->rx[13] == (ECAT_ETHERTYPE & 0xFF)) {
                uint8_t oi = l->rx[ETH_HDR + ECAT_HDR + 1];
                uint8_t age = (uint8_t)(idx - oi);
                if (age > attempt && age < 8) {
                    uint32_t late = h->time_us(h->ctx) - l->t_sent[oi & 7];
                    l->stat_stale++;
                    if (late > l->stale_max_us) l->stale_max_us = late;
                }
            }
        }
        l->stat_timeout++;
    }
    return ECAT_ERR_TIMEOUT;
}

int ecat_dg(ecat_link_t *l, uint8_t cmd, uint32_t addr, void *data, uint16_t len)
{
    ecat_dgreq_t r;
    int e;
    if (len > ECAT_DG_MAX_DATA)
        return ECAT_ERR_SIZE;
    r.cmd = cmd; r.addr = addr; r.data = data; r.len = len; r.wkc = 0;
    e = ecat_dg_multi(l, &r, 1);
    return e < 0 ? e : r.wkc;
}

const char *ecat_strerror(int err)
{
    switch (err) {
    case ECAT_OK:            return "ok";
    case ECAT_ERR_TIMEOUT:   return "timeout";
    case ECAT_ERR_WKC:       return "wrong working counter";
    case ECAT_ERR_PARAM:     return "invalid parameter";
    case ECAT_ERR_NOSLAVES:  return "no slaves found";
    case ECAT_ERR_SII:       return "SII/EEPROM error";
    case ECAT_ERR_STATE:     return "state transition failed";
    case ECAT_ERR_MBX:       return "mailbox error";
    case ECAT_ERR_SDO_ABORT: return "SDO abort";
    case ECAT_ERR_SIZE:      return "too large";
    case ECAT_ERR_HAL:       return "HAL/network error";
    case ECAT_ERR_NOCOE:     return "slave does not support CoE";
    case ECAT_ERR_NOTFOUND:  return "not found";
    case ECAT_ERR_DC:        return "DC synchronisation failed";
    case ECAT_ERR_ALIAS_DUP: return "duplicate Alias ID";
    case ECAT_ERR_ALIAS_RANGE: return "Alias ID outside 1..255";
    default:                 return "unknown error";
    }
}
