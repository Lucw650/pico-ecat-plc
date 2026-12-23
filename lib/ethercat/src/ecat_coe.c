/*
 * ecat_coe.c - mailbox transport and CoE SDO.
 *
 * Mailbox frame:  [len 2][addr 2][chan/prio 1][type|cnt 1][payload...]
 * CoE payload:    [number|service 2][cmd 1][index 2][sub 1][data 4][...]
 */
#include <string.h>
#include "ecat_coe.h"

#define SDO_HDR   10      /* coe(2) + cmd(1) + index(2) + sub(1) + data(4) */

static void pause_us(ecat_master_t *m, uint32_t us)
{
    if (m->link.hal->delay_us)
        m->link.hal->delay_us(m->link.hal->ctx, us);
}

/* payload part of the work buffer; caller fills it, mbx_send sends it */
static uint8_t *mbx_payload(ecat_master_t *m) { return m->mbx + ECAT_MBX_HDR; }

static int mbx_check(ecat_master_t *m, int si)
{
    if (si < 0 || si >= m->slave_count) return ECAT_ERR_PARAM;
    if (!(m->slave[si].mbx_proto & ECAT_MBXPROTO_COE) || !m->slave[si].mbx_out_size)
        return ECAT_ERR_NOCOE;
    return ECAT_OK;
}

static int mbx_send(ecat_master_t *m, int si, uint8_t type, uint16_t len)
{
    ecat_slave_t *s = &m->slave[si];
    uint32_t t0;

    if (len + ECAT_MBX_HDR > s->mbx_out_size)
        return ECAT_ERR_SIZE;

    memset(m->mbx + ECAT_MBX_HDR + len, 0, s->mbx_out_size - ECAT_MBX_HDR - len);
    ecat_put16(m->mbx, len);
    ecat_put16(m->mbx + 2, 0);
    m->mbx[4] = 0;
    s->mbx_cnt = (uint8_t)((s->mbx_cnt % 7) + 1);          /* 1..7 */
    m->mbx[5] = (uint8_t)((type & 0x0F) | (s->mbx_cnt << 4));

    /* Write the whole SM0 area (the last byte triggers the mailbox).
     * WKC 0 = mailbox still full -> try again.     */
    t0 = ecat_time_us(m);
    for (;;) {
        int wkc = ecat_fpwr(m, s->station, s->mbx_out_addr, m->mbx, s->mbx_out_size);
        if (wkc == 1) return ECAT_OK;
        if (wkc < 0 && wkc != ECAT_ERR_TIMEOUT) return wkc;
        if ((uint32_t)(ecat_time_us(m) - t0) > ECAT_MBX_TIMEOUT_US)
            return ECAT_ERR_TIMEOUT;
        ecat_keepalive(m);
        pause_us(m, m->pd_active ? 50 : 200);
    }
}

/* Wait for a mailbox from the slave. *p points to the payload in m->mbx. */
static int mbx_recv(ecat_master_t *m, int si, uint8_t *type, uint8_t **p,
                    uint16_t *len, uint32_t timeout_us)
{
    ecat_slave_t *s = &m->slave[si];
    uint32_t t0 = ecat_time_us(m);

    for (;;) {
        uint8_t st = 0;
        int wkc = ecat_fprd(m, s->station, ECAT_REG_SM_STAT(1), &st, 1);
        if (wkc == 1 && (st & 0x08)) {                  /* mailbox full */
            wkc = ecat_fprd(m, s->station, s->mbx_in_addr, m->mbx, s->mbx_in_size);
            if (wkc == 1) {
                uint16_t l = ecat_get16(m->mbx);
                if (l > s->mbx_in_size - ECAT_MBX_HDR)
                    l = (uint16_t)(s->mbx_in_size - ECAT_MBX_HDR);
                *type = m->mbx[5] & 0x0F;
                *p = m->mbx + ECAT_MBX_HDR;
                *len = l;
                return ECAT_OK;
            }
        }
        if ((uint32_t)(ecat_time_us(m) - t0) > timeout_us)
            return ECAT_ERR_TIMEOUT;
        ecat_keepalive(m);
        pause_us(m, m->pd_active ? 50 : 200);
    }
}

/* Fetch old messages (e.g. emergencies) from SM1 */
static void mbx_flush(ecat_master_t *m, int si)
{
    uint8_t t, *p;
    uint16_t l;
    int n;
    for (n = 0; n < 4; n++)
        if (mbx_recv(m, si, &t, &p, &l, 0) < 0)
            break;
}

/* Wait for a CoE SDO response. Emergencies are stored along the way.
 * Return: ECAT_OK with *p to the CoE header, or an error. */
static int coe_wait(ecat_master_t *m, int si, uint8_t **p, uint16_t *len)
{
    ecat_slave_t *s = &m->slave[si];
    uint32_t t0 = ecat_time_us(m);

    for (;;) {
        uint32_t el = ecat_time_us(m) - t0;
        uint8_t type;
        uint16_t svc;
        int r;

        if (el > ECAT_MBX_TIMEOUT_US)
            return ECAT_ERR_TIMEOUT;
        r = mbx_recv(m, si, &type, p, len, ECAT_MBX_TIMEOUT_US - el);
        if (r < 0) return r;
        if (type == ECAT_MBX_ERR) return ECAT_ERR_MBX;
        if (type != ECAT_MBX_COE || *len < 2) continue;

        svc = ecat_get16(*p) >> 12;
        if (svc == COE_EMERGENCY) {
            if (*len >= 4) s->emcy_code = ecat_get16(*p + 2);
            s->emcy_count++;
            continue;
        }
        if (svc != COE_SDO_RESP && svc != COE_SDO_REQ) continue;
        if (*len < SDO_HDR) continue;
        if ((*p)[2] == 0x80) {                           /* abort */
            s->sdo_abort = ecat_get32(*p + 6);
            return ECAT_ERR_SDO_ABORT;
        }
        return ECAT_OK;
    }
}

static void sdo_hdr(uint8_t *q, uint8_t cmd, uint16_t index, uint8_t sub)
{
    memset(q, 0, SDO_HDR);
    ecat_put16(q, (uint16_t)(COE_SDO_REQ << 12));
    q[2] = cmd;
    ecat_put16(q + 3, index);
    q[5] = sub;
}

int ecat_sdo_read(ecat_master_t *m, int si, uint16_t index, uint8_t sub,
                  void *buf, size_t size, size_t *outlen)
{
    uint8_t *out = (uint8_t *)buf, *p, cmd;
    uint16_t len;
    size_t total, got, n;
    int r, toggle = 0;

    if ((r = mbx_check(m, si)) < 0) return r;
    mbx_flush(m, si);

    sdo_hdr(mbx_payload(m), 0x40, index, sub);              /* upload request */
    if ((r = mbx_send(m, si, ECAT_MBX_COE, SDO_HDR)) < 0) return r;

    for (;;) {
        if ((r = coe_wait(m, si, &p, &len)) < 0) return r;
        if (ecat_get16(p + 3) == index && p[5] == sub) break;
    }
    cmd = p[2];
    if ((cmd & 0xE0) != 0x40) return ECAT_ERR_MBX;

    if (cmd & 0x02) {                                        /* expedited */
        n = (cmd & 0x01) ? (size_t)(4 - ((cmd >> 2) & 3)) : 4;
        memcpy(out, p + 6, n < size ? n : size);
        if (outlen) *outlen = n;
        return n <= size ? ECAT_OK : ECAT_ERR_SIZE;
    }

    /* normal: 4 bytes total size, then data       */
    total = ecat_get32(p + 6);
    if (total > size) return ECAT_ERR_SIZE;
    got = (size_t)(len - SDO_HDR);
    if (got > total) got = total;
    memcpy(out, p + SDO_HDR, got);

    while (got < total) {                                    /* segmented */
        uint8_t *q = mbx_payload(m);
        memset(q, 0, SDO_HDR);
        ecat_put16(q, (uint16_t)(COE_SDO_REQ << 12));
        q[2] = (uint8_t)(0x60 | (toggle << 4));
        if ((r = mbx_send(m, si, ECAT_MBX_COE, SDO_HDR)) < 0) return r;
        if ((r = coe_wait(m, si, &p, &len)) < 0) return r;
        cmd = p[2];
        if ((cmd & 0xE0) != 0x00 || ((cmd >> 4) & 1) != toggle) return ECAT_ERR_MBX;
        n = (size_t)(len - 3);
        if (len == SDO_HDR)                                  /* <7 bytes data */
            n = (size_t)(7 - ((cmd >> 1) & 7));
        if (got + n > total) n = total - got;
        memcpy(out + got, p + 3, n);
        got += n;
        toggle ^= 1;
        if (cmd & 0x01) break;                               /* last segment    */
    }
    if (outlen) *outlen = got;
    return ECAT_OK;
}

int ecat_sdo_write(ecat_master_t *m, int si, uint16_t index, uint8_t sub,
                   const void *data, size_t len)
{
    uint8_t *q, *p;
    uint16_t plen, rlen;
    int r;

    if ((r = mbx_check(m, si)) < 0) return r;
    mbx_flush(m, si);
    q = mbx_payload(m);

    if (len == 0) return ECAT_ERR_PARAM;
    if (len <= 4) {                                          /* expedited */
        sdo_hdr(q, (uint8_t)(0x23 | ((4 - len) << 2)), index, sub);
        memcpy(q + 6, data, len);
        plen = SDO_HDR;
    } else {                                                 /* normal */
        if (SDO_HDR + len + ECAT_MBX_HDR > m->slave[si].mbx_out_size)
            return ECAT_ERR_SIZE;
        sdo_hdr(q, 0x21, index, sub);
        ecat_put32(q + 6, (uint32_t)len);
        memcpy(q + SDO_HDR, data, len);
        plen = (uint16_t)(SDO_HDR + len);
    }
    if ((r = mbx_send(m, si, ECAT_MBX_COE, plen)) < 0) return r;

    for (;;) {
        if ((r = coe_wait(m, si, &p, &rlen)) < 0) return r;
        if (ecat_get16(p + 3) == index && p[5] == sub) break;
    }
    return p[2] == 0x60 ? ECAT_OK : ECAT_ERR_MBX;
}

int ecat_sdo_write_u8(ecat_master_t *m, int s, uint16_t idx, uint8_t sub, uint8_t v)
{
    return ecat_sdo_write(m, s, idx, sub, &v, 1);
}

int ecat_sdo_write_u16(ecat_master_t *m, int s, uint16_t idx, uint8_t sub, uint16_t v)
{
    uint8_t b[2];
    ecat_put16(b, v);
    return ecat_sdo_write(m, s, idx, sub, b, 2);
}

int ecat_sdo_write_u32(ecat_master_t *m, int s, uint16_t idx, uint8_t sub, uint32_t v)
{
    uint8_t b[4];
    ecat_put32(b, v);
    return ecat_sdo_write(m, s, idx, sub, b, 4);
}

int ecat_sdo_read_uint(ecat_master_t *m, int s, uint16_t idx, uint8_t sub, uint32_t *v)
{
    uint8_t b[4] = {0, 0, 0, 0};
    size_t n = 0;
    int r = ecat_sdo_read(m, s, idx, sub, b, sizeof(b), &n);
    if (r < 0) return r;
    *v = ecat_get32(b);
    return ECAT_OK;
}

/* ------------------------------------------------------------------ */
/* non-blocking download                                              */
/* ------------------------------------------------------------------ */

enum { JOB_FLUSH, JOB_SEND, JOB_WAIT };

int ecat_sdo_job_start(ecat_master_t *m, ecat_sdo_job_t *j, int si, uint16_t index,
                       uint8_t sub, const void *data, size_t len, int expedited,
                       uint32_t timeout_us)
{
    int r;
    if ((r = mbx_check(m, si)) < 0) return r;
    if (!len || len > sizeof(j->data)) return ECAT_ERR_SIZE;
    if (ECAT_MBX_HDR + SDO_HDR + len > m->slave[si].mbx_out_size) return ECAT_ERR_SIZE;
    memset(j, 0, sizeof(*j));
    j->slave = si;
    j->index = index;
    j->sub = sub;
    j->len = (uint8_t)len;
    memcpy(j->data, data, len);
    j->expedited = (uint8_t)(expedited && len <= 4);
    j->state = JOB_FLUSH;
    j->t0 = ecat_time_us(m);
    j->timeout_us = timeout_us;
    return ECAT_OK;
}

/* Fetch one message from SM1 into m->mbx. Return 1 = fetched, 0 = none (or lost frame) */
static int job_fetch(ecat_master_t *m, ecat_slave_t *s)
{
    uint8_t st = 0;
    if (ecat_fprd(m, s->station, ECAT_REG_SM_STAT(1), &st, 1) != 1 || !(st & 0x08)) return 0;
    return ecat_fprd(m, s->station, s->mbx_in_addr, m->mbx, s->mbx_in_size) == 1;
}

/* Write the request to SM0. Return 1 = accepted by the slave */
static int job_send(ecat_master_t *m, ecat_slave_t *s, ecat_sdo_job_t *j)
{
    uint8_t *q = mbx_payload(m);
    uint16_t len = SDO_HDR;

    memset(m->mbx, 0, s->mbx_out_size);
    if (j->expedited) {
        sdo_hdr(q, (uint8_t)(0x23 | ((4 - j->len) << 2)), j->index, j->sub);
        memcpy(q + 6, j->data, j->len);
    } else {
        sdo_hdr(q, 0x21, j->index, j->sub);
        ecat_put32(q + 6, j->len);
        memcpy(q + SDO_HDR, j->data, j->len);
        len = (uint16_t)(SDO_HDR + j->len);
    }
    /* same counter on a retry: a slave that already has it ignores the copy */
    if (!j->cnt) j->cnt = s->mbx_cnt = (uint8_t)((s->mbx_cnt % 7) + 1);
    ecat_put16(m->mbx, len);
    m->mbx[5] = (uint8_t)(ECAT_MBX_COE | (j->cnt << 4));
    return ecat_fpwr(m, s->station, s->mbx_out_addr, m->mbx, s->mbx_out_size) == 1;
}

/* Reply in m->mbx. Return 1 = done, 0 = not for this job, <0 = error */
static int job_reply(ecat_master_t *m, ecat_slave_t *s, ecat_sdo_job_t *j)
{
    const uint8_t *p = m->mbx + ECAT_MBX_HDR;
    uint16_t len = ecat_get16(m->mbx), svc;
    uint8_t type = m->mbx[5] & 0x0F;

    if (type == ECAT_MBX_ERR) return ECAT_ERR_MBX;
    if (type != ECAT_MBX_COE || len < 4) return 0;
    svc = ecat_get16(p) >> 12;
    if (svc == COE_EMERGENCY) {
        s->emcy_code = ecat_get16(p + 2);
        s->emcy_count++;
        return 0;
    }
    if ((svc != COE_SDO_RESP && svc != COE_SDO_REQ) || len < SDO_HDR) return 0;
    if (ecat_get16(p + 3) != j->index || p[5] != j->sub) return 0;
    if (p[2] == 0x80) {
        j->abort_code = s->sdo_abort = ecat_get32(p + 6);
        return ECAT_ERR_SDO_ABORT;
    }
    return p[2] == 0x60 ? 1 : ECAT_ERR_MBX;
}

int ecat_sdo_job_step(ecat_master_t *m, ecat_sdo_job_t *j)
{
    ecat_slave_t *s = &m->slave[j->slave];
    int r = 0;

    switch (j->state) {
    case JOB_FLUSH:                         /* old messages first (emergencies) */
        if (!job_fetch(m, s)) j->state = JOB_SEND;
        break;
    case JOB_SEND:                          /* mailbox still full: again next cycle */
        if (job_send(m, s, j)) j->state = JOB_WAIT;
        break;
    default:
        if (job_fetch(m, s)) r = job_reply(m, s, j);
        break;
    }
    if (!r && (uint32_t)(ecat_time_us(m) - j->t0) > j->timeout_us)
        return ECAT_ERR_TIMEOUT;
    return r;
}

/* ------------------------------------------------------------------ */
/* PDO mapping                                                        */
/* ------------------------------------------------------------------ */

static int read_assign(ecat_master_t *m, int si, uint16_t assign,
                       ecat_pdo_entry_t *ent, uint8_t *count, uint16_t *bytes)
{
    uint32_t n_pdo, pdo, n_ent, v;
    uint32_t bitpos = 0;
    unsigned a, e;
    int r;

    *count = 0;
    *bytes = 0;
    if ((r = ecat_sdo_read_uint(m, si, assign, 0, &n_pdo)) < 0) {
        /* object does not exist (e.g. terminal with inputs only): no PDOs */
        if (r == ECAT_ERR_SDO_ABORT &&
            (m->slave[si].sdo_abort == 0x06020000u || m->slave[si].sdo_abort == 0x06090011u))
            return ECAT_OK;
        return r;
    }
    for (a = 1; a <= n_pdo; a++) {
        if ((r = ecat_sdo_read_uint(m, si, assign, (uint8_t)a, &pdo)) < 0) {
            /* older Beckhoff terminals (EL4002): 0x1C13:00 = 1 but sub 1
             * does not exist -> skip this assignment    */
            if (r == ECAT_ERR_SDO_ABORT &&
                (m->slave[si].sdo_abort == 0x06020000u || m->slave[si].sdo_abort == 0x06090011u))
                continue;
            return r;
        }
        if ((r = ecat_sdo_read_uint(m, si, (uint16_t)pdo, 0, &n_ent)) < 0) return r;
        for (e = 1; e <= n_ent; e++) {
            if ((r = ecat_sdo_read_uint(m, si, (uint16_t)pdo, (uint8_t)e, &v)) < 0) return r;
            if (*count < ECAT_MAX_PDO_ENTRIES) {
                ecat_pdo_entry_t *pe = &ent[(*count)++];
                pe->index  = (uint16_t)(v >> 16);
                pe->sub    = (uint8_t)(v >> 8);
                pe->bits   = (uint8_t)v;
                pe->bitoff = (uint16_t)bitpos;
            }   /* more entries: only count the bits (size stays correct)    */
            bitpos += (uint8_t)v;
        }
    }
    *bytes = (uint16_t)((bitpos + 7) / 8);
    return ECAT_OK;
}

int ecat_read_pdo_mapping(ecat_master_t *m, int si)
{
    ecat_slave_t *s;
    int r;
    if ((r = mbx_check(m, si)) < 0) return r;
    s = &m->slave[si];
    if ((r = read_assign(m, si, 0x1C12, s->out_entries, &s->n_out, &s->out_bytes)) < 0) return r;
    return read_assign(m, si, 0x1C13, s->in_entries, &s->n_in, &s->in_bytes);
}

int ecat_write_pdo_mapping(ecat_master_t *m, int si, uint16_t assign_idx,
                           uint16_t pdo_idx, const uint32_t *entries, int n)
{
    int r, k;
    if ((r = ecat_sdo_write_u8(m, si, assign_idx, 0, 0)) < 0) return r;
    if ((r = ecat_sdo_write_u8(m, si, pdo_idx, 0, 0)) < 0) return r;
    for (k = 0; k < n; k++)
        if ((r = ecat_sdo_write_u32(m, si, pdo_idx, (uint8_t)(k + 1), entries[k])) < 0) return r;
    if ((r = ecat_sdo_write_u8(m, si, pdo_idx, 0, (uint8_t)n)) < 0) return r;
    if ((r = ecat_sdo_write_u16(m, si, assign_idx, 1, pdo_idx)) < 0) return r;
    return ecat_sdo_write_u8(m, si, assign_idx, 0, 1);
}
