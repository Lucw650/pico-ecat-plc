/*
 * ecat_master.c - scan, SII, AL states, SM/FMMU configuration, process data.
 */
#include <string.h>
#include "ecat_master.h"
#include "ecat_coe.h"
#include "ecat_dc.h"

/* ------------------------------------------------------------------ */
/* helper functions                                                   */
/* ------------------------------------------------------------------ */

uint32_t ecat_time_us(ecat_master_t *m)
{
    return m->link.hal->time_us(m->link.hal->ctx);
}

static void pause_us(ecat_master_t *m, uint32_t us)
{
    if (m->link.hal->delay_us)
        m->link.hal->delay_us(m->link.hal->ctx, us);
}

static int brd(ecat_master_t *m, uint16_t reg, void *d, uint16_t len)
{ return ecat_dg(&m->link, ECAT_CMD_BRD, ECAT_ADDR(0, reg), d, len); }

static int bwr(ecat_master_t *m, uint16_t reg, const void *d, uint16_t len)
{
    uint8_t buf[256];
    if (len > sizeof(buf)) return ECAT_ERR_SIZE;
    memcpy(buf, d, len);
    return ecat_dg(&m->link, ECAT_CMD_BWR, ECAT_ADDR(0, reg), buf, len);
}

static int apwr(ecat_master_t *m, uint16_t pos, uint16_t reg, const void *d, uint16_t len)
{
    uint8_t buf[16];
    if (len > sizeof(buf)) return ECAT_ERR_SIZE;
    memcpy(buf, d, len);
    /* auto-increment address: slave i has ADP = -i */
    return ecat_dg(&m->link, ECAT_CMD_APWR, ECAT_ADDR((uint16_t)(0u - pos), reg), buf, len);
}

int ecat_fprd(ecat_master_t *m, uint16_t station, uint16_t reg, void *data, uint16_t len)
{
    return ecat_dg(&m->link, ECAT_CMD_FPRD, ECAT_ADDR(station, reg), data, len);
}

int ecat_fpwr(ecat_master_t *m, uint16_t station, uint16_t reg, const void *data, uint16_t len)
{
    /* ecat_dg copies the reply back; work on a copy so that
     * the caller's const data is not touched.               */
    if (len <= 64) {
        uint8_t tmp[64];
        memcpy(tmp, data, len);
        return ecat_dg(&m->link, ECAT_CMD_FPWR, ECAT_ADDR(station, reg), tmp, len);
    }
    /* large writes (mailbox): data comes back unchanged, so safe      */
    return ecat_dg(&m->link, ECAT_CMD_FPWR, ECAT_ADDR(station, reg), (void *)data, len);
}

int ecat_init(ecat_master_t *m, const ecat_hal_t *hal)
{
    if (!m) return ECAT_ERR_PARAM;
    memset(m, 0, sizeof(*m));
    return ecat_link_init(&m->link, hal);
}

/* ------------------------------------------------------------------ */
/* process data                                                       */
/* ------------------------------------------------------------------ */

static void schedule_next(ecat_master_t *m, uint32_t now)
{
    int64_t step = (int64_t)(m->dc_active ? m->dc_cycle_ns : m->cycle_us * 1000u)
                 + (m->dc_active ? m->dc_corr_ns : 0) + m->sched_frac_ns;
    m->next_pd_us += (uint32_t)(step / 1000);
    m->sched_frac_ns = (int32_t)(step % 1000);
    /* too far behind (application stood still): start over    */
    if ((int32_t)(now - m->next_pd_us) > (int32_t)m->cycle_us) {
        m->next_pd_us = now + m->cycle_us;
        m->sched_frac_ns = 0;
    }
}

int ecat_pd_exchange(ecat_master_t *m)
{
    uint32_t now = ecat_time_us(m);
    int32_t late = (int32_t)(now - m->next_pd_us);
    ecat_dgreq_t r[1 + ECAT_MAX_SLAVES];
    int8_t who[1 + ECAT_MAX_SLAVES];       /* datagram -> slave (-1 = DC) */
    uint8_t t[8];
    int n = 0, i, e, wkc = 0;

    m->last_pd_us = now;
    /* [FRMW reference time -> all slaves][LRW slave 0][LRW slave 1]...  */
    if (m->dc_inited) {
        memset(t, 0, sizeof(t));
        r[n].cmd = ECAT_CMD_FRMW;
        r[n].addr = ECAT_ADDR(m->slave[m->dc_ref].station, ECAT_REG_DC_SYSTIME);
        r[n].data = t; r[n].len = 8; r[n].wkc = 0;
        who[n++] = -1;
    }
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        uint16_t len = (uint16_t)(s->out_bytes + s->in_bytes);
        if (!len) continue;
        r[n].cmd = ECAT_CMD_LRW; r[n].addr = s->out_offset;
        r[n].data = m->iomap + s->out_offset; r[n].len = len; r[n].wkc = 0;
        who[n++] = (int8_t)i;
    }
    if (!n) {
        m->last_wkc = 0;
        if (m->pd_active) schedule_next(m, now);
        return 0;
    }

    e = ecat_dg_multi(&m->link, r, n);
    if (e < 0) {
        wkc = e;
        /* no reply: the inputs are old, so every slave counts as bad
         * (otherwise the previous, good WKC remains and no COMM_LOST follows)   */
        for (i = 0; i < n; i++) {
            if (who[i] < 0) continue;
            m->slave[who[i]].wkc_last = 0;
            m->slave[who[i]].wkc_err++;
        }
    } else {
        for (i = 0; i < n; i++) {
            if (who[i] < 0) {
                /* delay relative to the schedule, measured just before send() */
                late = (int32_t)(m->link.t_send_us - m->next_pd_us);
                if (r[i].wkc >= 1)
                    ecat_dc_update(m, ecat_get64(t), late);
            } else {
                ecat_slave_t *s = &m->slave[who[i]];
                s->wkc_last = (uint8_t)r[i].wkc;
                if (s->wkc_last != s->wkc_exp) s->wkc_err++;
                wkc += r[i].wkc;
            }
        }
    }
    m->last_wkc = wkc;
    if (m->pd_active)
        schedule_next(m, now);
    return wkc;
}

void ecat_keepalive(ecat_master_t *m)
{
    if (m->pd_active && (int32_t)(ecat_time_us(m) - m->next_pd_us) >= 0)
        ecat_pd_exchange(m);
}

void ecat_wait_cycle(ecat_master_t *m)
{
    for (;;) {
        int32_t rem = (int32_t)(m->next_pd_us - ecat_time_us(m));
        if (rem <= 0)
            return;
        /* coarse sleep, busy-wait the last ~100 µs for precision       */
        if (rem > 150 && m->link.hal->delay_us)
            m->link.hal->delay_us(m->link.hal->ctx, (uint32_t)(rem - 100));
    }
}

uint8_t *ecat_pdo_ptr(ecat_master_t *m, int slave, int dir,
                      uint16_t index, uint8_t sub, uint8_t *bits)
{
    ecat_slave_t *s;
    const ecat_pdo_entry_t *e;
    int n, i;

    if (slave < 0 || slave >= m->slave_count) return NULL;
    s = &m->slave[slave];
    e = (dir == ECAT_DIR_OUT) ? s->out_entries : s->in_entries;
    n = (dir == ECAT_DIR_OUT) ? s->n_out : s->n_in;
    for (i = 0; i < n; i++) {
        if (e[i].index == index && e[i].sub == sub) {
            if (e[i].bitoff & 7) return NULL;
            if (bits) *bits = e[i].bits;
            return m->iomap + ((dir == ECAT_DIR_OUT) ? s->out_offset : s->in_offset)
                   + e[i].bitoff / 8;
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ */
/* SII (EEPROM)                                                       */
/* ------------------------------------------------------------------ */

static int sii_wait_idle(ecat_master_t *m, uint16_t st, uint16_t *ctl)
{
    uint32_t t0 = ecat_time_us(m);
    uint8_t b[2];
    for (;;) {
        int wkc = ecat_fprd(m, st, ECAT_REG_SII_CTL, b, 2);
        if (wkc == 1) {
            *ctl = ecat_get16(b);
            if (!(*ctl & 0x8000))      /* busy */
                return ECAT_OK;
        }
        if ((uint32_t)(ecat_time_us(m) - t0) > ECAT_SII_TIMEOUT_US)
            return ECAT_ERR_SII;
        pause_us(m, 50);
    }
}

/* Read 2 words (32 bits) from word address 'addr' */
static int sii_read32(ecat_master_t *m, uint16_t st, uint16_t addr, uint32_t *out)
{
    uint8_t cmd[6], d[4];
    uint16_t ctl;
    int r, tries;

    for (tries = 0; tries < 3; tries++) {
        if ((r = sii_wait_idle(m, st, &ctl)) < 0)
            return r;
        if (ctl & 0x6000) {            /* error bits: clear */
            memset(cmd, 0, 2);
            ecat_fpwr(m, st, ECAT_REG_SII_CTL, cmd, 2);
        }
        cmd[0] = 0x00; cmd[1] = 0x01;  /* read command  */
        ecat_put16(cmd + 2, addr);
        cmd[4] = cmd[5] = 0;
        if (ecat_fpwr(m, st, ECAT_REG_SII_CTL, cmd, 6) != 1)
            continue;
        if ((r = sii_wait_idle(m, st, &ctl)) < 0)
            return r;
        if (ctl & 0x6000)
            continue;
        if (ecat_fprd(m, st, ECAT_REG_SII_DATA, d, 4) != 1)
            continue;
        *out = ecat_get32(d);
        return ECAT_OK;
    }
    return ECAT_ERR_SII;
}

/* PDO category from the SII (ETG.2010): per PDO an 8 byte header (index, number
 * of entries, SM, ...) and per entry 8 bytes (index, sub, name, type, bits, ...).
 * Only PDOs assigned to an SM count (SM 0xFF = alternative).
 * a = word address of the category header, size = length in words. */
static int sii_read_pdos(ecat_master_t *m, ecat_slave_t *s, uint16_t a,
                         uint16_t size, int out)
{
    ecat_pdo_entry_t *ent = out ? s->out_entries : s->in_entries;
    uint8_t *cnt = out ? &s->n_out : &s->n_in;
    uint16_t p = (uint16_t)(a + 2), end = (uint16_t)(a + 2 + size);
    uint32_t w0, w1, bitpos = 0;
    int r, k, n, used, smn;

    if (*cnt) bitpos = ent[*cnt - 1].bitoff + ent[*cnt - 1].bits;
    while (p + 4 <= end) {
        if ((r = sii_read32(m, s->station, p, &w0)) < 0) return r;
        n = (uint8_t)(w0 >> 16);
        smn = (uint8_t)(w0 >> 24);
        used = smn != 0xFF;
        p = (uint16_t)(p + 4);
        for (k = 0; k < n && p + 4 <= end; k++, p = (uint16_t)(p + 4)) {
            if (!used) continue;
            if ((r = sii_read32(m, s->station, p, &w0)) < 0) return r;
            if ((r = sii_read32(m, s->station, (uint16_t)(p + 2), &w1)) < 0) return r;
            if (*cnt < ECAT_MAX_PDO_ENTRIES) {
                ecat_pdo_entry_t *pe = &ent[(*cnt)++];
                pe->index  = (uint16_t)w0;
                pe->sub    = (uint8_t)(w0 >> 16);
                pe->bits   = (uint8_t)(w1 >> 8);
                pe->bitoff = (uint16_t)bitpos;
            }
            bitpos += (uint8_t)(w1 >> 8);
            if (smn < ECAT_MAX_SM)
                s->sm[smn].pdo_bits = (uint16_t)(s->sm[smn].pdo_bits + (uint8_t)(w1 >> 8));
        }
    }
    return ECAT_OK;
}

static int sii_read_slave(ecat_master_t *m, ecat_slave_t *s)
{
    uint32_t v;
    uint16_t a = SII_CAT_START;
    int r, guard;

    if ((r = sii_read32(m, s->station, SII_VENDOR, &v)) < 0) return r;
    s->vendor_id = v;
    if ((r = sii_read32(m, s->station, SII_PRODUCT, &v)) < 0) return r;
    s->product_code = v;
    if ((r = sii_read32(m, s->station, SII_REVISION, &v)) < 0) return r;
    s->revision = v;

    if ((r = sii_read32(m, s->station, SII_RXMBX_OFS, &v)) < 0) return r;
    s->mbx_out_addr = (uint16_t)v; s->mbx_out_size = (uint16_t)(v >> 16);
    if ((r = sii_read32(m, s->station, SII_TXMBX_OFS, &v)) < 0) return r;
    s->mbx_in_addr = (uint16_t)v;  s->mbx_in_size = (uint16_t)(v >> 16);
    if ((r = sii_read32(m, s->station, SII_MBX_PROTO, &v)) < 0) return r;
    s->mbx_proto = (uint16_t)v;

    /* walk through the categories: SyncManagers, and for slaves without CoE also
     * the PDOs (TXPDO/RXPDO), because those have no 0x1C12/0x1C13 */
    s->sm_count = 0;
    s->n_out = s->n_in = 0;
    for (guard = 0; guard < 64; guard++) {
        uint16_t type, size;
        if ((r = sii_read32(m, s->station, a, &v)) < 0) return r;
        type = (uint16_t)v; size = (uint16_t)(v >> 16);
        if (type == SII_CAT_END)
            break;
        if ((type & 0x7FFF) == SII_CAT_SM) {
            int k, n = size / 4;
            for (k = 0; k < n && s->sm_count < ECAT_MAX_SM; k++) {
                uint32_t w0, w1;
                uint16_t wa = (uint16_t)(a + 2 + k * 4);
                ecat_sm_info_t *sm = &s->sm[s->sm_count];
                if ((r = sii_read32(m, s->station, wa, &w0)) < 0) return r;
                if ((r = sii_read32(m, s->station, wa + 2, &w1)) < 0) return r;
                sm->addr   = (uint16_t)w0;
                sm->len    = (uint16_t)(w0 >> 16);
                sm->ctrl   = (uint8_t)w1;
                sm->enable = (uint8_t)(w1 >> 16);
                sm->type   = (uint8_t)(w1 >> 24);
                s->sm_count++;
            }
        } else if (((type & 0x7FFF) == SII_CAT_TXPDO || (type & 0x7FFF) == SII_CAT_RXPDO) &&
                   !(s->mbx_proto & ECAT_MBXPROTO_COE)) {
            if ((r = sii_read_pdos(m, s, a, size, (type & 0x7FFF) == SII_CAT_RXPDO)) < 0)
                return r;
        }
        a = (uint16_t)(a + 2 + size);
    }
    return ECAT_OK;
}

/* One byte from the SII; blk and w remember the last block of 4 bytes read    */
static int sii_byte(ecat_master_t *m, uint16_t st, uint16_t base, uint32_t ofs,
                    uint32_t *blk, uint32_t *w)
{
    int r;
    if (ofs / 4 != *blk) {
        if ((r = sii_read32(m, st, (uint16_t)(base + ofs / 4 * 2), w)) < 0) return r;
        *blk = ofs / 4;
    }
    return (int)((*w >> (8 * (ofs % 4))) & 0xFF);
}

/* Text nr (from 1) in the STRINGS category: [count] ([length] [characters])...
 * base = word address of the data, bytes = length. Without a buffer for the whole. */
static int sii_string(ecat_master_t *m, uint16_t st, uint16_t base, uint32_t bytes,
                      int nr, char *buf, int max)
{
    uint32_t blk = 0xFFFFFFFFu, w = 0, p = 1;
    int c, len, k;

    if (nr < 1 || bytes < 1) return ECAT_OK;
    if ((c = sii_byte(m, st, base, 0, &blk, &w)) < 0) return c;
    if (nr > c) return ECAT_OK;
    for (;;) {
        if (p >= bytes) return ECAT_OK;
        if ((len = sii_byte(m, st, base, p, &blk, &w)) < 0) return len;
        p++;
        if (--nr == 0) break;
        p += (uint32_t)len;
    }
    for (k = 0; k < len && k < max - 1 && p < bytes; k++, p++) {
        if ((c = sii_byte(m, st, base, p, &blk, &w)) < 0) {
            buf[0] = 0;
            return c;
        }
        buf[k] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
        buf[k + 1] = 0;
    }
    return ECAT_OK;
}

/* Find a category. *data = word address of the contents, *size = length in words.
 * Return: 0, ECAT_ERR_NOTFOUND or a read error. */
static int sii_find(ecat_master_t *m, uint16_t st, uint16_t want,
                    uint16_t *data, uint16_t *size)
{
    uint32_t v;
    uint16_t a = SII_CAT_START;
    int r, guard;

    for (guard = 0; guard < 64; guard++) {
        if ((r = sii_read32(m, st, a, &v)) < 0) return r;
        if ((uint16_t)v == SII_CAT_END)
            break;
        *data = (uint16_t)(a + 2);
        *size = (uint16_t)(v >> 16);
        if ((uint16_t)v == want)
            return ECAT_OK;
        a = (uint16_t)(a + 2 + *size);
    }
    return ECAT_ERR_NOTFOUND;
}

int ecat_read_name(ecat_master_t *m, int slave, char *type, int type_len,
                   char *name, int name_len)
{
    uint32_t gen;
    uint16_t st, str, a, size;
    int r;

    if (type && type_len > 0) type[0] = 0;
    if (name && name_len > 0) name[0] = 0;
    if (slave < 0 || slave >= m->slave_count ||
        (type && type_len < 1) || (name && name_len < 1))
        return ECAT_ERR_PARAM;
    if (m->pd_active)
        return ECAT_ERR_STATE;

    st = m->slave[slave].station;
    /* GENERAL: byte 2 = OrderIdx (type number), byte 3 = NameIdx */
    r = sii_find(m, st, SII_CAT_GENERAL, &a, &size);
    if (r == ECAT_ERR_NOTFOUND || (r == ECAT_OK && size < 2)) return ECAT_OK;
    if (r < 0) return r;
    if ((r = sii_read32(m, st, a, &gen)) < 0) return r;
    r = sii_find(m, st, SII_CAT_STRINGS, &str, &size);
    if (r == ECAT_ERR_NOTFOUND) return ECAT_OK;
    if (r < 0) return r;

    if (type && (r = sii_string(m, st, str, 2u * size, (int)((gen >> 16) & 0xFF), type, type_len)) < 0)
        return r;
    if (name && (r = sii_string(m, st, str, 2u * size, (int)(gen >> 24), name, name_len)) < 0)
        return r;
    return ECAT_OK;
}

int ecat_read_info(ecat_master_t *m, int slave, uint32_t *serial, int16_t *ebus_ma)
{
    uint32_t v;
    uint16_t st, a, size;
    int r;

    if (serial) *serial = 0;
    if (ebus_ma) *ebus_ma = 0;
    if (slave < 0 || slave >= m->slave_count)
        return ECAT_ERR_PARAM;
    if (m->pd_active)
        return ECAT_ERR_STATE;

    st = m->slave[slave].station;
    if (serial && (r = sii_read32(m, st, SII_SERIAL, serial)) < 0) return r;
    if (ebus_ma) {
        /* GENERAL: bytes 12-13 = current on the E-bus, int16 in mA */
        if ((r = sii_find(m, st, SII_CAT_GENERAL, &a, &size)) < 0) return r;
        if (size < 7) return ECAT_ERR_NOTFOUND;
        if ((r = sii_read32(m, st, (uint16_t)(a + 6), &v)) < 0) return r;
        *ebus_ma = (int16_t)(uint16_t)v;
    }
    return ECAT_OK;
}

/* ------------------------------------------------------------------ */
/* SM / FMMU                                                          */
/* ------------------------------------------------------------------ */

static int write_sm(ecat_master_t *m, ecat_slave_t *s, int n,
                    uint16_t addr, uint16_t len, uint8_t ctrl)
{
    uint8_t b[8];
    ecat_put16(b, addr);
    ecat_put16(b + 2, len);
    b[4] = ctrl;
    b[5] = 0;
    b[6] = (len > 0) ? 0x01 : 0x00;   /* activate */
    b[7] = 0;
    return ecat_fpwr(m, s->station, (uint16_t)(ECAT_REG_SM0 + 8 * n), b, 8) == 1
           ? ECAT_OK : ECAT_ERR_WKC;
}

static int write_fmmu(ecat_master_t *m, ecat_slave_t *s, int n, uint32_t log,
                      uint16_t len, uint16_t phys, uint8_t type)
{
    uint8_t b[16];
    memset(b, 0, sizeof(b));
    ecat_put32(b, log);
    ecat_put16(b + 4, len);
    b[6] = 0;            /* logical start bit */
    b[7] = 7;            /* logical stop bit  */
    ecat_put16(b + 8, phys);
    b[10] = 0;           /* physical start bit */
    b[11] = type;        /* 1 = read (inputs), 2 = write (outputs) */
    b[12] = 1;           /* activate */
    return ecat_fpwr(m, s->station, (uint16_t)(ECAT_REG_FMMU0 + 16 * n), b, 16) == 1
           ? ECAT_OK : ECAT_ERR_WKC;
}

static const ecat_sm_info_t *find_sm(const ecat_slave_t *s, uint8_t type, int *idx)
{
    int i;
    for (i = 0; i < s->sm_count; i++)
        if (s->sm[i].type == type) { if (idx) *idx = i; return &s->sm[i]; }
    return NULL;
}

static int count_sm(const ecat_slave_t *s, uint8_t type)
{
    int i, n = 0;
    for (i = 0; i < s->sm_count; i++) n += s->sm[i].type == type;
    return n;
}

/* Process data length of a direction for a slave without CoE. From the SM
 * lengths in the SII; if those are 0, from the PDOs. With more than one SM (EL2809:
 * 2 x 8 outputs) the lengths are added up. */
static uint16_t sii_pd_len(ecat_slave_t *s, uint8_t type, const ecat_pdo_entry_t *e, int n)
{
    int i, multi = count_sm(s, type) > 1;
    uint16_t len = 0;

    for (i = 0; i < s->sm_count; i++) {
        ecat_sm_info_t *sm = &s->sm[i];
        if (sm->type != type) continue;
        if (multi && !sm->len) sm->len = (uint16_t)((sm->pdo_bits + 7) / 8);
        len = (uint16_t)(len + sm->len);
    }
    if (!len && n && count_sm(s, type))
        len = (uint16_t)((e[n - 1].bitoff + e[n - 1].bits + 7) / 8);
    return len;
}

/* Several SMs of the same type (slave without CoE): configure them all. SMs with
 * adjacent addresses share one FMMU: the EL2809 only has one. */
static int map_multi_sm(ecat_master_t *m, ecat_slave_t *s, uint8_t type, uint32_t log,
                        uint8_t def_ctrl, uint8_t dir, int *fmmu)
{
    uint16_t phys = 0, len = 0;
    int i, r;

    for (i = 0; i < s->sm_count; i++) {
        const ecat_sm_info_t *sm = &s->sm[i];
        if (sm->type != type || !sm->len) continue;
        if ((r = write_sm(m, s, i, sm->addr, sm->len, sm->ctrl ? sm->ctrl : def_ctrl)) < 0) return r;
        if (len && sm->addr != phys + len) {
            if ((r = write_fmmu(m, s, (*fmmu)++, log, len, phys, dir)) < 0) return r;
            log += len;
            len = 0;
        }
        if (!len) phys = sm->addr;
        len = (uint16_t)(len + sm->len);
    }
    return len ? write_fmmu(m, s, (*fmmu)++, log, len, phys, dir) : ECAT_OK;
}

/* ------------------------------------------------------------------ */
/* AL states                                                          */
/* ------------------------------------------------------------------ */

/* Take an optional slave out of the process image: no datagram, no WKC. The
 * offsets of the other slaves stay the same. */
static void skip_slave(ecat_master_t *m, ecat_slave_t *s, int err)
{
    m->expected_wkc -= s->wkc_exp;
    s->wkc_exp = s->wkc_last = 0;
    s->out_bytes = s->in_bytes = 0;
    s->n_out = s->n_in = 0;
    s->in_op = 0;
    s->skip_err = err;
}

static int read_al(ecat_master_t *m, ecat_slave_t *s)
{
    uint8_t b[2];
    int wkc = ecat_fprd(m, s->station, ECAT_REG_ALSTAT, b, 2);
    if (wkc != 1) return wkc < 0 ? wkc : ECAT_ERR_WKC;
    s->al_status = ecat_get16(b);
    if (s->al_status & ECAT_STATE_ERROR) {
        if (ecat_fprd(m, s->station, ECAT_REG_ALSTATCODE, b, 2) == 1)
            s->al_code = ecat_get16(b);
    }
    return ECAT_OK;
}

int ecat_recover(ecat_master_t *m)
{
    uint32_t now = ecat_time_us(m);
    int i, r, n, bad = 0;

    if (!m->pd_active)
        return ECAT_ERR_STATE;
    /* act at most every ECAT_RECOVER_INTERVAL_US; otherwise return the last
     * known state (a low WKC alone is no reliable
     * sign: some slaves simply keep counting in SAFEOP)  */
    if ((uint32_t)(now - m->recover_t) < ECAT_RECOVER_INTERVAL_US) {
        for (i = 0; i < m->slave_count; i++)
            if (!m->slave[i].in_op && !m->slave[i].skip_err) bad++;
        return bad;
    }
    m->recover_t = now;

    /* fast path: one BRD on the AL status (OR of all slaves). Exactly 0x08 and
     * everyone replied -> all in OP without error.    */
    {
        uint8_t b[2] = { 0, 0 };
        n = brd(m, ECAT_REG_ALSTAT, b, 2);
        if (n == m->slave_count && (ecat_get16(b) & 0x1F) == ECAT_STATE_OP) {
            for (i = 0; i < m->slave_count; i++)
                m->slave[i].in_op = 1;
            return 0;
        }
    }

    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        uint16_t st, ctl = 0;
        uint8_t b[2];

        if (s->skip_err) continue;
        /* A failed register access (lost frame) is no reason to give
         * up: this slave counts as "not in order" and the next round
         * tries again.      */
        if ((r = read_al(m, s)) < 0) {
            m->recover_err = r; m->recover_err_slave = i;
            /* Frame came back and all slaves answer the BRD, but this one
             * does not at its station address: it lost power, address and
             * settings are gone. Only a restart of the bus helps.      */
            if (r == ECAT_ERR_WKC && n == m->slave_count)
                return ECAT_ERR_STATE;
            if (!s->in_op) bad++;
            continue;
        }
        st = s->al_status & 0x0F;
        if (st == ECAT_STATE_OP && !(s->al_status & ECAT_STATE_ERROR)) {
            s->in_op = 1;
            continue;
        }
        if (st == ECAT_STATE_INIT || st == 0x03 /* BOOT */) {
            if (!s->optional)
                return ECAT_ERR_STATE;                       /* restart needed */
            skip_slave(m, s, ECAT_ERR_STATE);                /* not for this one */
            continue;
        }
        if (s->in_op) m->recover_count++;
        s->in_op = 0;
        bad++;
        if (s->al_status & ECAT_STATE_ERROR) {
            /* Acknowledge the error and request the same state without ack bit
             * right away. That is the normal order, and needed for slaves with
             * device emulation (they copy AL control to AL status).      */
            ecat_put16(b, (uint16_t)(st | ECAT_STATE_ACK));
            if ((r = ecat_fpwr(m, s->station, ECAT_REG_ALCTL, b, 2)) != 1) {
                m->recover_err = r < 0 ? r : ECAT_ERR_WKC; m->recover_err_slave = i;
                continue;
            }
            ctl = st;
        } else if (st == ECAT_STATE_SAFEOP) {
            ctl = ECAT_STATE_OP;
        } else {
            ctl = ECAT_STATE_SAFEOP;                         /* PREOP: SM/FMMU/DC are retained  */
        }
        ecat_put16(b, ctl);
        if ((r = ecat_fpwr(m, s->station, ECAT_REG_ALCTL, b, 2)) != 1) {
            m->recover_err = r < 0 ? r : ECAT_ERR_WKC; m->recover_err_slave = i;
        }
    }
    return bad;
}

int ecat_read_states(ecat_master_t *m)
{
    int i, r, lowest = 0xFF;
    for (i = 0; i < m->slave_count; i++) {
        if ((r = read_al(m, &m->slave[i])) < 0) return r;
        if ((m->slave[i].al_status & 0x0F) < lowest)
            lowest = m->slave[i].al_status & 0x0F;
    }
    return lowest;
}

int ecat_set_state(ecat_master_t *m, int slave, uint16_t state, uint32_t timeout_us)
{
    int first = slave < 0 ? 0 : slave;
    int last  = slave < 0 ? m->slave_count - 1 : slave;
    uint32_t t0;
    int i, r;
    /* skipped slaves stay in PREOP */
    int pd = slave < 0 && (state == ECAT_STATE_SAFEOP || state == ECAT_STATE_OP);

    if (slave >= m->slave_count) return ECAT_ERR_PARAM;

    for (i = first; i <= last; i++) {
        ecat_slave_t *s = &m->slave[i];
        uint8_t b[2];
        uint16_t ctl = state;
        if (pd && s->skip_err) continue;
        if ((r = read_al(m, s)) < 0) return r;
        if (s->al_status & ECAT_STATE_ERROR)
            ctl |= ECAT_STATE_ACK;
        ecat_put16(b, ctl);
        if (ecat_fpwr(m, s->station, ECAT_REG_ALCTL, b, 2) != 1)
            return ECAT_ERR_WKC;
    }

    t0 = ecat_time_us(m);
    for (;;) {
        int done = 1, refused = 0;
        int late = (uint32_t)(ecat_time_us(m) - t0) > timeout_us;
        for (i = first; i <= last; i++) {
            ecat_slave_t *s = &m->slave[i];
            if (pd && s->skip_err) continue;
            if ((r = read_al(m, s)) < 0) return r;
            if ((s->al_status & 0x0F) != state) {
                /* an optional slave that refuses SAFEOP does not block the rest */
                if (pd && state == ECAT_STATE_SAFEOP && s->optional &&
                    (late || (s->al_status & ECAT_STATE_ERROR))) {
                    skip_slave(m, s, late ? ECAT_ERR_TIMEOUT : ECAT_ERR_STATE);
                    continue;
                }
                /* refuses OP: report it, but only after the others are there */
                if (pd && s->optional && (s->al_status & ECAT_STATE_ERROR)) {
                    refused = 1;
                    continue;
                }
                done = 0;
                if (s->al_status & ECAT_STATE_ERROR)
                    return ECAT_ERR_STATE;      /* al_code holds the reason */
            }
        }
        if (done) return refused ? ECAT_ERR_STATE : ECAT_OK;
        if (late)
            return ECAT_ERR_TIMEOUT;
        ecat_keepalive(m);
        pause_us(m, m->pd_active ? 50 : 500);
    }
}

/* ------------------------------------------------------------------ */
/* scan                                                               */
/* ------------------------------------------------------------------ */

int ecat_scan(ecat_master_t *m)
{
    uint8_t b[256];
    uint32_t t0;
    int wkc, i, r;

    m->slave_count = 0;
    m->aliases_read = 0;
    m->pd_active = 0;
    m->iomap_size = 0;
    m->dc_inited = 0;
    m->dc_active = 0;

    b[0] = 0;
    wkc = brd(m, ECAT_REG_TYPE, b, 1);
    if (wkc < 0) return wkc;
    if (wkc == 0) return ECAT_ERR_NOSLAVES;
    if (wkc > ECAT_MAX_SLAVES) return ECAT_ERR_SIZE;
    m->slave_count = wkc;

    /* everything to INIT (with error ack), clear FMMU/SM, DC off, SII to ECAT */
    ecat_put16(b, ECAT_STATE_INIT | ECAT_STATE_ACK);
    bwr(m, ECAT_REG_ALCTL, b, 2);
    memset(b, 0, sizeof(b));
    bwr(m, ECAT_REG_FMMU0, b, 256);
    bwr(m, ECAT_REG_SM0, b, 128);
    bwr(m, ECAT_REG_DC_SYNCACT, b, 1);
    bwr(m, ECAT_REG_SII_CFG, b, 1);

    t0 = ecat_time_us(m);
    for (;;) {
        b[0] = b[1] = 0;
        /* BRD = OR of all slaves: only 0x01 when everyone is in INIT   */
        if (brd(m, ECAT_REG_ALSTAT, b, 2) == m->slave_count && (b[0] & 0x0F) == ECAT_STATE_INIT)
            break;
        if ((uint32_t)(ecat_time_us(m) - t0) > ECAT_STATE_TIMEOUT_US)
            return ECAT_ERR_STATE;
        pause_us(m, 1000);
    }

    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        memset(s, 0, sizeof(*s));
        s->station = (uint16_t)(ECAT_STATION_BASE + i);
        ecat_put16(b, s->station);
        if (apwr(m, (uint16_t)i, ECAT_REG_STADR, b, 2) != 1)
            return ECAT_ERR_WKC;
    }

    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        if ((r = sii_read_slave(m, s)) < 0)
            return r;

        if (s->mbx_out_size && s->mbx_in_size) {
            if (s->mbx_out_size > ECAT_MBX_MAX || s->mbx_in_size > ECAT_MBX_MAX)
                return ECAT_ERR_SIZE;
            if ((r = write_sm(m, s, 0, s->mbx_out_addr, s->mbx_out_size, 0x26)) < 0) return r;
            if ((r = write_sm(m, s, 1, s->mbx_in_addr,  s->mbx_in_size,  0x22)) < 0) return r;
        }
    }

    if ((r = ecat_set_state(m, -1, ECAT_STATE_PREOP, ECAT_STATE_TIMEOUT_US)) < 0)
        return r;
    return m->slave_count;
}

/* ------------------------------------------------------------------ */
/* process image                                                      */
/* ------------------------------------------------------------------ */

int ecat_config_map(ecat_master_t *m)
{
    uint16_t ofs = 0;
    int i, r;

    m->expected_wkc = 0;

    /* 1. determine the PDO layout per slave */
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        if (s->mbx_proto & ECAT_MBXPROTO_COE) {
            if ((r = ecat_read_pdo_mapping(m, i)) < 0) {
                if (!s->optional) return r;
                skip_slave(m, s, r);
            }
        } else {
            /* no CoE: SM lengths from SII; if that is 0, the PDOs from the
             * SII (entries already read by ecat_scan) */
            s->out_bytes = sii_pd_len(s, ECAT_SM_PD_OUT, s->out_entries, s->n_out);
            s->in_bytes  = sii_pd_len(s, ECAT_SM_PD_IN, s->in_entries, s->n_in);
        }
    }

    /* 2. layout contiguous per slave [out][in]: one datagram per slave,
     *    so one WKC per slave. Frame: 12 bytes header per datagram.  */
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        s->out_offset = ofs;
        s->in_offset  = (uint16_t)(ofs + s->out_bytes);
        ofs = (uint16_t)(ofs + s->out_bytes + s->in_bytes);
        s->wkc_exp = (uint8_t)((s->out_bytes ? 2 : 0) + (s->in_bytes ? 1 : 0));
        s->wkc_last = 0;
        s->wkc_err = 0;
    }
    if (ofs > ECAT_IOMAP_MAX ||
        (uint32_t)ofs + 12u * (m->slave_count + 1u) + 8u > ECAT_DG_MAX_DATA)
        return ECAT_ERR_SIZE;
    m->iomap_size = ofs;
    memset(m->iomap, 0, sizeof(m->iomap));

    /* 3. SM2/SM3 and FMMUs */
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        int smi, fmmu = 0;
        int coe = s->mbx_proto & ECAT_MBXPROTO_COE;
        const ecat_sm_info_t *sm;

        if (s->out_bytes && !coe && !s->out_phys && count_sm(s, ECAT_SM_PD_OUT) > 1) {
            if ((r = map_multi_sm(m, s, ECAT_SM_PD_OUT, s->out_offset, 0x64, 2, &fmmu)) < 0) return r;
            m->expected_wkc += 2;
        } else if (s->out_bytes) {
            if (!(sm = find_sm(s, ECAT_SM_PD_OUT, &smi))) return ECAT_ERR_SII;
            if (s->out_phys)                                /* Digital I/O, see ecat_master.h */
                r = write_sm(m, s, smi, (uint16_t)(s->out_phys + s->out_bytes - 1), 1, 0x44);
            else
                r = write_sm(m, s, smi, sm->addr, s->out_bytes, sm->ctrl ? sm->ctrl : 0x64);
            if (r < 0) return r;
            if ((r = write_fmmu(m, s, fmmu++, s->out_offset, s->out_bytes,
                                s->out_phys ? s->out_phys : sm->addr, 2)) < 0) return r;
            m->expected_wkc += 2;
        }
        if (s->in_bytes && !coe && count_sm(s, ECAT_SM_PD_IN) > 1) {
            if ((r = map_multi_sm(m, s, ECAT_SM_PD_IN, s->in_offset, 0x20, 1, &fmmu)) < 0) return r;
            m->expected_wkc += 1;
        } else if (s->in_bytes) {
            if (!(sm = find_sm(s, ECAT_SM_PD_IN, &smi))) return ECAT_ERR_SII;
            if ((r = write_sm(m, s, smi, sm->addr, s->in_bytes, sm->ctrl ? sm->ctrl : 0x20)) < 0) return r;
            if ((r = write_fmmu(m, s, fmmu++, s->in_offset, s->in_bytes, sm->addr, 1)) < 0) return r;
            m->expected_wkc += 1;
        }
        /* unused PD SM: address from the SII, length 0, not active. Older
         * Beckhoff terminals (EL4002) refuse SAFEOP (0x001E) if SM3 is empty. */
        if (!s->out_bytes && (sm = find_sm(s, ECAT_SM_PD_OUT, &smi)) && sm->addr)
            if ((r = write_sm(m, s, smi, sm->addr, 0, sm->ctrl ? sm->ctrl : 0x64)) < 0) return r;
        if (!s->in_bytes && (sm = find_sm(s, ECAT_SM_PD_IN, &smi)) && sm->addr)
            if ((r = write_sm(m, s, smi, sm->addr, 0, sm->ctrl ? sm->ctrl : 0x20)) < 0) return r;
    }

    /* DC: start SYNC0 on all configured slaves before SAFEOP       */
    if ((r = ecat_dc_activate(m)) < 0)
        return r;

    return ecat_set_state(m, -1, ECAT_STATE_SAFEOP, ECAT_STATE_TIMEOUT_US);
}

int ecat_start_op(ecat_master_t *m, uint32_t cycle_us)
{
    int r;
    if (m->dc_active)
        m->cycle_us = (m->dc_cycle_ns + 500u) / 1000u;    /* cycle = SYNC0  */
    else
        m->cycle_us = cycle_us ? cycle_us : 1000;
    m->next_pd_us = ecat_time_us(m);
    m->sched_frac_ns = 0;
    m->pd_active = 1;

    if (m->dc_active) {
        /* lock the phase first, only then request OP  */
        if ((r = ecat_dc_lock(m, 3000000u)) < 0)
            return r;
    } else {
        ecat_pd_exchange(m);
    }
    {
        int r2 = ecat_set_state(m, -1, ECAT_STATE_OP, ECAT_STATE_TIMEOUT_US), i;
        /* in SAFEOP slaves accept no outputs (lower WKC): only let the counters
         * count from OP on         */
        for (i = 0; i < m->slave_count; i++) {
            m->slave[i].wkc_err = 0;
            m->slave[i].in_op = (r2 == ECAT_OK && !m->slave[i].skip_err);
        }
        return r2;
    }
}

/* Request a state while the cycle keeps running (SYNC0 and process data
 * keep coming), wait until everyone is there or timeout. */
static void step_down(ecat_master_t *m, uint16_t state, uint32_t timeout_us)
{
    uint8_t b[2];
    uint32_t t0 = ecat_time_us(m), n = 0;
    ecat_put16(b, state);
    bwr(m, ECAT_REG_ALCTL, b, 2);
    while ((uint32_t)(ecat_time_us(m) - t0) < timeout_us) {
        ecat_wait_cycle(m);
        ecat_pd_exchange(m);
        /* check the state every 10 cycles; then continue for another 10 cycles */
        if (++n % 10 == 0) {
            int low = ecat_read_states(m), i, hi = 0;
            for (i = 0; i < m->slave_count; i++)
                if ((m->slave[i].al_status & 0x0F) > hi) hi = m->slave[i].al_status & 0x0F;
            if (low >= 0 && hi <= state)
                break;
        }
    }
    for (n = 0; n < 10; n++) {
        ecat_wait_cycle(m);
        ecat_pd_exchange(m);
    }
}

int ecat_stop(ecat_master_t *m)
{
    int r;
    /* Shut down cleanly: a drive in OP that suddenly gets no more frames/SYNC
     * reports a synchronisation error (e.g. 603F = 0x8700). */
    if (m->pd_active) {
        step_down(m, ECAT_STATE_SAFEOP, 500000);
        step_down(m, ECAT_STATE_PREOP, 500000);
    }
    r = ecat_set_state(m, -1, ECAT_STATE_INIT, ECAT_STATE_TIMEOUT_US);
    m->pd_active = 0;
    ecat_dc_disable(m);
    return r;
}
