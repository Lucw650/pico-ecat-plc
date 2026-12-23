/*
 * sim_hal.c - simulated EtherCAT bus as ecat_hal_t, to test the stack
 * without hardware. Emulates per slave: ESC register memory,
 * AP/FP/B/LRW datagrams, FMMUs, AL states, SII, CoE SDO (expedited,
 * normal, segmented upload) and a simple CiA402 drive in PP mode.
 */
#define _POSIX_C_SOURCE 199309L
#include <string.h>
#include <stdio.h>
#include <time.h>
#include "sim_hal.h"
#include "ecat_proto.h"

#define MEM       0x2000
#define MBX_OUT   0x1000
#define MBX_IN    0x1080
#define MBX_SIZE  48            /* small, so that segmented upload is tested  */
#define SM2_ADDR  0x1100
#define SM3_ADDR  0x1400
#define OD_MAX    96

typedef struct { uint16_t idx; uint8_t sub; uint8_t size; uint32_t val; } od_t;

typedef struct {
    uint8_t  mem[MEM];
    uint16_t sii[256];
    od_t     od[OD_MAX];
    int      n_od;
    uint8_t  mbx_cnt;
    /* drive */
    int32_t  pos, target;
    /* DC clock: local time = real + real*ppm/1e6 + base; system = local + 0x0920 + adj   */
    int32_t  ppm;
    int64_t  base, adj;
    uint16_t sw;
    uint16_t prev_cw;
    int      moving;
    int      homing;            /* mode 6 running                        */
    int      home_fail;         /* homing ends with an error (bit 13)    */
    int      coasts;            /* times the power went off while moving */
    int      fault;             /* drive in Fault (603F = 0x8700) */
    int      ferr;              /* force following error bit 13    */
    int      io;                /* digital I/O module without mailbox (DI = DO) */
    int      io_reject;         /* reject every n-th write to SM2 (0 = never)         */
    uint32_t io_writes;
    int      do_blocks;         /* output terminal: number of 1-byte SMs        */
    int      refuse;            /* see sim_refuse_* in sim_hal.h                */
    int      op_reads;          /* OP only after this many reads of AL status   */
    int      op_wait;
    int      sdo_mute;          /* carry out SDOs but send no reply */
    uint8_t  dl[8];             /* data of the last normal download */
    uint32_t dl_len;
} sim_slave_t;

static sim_slave_t S[SIM_MAX_SLAVES];
/* output register of the pins: 0x0152 = 0xFF00 -> IO16..31    */
static int io_out(const sim_slave_t *s)
{
    return s->mem[0x0152] == 0x00 && s->mem[0x0153] == 0xFF ? 0x0F02 : 0x0F00;
}
static int n_slaves;
static uint8_t resp[1600];
static int resp_len;
static uint32_t sim_lrw_count;
static const char devname[] = "SimDrive CiA402 test servo with a long name";

/* ---------------- OD ---------------- */
static od_t *od_find(sim_slave_t *s, uint16_t idx, uint8_t sub)
{
    int i;
    for (i = 0; i < s->n_od; i++)
        if (s->od[i].idx == idx && s->od[i].sub == sub) return &s->od[i];
    return NULL;
}
static void od_add(sim_slave_t *s, uint16_t idx, uint8_t sub, uint8_t size, uint32_t v)
{
    od_t *o = &s->od[s->n_od++];
    o->idx = idx; o->sub = sub; o->size = size; o->val = v;
}
static uint32_t od_get(sim_slave_t *s, uint16_t idx, uint8_t sub)
{
    od_t *o = od_find(s, idx, sub);
    return o ? o->val : 0;
}

/* bits in the PDO mapping of a direction */
static int pdo_bits(sim_slave_t *s, uint16_t assign)
{
    int a, e, bits = 0;
    for (a = 1; a <= (int)od_get(s, assign, 0); a++) {
        uint16_t pdo = (uint16_t)od_get(s, assign, (uint8_t)a);
        for (e = 1; e <= (int)od_get(s, pdo, 0); e++)
            bits += od_get(s, pdo, (uint8_t)e) & 0xFF;
    }
    return bits;
}
/* byte offset of an object in a direction, -1 = not mapped     */
static int pdo_off(sim_slave_t *s, uint16_t assign, uint16_t idx)
{
    int a, e, bits = 0;
    for (a = 1; a <= (int)od_get(s, assign, 0); a++) {
        uint16_t pdo = (uint16_t)od_get(s, assign, (uint8_t)a);
        for (e = 1; e <= (int)od_get(s, pdo, 0); e++) {
            uint32_t v = od_get(s, pdo, (uint8_t)e);
            if ((v >> 16) == idx) return bits / 8;
            bits += v & 0xFF;
        }
    }
    return -1;
}

/* ---------------- mailbox / CoE ---------------- */
static int seg_pos, seg_toggle;

static void mbx_reply(sim_slave_t *s, const uint8_t *coe, uint16_t len)
{
    uint8_t *o = s->mem + MBX_IN;
    if (s->sdo_mute) return;
    memset(o, 0, MBX_SIZE);
    ecat_put16(o, len);
    s->mbx_cnt = (uint8_t)((s->mbx_cnt % 7) + 1);
    o[5] = (uint8_t)(ECAT_MBX_COE | (s->mbx_cnt << 4));
    memcpy(o + 6, coe, len);
    s->mem[0x080D] |= 0x08;                     /* SM1 full */
}

static void sdo_abort(sim_slave_t *s, uint16_t idx, uint8_t sub, uint32_t code)
{
    uint8_t r[10];
    ecat_put16(r, COE_SDO_REQ << 12);
    r[2] = 0x80; ecat_put16(r + 3, idx); r[5] = sub; ecat_put32(r + 6, code);
    mbx_reply(s, r, 10);
}

static void handle_mbx(sim_slave_t *s)
{
    uint8_t *in = s->mem + MBX_OUT, *c = in + 6, r[MBX_SIZE];
    uint8_t cmd = c[2];
    uint16_t idx = ecat_get16(c + 3);
    uint8_t sub = c[5];
    od_t *o;

    if ((in[5] & 0x0F) != ECAT_MBX_COE) return;
    memset(r, 0, sizeof(r));
    ecat_put16(r, COE_SDO_RESP << 12);

    if (cmd == 0x40) {                                  /* upload */
        if (idx == 0x1008 && sub == 0) {
            uint16_t n = sizeof(devname) - 1, first = MBX_SIZE - 6 - 10;
            r[2] = 0x41; ecat_put16(r + 3, idx); r[5] = sub; ecat_put32(r + 6, n);
            memcpy(r + 10, devname, first);
            seg_pos = first; seg_toggle = 0;
            mbx_reply(s, r, (uint16_t)(10 + first));
            return;
        }
        if (!(o = od_find(s, idx, sub))) { sdo_abort(s, idx, sub, 0x06020000); return; }
        r[2] = (uint8_t)(0x43 | ((4 - o->size) << 2));
        ecat_put16(r + 3, idx); r[5] = sub; ecat_put32(r + 6, o->val);
        mbx_reply(s, r, 10);
    } else if ((cmd & 0xEF) == 0x60) {                  /* upload segment */
        int toggle = (cmd >> 4) & 1, n = (int)sizeof(devname) - 1 - seg_pos, max = MBX_SIZE - 6 - 3;
        if (toggle != seg_toggle) { sdo_abort(s, 0, 0, 0x05030000); return; }
        if (n > max) n = max;
        r[2] = (uint8_t)((toggle << 4) | ((seg_pos + n >= (int)sizeof(devname) - 1) ? 1 : 0));
        if (n < 7) r[2] |= (uint8_t)((7 - n) << 1);
        memcpy(r + 3, devname + seg_pos, n);
        seg_pos += n; seg_toggle ^= 1;
        mbx_reply(s, r, (uint16_t)(n < 7 ? 10 : 3 + n));
    } else if ((cmd & 0xE3) == 0x23) {                  /* expedited download */
        if (!(o = od_find(s, idx, sub))) { sdo_abort(s, idx, sub, 0x06020000); return; }
        o->val = ecat_get32(c + 6);
        if (o->size < 4) o->val &= (1u << (o->size * 8)) - 1;
        r[2] = 0x60; ecat_put16(r + 3, idx); r[5] = sub;
        mbx_reply(s, r, 10);
    } else if (cmd == 0x21) {                           /* normal download, complete */
        uint32_t n = ecat_get32(c + 6);
        if (!(o = od_find(s, idx, sub))) { sdo_abort(s, idx, sub, 0x06020000); return; }
        if (n > sizeof(s->dl) || ecat_get16(in) != 10 + n) { sdo_abort(s, idx, sub, 0x06070010); return; }
        s->dl_len = n;
        memcpy(s->dl, c + 10, n);
        o->val = ecat_get32(c + 10);
        r[2] = 0x60; ecat_put16(r + 3, idx); r[5] = sub;
        mbx_reply(s, r, 10);
    } else {
        sdo_abort(s, idx, sub, 0x05040001);
    }
}

/* ---------------- drive ---------------- */
static void drive_cycle(sim_slave_t *s)
{
    {
    int ocw = pdo_off(s, 0x1C12, 0x6040), otp = pdo_off(s, 0x1C12, 0x607A);
    int ovel = pdo_off(s, 0x1C12, 0x6081);
    int osw = pdo_off(s, 0x1C13, 0x6041), opos = pdo_off(s, 0x1C13, 0x6064);
    int omode = pdo_off(s, 0x1C12, 0x6060), omd = pdo_off(s, 0x1C13, 0x6061);
    int oavel = pdo_off(s, 0x1C13, 0x606C), oerr = pdo_off(s, 0x1C13, 0x603F);
    uint8_t *out = s->mem + SM2_ADDR, *in = s->mem + SM3_ADDR;
    uint16_t cw = ocw >= 0 ? ecat_get16(out + ocw) : 0;
    uint16_t st = s->sw & 0x6F;
    int32_t vel = (int32_t)(ovel >= 0 && ecat_get32(out + ovel) ? ecat_get32(out + ovel)
                                                                : od_get(s, 0x6081, 0));
    int32_t step = vel / 500 > 0 ? vel / 500 : 1;

    if ((s->mem[0x0130] & 0x0F) != ECAT_STATE_OP) cw = 0;
    if (omode >= 0 && (s->mem[0x0130] & 0x0F) == ECAT_STATE_OP) {
        od_t *o = od_find(s, 0x6060, 0);
        if (o) o->val = out[omode];
    }
    if (omd >= 0) in[omd] = (uint8_t)od_get(s, 0x6060, 0);
    if (oerr >= 0) ecat_put16(in + oerr, (uint16_t)(s->fault ? od_get(s, 0x603F, 0) : 0));
    if (oavel >= 0) ecat_put32(in + oavel, 0);
    if (pdo_off(s, 0x1C13, 0x60FD) >= 0)
        ecat_put32(in + pdo_off(s, 0x1C13, 0x60FD), od_get(s, 0x60FD, 0));

    /* fault: Fault (0x08) until a rising edge on bit 7    */
    if (s->fault) {
        s->moving = 0;
        if ((cw & 0x80) && !(s->prev_cw & 0x80)) {
            s->fault = 0;
            st = 0x40;
        } else {
            s->sw = (uint16_t)((s->sw & ~0x6F) | 0x08);
            s->prev_cw = cw;
            if (osw >= 0) ecat_put16(in + osw, s->sw);
            if (opos >= 0) ecat_put32(in + opos, (uint32_t)s->pos);
            return;
        }
    }

    /* power state machine (quick stop: 605A = 2 -> to SOD after standstill) */
    if (st == 0x07)                                           st = 0x40;
    else if ((cw & 0x06) == 0x02 && st == 0x27)               { st = 0x07; s->moving = 0; }
    else if (!(cw & 0x02))                                    st = 0x40;
    else if ((cw & 0x0F) == 0x06)                             st = 0x21;
    else if ((cw & 0x0F) == 0x07 && (st == 0x21 || st == 0x27)) st = 0x23;
    else if ((cw & 0x0F) == 0x0F && (st == 0x23 || st == 0x27)) st = 0x27;

    if (st != 0x27 && (s->sw & 0x6F) == 0x27) {
        if (st != 0x07 && (s->moving || s->homing)) s->coasts++;
        s->moving = s->homing = 0;
    }
    s->sw &= (uint16_t)~(0x6F);
    s->sw |= st;

    /* homing: to position 0, which then becomes 607C; attained stays on */
    if (od_get(s, 0x6060, 0) == 6) {
        s->moving = 0;
        if (st == 0x27 && (cw & 0x10) && !(s->prev_cw & 0x10)) {
            s->homing = 1;
            s->sw &= (uint16_t)~0x3400;
        }
        if (!(cw & 0x10)) s->homing = 0;
        if (s->homing && !(cw & 0x0100)) {
            int32_t d = -s->pos;
            if (d > step) d = step;
            if (d < -step) d = -step;
            s->pos += d;
            if (oavel >= 0) ecat_put32(in + oavel, (uint32_t)(d * 500));
            if (s->home_fail) { s->homing = 0; s->sw |= 0x2000; }
            else if (!s->pos) { s->homing = 0; s->sw |= 0x1400; s->pos = (int32_t)od_get(s, 0x607C, 0); }
        }
        s->prev_cw = cw;
        if (osw >= 0) ecat_put16(in + osw, s->sw);
        if (opos >= 0) ecat_put32(in + opos, (uint32_t)s->pos);
        return;
    }

    /* PP handshake */
    if (st == 0x27 && (cw & 0x10) && !(s->prev_cw & 0x10) && otp >= 0) {
        int32_t t = (int32_t)ecat_get32(out + otp);
        s->target = (cw & 0x40) ? s->pos + t : t;
        s->moving = 1;
        s->sw |= 0x1000;
        s->sw &= (uint16_t)~0x0400;
    }
    if (!(cw & 0x10)) s->sw &= (uint16_t)~0x1000;
    if (s->moving && st == 0x27 && (cw & 0x0100)) {
        s->sw |= 0x0400;                        /* halt: standstill = target reached */
    } else if (s->moving && st == 0x27) {
        int32_t d = s->target - s->pos;
        s->sw &= (uint16_t)~0x0400;
        if (d > step) d = step;
        if (d < -step) d = -step;
        s->pos += d;
        if (oavel >= 0) ecat_put32(in + oavel, (uint32_t)(d * 500));
        if (s->pos == s->target) { s->moving = 0; s->sw |= 0x0400; }
    }
    if (s->ferr) s->sw |= 0x2000; else s->sw &= (uint16_t)~0x2000;
    s->prev_cw = cw;

    if (osw >= 0) ecat_put16(in + osw, s->sw);
    if (opos >= 0) ecat_put32(in + opos, (uint32_t)s->pos);
    }
}

/* ---------------- register side effects ---------------- */
static uint64_t local_at(const sim_slave_t *s, uint64_t t);
static uint64_t t_pass(const sim_slave_t *s);
static int sidx(const sim_slave_t *s);
#define HOP_NS 700
static uint64_t g_t_frame;

static void after_write(sim_slave_t *s, uint16_t ado, uint16_t len)
{
    uint16_t end = (uint16_t)(ado + len);

    if (ado <= 0x0900 && end > 0x0900) {               /* latch the receive times    */
        int i = sidx(s), last = (i == n_slaves - 1);
        uint64_t tp = t_pass(s);
        ecat_put32(s->mem + 0x0900, (uint32_t)local_at(s, tp));
        ecat_put32(s->mem + 0x0904, last ? 0 :
                   (uint32_t)local_at(s, g_t_frame + (uint64_t)(2 * (n_slaves - 1) - i) * HOP_NS));
        ecat_put64(s->mem + 0x0918, local_at(s, tp));
    }

    if (ado <= 0x0120 && end > 0x0120) {               /* AL control */
        uint8_t req = s->mem[0x0120] & 0x0F;
        if (s->mem[0x0120] & 0x10) s->mem[0x0130] &= (uint8_t)~0x10;
        if (req == ECAT_STATE_SAFEOP && (s->refuse == 1 || s->refuse == 2)) {
            if (s->refuse == 1) {
                s->mem[0x0130] = (uint8_t)((s->mem[0x0130] & 0x0F) | 0x10);
                ecat_put16(s->mem + 0x0134, 0x001E);
            }
            return;
        }
        if (req == ECAT_STATE_SAFEOP && !s->do_blocks) {   /* terminal: no check */
            /* SM2/SM3 length must match the PDO mapping        */
            uint16_t l2 = ecat_get16(s->mem + 0x0812), l3 = ecat_get16(s->mem + 0x081A);
            uint16_t e2 = (uint16_t)(s->io ? (io_out(s) == 0x0F02 ? 1 : 2)   /* outputs at 0x0F02: SM2 only 0x0F03 */
                                           : (pdo_bits(s, 0x1C12) + 7) / 8);
            uint16_t e3 = (uint16_t)(s->io ? 2 : (pdo_bits(s, 0x1C13) + 7) / 8);
            if (l2 != e2 || l3 != e3) {
                s->mem[0x0130] = (uint8_t)((s->mem[0x0130] & 0x0F) | 0x10);
                ecat_put16(s->mem + 0x0134, 0x001D);
                return;
            }
        }
        if (req == ECAT_STATE_OP && s->refuse >= 3) {
            s->mem[0x0130] = (uint8_t)((s->refuse == 4 ? ECAT_STATE_INIT : ECAT_STATE_SAFEOP) | 0x10);
            ecat_put16(s->mem + 0x0134, 0x001D);
            return;
        }
        if (req == ECAT_STATE_OP && s->op_reads) { s->op_wait = s->op_reads; return; }
        s->mem[0x0130] = req;
    }
    if (ado <= 0x0502 && end > 0x0503) {               /* SII command  */
        if (s->mem[0x0503] & 0x01) {
            uint16_t a = ecat_get16(s->mem + 0x0504);
            ecat_put16(s->mem + 0x0508, s->sii[a & 0xFF]);
            ecat_put16(s->mem + 0x050A, s->sii[(a + 1) & 0xFF]);
            s->mem[0x0503] = 0;
        }
    }
    if (ado <= MBX_OUT + MBX_SIZE - 1 && end > MBX_OUT + MBX_SIZE - 1)
        handle_mbx(s);
}

static void after_read(sim_slave_t *s, uint16_t ado, uint16_t len)
{
    if (ado == 0x0130 && s->op_wait && --s->op_wait == 0)
        s->mem[0x0130] = ECAT_STATE_OP;
    if (ado <= MBX_IN + MBX_SIZE - 1 && ado + len > MBX_IN + MBX_SIZE - 1)
        s->mem[0x080D] &= (uint8_t)~0x08;
}

/* ---------------- DC clock model ---------------- */

static uint64_t real_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}
static uint64_t local_at(const sim_slave_t *s, uint64_t t)
{
    return (uint64_t)((int64_t)t + (int64_t)t * s->ppm / 1000000 + s->base);
}
static uint64_t sys_at(const sim_slave_t *s, uint64_t t)
{
    return local_at(s, t) + ecat_get64(s->mem + 0x0920) + (uint64_t)s->adj;
}
static int sidx(const sim_slave_t *s) { return (int)(s - S); }
static uint64_t t_pass(const sim_slave_t *s) { return g_t_frame + (uint64_t)sidx(s) * HOP_NS; }

/* ESC clock controller (simplified): compare received system time + delay     */
static void dc_time_write(sim_slave_t *s, uint64_t received)
{
    int64_t diff = (int64_t)(received + ecat_get32(s->mem + 0x0928) - sys_at(s, t_pass(s)));
    uint32_t v = (uint32_t)(diff < 0 ? -diff : diff) & 0x7FFFFFFFu;
    /* 0x092C: bit 31 = 1 if local time is smaller than received   */
    if (diff > 0) v |= 0x80000000u;
    ecat_put32(s->mem + 0x092C, v);
    s->adj += diff / 2;
}

/* ---------------- frame processing ---------------- */
static void process_dg(uint8_t *d)
{
    uint8_t cmd = d[0];
    uint16_t adp = ecat_get16(d + 2), ado = ecat_get16(d + 4);
    uint32_t lad = ecat_get32(d + 2);
    uint16_t dlen = ecat_get16(d + 6) & 0x7FF;
    uint8_t *data = d + 10;
    uint16_t wkc = ecat_get16(data + dlen);
    int i, k;

    for (i = 0; i < n_slaves; i++) {
        sim_slave_t *s = &S[i];
        int hit = 0;
        switch (cmd) {
        case ECAT_CMD_APRD: case ECAT_CMD_APWR: hit = ((uint16_t)(adp + i) == 0); break;
        case ECAT_CMD_FPRD: case ECAT_CMD_FPWR: hit = (ecat_get16(s->mem + 0x10) == adp); break;
        case ECAT_CMD_BRD:  case ECAT_CMD_BWR:  hit = 1; break;
        case ECAT_CMD_FRMW: hit = 1; break;
        }
        if (cmd == ECAT_CMD_LRW) {
            int w = 0, r = 0;
            for (k = 0; k < 16; k++) {
                uint8_t *fm = s->mem + 0x0600 + 16 * k;
                uint32_t fl = ecat_get32(fm);
                uint16_t fn = ecat_get16(fm + 4), ph = ecat_get16(fm + 8);
                if (!fm[12] || fl < lad || fl + fn > lad + dlen) continue;
                if (fm[11] == 2) {
                    if (s->io && s->io_reject && ++s->io_writes % (uint32_t)s->io_reject == 0)
                        continue;                       /* SM2 buffer busy: rejected   */
                    if (s->do_blocks) {                 /* only bytes under an active SM */
                        int b, q;
                        for (b = 0; b < fn; b++)
                            for (q = 0; q < 8; q++) {
                                uint8_t *sm = s->mem + 0x0800 + 8 * q;
                                uint16_t sa = ecat_get16(sm), sl = ecat_get16(sm + 2);
                                if (sm[6] & 1 && ph + b >= sa && ph + b < sa + sl)
                                    s->mem[ph + b] = data[fl - lad + (uint32_t)b];
                            }
                    } else
                        memcpy(s->mem + ph, data + (fl - lad), fn);
                    w = 1;
                }
            }
            if (s->io) {
                if ((s->mem[0x0130] & 0x0F) >= ECAT_STATE_SAFEOP)
                    memcpy(s->mem + 0x1000, s->mem + io_out(s), 2);   /* DI = DO (loop) */
            } else if ((s->mem[0x0130] & 0x0F) >= ECAT_STATE_SAFEOP) { drive_cycle(s); sim_lrw_count++; }
            for (k = 0; k < 16; k++) {
                uint8_t *fm = s->mem + 0x0600 + 16 * k;
                uint32_t fl = ecat_get32(fm);
                uint16_t fn = ecat_get16(fm + 4), ph = ecat_get16(fm + 8);
                if (!fm[12] || fl < lad || fl + fn > lad + dlen) continue;
                if (fm[11] == 1) { memcpy(data + (fl - lad), s->mem + ph, fn); r = 1; }
            }
            wkc = (uint16_t)(wkc + (w ? 2 : 0) + (r ? 1 : 0));
            continue;
        }
        if (!hit || ado + dlen > MEM) continue;
        if (ado <= 0x0910 && ado + dlen >= 0x0918)
            ecat_put64(s->mem + 0x0910, sys_at(s, t_pass(s)));
        if (cmd == ECAT_CMD_FRMW) {
            /* addressed slave reads, all others write          */
            if (ecat_get16(s->mem + 0x10) == adp)
                memcpy(data, s->mem + ado, dlen);
            else if (ado == 0x0910 && dlen == 8)
                dc_time_write(s, ecat_get64(data));
            wkc++;
            continue;
        }
        switch (cmd) {
        case ECAT_CMD_APRD: case ECAT_CMD_FPRD:
            memcpy(data, s->mem + ado, dlen); after_read(s, ado, dlen); break;
        case ECAT_CMD_BRD:
            for (k = 0; k < dlen; k++) data[k] |= s->mem[ado + k];
            break;
        default:
            if (cmd == ECAT_CMD_FPWR && ado == MBX_OUT && (s->mem[0x0805] & 0x08)) continue;
            memcpy(s->mem + ado, data, dlen); after_write(s, ado, dlen); break;
        }
        wkc++;
    }
    ecat_put16(data + dlen, wkc);
}

static void process(uint8_t *f, int len)
{
    uint8_t *d = f + 16;
    g_t_frame = real_ns();
    for (;;) {
        uint16_t l = ecat_get16(d + 6);
        process_dg(d);
        if (!(l & 0x8000)) break;                    /* no "more" bit   */
        d += 10 + (l & 0x7FF) + 2;
        if (d - f + 12 > len) break;
    }
    f[6] |= 0x02;                       /* ESC changes source MAC */
}

/* ---------------- HAL ---------------- */
static int sim_send(void *c, const uint8_t *frame, uint16_t len)
{
    (void)c;
    memcpy(resp, frame, len);
    resp_len = len;
    process(resp, len);
    return 0;
}

static int sim_recv(void *c, uint8_t *buf, uint16_t maxlen, uint32_t to)
{
    (void)c; (void)to;
    if (!resp_len || resp_len > maxlen) return 0;
    memcpy(buf, resp, resp_len);
    int n = resp_len; resp_len = 0;
    return n;
}

static uint32_t sim_time(void *c)
{
    struct timespec ts; (void)c;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u);
}

static void sim_delay(void *c, uint32_t us)
{
    struct timespec ts = { 0, (long)us * 1000L };
    (void)c;
    nanosleep(&ts, NULL);
}

void sim_hal_open(ecat_hal_t *hal, int slaves)
{
    static const uint8_t mac[6] = { 0x02, 0, 0, 0, 0, 1 };
    int i;
    n_slaves = slaves;
    for (i = 0; i < slaves; i++) {
        sim_slave_t *s = &S[i];
        uint16_t *e = s->sii;
        memset(s, 0, sizeof(*s));
        s->mem[0x0130] = ECAT_STATE_INIT;
        s->mem[0x0008] = 0xCC; s->mem[0x0009] = 0x01;     /* features: DC */
        /* DL status: port 0 link; port 1 link except on the last one   */
        ecat_put16(s->mem + 0x0110, (uint16_t)(i == slaves - 1 ? 0x5410 : 0x5030));
        {
            static const int32_t ppm[SIM_MAX_SLAVES] = { 30, -40, 70, -10 };
            s->ppm  = ppm[i];
            s->base = 1000000000000ll * (i + 1) + 777777ll * i;
            s->adj  = 0;
        }
        s->sw = 0x0040;
        s->pos = 1000 * (i + 1);
        e[0x08] = 0x0ABC; e[0x0A] = (uint16_t)(0x100 + i);
        e[0x18] = MBX_OUT; e[0x19] = MBX_SIZE; e[0x1A] = MBX_IN; e[0x1B] = MBX_SIZE;
        e[0x1C] = ECAT_MBXPROTO_COE;
        e[0x40] = 41; e[0x41] = 16;          /* SM category, 4 SMs   */
        e[0x42] = MBX_OUT;  e[0x43] = MBX_SIZE; e[0x44] = 0x0026; e[0x45] = 0x0101;
        e[0x46] = MBX_IN;   e[0x47] = MBX_SIZE; e[0x48] = 0x0022; e[0x49] = 0x0201;
        e[0x4A] = SM2_ADDR; e[0x4B] = 0;        e[0x4C] = 0x0064; e[0x4D] = 0x0301;
        e[0x4E] = SM3_ADDR; e[0x4F] = 0;        e[0x50] = 0x0020; e[0x51] = 0x0401;
        e[0x52] = 0xFFFF;

        od_add(s, 0x1000, 0, 4, 0x00020192);
        od_add(s, 0x1C12, 0, 1, 1); od_add(s, 0x1C12, 1, 2, 0x1600);
        od_add(s, 0x1C13, 0, 1, 1); od_add(s, 0x1C13, 1, 2, 0x1A00);
        od_add(s, 0x1600, 0, 1, 2);
        od_add(s, 0x1600, 1, 4, 0x60400010); od_add(s, 0x1600, 2, 4, 0x607A0020);
        od_add(s, 0x1600, 3, 4, 0); od_add(s, 0x1600, 4, 4, 0);
        od_add(s, 0x1600, 5, 4, 0); od_add(s, 0x1600, 6, 4, 0);
        od_add(s, 0x1A00, 0, 1, 2);
        od_add(s, 0x1A00, 1, 4, 0x60410010); od_add(s, 0x1A00, 2, 4, 0x60640020);
        od_add(s, 0x1A00, 3, 4, 0); od_add(s, 0x1A00, 4, 4, 0);
        od_add(s, 0x1A00, 5, 4, 0); od_add(s, 0x1A00, 6, 4, 0);
        od_add(s, 0x1018, 1, 4, 0x0ABC); od_add(s, 0x1018, 2, 4, (uint32_t)(0x100 + i));
        od_add(s, 0x2013, 2, 2, 0);                         /* Alias ID */
        od_add(s, 0x6065, 0, 4, 0x100000); od_add(s, 0x6066, 0, 2, 0);
        od_add(s, 0x6067, 0, 4, 734); od_add(s, 0x6068, 0, 2, 0);
        od_add(s, 0x6085, 0, 4, 0x7FFFFFFF); od_add(s, 0x607F, 0, 4, 0x6400000);
        od_add(s, 0x603F, 0, 2, 0);
        od_add(s, 0x6091, 1, 4, 1); od_add(s, 0x6091, 2, 4, 1);   /* gearing */
        od_add(s, 0x1C32, 1, 2, 1); od_add(s, 0x1C32, 2, 4, 4000000);
        od_add(s, 0x1C33, 1, 2, 0x22); od_add(s, 0x1C33, 2, 4, 4000000);
        od_add(s, 0x6060, 0, 1, 0);
        od_add(s, 0x6081, 0, 4, 1000); od_add(s, 0x6083, 0, 4, 0); od_add(s, 0x6084, 0, 4, 0);
    }
    memset(hal, 0, sizeof(*hal));
    memcpy(hal->mac, mac, 6);
    hal->send = sim_send;
    hal->recv = sim_recv;
    hal->time_us = sim_time;
    hal->delay_us = sim_delay;
}

/* Turn a slave into an EC2-IO16T: no mailbox, SII SM length 0, SM2 0x0F00
 * (DO, 2 bytes), SM3 0x1000 (DI, 2 bytes). DI follows DO. After sim_hal_open. */
void sim_make_io(int slave, int reject_every)
{
    sim_slave_t *s = &S[slave];
    uint16_t *e = s->sii;
    s->io = 1;
    s->io_reject = reject_every;
    s->mem[0x0140] = 0x04;                           /* Digital I/O */
    ecat_put16(s->mem + 0x0152, 0xFF00);             /* IO16..31 = output  */
    s->n_od = 0;
    e[0x08] = 0x0B95; e[0x0A] = 0x1002;
    e[0x18] = 0; e[0x19] = 0; e[0x1A] = 0; e[0x1B] = 0;
    e[0x1C] = 0;                                     /* no mailbox   */
    e[0x42] = 0;      e[0x43] = 0; e[0x44] = 0x0000; e[0x45] = 0x0100;
    e[0x46] = 0;      e[0x47] = 0; e[0x48] = 0x0000; e[0x49] = 0x0200;
    e[0x4A] = 0x0F00; e[0x4B] = 0; e[0x4C] = 0x0044; e[0x4D] = 0x0301;
    e[0x4E] = 0x1000; e[0x4F] = 0; e[0x50] = 0x0000; e[0x51] = 0x0401;
}

void sim_make_do(int slave, uint32_t product, int blocks, int sii_len)
{
    sim_slave_t *s = &S[slave];
    uint16_t *e = s->sii;
    int a = 0x40, i;

    s->io = 1;
    s->do_blocks = blocks;
    s->n_od = 0;
    e[0x08] = 0x0002; e[0x09] = 0;
    e[0x0A] = (uint16_t)product; e[0x0B] = (uint16_t)(product >> 16);
    for (i = 0x18; i <= 0x1C; i++) e[i] = 0;         /* no mailbox */
    e[a++] = 41; e[a++] = (uint16_t)(4 * blocks);
    for (i = 0; i < blocks; i++) {
        e[a++] = (uint16_t)(0x0F00 + i); e[a++] = (uint16_t)sii_len;
        e[a++] = 0x0044; e[a++] = 0x0301;
    }
    e[a++] = 51; e[a++] = (uint16_t)(8 * 8 * blocks);   /* RxPDO: 1 PDO per channel */
    for (i = 0; i < 8 * blocks; i++) {
        e[a++] = (uint16_t)(0x1600 + i);
        e[a++] = (uint16_t)(1 | (i / 8) << 8);          /* 1 entry, SM number */
        e[a++] = 0; e[a++] = 0;
        e[a++] = (uint16_t)(0x7000 + 0x10 * i); e[a++] = 1;
        e[a++] = 0x0101; e[a++] = 0;                    /* BOOL, 1 bit */
    }
    e[a] = 0xFFFF;
}
void sim_refuse_safeop(int slave, int how) { S[slave].refuse = how; }
void sim_refuse_op(int slave, int to_init) { S[slave].refuse = to_init ? 4 : 3; }
void sim_slow_op(int slave, int reads) { S[slave].op_reads = reads; }
void sim_sdo_mute(int slave, int on) { S[slave].sdo_mute = on; }
uint32_t sim_sdo_download(int slave, uint8_t *buf8) { memcpy(buf8, S[slave].dl, 8); return S[slave].dl_len; }
/* Emergency message in the mailbox of the slave */
void sim_emergency(int slave, uint16_t code)
{
    uint8_t c[10] = { 0 };
    ecat_put16(c, COE_EMERGENCY << 12);
    ecat_put16(c + 2, code);
    mbx_reply(&S[slave], c, 10);
}
void sim_io_reject(int slave, int reject_every) { S[slave].io_reject = reject_every; }
uint16_t sim_io_do(int slave) { return ecat_get16(S[slave].mem + io_out(&S[slave])); }
uint16_t sim_reg16(int slave, uint16_t reg) { return ecat_get16(S[slave].mem + reg); }
void sim_reg16_set(int slave, uint16_t reg, uint16_t v) { ecat_put16(S[slave].mem + reg, v); }

/* Append type number and name to the SII. After sim_hal_open / sim_make_io.     */
void sim_sii_name(int slave, const char *type, const char *name)
{
    uint16_t *e = S[slave].sii;
    uint8_t t[128];
    size_t lt = strlen(type), ln = strlen(name), n, k;
    int a = 0x40;

    if (3 + lt + ln > sizeof(t)) return;
    memset(t, 0, sizeof(t));
    t[0] = 2;
    t[1] = (uint8_t)lt; memcpy(t + 2, type, lt);
    t[2 + lt] = (uint8_t)ln; memcpy(t + 3 + lt, name, ln);
    n = (3 + lt + ln + 1) / 2;

    while (e[a] != 0xFFFF) a += 2 + e[a + 1];
    e[a] = 10; e[a + 1] = (uint16_t)n;
    for (k = 0; k < n; k++) e[a + 2 + (int)k] = ecat_get16(t + 2 * k);
    a += 2 + (int)n;
    e[a] = 30; e[a + 1] = 16;
    memset(e + a + 2, 0, 32);
    e[a + 3] = 0x0201;                               /* OrderIdx 1, NameIdx 2 */
    e[a + 18] = 0xFFFF;
}

/* Serial number and E-bus current (in GENERAL). After sim_sii_name. */
void sim_sii_info(int slave, uint32_t serial, int ebus_ma)
{
    uint16_t *e = S[slave].sii;
    int a = 0x40;
    e[0x0E] = (uint16_t)serial; e[0x0F] = (uint16_t)(serial >> 16);
    while (e[a] != 0xFFFF && e[a] != 30) a += 2 + e[a + 1];
    if (e[a] == 30) e[a + 2 + 6] = (uint16_t)ebus_ma;
}

/* imitate a synchronisation error: AL -> SAFEOP + error 0x001A, drive in Fault */
void sim_sync_error(int slave)
{
    sim_slave_t *s = &S[slave];
    s->mem[0x0130] = (uint8_t)(ECAT_STATE_SAFEOP | 0x10);
    ecat_put16(s->mem + 0x0134, 0x001A);
    s->fault = 1;
    {
        od_t *o = od_find(s, 0x603F, 0);
        if (o) o->val = 0x8700; else od_add(s, 0x603F, 0, 2, 0x8700);
    }
}
void sim_homing_fail(int slave, int on) { S[slave].home_fail = on; }
int sim_drive_coasts(int slave) { return S[slave].coasts; }
void sim_drive_off(int slave) { S[slave].sw = (uint16_t)((S[slave].sw & ~0x6F) | 0x40); S[slave].moving = 0; }
int sim_drive_pos(int slave) { return S[slave].pos; }
void sim_od_set(int slave, uint16_t idx, uint8_t sub, uint32_t v)
{
    od_t *o = od_find(&S[slave], idx, sub);
    if (o) o->val = v;
}
/* extra 32-bit object in the OD (after sim_hal_open) */
void sim_od_new(int slave, uint16_t idx, uint8_t sub, uint32_t v) { od_add(&S[slave], idx, sub, 4, v); }
void sim_following_error(int slave, int on) { S[slave].ferr = on; }

int sim_drive_mode(int slave) { return (int)od_get(&S[slave], 0x6060, 0); }
uint32_t sim_od(int slave, uint16_t idx, uint8_t sub) { return od_get(&S[slave], idx, sub); }
int sim_sync0_active(int slave) { return S[slave].mem[0x0981] == 0x03 && ecat_get32(S[slave].mem + 0x09A0) != 0; }
int32_t sim_ref_ppm(void) { return S[0].ppm; }
uint32_t sim_dc_delay(int slave) { return ecat_get32(S[slave].mem + 0x0928); }
uint64_t sim_sync0_start(int slave) { return ecat_get64(S[slave].mem + 0x0990); }
/* system time of slave k minus that of slave 0, at the same real moment    */
int64_t sim_systime_diff(int slave)
{
    uint64_t t = real_ns();
    return (int64_t)(sys_at(&S[slave], t) - sys_at(&S[0], t));
}
