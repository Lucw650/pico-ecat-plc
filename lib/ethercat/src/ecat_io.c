/*
 * ecat_io.c - I/O modules: digital and analog. See ecat_io.h.
 */
#include "ecat_io.h"

#include <string.h>
#include "ecat_proto.h"

#define VENDOR_BECKHOFF   0x00000002u
#define BK_FAMILY_EL      0x3052u          /* low word product code "EL"  */
#define BK_FAMILY_EK      0x2C52u          /* "EK" (coupler)              */

typedef struct {
    uint32_t vendor, product;
    uint8_t  out_bytes, in_bytes;
} io_type_t;

/* built-in types (digital, without PDO info in the SII)  */
static const io_type_t builtin[] = {
    { 0x00000B95u, 0x00001002u, 2, 2 },     /* AMSAMOTION EC2-IO16T: 16 DO, 16 DI */
};

static io_type_t user_types[ECAT_IO_USER_TYPES];
static int n_user;

typedef struct {
    int      slave;
    uint8_t  kind;                  /* ECAT_IO_DIGITAL / _ANALOG_IN / _OUT */
    uint8_t  unit;                  /* ECAT_IO_UNIT_*                       */
    int32_t  lo, hi;                /* value at raw 0 and at raw 0x7FFF     */
    uint16_t alias;                 /* register 0x0012, 0 = none            */
    int32_t  dio_cfg;               /* register 0x0152, or <0               */
    uint16_t bad;                   /* consecutive bad cycles               */
    uint32_t errors;
} io_mod_t;

static ecat_master_t *master;
static io_mod_t mods[ECAT_IO_MAX];
static int n_mods;

int ecat_io_type_add(uint32_t vendor, uint32_t product, uint8_t out_bytes, uint8_t in_bytes)
{
    if (!vendor) return ECAT_ERR_PARAM;
    if (n_user >= ECAT_IO_USER_TYPES) return ECAT_ERR_SIZE;
    user_types[n_user].vendor = vendor;
    user_types[n_user].product = product;
    user_types[n_user].out_bytes = out_bytes;
    user_types[n_user].in_bytes = in_bytes;
    n_user++;
    return ECAT_OK;
}

static const io_type_t *find_type(const ecat_slave_t *s)
{
    int i;
    for (i = 0; i < n_user; i++)            /* own types first   */
        if (user_types[i].vendor == s->vendor_id &&
            (!user_types[i].product || user_types[i].product == s->product_code))
            return &user_types[i];
    for (i = 0; i < (int)(sizeof(builtin) / sizeof(builtin[0])); i++)
        if (builtin[i].vendor == s->vendor_id && builtin[i].product == s->product_code)
            return &builtin[i];
    return NULL;
}

/* Find the SM of a type (PD_OUT/PD_IN); if it is missing, create it at
 * index smn (SM2 = out, SM3 = in) with the default address from the SII order. */
static void set_pd_len(ecat_slave_t *s, uint8_t type, int smn, uint16_t len)
{
    int i;
    ecat_sm_info_t *sm = NULL;
    if (!len) return;
    for (i = 0; i < s->sm_count; i++)
        if (s->sm[i].type == type) { sm = &s->sm[i]; break; }
    if (!sm) {
        if (smn >= ECAT_MAX_SM) return;
        if (s->sm_count <= smn) s->sm_count = (uint8_t)(smn + 1);
        sm = &s->sm[smn];
        sm->type = type;
        if (!sm->addr) sm->addr = type == ECAT_SM_PD_OUT ? 0x0F00 : 0x1000;
    }
    if (sm->len) return;                    /* SII already gives a length */
    sm->len = len;
    sm->enable = 1;
    if (!sm->ctrl) sm->ctrl = type == ECAT_SM_PD_OUT ? 0x44 : 0x20;
}

/* Beckhoff analog terminal: unit and scale from the type number (see ecat_io.h) */
static void analog_scale(io_mod_t *d, unsigned nr)
{
    unsigned x = nr % 1000, t = (x % 100) / 10;
    int mode = 0;                           /* 1 = ±10V/0-10V, 2 = 0-20mA, 3 = 4-20mA */
    if (x < 200) {
        if (nr / 1000 == 3) {
            static const uint8_t m3[10] = { 1, 2, 3, 0, 2, 3, 1, 0, 0, 0 };
            mode = m3[t];
        } else {
            static const uint8_t m4[10] = { 1, 2, 3, 1, 0, 0, 0, 0, 0, 0 };
            mode = m4[t];
        }
    }
    switch (mode) {
    case 1:  d->unit = ECAT_IO_UNIT_MV; d->lo = 0;    d->hi = 10000; break;
    case 2:  d->unit = ECAT_IO_UNIT_UA; d->lo = 0;    d->hi = 20000; break;
    case 3:  d->unit = ECAT_IO_UNIT_UA; d->lo = 4000; d->hi = 20000; break;
    default: d->unit = ECAT_IO_UNIT_RAW; d->lo = 0;   d->hi = 0x7FFF; break;
    }
}

/* EC2-IO16T (ASIX AX58100, PDI = Digital I/O): the output register is
 * 0x0F00:0x0F03, one bit per IO pin. Register 0x0152 tells which pins
 * are outputs (1 bit per 2 pins). 0xFF00 = IO16..31, so 0x0F02:0x0F03.
 * With another value the setting from the SII is kept.         */
static void dio_setup(ecat_master_t *m, ecat_slave_t *s, io_mod_t *d)
{
    uint8_t pdi = 0, b[2] = { 0, 0 };
    if (ecat_fprd(m, s->station, ECAT_REG_PDICTL, &pdi, 1) != 1 ||
        ecat_fprd(m, s->station, ECAT_REG_PDIEXT, b, 2) != 1) {
        d->dio_cfg = ECAT_ERR_WKC;
        return;
    }
    if (pdi != 0x04) return;                /* no Digital I/O   */
    d->dio_cfg = ecat_get16(b);
    if (d->dio_cfg == 0xFF00) s->out_phys = 0x0F02;
}

/* does a slave without CoE have process data? (EK1100: no) */
static int has_pd(const ecat_slave_t *s)
{
    int i;
    if (s->mbx_proto & ECAT_MBXPROTO_COE) return 1;     /* only certain after config_map */
    if (s->n_out || s->n_in) return 1;
    for (i = 0; i < s->sm_count; i++)
        if ((s->sm[i].type == ECAT_SM_PD_OUT || s->sm[i].type == ECAT_SM_PD_IN) && s->sm[i].len)
            return 1;
    return 0;
}

int ecat_io_bind(ecat_master_t *m)
{
    int i;
    if (!m) return ECAT_ERR_PARAM;
    master = m;
    n_mods = 0;
    memset(mods, 0, sizeof(mods));
    for (i = 0; i < m->slave_count && n_mods < ECAT_IO_MAX; i++) {
        ecat_slave_t *s = &m->slave[i];
        const io_type_t *t = find_type(s);
        io_mod_t *d = &mods[n_mods];
        uint8_t b[2] = { 0, 0 };
        s->out_phys = 0;
        d->dio_cfg = ECAT_ERR_PARAM;
        if (t) {
            if (!(s->mbx_proto & ECAT_MBXPROTO_COE)) {
                set_pd_len(s, ECAT_SM_PD_OUT, 2, t->out_bytes);
                set_pd_len(s, ECAT_SM_PD_IN, 3, t->in_bytes);
            }
            d->kind = ECAT_IO_DIGITAL;
            if (t == &builtin[0]) dio_setup(m, s, d);
        } else if (s->vendor_id == VENDOR_BECKHOFF && has_pd(s)) {
            unsigned nr = s->product_code >> 16;
            switch (nr / 1000) {
            case 1: case 2: d->kind = ECAT_IO_DIGITAL; break;
            case 3: d->kind = ECAT_IO_ANALOG_IN;  analog_scale(d, nr); break;
            case 4: d->kind = ECAT_IO_ANALOG_OUT; analog_scale(d, nr); break;
            default: continue;              /* encoder, communication, ...: no  */
            }
        } else {
            continue;
        }
        d->slave = i;
        if (ecat_fprd(m, s->station, 0x0012, b, 2) == 1)
            d->alias = ecat_get16(b);
        n_mods++;
    }
    return n_mods;
}

static io_mod_t *get(int io)
{
    return (master && io >= 0 && io < n_mods) ? &mods[io] : NULL;
}

static ecat_slave_t *slv(const io_mod_t *d)
{
    return &master->slave[d->slave];
}

void ecat_io_process(void)
{
    int i;
    for (i = 0; i < n_mods; i++) {
        ecat_slave_t *s = slv(&mods[i]);
        if (!master->pd_active || !s->in_op || s->wkc_last != s->wkc_exp) {
            mods[i].errors++;
            if (mods[i].bad < 0xFFFF) mods[i].bad++;
        } else {
            mods[i].bad = 0;
        }
    }
}

/* ---------------- bits in the process image ---------------- */

static uint8_t *area(const io_mod_t *d, int out)
{
    const ecat_slave_t *s = slv(d);
    if (!(out ? s->out_bytes : s->in_bytes)) return NULL;
    return master->iomap + (out ? s->out_offset : s->in_offset);
}

static uint32_t get_bits(const uint8_t *p, unsigned bitoff, unsigned bits)
{
    uint32_t v = 0;
    unsigned k;
    for (k = 0; k < bits && k < 32; k++)
        if (p[(bitoff + k) / 8] & (1u << ((bitoff + k) % 8))) v |= 1u << k;
    return v;
}

static void put_bits(uint8_t *p, unsigned bitoff, unsigned bits, uint32_t v)
{
    unsigned k;
    for (k = 0; k < bits && k < 32; k++) {
        uint8_t mask = (uint8_t)(1u << ((bitoff + k) % 8));
        if ((v >> k) & 1u) p[(bitoff + k) / 8] |= mask;
        else               p[(bitoff + k) / 8] &= (uint8_t)~mask;
    }
}

/* ---------------- channels ---------------- */

/* Digital channel ch in direction out: bit position, or -1. With count != NULL:
 * only count the number of channels. */
static int dig_chan(const io_mod_t *d, int out, int ch, int *count)
{
    const ecat_slave_t *s = slv(d);
    const ecat_pdo_entry_t *e = out ? s->out_entries : s->in_entries;
    int n = out ? s->n_out : s->n_in, i, k = 0;
    if (d->kind != ECAT_IO_DIGITAL) { if (count) *count = 0; return -1; }
    if (!n) {                               /* no PDO info: every bit is a channel */
        int nb = 8 * (out ? s->out_bytes : s->in_bytes);
        if (count) *count = nb;
        return (ch >= 0 && ch < nb) ? ch : -1;
    }
    /* every bit of an entry is a channel: EL1004 4 x 1 bit, EC2-IO16T
     * 1 x 16 bit (0x7000:00 / 0x6000:00). Padding (index 0) does not count. */
    for (i = 0; i < n; i++) {
        if (!e[i].index) continue;
        if (!count && ch >= k && ch < k + e[i].bits) return e[i].bitoff + (ch - k);
        k += e[i].bits;
    }
    if (count) *count = k;
    return -1;
}

static int dig_count(const io_mod_t *d, int out)
{
    int n = 0;
    dig_chan(d, out, 0, &n);
    return n;
}

/* Analog channel ch: the ch-th 16-bit entry (index != 0) of that direction.
 *   new layout:      0x6000/0x7000 + 0x10*ch sub 0x11, status = 1/2-bit
 *                    entries sub 1..16 of the same index
 *   old layout:      EL3162 0x3101:02 (status 8 bit at 0x3101:01),
 *                    EL4002 0x7000:01 */
static const ecat_pdo_entry_t *ana_entry(const io_mod_t *d, int out, int ch)
{
    const ecat_slave_t *s = slv(d);
    const ecat_pdo_entry_t *e = out ? s->out_entries : s->in_entries;
    int n = out ? s->n_out : s->n_in, i, k = 0;
    if (d->kind != (out ? ECAT_IO_ANALOG_OUT : ECAT_IO_ANALOG_IN) || ch < 0)
        return NULL;
    for (i = 0; i < n; i++)
        if (e[i].bits == 16 && e[i].index && k++ == ch) return &e[i];
    return NULL;
}

static int ana_count(const io_mod_t *d, int out)
{
    int k = 0;
    while (ana_entry(d, out, k)) k++;
    return k;
}

static int32_t raw_to_val(const io_mod_t *d, int16_t raw)
{
    return d->lo + (int32_t)(((int64_t)raw * (d->hi - d->lo) + (raw >= 0 ? 16383 : -16383)) / 0x7FFF);
}

static int16_t val_to_raw(const io_mod_t *d, int32_t v)
{
    int64_t num = (int64_t)(v - d->lo) * 0x7FFF, den = d->hi - d->lo, r;
    r = (num + (num >= 0 ? den / 2 : -den / 2)) / den;
    if (r > 32767) r = 32767;
    if (r < -32768) r = -32768;
    return (int16_t)r;
}

/* ---------------- raw access ----------------   */

uint8_t *ecat_io_out_ptr(int io)
{
    io_mod_t *d = get(io);
    return d ? area(d, 1) : NULL;
}

const uint8_t *ecat_io_in_ptr(int io)
{
    io_mod_t *d = get(io);
    return d ? area(d, 0) : NULL;
}

/* ---------------- digital per module ----------------  */

int ecat_io_num_outputs(int io)
{
    io_mod_t *d = get(io);
    return d ? dig_count(d, 1) : ECAT_ERR_NOTFOUND;
}

int ecat_io_num_inputs(int io)
{
    io_mod_t *d = get(io);
    return d ? dig_count(d, 0) : ECAT_ERR_NOTFOUND;
}

int ecat_io_write_mask(int io, uint32_t mask, uint32_t value)
{
    io_mod_t *d = get(io);
    uint8_t *p;
    int n, k;
    if (!d) return ECAT_ERR_NOTFOUND;
    if (!(p = area(d, 1)) || !(n = dig_count(d, 1))) return ECAT_ERR_PARAM;
    if (n < 32 && (mask >> n)) return ECAT_ERR_PARAM;
    for (k = 0; k < n && k < 32; k++)
        if ((mask >> k) & 1u)
            put_bits(p, (unsigned)dig_chan(d, 1, k, NULL), 1, (value >> k) & 1u);
    return ECAT_OK;
}

int ecat_io_write(int io, uint32_t value)
{
    io_mod_t *d = get(io);
    int n;
    if (!d) return ECAT_ERR_NOTFOUND;
    n = dig_count(d, 1);
    if (!n) return ECAT_ERR_PARAM;
    return ecat_io_write_mask(io, n >= 32 ? 0xFFFFFFFFu : ((1u << n) - 1u), value);
}

int ecat_io_set(int io, int ch, int on)
{
    int nb = ecat_io_num_outputs(io);
    if (nb < 0) return nb;
    if (ch < 0 || ch >= nb || ch >= 32) return ECAT_ERR_PARAM;
    return ecat_io_write_mask(io, 1u << ch, on ? 1u << ch : 0);
}

int ecat_io_toggle(int io, int ch)
{
    int nb = ecat_io_num_outputs(io);
    if (nb < 0) return nb;
    if (ch < 0 || ch >= nb || ch >= 32) return ECAT_ERR_PARAM;
    return ecat_io_set(io, ch, !((ecat_io_get_outputs(io) >> ch) & 1u));
}

static uint32_t dig_value(io_mod_t *d, int out)
{
    const uint8_t *p = area(d, out);
    uint32_t v = 0;
    int n, k;
    if (!p) return 0;
    n = dig_count(d, out);
    for (k = 0; k < n && k < 32; k++)
        v |= get_bits(p, (unsigned)dig_chan(d, out, k, NULL), 1) << k;
    return v;
}

uint32_t ecat_io_get_outputs(int io)
{
    io_mod_t *d = get(io);
    return d ? dig_value(d, 1) : 0;
}

uint32_t ecat_io_read(int io)
{
    io_mod_t *d = get(io);
    return d ? dig_value(d, 0) : 0;
}

int ecat_io_get(int io, int ch)
{
    int nb = ecat_io_num_inputs(io);
    if (nb < 0) return nb;
    if (ch < 0 || ch >= nb || ch >= 32) return ECAT_ERR_PARAM;
    return (int)((ecat_io_read(io) >> ch) & 1u);
}

/* ---------------- analog per module ----------------  */

int ecat_io_num_aout(int io)
{
    io_mod_t *d = get(io);
    return d ? ana_count(d, 1) : ECAT_ERR_NOTFOUND;
}

int ecat_io_num_ain(int io)
{
    io_mod_t *d = get(io);
    return d ? ana_count(d, 0) : ECAT_ERR_NOTFOUND;
}

int ecat_io_unit(int io)
{
    io_mod_t *d = get(io);
    if (!d) return ECAT_ERR_NOTFOUND;
    return d->kind == ECAT_IO_DIGITAL ? ECAT_ERR_PARAM : d->unit;
}

int ecat_io_aout_raw(int io, int ch, int16_t raw)
{
    io_mod_t *d = get(io);
    const ecat_pdo_entry_t *e;
    uint8_t *p;
    if (!d) return ECAT_ERR_NOTFOUND;
    if (!(e = ana_entry(d, 1, ch)) || !(p = area(d, 1))) return ECAT_ERR_PARAM;
    put_bits(p, e->bitoff, 16, (uint16_t)raw);
    return ECAT_OK;
}

int ecat_io_aout_set(int io, int ch, int32_t value)
{
    io_mod_t *d = get(io);
    if (!d) return ECAT_ERR_NOTFOUND;
    return ecat_io_aout_raw(io, ch, val_to_raw(d, value));
}

int ecat_io_aout_get(int io, int ch, int32_t *value)
{
    io_mod_t *d = get(io);
    const ecat_pdo_entry_t *e;
    uint8_t *p;
    if (!d) return ECAT_ERR_NOTFOUND;
    if (!value || !(e = ana_entry(d, 1, ch)) || !(p = area(d, 1))) return ECAT_ERR_PARAM;
    *value = raw_to_val(d, (int16_t)get_bits(p, e->bitoff, 16));
    return ECAT_OK;
}

int ecat_io_ain_status(int io, int ch)
{
    io_mod_t *d = get(io);
    const ecat_slave_t *s;
    const uint8_t *p;
    const ecat_pdo_entry_t *v;
    int i, st = 0;
    if (!d) return ECAT_ERR_NOTFOUND;
    if (!(v = ana_entry(d, 0, ch)) || !(p = area(d, 0))) return ECAT_ERR_PARAM;
    s = slv(d);
    for (i = 0; i < s->n_in; i++) {
        const ecat_pdo_entry_t *e = &s->in_entries[i];
        if (e == v || e->index != v->index || e->sub < 1 || e->sub > 16) continue;
        if (e->sub - 1 + e->bits > 16) continue;
        st |= (int)(get_bits(p, e->bitoff, e->bits) << (e->sub - 1));
    }
    return st;
}

int ecat_io_ain_raw(int io, int ch, int16_t *raw)
{
    io_mod_t *d = get(io);
    const ecat_pdo_entry_t *e;
    const uint8_t *p;
    int st;
    if (!d) return ECAT_ERR_NOTFOUND;
    if (!raw || !(e = ana_entry(d, 0, ch)) || !(p = area(d, 0))) return ECAT_ERR_PARAM;
    *raw = (int16_t)get_bits(p, e->bitoff, 16);
    if (!ecat_io_ok(io)) return ECAT_ERR_STATE;
    st = ecat_io_ain_status(io, ch);
    return st < 0 ? st : (st & ECAT_IO_AI_FAULTS);
}

int ecat_io_ain_get(int io, int ch, int32_t *value)
{
    io_mod_t *d = get(io);
    int16_t raw = 0;
    int r;
    if (!d) return ECAT_ERR_NOTFOUND;
    if (!value) return ECAT_ERR_PARAM;
    r = ecat_io_ain_raw(io, ch, &raw);
    if (r == ECAT_ERR_NOTFOUND || r == ECAT_ERR_PARAM) return r;
    *value = raw_to_val(d, raw);
    return r;
}

/* ---------------- continuous numbering ----------------  */

int ecat_io_locate(int out, int analog, int n, int *ch)
{
    int i;
    if (n < 0) return ECAT_ERR_NOTFOUND;
    for (i = 0; i < n_mods; i++) {
        int c = analog ? ana_count(&mods[i], out) : dig_count(&mods[i], out);
        if (n < c) {
            if (ch) *ch = n;
            return i;
        }
        n -= c;
    }
    return ECAT_ERR_NOTFOUND;
}

static int total(int out, int analog)
{
    int i, t = 0;
    for (i = 0; i < n_mods; i++)
        t += analog ? ana_count(&mods[i], out) : dig_count(&mods[i], out);
    return t;
}

int ecat_io_do_count(void) { return total(1, 0); }
int ecat_io_di_count(void) { return total(0, 0); }
int ecat_io_ao_count(void) { return total(1, 1); }
int ecat_io_ai_count(void) { return total(0, 1); }

int ecat_io_do_set(int n, int on)
{
    int ch, io = ecat_io_locate(1, 0, n, &ch);
    return io < 0 ? io : ecat_io_set(io, ch, on);
}

int ecat_io_do_get(int n)
{
    int ch, io = ecat_io_locate(1, 0, n, &ch);
    return io < 0 ? io : (int)((ecat_io_get_outputs(io) >> ch) & 1u);
}

int ecat_io_di_get(int n)
{
    int ch, io = ecat_io_locate(0, 0, n, &ch);
    return io < 0 ? io : ecat_io_get(io, ch);
}

int ecat_io_ao_set(int n, int32_t value)
{
    int ch, io = ecat_io_locate(1, 1, n, &ch);
    return io < 0 ? io : ecat_io_aout_set(io, ch, value);
}

int ecat_io_ai_get(int n, int32_t *value)
{
    int ch, io = ecat_io_locate(0, 1, n, &ch);
    return io < 0 ? io : ecat_io_ain_get(io, ch, value);
}

/* ---------------- status and table ---------------- */

int ecat_io_ok(int io)
{
    io_mod_t *d = get(io);
    if (!d || !master->pd_active || !slv(d)->in_op) return 0;
    return d->bad < ECAT_IO_BAD_CYCLES;
}

uint32_t ecat_io_errors(int io)
{
    io_mod_t *d = get(io);
    return d ? d->errors : 0;
}

int ecat_io_count(void)
{
    return master ? n_mods : 0;
}

int ecat_io_slave(int io)
{
    io_mod_t *d = get(io);
    return d ? d->slave : ECAT_ERR_NOTFOUND;
}

int ecat_io_out_direct(int io)
{
    io_mod_t *d = get(io);
    return d ? slv(d)->out_phys != 0 : ECAT_ERR_NOTFOUND;
}

int32_t ecat_io_dio_cfg(int io)
{
    io_mod_t *d = get(io);
    return d ? d->dio_cfg : ECAT_ERR_NOTFOUND;
}

int ecat_io_kind(int io)
{
    io_mod_t *d = get(io);
    return d ? d->kind : ECAT_ERR_NOTFOUND;
}

static void put_str(char *buf, int len, int *pos, const char *s)
{
    while (*s && *pos < len - 1) buf[(*pos)++] = *s++;
    buf[*pos] = 0;
}

static void put_hex(char *buf, int len, int *pos, uint32_t v)
{
    char t[11];
    int k;
    t[0] = '0'; t[1] = 'x';
    for (k = 0; k < 8; k++) t[2 + k] = "0123456789ABCDEF"[(v >> (28 - 4 * k)) & 0xF];
    t[10] = 0;
    put_str(buf, len, pos, t);
}

const char *ecat_io_name(int io, char *buf, int len)
{
    io_mod_t *d = get(io);
    const ecat_slave_t *s;
    int pos = 0;
    if (!buf || len < 1) return buf;
    buf[0] = 0;
    if (!d) return buf;
    s = slv(d);
    if (s->vendor_id == 0x00000B95u && s->product_code == 0x00001002u) {
        put_str(buf, len, &pos, "EC2-IO16T");
    } else if (s->vendor_id == VENDOR_BECKHOFF &&
               ((s->product_code & 0xFFFF) == BK_FAMILY_EL || (s->product_code & 0xFFFF) == BK_FAMILY_EK)) {
        unsigned nr = s->product_code >> 16;
        char t[5];
        t[0] = (char)('0' + nr / 1000 % 10); t[1] = (char)('0' + nr / 100 % 10);
        t[2] = (char)('0' + nr / 10 % 10);   t[3] = (char)('0' + nr % 10); t[4] = 0;
        put_str(buf, len, &pos, (s->product_code & 0xFFFF) == BK_FAMILY_EL ? "EL" : "EK");
        put_str(buf, len, &pos, t);
    } else {
        put_hex(buf, len, &pos, s->vendor_id);
        put_str(buf, len, &pos, ":");
        put_hex(buf, len, &pos, s->product_code);
    }
    return buf;
}

int ecat_io_find_alias(uint16_t alias)
{
    int i;
    if (!alias) return ECAT_ERR_NOTFOUND;
    for (i = 0; i < n_mods; i++)
        if (mods[i].alias == alias) return i;
    return ECAT_ERR_NOTFOUND;
}
