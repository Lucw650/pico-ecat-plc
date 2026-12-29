/*
 * drive.c - CiA 402 drives as PLC I/O, see drive.h.
 */
#include <string.h>
#include "drive.h"
#include "ecat_coe.h"
#include "ecat_dc.h"
#include "plc_config.h"

#define CW_QUICK_STOP  0x0002
#define MODE_PP        1
#define BAD_CYCLES     3          /* consecutive bad cycles -> not online    */

typedef struct {
    int      slave, usable, bad;
    uint8_t *cw, *mode, *tpos, *pvel, *acc, *dec, *tvel;            /* out   */
    uint8_t *sw, *err, *disp, *pos, *vel, *din;                     /* in    */
} drive_t;

static ecat_master_t *m;
static drive_t        drv[IMG_DRIVES];
static int            n_drv;

/* Write an object only when it differs, and read it back. */
static int ensure(int s, uint16_t idx, uint8_t sub, int size, uint32_t want)
{
    uint32_t v = 0;
    int r = ecat_sdo_read_uint(m, s, idx, sub, &v);
    if (r < 0 || v == want) return r;
    log_msg("   %04X:%02X %lu -> %lu", idx, sub, (unsigned long)v, (unsigned long)want);
    r = size == 1 ? ecat_sdo_write_u8(m, s, idx, sub, (uint8_t)want)
                  : ecat_sdo_write_u32(m, s, idx, sub, want);
    if (r < 0 || (r = ecat_sdo_read_uint(m, s, idx, sub, &v)) < 0) return r;
    return v == want ? ECAT_OK : ECAT_ERR_PARAM;
}

static int configure(int s)
{
    static const uint32_t rx[] = {
        ECAT_PDO_ENTRY(0x6040, 0, 16), ECAT_PDO_ENTRY(0x607A, 0, 32),
        ECAT_PDO_ENTRY(0x6081, 0, 32), ECAT_PDO_ENTRY(0x6083, 0, 32),
        ECAT_PDO_ENTRY(0x6084, 0, 32), ECAT_PDO_ENTRY(0x60FF, 0, 32),
        ECAT_PDO_ENTRY(0x6060, 0, 8),
    };
    static const uint32_t tx[] = {
        ECAT_PDO_ENTRY(0x6041, 0, 16), ECAT_PDO_ENTRY(0x6064, 0, 32),
        ECAT_PDO_ENTRY(0x606C, 0, 32), ECAT_PDO_ENTRY(0x6061, 0, 8),
        ECAT_PDO_ENTRY(0x603F, 0, 16), ECAT_PDO_ENTRY(0x60FD, 0, 32),
    };
    static const struct { uint16_t idx; uint8_t sub; const char *name; } info[] = {
        { 0x6502, 0, "supported modes" }, { 0x6091, 1, "gear motor" }, { 0x6091, 2, "gear shaft" },
        { 0x607F, 0, "max velocity" },    { 0x6085, 0, "quick stop dec" },
        { 0x6065, 0, "following window" },{ 0x6067, 0, "position window" },
        { 0x6063, 0, "encoder position" },{ 0x6064, 0, "position" },
        { 0x6083, 0, "acceleration" },    { 0x6084, 0, "deceleration" },
        { 0x605A, 0, "quick stop code" }, { 0x605D, 0, "halt code" },
        { 0x2040, 7, "bus volt. (0.1 V)" },            /* AS715N: U40.06 */
        { 0x2040, 0x31, "heatsink (0.1 C)" },          /* AS715N: U40.30 */
        { 0x1C32, 1, "sync type" },       { 0x1C32, 2, "sync cycle ns" },
        { 0x2013, 3, "sync loss limit" }, { 0x2013, 5, "sync loss count" },
        { 0x2013, 6, "sync mode" },       { 0x2013, 7, "sync error limit" },
        { 0x2013, 0x13, "IRQ loss count" },
        { 0x6098, 0, "home method" },     { 0x607C, 0, "home offset" },
        { 0x60E6, 0, "home relative" },
        { 0x603F, 0, "error code" },      { 0x203F, 0, "internal error" },
    };
    unsigned i;
    uint32_t v;
    int r;

    for (i = 0; i < sizeof info / sizeof info[0]; i++)
        if (ecat_sdo_read_uint(m, s, info[i].idx, info[i].sub, &v) == ECAT_OK)
            log_msg("   %04X:%02X %-16s %lu (0x%lX)", info[i].idx, info[i].sub, info[i].name,
                    (unsigned long)v, (unsigned long)v);
    if ((r = ensure(s, 0x6091, 1, 4, PLC_DRIVE_GEAR_MOTOR)) < 0 ||
        (r = ensure(s, 0x6091, 2, 4, PLC_DRIVE_GEAR_SHAFT)) < 0 ||
        (r = ensure(s, 0x6085, 0, 4, PLC_DRIVE_QSTOP_DEC)) < 0 ||
        (r = ensure(s, 0x6065, 0, 4, PLC_DRIVE_FOLLOW_WIN)) < 0 ||
        (r = ensure(s, 0x6067, 0, 4, PLC_DRIVE_POS_WIN)) < 0) {
        log_msg("   gear or units not accepted (PLC_DRIVE_* in plc_config.h)");
        return r;
    }
    if ((r = ensure(s, 0x6098, 0, 1, PLC_DRIVE_HOME_METHOD)) < 0 || (r = ensure(s, 0x607C, 0, 4, 0)) < 0) {
        log_msg("   homing method %u or home offset 0 not accepted", PLC_DRIVE_HOME_METHOD);
        return r;
    }
    if ((r = ecat_write_pdo_mapping(m, s, 0x1C12, 0x1600, rx, 7)) < 0 ||
        (r = ecat_write_pdo_mapping(m, s, 0x1C13, 0x1A00, tx, 6)) < 0 ||
        (r = ecat_sdo_write_u8(m, s, 0x6060, 0, MODE_PP)) < 0)
        return r;
    /* The AS715N refuses 0x1C32:02 and remembers the last forced cycle: impose ours. */
    m->dc_force_cycle = 1;
    return ecat_dc_config(m, s, ECAT_DRIVE_CYCLE_NS, ECAT_DRIVE_CYCLE_NS / 2);
}

int drives_config(ecat_master_t *master)
{
    int i, r, ok = 0;

    m = master;
    n_drv = 0;
    memset(drv, 0, sizeof drv);
    for (i = 0; i < m->slave_count; i++) {
        uint32_t type = 0;
        if (!(m->slave[i].mbx_proto & ECAT_MBXPROTO_COE) ||
            ecat_sdo_read_uint(m, i, 0x1000, 0, &type) < 0 || (type & 0xFFFF) != 402)
            continue;
        if (n_drv == IMG_DRIVES) {
            log_msg("more than %d drives: slave %d ignored", IMG_DRIVES, i);
            continue;
        }
        log_msg("drive %d = slave %d:", n_drv, i);
        drv[n_drv].slave = i;
        r = configure(i);
        if (r < 0)
            log_msg("drive %d: configuration failed: %s, SDO abort 0x%08lX", n_drv,
                    ecat_strerror(r), (unsigned long)m->slave[i].sdo_abort);
        else {
            drv[n_drv].usable = 1;
            m->slave[i].optional = 0;         /* lost power: restart the bus */
            ok++;
        }
        n_drv++;
    }
    return ok;
}

int drives_count(void) { return n_drv; }

int drives_is_slave(int s)
{
    int d;
    for (d = 0; d < n_drv; d++)
        if (drv[d].slave == s) return 1;
    return 0;
}

void drives_start(void)
{
    int d;
    for (d = 0; d < n_drv; d++) {
        drive_t *D = &drv[d];
        int s = D->slave;
        if (!D->usable) continue;
        D->cw   = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6040, 0, NULL);
        D->tpos = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x607A, 0, NULL);
        D->pvel = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6081, 0, NULL);
        D->acc  = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6083, 0, NULL);
        D->dec  = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6084, 0, NULL);
        D->tvel = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x60FF, 0, NULL);
        D->mode = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6060, 0, NULL);
        D->sw   = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x6041, 0, NULL);
        D->pos  = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x6064, 0, NULL);
        D->vel  = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x606C, 0, NULL);
        D->disp = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x6061, 0, NULL);
        D->err  = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x603F, 0, NULL);
        D->din  = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x60FD, 0, NULL);
        if (!D->cw || !D->tpos || !D->pvel || !D->acc || !D->dec || !D->tvel || !D->mode ||
            !D->sw || !D->pos || !D->vel || !D->disp || !D->err || !D->din) {
            log_msg("drive %d: process data incomplete, not used", d);
            D->usable = 0;
        }
        D->bad = BAD_CYCLES;                      /* online after the first good cycle */
    }
    drives_write(NULL, 0);
}

void drives_read(img_in_t *in)
{
    int d;
    for (d = 0; d < n_drv; d++) {
        drive_t *D = &drv[d];
        const ecat_slave_t *s = &m->slave[D->slave];
        img_drive_in_t *I = &in->drv[d];

        if (!D->usable) continue;                 /* image stays 0             */
        if (s->in_op && s->wkc_last == s->wkc_exp) D->bad = 0;
        else if (D->bad < BAD_CYCLES)              D->bad++;
        I->online  = D->bad < BAD_CYCLES;
        I->status  = ecat_get16(D->sw);
        I->error   = ecat_get16(D->err);
        I->mode    = *D->disp;
        I->d[0]    = ecat_get32(D->pos);
        I->d[1]    = ecat_get32(D->vel);
        I->d[2]    = ecat_get32(D->din);
    }
}

void drives_write(const img_out_t *out, int ok)
{
    int d;
    for (d = 0; d < n_drv; d++) {
        drive_t *D = &drv[d];
        const img_drive_out_t *O;

        if (!D->usable) continue;
        if (!ok) {                                /* the rest keeps its last value */
            ecat_put16(D->cw, CW_QUICK_STOP);
            ecat_put32(D->tvel, 0);
            if (!*D->mode) *D->mode = MODE_PP;
            continue;
        }
        O = &out->drv[d];
        ecat_put16(D->cw, O->control);
        *D->mode = O->mode ? O->mode : MODE_PP;
        ecat_put32(D->tpos, O->d[0]);
        ecat_put32(D->pvel, O->d[1]);
        ecat_put32(D->acc,  O->d[2] ? O->d[2] : PLC_DRIVE_ACC);
        ecat_put32(D->dec,  O->d[3] ? O->d[3] : PLC_DRIVE_ACC);
        ecat_put32(D->tvel, O->d[4]);
    }
}
