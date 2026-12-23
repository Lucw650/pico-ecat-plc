/*
 * ecat_cia402.c - start-up and process data of a CiA402 drive.
 */
#include <string.h>
#include "ecat_cia402.h"
#include "ecat_coe.h"
#include "ecat_dc.h"

#define MODE_PP 1

int ecat_is_cia402(ecat_master_t *m, int slave)
{
    ecat_slave_t *s;
    uint32_t v = 0;

    if (slave < 0 || slave >= m->slave_count)
        return 0;
    s = &m->slave[slave];
    if (!(s->mbx_proto & ECAT_MBXPROTO_COE) ||
        ecat_sdo_read_uint(m, slave, 0x1000, 0, &v) != ECAT_OK)
        return 0;
    s->device_type = v;
    return (v & 0xFFFF) == 402;
}

int ecat_cia402_config(ecat_cia402_t *ax, ecat_master_t *m, int slave, uint32_t cycle_ns)
{
    static const uint32_t rx[] = {
        ECAT_PDO_ENTRY(0x6040, 0, 16),    /* controlword          */
        ECAT_PDO_ENTRY(0x607A, 0, 32),    /* target position      */
        ECAT_PDO_ENTRY(0x6081, 0, 32),    /* profile velocity     */
        ECAT_PDO_ENTRY(0x6083, 0, 32),    /* profile acceleration */
        ECAT_PDO_ENTRY(0x6084, 0, 32),    /* profile deceleration */
        ECAT_PDO_ENTRY(0x6060, 0, 8),     /* modes of operation   */
    };
    static const uint32_t tx[] = {
        ECAT_PDO_ENTRY(0x6041, 0, 16),    /* statusword           */
        ECAT_PDO_ENTRY(0x6064, 0, 32),    /* position actual      */
        ECAT_PDO_ENTRY(0x606C, 0, 32),    /* velocity actual      */
        ECAT_PDO_ENTRY(0x6061, 0, 8),     /* mode display         */
        ECAT_PDO_ENTRY(0x603F, 0, 16),    /* error code           */
        ECAT_PDO_ENTRY(0x60FD, 0, 32),    /* digital inputs       */
    };
    int r;

    memset(ax, 0, sizeof *ax);
    ax->m = m;
    ax->slave = slave;
    /* First read: once in the PDO, these objects are overwritten every cycle. */
    if ((r = ecat_sdo_read_uint(m, slave, 0x6081, 0, &ax->vel0)) < 0 ||
        (r = ecat_sdo_read_uint(m, slave, 0x6083, 0, &ax->acc0)) < 0 ||
        (r = ecat_sdo_read_uint(m, slave, 0x6084, 0, &ax->dec0)) < 0 ||
        (r = ecat_write_pdo_mapping(m, slave, 0x1C12, 0x1600, rx, 6)) < 0 ||
        (r = ecat_write_pdo_mapping(m, slave, 0x1C13, 0x1A00, tx, 6)) < 0 ||
        (r = ecat_sdo_write_u8(m, slave, 0x6060, 0, MODE_PP)) < 0)
        return r;
    return ecat_dc_config(m, slave, cycle_ns, cycle_ns / 2);
}

int ecat_cia402_start(ecat_cia402_t *ax)
{
    ecat_master_t *m = ax->m;
    int s = ax->slave;

    ax->ready = 0;
    if (m->slave[s].skip_err)
        return m->slave[s].skip_err;
    ax->cw     = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6040, 0, NULL);
    ax->target = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x607A, 0, NULL);
    ax->vel    = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6081, 0, NULL);
    ax->acc    = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6083, 0, NULL);
    ax->dec    = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6084, 0, NULL);
    ax->mode   = ecat_pdo_ptr(m, s, ECAT_DIR_OUT, 0x6060, 0, NULL);
    ax->sw     = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x6041, 0, NULL);
    ax->pos    = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x6064, 0, NULL);
    ax->actvel = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x606C, 0, NULL);
    ax->moded  = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x6061, 0, NULL);
    ax->err    = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x603F, 0, NULL);
    ax->din    = ecat_pdo_ptr(m, s, ECAT_DIR_IN,  0x60FD, 0, NULL);
    if (!ax->cw || !ax->target || !ax->vel || !ax->acc || !ax->dec || !ax->mode ||
        !ax->sw || !ax->pos || !ax->actvel || !ax->moded || !ax->err || !ax->din)
        return ECAT_ERR_NOTFOUND;
    ax->ready = 1;
    ecat_cia402_idle(ax);
    return ECAT_OK;
}

int ecat_cia402_ok(const ecat_cia402_t *ax)
{
    const ecat_slave_t *s;
    if (!ax->ready)
        return 0;
    s = &ax->m->slave[ax->slave];
    return !s->skip_err && s->in_op && s->wkc_last == s->wkc_exp;
}

int ecat_cia402_read(const ecat_cia402_t *ax, ecat_cia402_in_t *in)
{
    if (!ecat_cia402_ok(ax))
        return 0;
    in->statusword = ecat_get16(ax->sw);
    in->position   = (int32_t)ecat_get32(ax->pos);
    in->velocity   = (int32_t)ecat_get32(ax->actvel);
    in->mode       = (int8_t)*ax->moded;
    in->error      = ecat_get16(ax->err);
    in->din        = ecat_get32(ax->din);
    return 1;
}

void ecat_cia402_write(ecat_cia402_t *ax, const ecat_cia402_out_t *out)
{
    if (!ax->ready || ax->m->slave[ax->slave].skip_err)
        return;
    ecat_put16(ax->cw, out->controlword);
    ecat_put32(ax->target, (uint32_t)out->target);
    ecat_put32(ax->vel, out->velocity);
    ecat_put32(ax->acc, out->acceleration ? out->acceleration : ax->acc0);
    ecat_put32(ax->dec, out->deceleration ? out->deceleration : ax->dec0);
    *ax->mode = (uint8_t)out->mode;
}

void ecat_cia402_idle(ecat_cia402_t *ax)
{
    ecat_cia402_out_t o;
    memset(&o, 0, sizeof o);
    o.mode = MODE_PP;
    o.velocity = ax->vel0;
    if (ax->ready)
        o.target = (int32_t)ecat_get32(ax->pos);
    ecat_cia402_write(ax, &o);
}

const char *ecat_cia402_state_str(uint16_t sw)
{
    switch (sw & 0x4F) {
    case 0x00: return "not ready to switch on";
    case 0x40: return "switch on disabled";
    case 0x0F: return "fault reaction active";
    case 0x08: return "FAULT";
    }
    switch (sw & 0x6F) {
    case 0x21: return "ready to switch on";
    case 0x23: return "switched on";
    case 0x27: return "OPERATION ENABLED";
    case 0x07: return "quick stop active";
    }
    return "unknown state";
}
