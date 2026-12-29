/*
 * ecat_alias.c - read and look up the Alias ID of every slave.
 */
#include "ecat_alias.h"
#include "ecat_coe.h"

typedef struct {
    uint32_t vendor, product;   /* product 0 = wildcard   */
    uint16_t index;
    uint8_t  sub;
} alias_src_t;

static const alias_src_t builtin[] = {
    { 0x00400000u, 0x00000715u, 0x2013, 0x02 },     /* STEPPERONLINE A6N (AS715N) */
};
static alias_src_t user_src[ECAT_ALIAS_USER_SOURCES];
static int n_user;

int ecat_alias_source_add(uint32_t vendor, uint32_t product, uint16_t index, uint8_t sub)
{
    if (n_user >= ECAT_ALIAS_USER_SOURCES)
        return ECAT_ERR_SIZE;
    user_src[n_user].vendor = vendor;
    user_src[n_user].product = product;
    user_src[n_user].index = index;
    user_src[n_user].sub = sub;
    n_user++;
    return ECAT_OK;
}

static const alias_src_t *find_src(const ecat_slave_t *s)
{
    unsigned i;
    /* sources of the application take precedence over the built-in ones */
    for (i = 0; i < (unsigned)n_user; i++)
        if (user_src[i].vendor == s->vendor_id &&
            (!user_src[i].product || user_src[i].product == s->product_code))
            return &user_src[i];
    for (i = 0; i < sizeof(builtin) / sizeof(builtin[0]); i++)
        if (builtin[i].vendor == s->vendor_id &&
            (!builtin[i].product || builtin[i].product == s->product_code))
            return &builtin[i];
    return 0;
}

static int is_drive(const ecat_slave_t *s)
{
    return (s->device_type & 0xFFFF) == 402;
}

int ecat_read_aliases(ecat_master_t *m)
{
    int i, j, found = 0;

    m->aliases_read = 0;
    m->alias_err_slave[0] = m->alias_err_slave[1] = -1;

    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        const alias_src_t *src = find_src(s);
        uint32_t v = 0;
        uint8_t b[2];

        s->alias = 0;
        s->alias_src = ECAT_ALIAS_SRC_NONE;
        s->device_type = 0;

        if (s->mbx_proto & ECAT_MBXPROTO_COE) {
            if (ecat_sdo_read_uint(m, i, 0x1000, 0, &v) == ECAT_OK)
                s->device_type = v;
            /* an abort (object does not exist) is no error: use register 0x0012 then */
            if (src && ecat_sdo_read_uint(m, i, src->index, src->sub, &v) == ECAT_OK && v) {
                s->alias = (uint16_t)v;
                s->alias_src = ECAT_ALIAS_SRC_SDO;
            }
        }
        if (!s->alias && ecat_fprd(m, s->station, 0x0012, b, 2) == 1 && ecat_get16(b)) {
            s->alias = ecat_get16(b);
            s->alias_src = ECAT_ALIAS_SRC_REG;
        }
        if (is_drive(s) && s->alias > ECAT_ALIAS_MAX) {
            m->alias_err_slave[0] = i;
            return ECAT_ERR_ALIAS_RANGE;
        }
        if (s->alias)
            found++;
    }

    for (i = 0; i < m->slave_count; i++)
        for (j = i + 1; j < m->slave_count; j++)
            if (m->slave[i].alias && m->slave[i].alias == m->slave[j].alias) {
                m->alias_err_slave[0] = i;
                m->alias_err_slave[1] = j;
                return ECAT_ERR_ALIAS_DUP;
            }

    m->aliases_read = 1;
    return found;
}

int ecat_find_alias(ecat_master_t *m, uint16_t alias)
{
    int i, r;
    if (!alias)
        return ECAT_ERR_PARAM;
    if (!m->aliases_read && (r = ecat_read_aliases(m)) < 0)
        return r;
    for (i = 0; i < m->slave_count; i++)
        if (m->slave[i].alias == alias)
            return i;
    return ECAT_ERR_NOTFOUND;
}

int ecat_drive_alias(const ecat_master_t *m, int slave)
{
    int i, alias;

    if (slave < 0 || slave >= m->slave_count)
        return ECAT_ERR_PARAM;
    /* range error: ecat_read_aliases stopped there, the rest was not read */
    if (!m->aliases_read && m->alias_err_slave[0] >= 0 && m->alias_err_slave[1] < 0)
        return ECAT_ERR_ALIAS_RANGE;
    alias = m->slave[slave].alias;
    for (i = 0; alias && i < m->slave_count; i++)
        if (i != slave && is_drive(&m->slave[i]) && m->slave[i].alias == alias)
            return ECAT_ERR_ALIAS_DUP;
    return alias;
}

const char *ecat_alias_src_str(uint8_t src)
{
    switch (src) {
    case ECAT_ALIAS_SRC_SDO: return "SDO";
    case ECAT_ALIAS_SRC_REG: return "REG";
    default:                 return "-";
    }
}
