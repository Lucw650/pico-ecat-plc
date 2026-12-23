/*
 * ecat_dc.c - distributed clocks: time synchronisation, SYNC0, phase lock.
 *
 * Propagation delay (line and tree, e.g. EK1100 with E-bus on port 3):
 *   All slaves latch the receive time per port on a BWR to
 *   0x0900. A frame enters on port 0 and visits the open ports in
 *   the order 3, 1, 2. The tree follows from the scan order (depth first):
 *   parent of slave i = last previous slave that still has a free open port.
 *   For child c on port X of parent p:
 *     roundtrip = t_X(p) - t_previous port(p)      (out + subtree + back)
 *     inner(c)  = t_last open port(c) - t_0(c)     (time in the subtree of c)
 *     cable L   = (roundtrip - inner(c)) / 2
 *     delay(c)  = delay(p) + (t_previous port(p) - t_0(p)) + L
 *   For a line this is (loop_p - loop_c) / 2 as before. A slave
 *   without DC latches no times: only 0 counts there (small error).
 *
 * Offset: at the moment the frame passed the reference (local
 *   time rx_ref) it was delay_k later at slave k (local time rx_k):
 *   offset_k = rx_ref + delay_k - rx_k  (for the reference itself: 0).
 *
 * Phase control of the master: after every cycle
 *   phase = (t_ref - start) mod cycle   (t_ref from the FRMW in the frame).
 * Error e = phase - shift, minus the known send delay of the master
 * (so OS jitter does not count as clock error). A PI controller adjusts the length of the
 * next master cycle: period = cycle - (e/8 + sum(e)/256).
 */
#include <string.h>
#include "ecat_dc.h"
#include "ecat_coe.h"

#define DC_START_DELAY_NS  100000000ull   /* SYNC0 starts 100 ms in the future */
#define DC_LOCK_CYCLES     100            /* this many cycles within tolerance */
#define DC_SPEED_START     0x1000         /* reset of the clock controller     */

/* order in which an ESC visits its ports (port 0 = entry)        */
static const uint8_t port_order[3] = { 3, 1, 2 };

static int port_open(const ecat_slave_t *s, int port)
{
    return (s->dl_status >> (4 + port)) & 1;    /* physical link */
}

/* receive time of the frame that returns on the open port before 'port'
 * (in the order 0, 3, 1, 2); for the first open port that is t0    */
static uint32_t t_before(const ecat_slave_t *s, const uint32_t *t, int port)
{
    uint32_t v = t[0];
    int k;
    for (k = 0; k < 3 && port_order[k] != port; k++)
        if (port_open(s, port_order[k])) v = t[port_order[k]];
    return v;
}

int ecat_dc_init(ecat_master_t *m)
{
    uint8_t b[16];
    uint32_t t[ECAT_MAX_SLAVES][4];
    int i, k, prev, wkc, ref = -1;
    uint32_t n;

    m->dc_inited = 0;
    m->dc_active = 0;

    /* 1. DC support and topology       */
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        if (ecat_fprd(m, s->station, ECAT_REG_FEATURES, b, 2) != 1) return ECAT_ERR_WKC;
        s->dc_capable = (ecat_get16(b) & ECAT_FEAT_DC) ? 1 : 0;
        if (ecat_fprd(m, s->station, ECAT_REG_DL_STATUS, b, 2) != 1) return ECAT_ERR_WKC;
        s->dl_status = ecat_get16(b);
        s->dc_delay = 0;
        s->dc_sync0 = 0;
        if (s->dc_capable && ref < 0)
            ref = i;
    }
    if (ref < 0)
        return ECAT_ERR_DC;
    m->dc_ref = ref;

    /* 2. latch the receive times in all slaves at once      */
    memset(b, 0, 4);
    wkc = ecat_dg(&m->link, ECAT_CMD_BWR, ECAT_ADDR(0, ECAT_REG_DC_RXTIME), b, 4);
    if (wkc < 0) return wkc;
    if (wkc != m->slave_count) return ECAT_ERR_WKC;

    memset(t, 0, sizeof(t));
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        if (!s->dc_capable) continue;
        if (ecat_fprd(m, s->station, ECAT_REG_DC_RXTIME, b, 16) != 1) return ECAT_ERR_WKC;
        for (k = 0; k < 4; k++) t[i][k] = ecat_get32(b + 4 * k);
        s->dc_rx_port0 = t[i][0];
        s->dc_rx_port1 = t[i][1];
        if (ecat_fprd(m, s->station, ECAT_REG_DC_RXLOCAL, b, 8) != 1) return ECAT_ERR_WKC;
        s->dc_rx_local = ecat_get64(b);
    }

    /* 3. build the tree (depth first) and the propagation delays.
     *    rem[i] = open ports of slave i that have no child yet.      */
    {
        int stack[ECAT_MAX_SLAVES], rem[ECAT_MAX_SLAVES], used[ECAT_MAX_SLAVES];
        int sp = 0;
        for (i = 0; i < m->slave_count; i++) {
            ecat_slave_t *s = &m->slave[i];
            rem[i] = 0;
            used[i] = 0;
            for (k = 0; k < 3; k++) rem[i] += port_open(s, port_order[k]);
            if (i > 0) {
                ecat_slave_t *p;
                int port = -1, cnt = 0;
                uint32_t tb, rt, in_c, last;
                int32_t l;
                while (sp > 0 && rem[stack[sp - 1]] == 0) sp--;
                if (sp == 0) return ECAT_ERR_DC;        /* more slaves than ports  */
                prev = stack[sp - 1];
                p = &m->slave[prev];
                /* the (used+1)-th open port of the parent */
                for (k = 0; k < 3; k++)
                    if (port_open(p, port_order[k]) && cnt++ == used[prev]) { port = port_order[k]; break; }
                used[prev]++;
                rem[prev]--;
                s->dc_delay = p->dc_delay;
                if (p->dc_capable && port >= 0) {
                    tb = t_before(p, t[prev], port);
                    rt = t[prev][port] - tb;
                    last = t[i][0];
                    if (s->dc_capable)
                        for (k = 0; k < 3; k++)
                            if (port_open(s, port_order[k])) last = t[i][port_order[k]];
                    in_c = last - t[i][0];
                    l = (int32_t)(rt - in_c) / 2;
                    if (l < 0) l = 0;
                    s->dc_delay = p->dc_delay + (tb - t[prev][0]) + (uint32_t)l;
                }
            }
            stack[sp++] = i;
        }
        /* delays relative to the reference clock   */
        for (i = m->slave_count - 1; i >= 0; i--)
            m->slave[i].dc_delay -= m->slave[ref].dc_delay;
    }

    /* 4. offsets, delays, reset the clock controller */
    for (i = ref; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        uint64_t off;
        if (!s->dc_capable) continue;
        off = m->slave[ref].dc_rx_local + s->dc_delay - s->dc_rx_local;
        ecat_put64(b, off);
        if (ecat_fpwr(m, s->station, ECAT_REG_DC_OFFSET, b, 8) != 1) return ECAT_ERR_WKC;
        ecat_put32(b, s->dc_delay);
        if (ecat_fpwr(m, s->station, ECAT_REG_DC_DELAY, b, 4) != 1) return ECAT_ERR_WKC;
        ecat_put16(b, DC_SPEED_START);
        if (ecat_fpwr(m, s->station, ECAT_REG_DC_SPEEDSTART, b, 2) != 1) return ECAT_ERR_WKC;
    }

    /* 5. static drift compensation: distribute the reference time repeatedly */
    for (n = 0; n < ECAT_DC_STATIC_FRAMES; n++) {
        memset(b, 0, 8);
        wkc = ecat_dg(&m->link, ECAT_CMD_FRMW,
                      ECAT_ADDR(m->slave[ref].station, ECAT_REG_DC_SYSTIME), b, 8);
        if (wkc < 0) return wkc;
    }

    m->dc_inited = 1;
    return ECAT_OK;
}

int ecat_dc_config(ecat_master_t *m, int slave, uint32_t cycle_ns, uint32_t shift_ns)
{
    ecat_slave_t *s;
    uint8_t b[8];
    uint32_t v;
    int r;

    if (slave < 0 || slave >= m->slave_count || cycle_ns < 100000u || shift_ns >= cycle_ns)
        return ECAT_ERR_PARAM;
    if (!m->dc_inited && (r = ecat_dc_init(m)) < 0)
        return r;
    s = &m->slave[slave];
    if (!s->dc_capable || slave < m->dc_ref)
        return ECAT_ERR_DC;

    /* Sync settings in the object dictionary: best effort. Many slave
     * stacks make 0x1C32:01 read-only and derive the mode themselves from the
     * SYNC0 activation register (0x0981). If 0x1C32:02 is read-only, the
     * cycle time of the drive is adopted.     */
    if (s->mbx_proto & ECAT_MBXPROTO_COE) {
        (void)ecat_sdo_write_u16(m, slave, 0x1C32, 1, 2);
        if (ecat_sdo_write_u32(m, slave, 0x1C32, 2, cycle_ns) < 0) {
            r = ecat_sdo_read_uint(m, slave, 0x1C32, 2, &v);
            if (!m->dc_force_cycle && r == ECAT_OK && v >= 100000u && v != cycle_ns) {
                shift_ns = (uint32_t)((uint64_t)shift_ns * v / cycle_ns);
                cycle_ns = v;
            }
        }
        (void)ecat_sdo_write_u16(m, slave, 0x1C33, 1, 2);
        (void)ecat_sdo_write_u32(m, slave, 0x1C33, 2, cycle_ns);
    }

    /* all SYNC0 slaves must have the same cycle       */
    for (r = 0; r < m->slave_count; r++)
        if (m->slave[r].dc_sync0 && m->dc_cycle_ns != cycle_ns)
            return ECAT_ERR_PARAM;

    /* ESC: SYNC0 off, cyclic unit to ECAT, cycle time   */
    b[0] = 0;
    if (ecat_fpwr(m, s->station, ECAT_REG_DC_SYNCACT, b, 1) != 1) return ECAT_ERR_WKC;
    if (ecat_fpwr(m, s->station, ECAT_REG_DC_CYCUNIT, b, 1) != 1) return ECAT_ERR_WKC;
    ecat_put32(b, cycle_ns);
    ecat_put32(b + 4, 0);                                   /* SYNC1 not used      */
    if (ecat_fpwr(m, s->station, ECAT_REG_DC_CYCLE0, b, 8) != 1) return ECAT_ERR_WKC;

    s->dc_sync0    = 1;
    m->dc_cycle_ns = cycle_ns;
    m->dc_shift_ns = shift_ns;
    return ECAT_OK;
}

int ecat_dc_activate(ecat_master_t *m)
{
    uint8_t b[8];
    uint64_t now;
    int i, any = 0;

    if (m->dc_active || !m->dc_inited)
        return ECAT_OK;
    for (i = 0; i < m->slave_count; i++)
        any |= m->slave[i].dc_sync0;
    if (!any)
        return ECAT_OK;

    /* one common start time in system time            */
    if (ecat_fprd(m, m->slave[m->dc_ref].station, ECAT_REG_DC_SYSTIME, b, 8) != 1)
        return ECAT_ERR_WKC;
    now = ecat_get64(b);
    m->dc_start = now + DC_START_DELAY_NS;

    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        if (!s->dc_sync0) continue;
        ecat_put64(b, m->dc_start);
        if (ecat_fpwr(m, s->station, ECAT_REG_DC_START0, b, 8) != 1) return ECAT_ERR_WKC;
    }
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        if (!s->dc_sync0) continue;
        b[0] = 0x03;                                        /* cyclic on + SYNC0 */
        if (ecat_fpwr(m, s->station, ECAT_REG_DC_SYNCACT, b, 1) != 1) return ECAT_ERR_WKC;
    }

    m->dc_time       = now;
    m->dc_err_ns     = 0;
    m->dc_corr_ns    = 0;
    m->dc_integ      = 0;
    m->dc_lock_count = 0;
    m->dc_locked     = 0;
    m->dc_outliers   = 0;
    m->dc_active     = 1;
    return ECAT_OK;
}

int32_t ecat_dc_sync_diff(ecat_master_t *m)
{
    uint8_t b[4];
    int32_t max = 0;
    int i;

    if (!m->dc_inited) return ECAT_ERR_DC;
    for (i = m->dc_ref; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        uint32_t v;
        int32_t d;
        if (!s->dc_capable) continue;
        if (ecat_fprd(m, s->station, ECAT_REG_DC_DIFF, b, 4) != 1) return ECAT_ERR_WKC;
        v = ecat_get32(b);
        /* bit 31: 1 = local time smaller than received; bit 30..0 magnitude */
        d = (int32_t)(v & 0x7FFFFFFFu);
        if (v & 0x80000000u) d = -d;
        s->dc_diff_ns = d;
        if (i == m->dc_ref) continue;
        if (d < 0) d = -d;
        if (d > max) max = d;
    }
    return max;
}

void ecat_dc_update(ecat_master_t *m, uint64_t t, int32_t late_us)
{
    int32_t c = (int32_t)m->dc_cycle_ns, e, corr;
    int64_t lim;

    m->dc_time = t;
    if (!m->dc_active || t < m->dc_start)
        return;                                   /* SYNC0 not started yet  */

    e = (int32_t)((t - m->dc_start) % (uint64_t)c) - (int32_t)m->dc_shift_ns;
    if (e > c / 2) e -= c;
    else if (e < -c / 2) e += c;
    m->dc_err_ns = e;

    if (e < c / 20 && e > -c / 20) m->dc_lock_count++;
    else m->dc_lock_count = 0;

    /* A frame sent too late or too early says little about the clocks:
     * too far off -> skip; otherwise subtract the known delay,
     * so that only the real clock difference is controlled. */
    if (late_us > c / 10000 || late_us < -(c / 10000))
        return;
    e -= late_us * 1000;

    /* Once locked, a real clock error grows only a few ns per cycle.
     * So a jump > 2% of the cycle is almost certainly OS jitter that could
     * not be measured: ignore it 2x, only believe the 3rd in a row.         */
    if (m->dc_locked && (e > c / 50 || e < -(c / 50))) {
        if (++m->dc_outliers < 3)
            return;
    } else {
        m->dc_outliers = 0;
    }

    m->dc_integ += e;
    lim = (int64_t)c * 64;
    if (m->dc_integ > lim) m->dc_integ = lim;
    if (m->dc_integ < -lim) m->dc_integ = -lim;

    corr = -(int32_t)(e / 8 + m->dc_integ / 256);
    if (corr > c / 10) corr = c / 10;
    if (corr < -c / 10) corr = -c / 10;
    m->dc_corr_ns = corr;
}

int ecat_dc_lock(ecat_master_t *m, uint32_t timeout_us)
{
    uint32_t t0 = ecat_time_us(m);
    m->dc_lock_count = 0;
    while (m->dc_lock_count < DC_LOCK_CYCLES) {
        if ((uint32_t)(ecat_time_us(m) - t0) > timeout_us)
            return ECAT_ERR_DC;
        ecat_wait_cycle(m);
        ecat_pd_exchange(m);
    }
    m->dc_locked = 1;
    return ECAT_OK;
}

void ecat_dc_disable(ecat_master_t *m)
{
    uint8_t b = 0;
    int i;
    for (i = 0; i < m->slave_count; i++) {
        ecat_slave_t *s = &m->slave[i];
        if (!s->dc_sync0) continue;
        ecat_fpwr(m, s->station, ECAT_REG_DC_SYNCACT, &b, 1);
        s->dc_sync0 = 0;
    }
    m->dc_active = 0;
    m->dc_inited = 0;
}
