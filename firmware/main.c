/*
 * main.c - boards with a W5500 or W6300: PLC program (STruC++) with EtherCAT I/O.
 *
 * Core 1: EtherCAT master + I/O API (lib/ethercat). Free-running cycle of
 *         ECAT_CYCLE_US without DC; with a CiA402 drive on the bus a cycle of
 *         ECAT_DRIVE_CYCLE_NS with DC. Every cycle: module inputs to the shared
 *         image, the PLC output image to the modules.
 *         Only core 1 calls ecat_* (not thread-safe).
 * Core 0: PLC runtime (plc_runtime.cpp) and the USB output.
 * See docs/how_it_works.txt.
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "ecat_master.h"
#include "ecat_coe.h"
#include "ecat_io.h"
#include "ecat_cia402.h"
#include "io_image.h"
#include "local_io.h"
#include "plc_axis.h"
#include "ecat_alias.h"
#include "plc_sdo.h"
#include "drive.h"
#include "plc_config.h"

/* Ethernet chip of the board */
#if PLC_W6300
#include "ecat_hal_w6300_pico.h"
#define ETH_NAME          "W6300"
#define eth_open(h)       ecat_hal_w6300_pico_open(h, ECAT_QSPI_HZ)
#define eth_hz()          ecat_hal_w6300_pico_hz()
#define eth_link()        (ecat_hal_w6300_phy(ecat_hal_w6300_pico_ctx()) & 1)
#define eth_memtest()     ecat_hal_w6300_memtest(ecat_hal_w6300_pico_ctx())
#else
#include "ecat_hal_w55rp20.h"
#define ETH_NAME          "W5500"
#define eth_open(h)       ecat_hal_w55rp20_open(h, ECAT_SPI_HZ)
#define eth_hz()          ecat_hal_w55rp20_spi_hz()
#define eth_link()        ecat_hal_w55rp20_link()
#define eth_memtest()     ecat_hal_w5500_memtest(ecat_hal_w55rp20_ctx())
#endif

#if IMG_MOD_MAX != ECAT_IO_MAX
#error "IMG_MOD_MAX must equal ECAT_IO_MAX"
#endif

void plc_main(void);                 /* plc_runtime.cpp, does not return */
int  plc_uses_drive_io(void);        /* program has addresses %..300 - 339 */

static ecat_hal_t    hal;
static ecat_master_t m;

typedef struct { uint32_t vendor, product; } exp_mod_t;
static const exp_mod_t expected[] = { PLC_EXPECTED_MODULES { 0, 0 } };
#define N_EXPECTED ((int)(sizeof expected / sizeof expected[0]) - 1)

static img_layout_t first;           /* setup at the first start */
static int          have_first;
static img_layout_t cur;
static int          layout_ok;       /* cur matches: image valid */

/* CiA402 drives, in cable order */
static ecat_cia402_t axis[ECAT_AXES_MAX];
static uint16_t      axis_alias[ECAT_AXES_MAX];   /* Alias ID, 0 = none (usable) */
static int           n_axes;
static int           drive_io;       /* 1 = drives as I/O (drive.c), 0 = guard */
static int           no_drives;      /* DC failed: start without the drives */

/* ---------------- startup ---------------- */

static int is_io_slave(int s)
{
    int i;
    for (i = 0; i < ecat_io_count(); i++)
        if (ecat_io_slave(i) == s) return 1;
    return 0;
}

static int is_axis_slave(int s)
{
    int i;
    for (i = 0; i < n_axes; i++)
        if (axis[i].slave == s) return 1;
    return 0;
}

/* Settings of the drive that matter for the program; "-" = object not there. */
static void log_drive(int slave)
{
    static const struct { uint16_t idx; uint8_t sub; const char *name; } obj[] = {
        { 0x6091, 1, "gear motor" }, { 0x6091, 2, "gear shaft" },
        { 0x607D, 1, "min pos" },    { 0x607D, 2, "max pos" },
        { 0x6085, 0, "quick stop dec" }, { 0x6098, 0, "homing method" },
    };
    unsigned i;
    for (i = 0; i < sizeof obj / sizeof obj[0]; i++) {
        uint32_t v = 0;
        int r = ecat_sdo_read_uint(&m, slave, obj[i].idx, obj[i].sub, &v);
        if (r < 0)
            log_msg("   %04X:%02X %s -", obj[i].idx, obj[i].sub, obj[i].name);
        else
            log_msg("   %04X:%02X %s %ld", obj[i].idx, obj[i].sub, obj[i].name,
                    obj[i].idx == 0x6098 ? (long)(int8_t)v : (long)(int32_t)v);
    }
}

/* Find and configure the drives, in PREOP. A drive that fails is left out: it
 * may not block the I/O. */
static void setup_drives(void)
{
    int i, r, a;

    n_axes = 0;
    if (no_drives) {
        log_msg("starting without the drives");
        return;
    }
    ecat_read_aliases(&m);             /* errors: per drive, from ecat_drive_alias */
    for (i = 0; i < m.slave_count; i++) {
        if (is_io_slave(i) || !ecat_is_cia402(&m, i))
            continue;
        if (n_axes >= ECAT_AXES_MAX) {
            log_msg("slave %d: more than %d drives, ignored", i, ECAT_AXES_MAX);
            continue;
        }
        r = ecat_cia402_config(&axis[n_axes], &m, i, ECAT_DRIVE_CYCLE_NS);
        if (r < 0) {
            log_msg("slave %d: drive not configured: %s (SDO abort 0x%08lX)", i,
                    ecat_strerror(r), (unsigned long)m.slave[i].sdo_abort);
            continue;
        }
        a = ecat_drive_alias(&m, i);
        axis_alias[n_axes] = (uint16_t)(a > 0 ? a : 0);
        log_msg("axis %d: slave %d, alias %d, CiA402 drive", n_axes, i, m.slave[i].alias);
        if (a < 0)
            log_msg("   alias not usable: %s", ecat_strerror(a));
        log_drive(i);
        n_axes++;
    }
}

/* Slaves that are not an I/O module get no addresses: say so, and why a
 * slave was skipped. A coupler (EK1100) simply has no process data. */
static void log_ignored(void)
{
    int i;
    for (i = 0; i < m.slave_count; i++) {
        const ecat_slave_t *s = &m.slave[i];
        if (is_io_slave(i) || ((is_axis_slave(i) || drives_is_slave(i)) && !s->skip_err)) continue;
        if (s->skip_err)
            log_msg("slave %d unknown: ignored, no addresses (left in PREOP: %s, AL code 0x%04X)",
                    i, ecat_strerror(s->skip_err), s->al_code);
        else if (s->out_bytes || s->in_bytes)
            log_msg("slave %d unknown: ignored, no addresses", i);
        else
            log_msg("slave %d: no process data (coupler?), no addresses", i);
    }
}

static int ecat_setup(void)
{
    int i, n, r;

    n = ecat_scan(&m);
    if (n < 0) {
        log_msg("scan: %s (link %s)", ecat_strerror(n), eth_link() ? "yes" : "NO");
        return n;
    }
    log_msg("%d slave(s):", n);
    for (i = 0; i < n; i++) {
        char type[17];
        if (ecat_read_name(&m, i, type, sizeof type, NULL, 0) < 0 || !type[0])
            strcpy(type, "-");
        log_msg(" [%d] vendor 0x%08lX product 0x%08lX %s", i,
                (unsigned long)m.slave[i].vendor_id, (unsigned long)m.slave[i].product_code, type);
    }
    if ((r = ecat_io_bind(&m)) < 0) {
        log_msg("I/O modules: %s", ecat_strerror(r));
        return r;
    }
    /* unknown slaves may not block the bus */
    for (i = 0; i < n; i++)
        m.slave[i].optional = (uint8_t)!is_io_slave(i);
    /* The program decides who controls the drives, never both: drive.c when it uses
     * the addresses %..300, otherwise the guard (ETC_AxisDS402). */
    drive_io = plc_uses_drive_io();
    if (drive_io) {
        n_axes = 0;
        drives_config(&m);
    } else
        setup_drives();
    if ((r = ecat_config_map(&m)) < 0) {
        log_msg("config_map: %s", ecat_strerror(r));
        return r;
    }
    log_ignored();
    for (i = 0; i < ECAT_AXES_MAX; i++)
        plc_axis_down(i);              /* forget the drives of the last start */
    for (i = 0; i < n_axes; i++) {
        if ((r = ecat_cia402_start(&axis[i])) < 0)
            log_msg("axis %d: not available: %s", i, ecat_strerror(r));
        else
            plc_axis_start(i, &axis[i], axis_alias[i]);
    }
    if ((r = ecat_start_op(&m, ECAT_CYCLE_US)) < 0) {
        if (r == ECAT_ERR_DC && !drive_io)
            no_drives = 1;             /* no DC lock: next attempt with the I/O only */
        /* A slave that refuses OP (e.g. a drive that expects DC) does not
         * block the I/O: only give up if an I/O module is not in OP. */
        int io_ok = ecat_read_states(&m) >= 0;
        log_msg("OP: %s", ecat_strerror(r));
        for (i = 0; i < m.slave_count; i++)
            if ((m.slave[i].al_status & 0x1F) != ECAT_STATE_OP)
                log_msg("  slave %d not in OP: AL 0x%02X code 0x%04X", i,
                        m.slave[i].al_status, m.slave[i].al_code);
        for (i = 0; i < ecat_io_count(); i++)
            if ((m.slave[ecat_io_slave(i)].al_status & 0x1F) != ECAT_STATE_OP)
                io_ok = 0;
        if (!io_ok)
            return r;
        log_msg("  all I/O modules in OP: continuing without the other slave(s)");
    }
    drives_start();
    plc_axis_ready();
    log_msg("OP, image %u bytes, WKC %d, cycle %lu us", m.iomap_size, m.expected_wkc,
            (unsigned long)m.cycle_us);
    return 0;
}

static int nz(int v) { return v < 0 ? 0 : v; }

/* Places in the image: every module starts on a new byte / a new word.
 * Return NULL or an error message. */
static const char *build_layout(img_layout_t *L)
{
    static char err[96];
    int i, ch, di = 0, dq = 0, ai = 0, ao = 0;

    memset(L, 0, sizeof *L);
    L->n_modules = ecat_io_count();
    L->n_drives  = drives_count();
    for (i = 0; i < L->n_modules; i++) {
        img_module_t *M = &L->mod[i];
        int s = ecat_io_slave(i);

        ecat_io_name(i, M->name, sizeof M->name);
        M->slave   = (uint16_t)s;
        M->vendor  = m.slave[s].vendor_id;
        M->product = m.slave[s].product_code;
        M->ndi = (uint8_t)nz(ecat_io_num_inputs(i));
        M->ndo = (uint8_t)nz(ecat_io_num_outputs(i));
        M->nai = (uint8_t)nz(ecat_io_num_ain(i));
        M->nao = (uint8_t)nz(ecat_io_num_aout(i));
        if (M->ndi > 32 || M->ndo > 32) {
            snprintf(err, sizeof err, "module %d (%s): more than 32 digital channels", i, M->name);
            return err;
        }
        M->di_byte = (uint8_t)di;  di += (M->ndi + 7) / 8;
        M->do_byte = (uint8_t)dq;  dq += (M->ndo + 7) / 8;
        M->ai_word = (uint8_t)ai;  ai += M->nai;
        M->ao_word = (uint8_t)ao;  ao += M->nao;
        if (di > IMG_BUS_MAX || dq > IMG_BUS_MAX || ai > IMG_BUS_MAX || ao > IMG_BUS_MAX) {
            snprintf(err, sizeof err, "too many channels from module %d on (max %d bytes/words)",
                     i, IMG_BUS_MAX);
            return err;
        }
        for (ch = 0; ch < M->ndi; ch++)
            L->di_mask[M->di_byte + ch / 8] |= (uint8_t)(1u << (ch % 8));
        for (ch = 0; ch < M->ndo; ch++)
            L->do_mask[M->do_byte + ch / 8] |= (uint8_t)(1u << (ch % 8));
    }
    L->di_bytes = (uint8_t)di;
    L->do_bytes = (uint8_t)dq;
    L->ai_words = (uint8_t)ai;
    L->ao_words = (uint8_t)ao;
    return NULL;
}

static void log_layout(const img_layout_t *L)
{
    int i;
    log_msg("I/O modules and addresses:");
    for (i = 0; i < L->n_modules; i++) {
        const img_module_t *M = &L->mod[i];
        char d[40] = "", q[40] = "", a[24] = "", o[24] = "";
        if (M->ndi) snprintf(d, sizeof d, " %%IX%u.0..%%IX%u.%u", M->di_byte,
                             M->di_byte + (M->ndi - 1) / 8, (M->ndi - 1) % 8);
        if (M->ndo) snprintf(q, sizeof q, " %%QX%u.0..%%QX%u.%u", M->do_byte,
                             M->do_byte + (M->ndo - 1) / 8, (M->ndo - 1) % 8);
        if (M->nai) snprintf(a, sizeof a, " %%IW%u..%%IW%u", M->ai_word, M->ai_word + M->nai - 1);
        if (M->nao) snprintf(o, sizeof o, " %%QW%u..%%QW%u", M->ao_word, M->ao_word + M->nao - 1);
        log_msg(" io %d slave %u %-10s%s%s%s%s", i, M->slave, M->name, d, q, a, o);
    }
    for (i = 0; i < L->n_drives; i++)
        log_msg(" drive %d: %%IW%d %%ID%d.. / %%QW%d %%QD%d..", i, IMG_DRV_BASE + IMG_DRV_STEP * i,
                IMG_DRV_BASE + IMG_DRV_STEP * i, IMG_DRV_BASE + IMG_DRV_STEP * i,
                IMG_DRV_BASE + IMG_DRV_STEP * i);
    log_msg("Table for PLC_EXPECTED_MODULES (plc_config.h):");
    for (i = 0; i < L->n_modules; i++)
        log_msg("    { 0x%08lX, 0x%08lX },  \\", (unsigned long)L->mod[i].vendor,
                (unsigned long)L->mod[i].product);
}

/* Does the setup match? Return NULL or an error message. */
static const char *check_layout(const img_layout_t *L)
{
    static char err[96];
    int i;

    if (N_EXPECTED > 0) {
        if (L->n_modules != N_EXPECTED) {
            snprintf(err, sizeof err, "%d I/O modules on the bus, %d expected",
                     L->n_modules, N_EXPECTED);
            return err;
        }
        for (i = 0; i < N_EXPECTED; i++)
            if (L->mod[i].vendor != expected[i].vendor || L->mod[i].product != expected[i].product) {
                snprintf(err, sizeof err, "module %d is %s (0x%08lX), expected product 0x%08lX",
                         i, L->mod[i].name, (unsigned long)L->mod[i].product,
                         (unsigned long)expected[i].product);
                return err;
            }
    }
    if (have_first) {
        if (L->n_modules != first.n_modules) {
            snprintf(err, sizeof err, "%d I/O modules, there were %d at the start",
                     L->n_modules, first.n_modules);
            return err;
        }
        if (L->n_drives != first.n_drives) {
            snprintf(err, sizeof err, "%d drives, there were %d at the start",
                     L->n_drives, first.n_drives);
            return err;
        }
        for (i = 0; i < L->n_modules; i++) {
            const img_module_t *a = &L->mod[i], *b = &first.mod[i];
            if (a->vendor != b->vendor || a->product != b->product || a->ndi != b->ndi ||
                a->ndo != b->ndo || a->nai != b->nai || a->nao != b->nao) {
                snprintf(err, sizeof err, "module %d is %s, was %s at the start", i, a->name, b->name);
                return err;
            }
        }
    }
    return NULL;
}

/* ---------------- cycle ---------------- */

static void read_inputs(img_in_t *in)
{
    int i, b, ch, all_ok = 1;

    memset(in, 0, sizeof *in);
    if (!layout_ok)
        return;                                    /* everything 0, also %IX90.0 */
    for (i = 0; i < cur.n_modules; i++) {
        const img_module_t *M = &cur.mod[i];
        if (ecat_io_ok(i))
            in->di[IMG_MODOK_BYTE + i / 8] |= (uint8_t)(1u << (i % 8));
        else
            all_ok = 0;
        if (M->ndi) {
            uint32_t v = ecat_io_read(i);
            for (b = 0; b < (M->ndi + 7) / 8; b++)
                in->di[M->di_byte + b] = (uint8_t)(v >> (8 * b)) & cur.di_mask[M->di_byte + b];
        }
        for (ch = 0; ch < M->nai; ch++) {
            int32_t v = 0;
            int r = ecat_io_ain_get(i, ch, &v);
            if (v > 32767) v = 32767;
            if (v < -32768) v = -32768;
            in->ai[M->ai_word + ch] = (int16_t)v;
            in->ai[IMG_AI_FAULT + M->ai_word + ch] =
                r > 0 ? (int16_t)(r & ECAT_IO_AI_FAULTS) : r < 0 ? IMG_AI_NOCOMM : 0;
        }
    }
    if (all_ok)
        in->di[IMG_STAT_BYTE] = 1;
    drives_read(in);
}

static void write_outputs(const img_out_t *out)
{
    int i, b, ch;

    for (i = 0; i < cur.n_modules; i++) {
        const img_module_t *M = &cur.mod[i];
        if (M->ndo) {
            uint32_t v = 0;
            for (b = 0; b < (M->ndo + 7) / 8; b++)
                v |= (uint32_t)(out->dq[M->do_byte + b] & cur.do_mask[M->do_byte + b]) << (8 * b);
            ecat_io_write(i, v);       /* every cycle: covers rejected writes */
        }
        for (ch = 0; ch < M->nao; ch++)
            ecat_io_aout_set(i, ch, out->aq[M->ao_word + ch]);
    }
}

/* Drives: words of the program through the guard (plc_axis.cpp), report changes. */
static void run_drives(int run, int log_pos)
{
    static ecat_guard_stat_t prev[ECAT_AXES_MAX];
    int i;

    for (i = 0; i < n_axes; i++) {
        const ecat_guard_stat_t *s = plc_axis_stat(i);
        ecat_guard_stat_t *p = &prev[i];
        int changed, pos;

        if (!axis[i].ready)
            continue;
        plc_axis_step(i, &axis[i], run);
        if (s->locks != p->locks && s->reason != ECAT_LOCK_START)
            log_msg("axis %d: switched off: %s", i, ecat_guard_reason_str(s->reason));
        if (p->valid && !s->valid)
            log_msg("axis %d: communication NOT OK", i);
        changed = s->valid && (!p->valid || s->in.error != p->in.error ||
                               (s->in.statusword & 0x6F) != (p->in.statusword & 0x6F));
        pos = s->valid && log_pos && s->in.position != p->in.position;
        if (changed)
            log_msg("axis %d: %s (statusword 0x%04X, error 0x%04X), position %ld", i,
                    ecat_cia402_state_str(s->in.statusword), s->in.statusword, s->in.error,
                    (long)s->in.position);
        else if (pos)
            log_msg("axis %d: position %ld", i, (long)s->in.position);
        {
            int32_t old = p->in.position;
            *p = *s;
            if (!changed && !pos)
                p->in.position = old;            /* last one that was reported */
        }
    }
}

/* Before the bus stops: brake the drives while there are still frames. */
static void stop_drives(void)
{
    int i, n, busy = 1;

    for (n = 0; n < 125 && busy; n++) {
        ecat_wait_cycle(&m);
        ecat_pd_exchange(&m);
        busy = 0;
        run_drives(0, 0);
        for (i = 0; i < n_axes; i++) {
            const ecat_guard_stat_t *s = plc_axis_stat(i);
            uint16_t st = s->in.statusword & 0x6F;
            if (axis[i].ready && s->valid && (st == 0x27 || st == 0x07))
                busy = 1;
        }
    }
    for (i = 0; i < ECAT_AXES_MAX; i++)
        plc_axis_down(i);
}

/* Returns when a full restart is needed. */
static void ecat_run(void)
{
    static img_in_t  in;
    static img_out_t out;
    uint32_t bad_t = 0, t_log = time_us_32(), t_start = t_log, t_pos = t_log, t_prev = t_log;
    uint8_t ok_prev[IMG_MOD_MAX];
    int i, settled = 0;

    for (;;) {
        uint32_t t0;
        int rr, log_pos, plc_run;

        ecat_wait_cycle(&m);
        t0 = time_us_32();
        if (ecat_pd_exchange(&m) != m.expected_wkc)
            io_status.wkc_err++;
        rr = ecat_recover(&m);
        ecat_io_process();
        log_pos = t0 - t_pos >= 1000000u;      /* position: at most once a second */
        if (log_pos)
            t_pos = t0;

        read_inputs(&in);
        io_image_put_inputs(&in);
        plc_run = io_image_get_outputs(&out) && layout_ok;
        if (!plc_run)
            memset(&out, 0, sizeof out);
        run_drives(plc_run, log_pos);
        drives_write(&out, plc_run);
        if (layout_ok) {
            write_outputs(&out);
            plc_sdo_step(&m);          /* SDO write of the program, if any */
        }

        io_status.cycles++;
        io_status.cycle_us = time_us_32() - t0;
        if (io_status.cycle_us > io_status.max_cycle_us) {
            io_status.max_cycle_us = io_status.cycle_us;
            io_status.max_cycle_at = io_status.cycles;
        }
        if (t0 - t_prev > io_status.late_us) {
            io_status.late_us = t0 - t_prev;
            io_status.late_at = io_status.cycles;
        }
        if (t0 - t_prev > m.cycle_us + m.cycle_us / 4)
            io_status.late_n++;
        t_prev = t0;
        if (m.dc_active && settled) {
            io_status.dc_err = m.dc_err_ns;
            if (m.dc_err_ns < io_status.dc_min) io_status.dc_min = m.dc_err_ns;
            if (m.dc_err_ns > io_status.dc_max) io_status.dc_max = m.dc_err_ns;
        }

        /* Report modules that drop out or come back. Not during the first
         * ECAT_SETTLE_US after OP: ecat_io_ok still toggles then (slaves only
         * seen in OP by ecat_recover, first cycles with a low WKC). After that,
         * report once the modules that are still not OK. */
        if (!settled) {
            if (time_us_32() - t_start >= ECAT_SETTLE_US) {
                settled = 1;
                for (i = 0; i < cur.n_modules; i++) {
                    ok_prev[i] = (uint8_t)ecat_io_ok(i);
                    if (!ok_prev[i])
                        log_msg("io %d (%s): communication NOT OK after the start",
                                i, cur.mod[i].name);
                }
            }
        } else {
            for (i = 0; i < cur.n_modules; i++) {
                uint8_t ok = (uint8_t)ecat_io_ok(i);
                if (ok != ok_prev[i])
                    log_msg("io %d (%s): communication %s", i, cur.mod[i].name,
                            ok ? "OK again" : "NOT OK");
                ok_prev[i] = ok;
            }
        }

        if (rr < 0) {                          /* slave in INIT or address lost */
            if (!bad_t)
                bad_t = time_us_32() | 1;
            else if (time_us_32() - bad_t > ECAT_RESTART_US) {
                log_msg("bus: full restart needed (%s)", ecat_strerror(rr));
                return;
            }
        } else
            bad_t = 0;

        if (time_us_32() - t_log >= 10000000u) {   /* every 10 s, only on errors */
            t_log += 10000000u;
            if (m.last_wkc != m.expected_wkc || rr != 0)
                log_msg("bus: WKC %d/%d, %lu bad cycles, %d slave(s) not in OP",
                        m.last_wkc, m.expected_wkc, (unsigned long)io_status.wkc_err, rr);
        }
    }
}

/* Report once, not every second: without EtherCAT this may last forever. */
static void wait_link(void)
{
    if (eth_link())
        return;
    log_msg("no Ethernet link: waiting for the bus");
    while (!eth_link())
        sleep_ms(500);
    log_msg("Ethernet link up");
}

static void core1_main(void)
{
    int r;

    local_io_guard_start();              /* also works without a bus */
    r = eth_open(&hal);
    if (r < 0) {
        for (;;) {
            log_msg(ETH_NAME " init error %d (-1 reset, -2 no " ETH_NAME ", -3 socket)", r);
            sleep_ms(2000);
        }
    }
    {
        uint32_t bad = eth_memtest();
        if (bad) {
            for (;;) {
                log_msg("SPI test: %lu bad bytes, stopped", (unsigned long)bad);
                sleep_ms(2000);
            }
        }
    }
    log_msg(ETH_NAME " ok, SPI %lu Hz", (unsigned long)eth_hz());
    wait_link();
    ecat_init(&m, &hal);
    m.dc_force_cycle = 1;                /* AS715N: see ecat_cia402_config */

    for (;;) {
        const char *e;

        while (ecat_setup() < 0) {
            ecat_stop(&m);
            sleep_ms(2000);
            wait_link();
            log_msg("retrying...");
        }
        e = build_layout(&cur);
        if (!e)
            e = check_layout(&cur);
        log_layout(&cur);
        if (e) {
            layout_ok = 0;
            snprintf(io_status.bus_error, sizeof io_status.bus_error, "%s", e);
            log_msg("SETUP MISMATCH: %s. Outputs stay off.", e);
            __dmb();
            io_status.bus_state = BUS_ERROR;
        } else {
            if (!have_first) {
                first = cur;
                have_first = 1;
                io_image_set_layout(&first);
            }
            layout_ok = 1;
            io_status.bus_error[0] = 0;
            __dmb();
            io_status.bus_state = BUS_RUN;
        }
        ecat_run();

        plc_sdo_bus_down();
        stop_drives();
        no_drives = 0;
        layout_ok = 0;
        io_status.restarts++;
        io_status.bus_state = BUS_RESTART;
        {
            static img_in_t empty;              /* inputs and status 0 */
            io_image_put_inputs(&empty);
        }
        ecat_stop(&m);
        sleep_ms(500);
    }
}

/* Core 1 runs the whole master (scan buffers + vsnprintf in the log): the
 * default core 1 stack is too small. Own stack of 8 KB. */
static uint32_t core1_stack[0x2000 / sizeof(uint32_t)];

int main(void)
{
    stdio_init_all();
    io_image_init();
    plc_axis_init();
    log_msg("PLC with EtherCAT I/O on " PLC_BOARD_NAME);
    multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof core1_stack);
    plc_main();
}
