// plc_axis.cpp - CiA402 drives: passes the words of the block ETC_AxisDS402
// (lib/st/etc_axis.st, core 0) to the guard on core 1 and back.
// Both directions are copied under a hardware spinlock. What is allowed is decided
// in lib/ethercat/src/ecat_axis_guard.c.
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "plc_config.h"
#if PLC_ETHERCAT
#include "plc_axis.h"
extern "C" {
#include "io_image.h"
#include "ecat_alias.h"
}

// Block not called for this long (or 3 x its own interval, at most 1 s): quick stop.
#define SILENT_MIN_US 100000u
#define SILENT_MAX_US 1000000u

#define DEVICE_BASE   1001u     // uiDevice of the first slave, as in plc_sdo.cpp

static spin_lock_t *lock;

static struct {
    ecat_guard_cmd_t  cmd;              // written by core 0
    uint32_t          t_put, silent_us;
    bool              used;
    ecat_guard_stat_t stat;             // written by core 1
    uint16_t          alias, device;    // written by core 1; device 0 = no drive here
} ch[ECAT_AXES_MAX];

static bool ready;                      // written by core 1: bus in OP, aliases known

static ecat_guard_t guard[ECAT_AXES_MAX];   // core 1 only
#endif

// ---------------------------------------------------------------- core 0

namespace strucpp {

// Called by ETC_AxisDS402 every scan. Return: statusword for the MC_ blocks.
// alias <> 0: the drive with that Alias ID, never another one; 0: drive number axis.
// flags: 1 = online, 2 = operation enabled, 4 = locked by the guard.
// device: 1001 + slave number, for the SDO blocks; 0 = no such drive.
uint16_t etc_axis_exchange(int16_t axis, uint16_t alias, uint16_t cw, int8_t mode, int32_t target, uint32_t vel,
                           uint32_t acc, uint32_t dec, int32_t min, int32_t max,
                           uint32_t standstill, int8_t *mode_act, int32_t *pos, int32_t *vel_act,
                           uint16_t *error, uint32_t *din, uint8_t *flags,
                           uint16_t *device)
{
    *device = 0;
#if PLC_ETHERCAT
    static uint32_t told[(ECAT_ALIAS_MAX + 32) / 32];   // missing aliases already reported
    ecat_guard_move_t v = { target, vel, acc, dec };
    uint32_t s = spin_lock_blocking(lock);
    bool up = ready;
    if (alias) {                        // look up every scan: the bus may have changed
        axis = -1;
        for (int i = 0; i < ECAT_AXES_MAX; i++)
            if (ch[i].device && ch[i].alias == alias) axis = (int16_t)i;
    }
    if (axis >= 0 && axis < ECAT_AXES_MAX) {
        uint32_t now = time_us_32(), dt = now - ch[axis].t_put;
        ecat_guard_cmd_t *c = &ch[axis].cmd;

        if (!ch[axis].used || dt > SILENT_MAX_US / 3) dt = SILENT_MAX_US / 3;
        ch[axis].silent_us = 3 * dt < SILENT_MIN_US ? SILENT_MIN_US : 3 * dt;
        ch[axis].t_put = now;
        ch[axis].used = true;
        c->min = min;
        c->max = max;
        c->standstill_vel = standstill;
        ecat_guard_put(c, cw, mode, &v);
        ecat_guard_stat_t st = ch[axis].stat;
        uint16_t sw = ecat_guard_statusword(c, &st);
        *device = ch[axis].device;
        spin_unlock(lock, s);

        *flags = st.valid ? 1 : 0;
        if (st.valid) {
            if ((st.in.statusword & 0x6F) == 0x27) *flags |= 2;
            *mode_act = st.in.mode;
            *pos = st.in.position;
            *vel_act = st.in.velocity;
            *error = st.in.error;
            *din = st.in.din;
        }
        if (st.locked) *flags |= 4;
        return sw;
    }
    spin_unlock(lock, s);
    if (alias && up) {
        unsigned a = alias <= ECAT_ALIAS_MAX ? alias : 0;       // 0 = all that are too large
        if (!(told[a / 32] >> (a % 32) & 1)) {
            told[a / 32] |= 1u << (a % 32);
            log_msg("uiAlias %u: no drive with this Alias ID, the axis stays off", alias);
        }
    }
#endif
    (void)cw; (void)mode; (void)target; (void)vel; (void)acc; (void)dec; (void)min; (void)max;
    (void)standstill; (void)mode_act; (void)pos; (void)vel_act; (void)error; (void)din; (void)axis; (void)alias;
    *flags = 4;
    return 0x0008;                      // no such axis: fault
}

} // namespace strucpp

// ---------------------------------------------------------------- core 1

#if PLC_ETHERCAT

void plc_axis_init(void)
{
    lock = spin_lock_init(spin_lock_claim_unused(true));
}

static void copy_cmd(int i, ecat_guard_cmd_t *c, int *fresh)
{
    uint32_t s = spin_lock_blocking(lock);
    *c = ch[i].cmd;
    *fresh = ch[i].used && time_us_32() - ch[i].t_put <= ch[i].silent_us;
    spin_unlock(lock, s);
}

static void copy_stat(int i)
{
    uint32_t s = spin_lock_blocking(lock);
    ch[i].stat = guard[i].st;
    spin_unlock(lock, s);
}

void plc_axis_start(int i, const ecat_cia402_t *ax, uint16_t alias)
{
    ecat_guard_cmd_t c;
    int fresh;
    copy_cmd(i, &c, &fresh);
    ecat_guard_init(&guard[i], ax, &c);
    uint32_t s = spin_lock_blocking(lock);
    ch[i].stat = guard[i].st;           // locked, together with whose drive it is
    ch[i].alias = alias;
    ch[i].device = (uint16_t)(DEVICE_BASE + ax->slave);
    spin_unlock(lock, s);
}

void plc_axis_ready(void)
{
    uint32_t s = spin_lock_blocking(lock);
    ready = true;
    spin_unlock(lock, s);
}

void plc_axis_step(int i, ecat_cia402_t *ax, int run)
{
    ecat_guard_cmd_t c;
    int fresh;
    copy_cmd(i, &c, &fresh);
    ecat_guard_step(&guard[i], ax, &c, run && fresh, time_us_32());
    copy_stat(i);
}

void plc_axis_down(int i)
{
    guard[i].st.valid = 0;
    guard[i].st.locked = 1;
    uint32_t s = spin_lock_blocking(lock);
    ch[i].stat = guard[i].st;
    ch[i].alias = ch[i].device = 0;
    ready = false;
    spin_unlock(lock, s);
}

const ecat_guard_stat_t *plc_axis_stat(int i) { return &guard[i].st; }

#endif
