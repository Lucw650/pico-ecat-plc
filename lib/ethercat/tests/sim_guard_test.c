/*
 * sim_guard_test.c - the guard between a program and a CiA402 drive
 * (ecat_axis_guard.c), on the simulated bus.
 *
 *   gcc -std=gnu11 -Wall -Wextra -Ilib/ethercat/src -Ilib/ethercat/tests \
 *       lib/ethercat/tests/sim_guard_test.c lib/ethercat/tests/sim_hal.c \
 *       lib/ethercat/src/ecat_*.c -o sim_guard_test && ./sim_guard_test
 */
#include <stdio.h>
#include <string.h>
#include "ecat_master.h"
#include "ecat_axis_guard.h"
#include "sim_hal.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static ecat_hal_t hal;
static ecat_master_t m;
static ecat_cia402_t ax;
static ecat_guard_t g;
static ecat_guard_cmd_t c;
static ecat_guard_move_t v = { 0, 10000, 0, 0 };    /* 20 units per cycle */
static int run = 1;

static void cycles(int n)
{
    while (n--) {
        ecat_wait_cycle(&m);
        ecat_pd_exchange(&m);
        ecat_recover(&m);
        ecat_guard_step(&g, &ax, &c, run, ecat_time_us(&m));
    }
}

/* one scan of the program; returns the statusword it would see */
static uint16_t put(uint16_t cw, int mode, int n)
{
    ecat_guard_put(&c, cw, (int8_t)mode, &v);
    cycles(n);
    return ecat_guard_statusword(&c, &g.st);
}

static void enable(void)
{
    put(0, 1, 2); put(0x06, 1, 3); put(0x07, 1, 3);
    CHECK((put(0x0F, 1, 4) & 0x6F) == 0x27, "not enabled: 0x%04X", g.st.in.statusword);
    CHECK(!g.st.locked, "locked: %s", ecat_guard_reason_str(g.st.reason));
}

static int until(uint16_t cw, int mode, uint16_t bits)       /* returns scans */
{
    int n = 0;
    while (!(put(cw, mode, 2) & bits) && ++n < 500) { }
    return n;
}

int main(void)
{
    int r, i, n, pos;
    uint16_t sw;

    sim_hal_open(&hal, 2);
    sim_od_new(1, 0x60FD, 0, 0);
    sim_od_new(1, 0x607C, 0, 0);
    ecat_init(&m, &hal);
    m.dc_force_cycle = 1;
    CHECK(ecat_scan(&m) == 2, "scan");
    m.slave[0].optional = 1;
    r = ecat_cia402_config(&ax, &m, 1, 1000000);        /* 1 ms: a fast test */
    CHECK(r == 0, "config %s", ecat_strerror(r));
    CHECK(ecat_config_map(&m) == 0 && ecat_cia402_start(&ax) == 0, "map");
    c.standstill_vel = 10;
    ecat_guard_init(&g, &ax, &c);
    CHECK(ecat_guard_statusword(&c, &g.st) & 8, "no fault while offline");
    CHECK(ecat_start_op(&m, 0) == 0, "OP");

    /* a program that starts with "enable" may not switch the drive on */
    put(0x0F, 1, 20); put(0x06, 1, 5); put(0x07, 1, 5); put(0x0F, 1, 5);
    CHECK(g.st.locked && (g.st.in.statusword & 0x4F) == 0x40, "on without off first");
    enable();
    CHECK(sim_drive_pos(1) == 2000, "moved by enabling");

    /* A -> B; done only for the new movement */
    v.target = 6000;
    sw = put(0x1F, 1, 1);
    CHECK((sw & 0x1400) == 0x1000, "first scan 0x%04X", sw);
    n = until(0x1F, 1, 0x0400);
    CHECK(sim_drive_pos(1) == 6000 && n > 40, "position %d, %d scans", sim_drive_pos(1), n);
    CHECK((put(0x1F, 1, 60) & 0x4000), "no standstill");
    CHECK(!(put(0x0F, 1, 0) & 0x3400), "result without start");
    v.target = 7000;                                     /* start after 1 cycle low */
    put(0x0F, 1, 1);
    CHECK(!(put(0x1F, 1, 0) & 0x0400), "old done");
    CHECK(!(put(0x1F, 1, 1) & 0x0400), "old done");
    until(0x1F, 1, 0x0400);
    CHECK(sim_drive_pos(1) == 7000, "position %d", sim_drive_pos(1));
    put(0x0F, 1, 0);                                     /* bit 4 low, never seen by the bus */
    until(0x1F, 1, 0x0400);                              /* same target again */
    CHECK(sim_drive_pos(1) == 7000 && g.st.result == ECAT_GUARD_DONE, "same target");

    /* later changes of the program do not touch a running movement; replace it */
    put(0x0F, 1, 3); v.target = 9000; put(0x1F, 1, 20);
    v.target = 0; v.velocity = 0; put(0x0F, 1, 20);
    CHECK(ecat_get32(ax.target) == 9000 && ecat_get32(ax.vel) == 10000, "values changed");
    v.velocity = 10000; v.target = 7000; until(0x1F, 1, 0x0400);
    CHECK(sim_drive_pos(1) == 7000, "replaced: %d", sim_drive_pos(1));

    /* relative: from the last target */
    for (i = 0; i < 2; i++) { v.target = 100; put(0x4F, 1, 3); until(0x5F, 1, 0x0400); }
    CHECK(sim_drive_pos(1) == 7200, "relative: %d", sim_drive_pos(1));

    /* refused: velocity 0, outside the limits, other mode */
    put(0x0F, 1, 3); v.velocity = 0; CHECK(put(0x1F, 1, 5) & 0x2000, "velocity 0"); v.velocity = 10000;
    c.min = 0; c.max = 8000;
    put(0x0F, 1, 3); v.target = 8001; CHECK(put(0x1F, 1, 5) & 0x2000, "limit");
    put(0x0F, 1, 3); v.target = -1;   CHECK(put(0x1F, 1, 5) & 0x2000, "limit");
    put(0x4F, 1, 3); v.target = 801;  CHECK(put(0x5F, 1, 5) & 0x2000, "relative limit");
    put(0x0F, 1, 3); CHECK(put(0x1F, 3, 5) & 0x2000, "mode 3");
    put(0x0F, 1, 60);
    CHECK(sim_drive_pos(1) == 7200, "moved: %d", sim_drive_pos(1));
    c.min = c.max = 0;

    /* stop: error for the movement, no start meanwhile, does not go on afterwards */
    v.target = 12000; put(0x1F, 1, 40);
    sw = put(0x11F, 1, 4);
    CHECK((sw & 0x2400) == 0x2000, "stop: 0x%04X", sw);
    pos = sim_drive_pos(1);
    CHECK(pos > 7200 && pos < 12000 && (put(0x11F, 1, 70) & 0x4000), "no standstill at %d", pos);
    put(0x10F, 1, 2); CHECK(put(0x11F, 1, 5) & 0x2000, "start during stop");
    put(0x0F, 1, 100);
    CHECK(sim_drive_pos(1) == pos, "goes on after the stop: %d -> %d", pos, sim_drive_pos(1));
    v.target = 12000; put(0x1F, 1, 20); put(0x10F, 1, 1); put(0x0F, 1, 100);   /* short stop */
    pos = sim_drive_pos(1); put(0x0F, 1, 50);
    CHECK(pos < 12000 && sim_drive_pos(1) == pos, "short stop: %d", sim_drive_pos(1));
    v.target = 8000; until(0x1F, 1, 0x0400);
    CHECK(sim_drive_pos(1) == 8000, "after the stop: %d", sim_drive_pos(1));

    /* switching off while moving, bit 3 first (MC_Power): brake, do not coast */
    put(0x0F, 1, 3); v.target = 0; put(0x1F, 1, 20);
    put(0x17, 1, 5); CHECK((g.st.in.statusword & 0x6F) == 0x27, "bit 3 passed on");
    put(0x04, 1, 10);
    CHECK((g.st.in.statusword & 0x4F) == 0x40 && !sim_drive_coasts(1), "off: 0x%04X", g.st.in.statusword);
    CHECK(sim_drive_pos(1) > 6000, "position %d", sim_drive_pos(1));

    /* program stops or hangs while moving */
    enable(); v.target = 0; put(0x1F, 1, 20); pos = sim_drive_pos(1);
    n = (int)g.st.locks; run = 0; cycles(10); run = 1;
    CHECK(!sim_drive_coasts(1) && pos - sim_drive_pos(1) < 100, "no quick stop");
    CHECK(g.st.locked && g.st.reason == ECAT_LOCK_PROGRAM && (int)g.st.locks == n + 1, "lock");
    sw = put(0x1F, 1, 1); CHECK((sw & 0x2008) == 0x2008, "MC_Power sees nothing: 0x%04X", sw);
    for (i = 0; i < 5; i++) sw = put(0x1F, 1, 20);
    CHECK(!(sw & 8) && g.st.locked && (g.st.in.statusword & 0x4F) == 0x40, "0x%04X", sw);
    put(0x0F, 1, 3); put(0x1F, 1, 20); CHECK(g.st.locked, "start unlocked it");
    enable();

    /* the drive switches off by itself (STO) */
    sim_drive_off(1); put(0x0F, 1, 20);
    CHECK(g.st.locked && g.st.reason == ECAT_LOCK_DROPPED, "dropped: %d", g.st.reason);
    enable();

    /* loss of communication, with a fault of the drive; explicit reset */
    v.target = 0; put(0x1F, 1, 20); sim_sync_error(1); cycles(1);
    for (i = 0; i < 100; i++) sw = put(0x1F, 1, 2);
    CHECK(g.st.locked && g.st.valid && (sw & 8), "0x%04X", sw);
    CHECK(put(0x0F, 1, 5) & 8, "fault gone by itself");
    CHECK(!(put(0x8F, 1, 5) & 8) && (g.st.in.statusword & 0x4F) == 0x40, "reset");
    CHECK(g.st.locked, "on after reset");
    enable();

    /* homing after homing: no old result; 607C = position afterwards */
    sim_od_set(1, 0x607C, 0, 500);
    for (i = 0; i < 2; i++) {
        put(0x07, 1, 3); put(0x07, 6, 6); put(0x0F, 6, 6);
        CHECK((put(0x1F, 6, 1) & 0x3400) == 0 && !(put(0x1F, 6, 10) & 0x1000), "old homing result");
        until(0x1F, 6, 0x1000);
        CHECK(sim_drive_pos(1) == 500, "homing: %d", sim_drive_pos(1));
        put(0x0F, 6, 3); put(0x07, 6, 3); put(0x07, 1, 6); put(0x0F, 1, 6);
        v.target = 3000; until(0x1F, 1, 0x0400);
        CHECK(sim_drive_pos(1) == 3000, "move after homing: %d", sim_drive_pos(1));
        put(0x0F, 1, 3);
    }
    /* homing given up, stopped, failed */
    put(0x07, 1, 3); put(0x07, 6, 6); put(0x0F, 6, 6); put(0x1F, 6, 10); put(0x0F, 6, 5);
    pos = sim_drive_pos(1); put(0x0F, 6, 30);
    CHECK(pos > 500 && sim_drive_pos(1) == pos, "homing goes on");
    put(0x1F, 6, 10); CHECK(put(0x11F, 6, 3) & 0x2000, "homing stopped");
    put(0x0F, 6, 5); sim_homing_fail(1, 1); until(0x1F, 6, 0x3000);
    CHECK((put(0x1F, 6, 1) & 0x3000) == 0x2000, "homing error");

    /* restart of the bus: locked again */
    ecat_guard_init(&g, &ax, &c); put(0x0F, 1, 10);
    CHECK(g.st.locked && (g.st.in.statusword & 0x4F) == 0x40, "bus restart");
    CHECK(!sim_drive_coasts(1), "coasted %d times", sim_drive_coasts(1));
    ecat_stop(&m);
    printf(fails ? "%d CHECKS FAILED\n" : "ALL GUARD TESTS OK\n", fails);
    return fails != 0;
}
