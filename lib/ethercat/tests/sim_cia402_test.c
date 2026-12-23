/*
 * sim_cia402_test.c - start-up of a CiA402 drive between I/O modules
 * (ecat_cia402.c), on the simulated bus.
 *
 *   gcc -std=gnu11 -Wall -Wextra -Ilib/ethercat/src -Ilib/ethercat/tests \
 *       lib/ethercat/tests/sim_cia402_test.c lib/ethercat/tests/sim_hal.c \
 *       lib/ethercat/src/ecat_*.c -o sim_cia402_test && ./sim_cia402_test
 */
#include <stdio.h>
#include <string.h>
#include "ecat_master.h"
#include "ecat_cia402.h"
#include "ecat_io.h"
#include "sim_hal.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static ecat_hal_t hal;
static ecat_master_t m;
static ecat_cia402_t ax;

/* EL2008 | drive | EC2-IO16T */
static void scan(void)
{
    int r;
    sim_hal_open(&hal, 3);
    sim_make_do(0, 0x07D83052, 1, 0);
    sim_make_io(2, 0);
    sim_od_new(1, 0x60FD, 0, 0);
    sim_od_set(1, 0x6083, 0, 5000);
    sim_od_set(1, 0x6084, 0, 6000);
    ecat_init(&m, &hal);
    m.dc_force_cycle = 1;
    r = ecat_scan(&m);
    CHECK(r == 3, "scan %d", r);
    r = ecat_io_bind(&m);
    CHECK(r == 2, "bind %d", r);
    m.slave[1].optional = 1;
}

static void cycle(void)
{
    ecat_io_write(0, 0x5A);
    ecat_io_write(1, 0xC33C);
    ecat_wait_cycle(&m);
    ecat_pd_exchange(&m);
    ecat_recover(&m);
    ecat_io_process();
}

static void check_io(void)
{
    CHECK((sim_io_do(0) & 0xFF) == 0x5A && sim_io_do(2) == 0xC33C, "outputs 0x%04X 0x%04X",
          sim_io_do(0), sim_io_do(2));
    CHECK(ecat_io_ok(0) == 1 && ecat_io_ok(1) == 1, "module not ok");
}

static void test_start(void)
{
    int before = fails, i, r;
    ecat_cia402_in_t in;
    ecat_cia402_out_t out;

    scan();
    CHECK(!ecat_is_cia402(&m, 0) && ecat_is_cia402(&m, 1) && !ecat_is_cia402(&m, 2), "detection");
    r = ecat_cia402_config(&ax, &m, 1, 4000000);
    CHECK(r == 0, "config %s", ecat_strerror(r));
    CHECK(ax.vel0 == 1000 && ax.acc0 == 5000 && ax.dec0 == 6000, "start values");
    r = ecat_config_map(&m);
    CHECK(r == 0, "config_map %s", ecat_strerror(r));
    CHECK(m.slave[1].out_bytes == 19 && m.slave[1].in_bytes == 17, "PDO %u/%u bytes",
          m.slave[1].out_bytes, m.slave[1].in_bytes);
    r = ecat_cia402_start(&ax);
    CHECK(r == 0, "start %s", ecat_strerror(r));
    CHECK(!ecat_cia402_ok(&ax), "ok before OP");
    r = ecat_start_op(&m, 2000);
    CHECK(r == 0, "OP %s", ecat_strerror(r));
    CHECK(m.cycle_us == 4000 && sim_sync0_active(1), "cycle %lu", (unsigned long)m.cycle_us);

    for (i = 0; i < 60; i++) {
        cycle();
        memset(&in, 0, sizeof in);
        CHECK(ecat_cia402_read(&ax, &in) == 1, "no data in cycle %d", i);
        ecat_cia402_idle(&ax);
        CHECK(ecat_get16(ax.cw) == 0 && (int32_t)ecat_get32(ax.target) == in.position, "not idle");
        CHECK(ecat_get32(ax.acc) == 5000 && ecat_get32(ax.dec) == 6000 &&
              ecat_get32(ax.vel) == 1000 && *ax.mode == 1, "profile values lost");
    }
    CHECK(in.position == 2000 && sim_drive_pos(1) == 2000, "position %ld", (long)in.position);
    CHECK((in.statusword & 0x4F) == 0x40, "statusword 0x%04X", in.statusword);
    CHECK(in.mode == 1, "mode %d", in.mode);
    check_io();

    /* raw outputs reach the PDO; 0 = keep the value of the drive */
    memset(&out, 0, sizeof out);
    out.controlword = 6; out.target = -5; out.velocity = 7; out.acceleration = 8; out.mode = 6;
    ecat_cia402_write(&ax, &out);
    CHECK((int32_t)ecat_get32(ax.target) == -5 && ecat_get32(ax.vel) == 7 &&
          ecat_get32(ax.acc) == 8 && ecat_get32(ax.dec) == 6000, "write");
    for (i = 0; i < 3; i++) cycle();
    CHECK(ecat_cia402_read(&ax, &in) && (in.statusword & 0x6F) == 0x21 && in.mode == 6,
          "statusword 0x%04X mode %d", in.statusword, in.mode);

    sim_sync_error(1);
    for (i = 0; i < 20 && ecat_cia402_read(&ax, &in); i++) cycle();   /* seen by ecat_recover */
    CHECK(!ecat_cia402_read(&ax, &in), "drive out of OP: data must be invalid");
    check_io();
    ecat_stop(&m);
    printf("drive start-up: %s\n", fails == before ? "OK" : "FAILED");
}

/* The drive does not work: the I/O must go on. */
static void test_refuse(const char *name, int safeop)
{
    int before = fails, i, r;
    scan();
    r = ecat_cia402_config(&ax, &m, 1, 4000000);
    CHECK(r == 0, "config %s", ecat_strerror(r));
    if (safeop) sim_refuse_safeop(1, 1); else sim_refuse_op(1, 0);
    r = ecat_config_map(&m);
    CHECK(r == 0, "config_map %s", ecat_strerror(r));
    r = ecat_cia402_start(&ax);
    CHECK(safeop ? r < 0 : r == 0, "start %d", r);
    r = ecat_start_op(&m, 2000);
    CHECK(safeop ? r == 0 : r == ECAT_ERR_STATE, "OP %d", r);
    for (i = 0; i < 60; i++) {
        cycle();
        CHECK(!ecat_cia402_ok(&ax), "drive ok");
        ecat_cia402_idle(&ax);
    }
    check_io();
    ecat_stop(&m);
    printf("%s: %s\n", name, fails == before ? "OK" : "FAILED");
}

int main(void)
{
    test_start();
    test_refuse("drive refuses SAFEOP", 1);
    test_refuse("drive refuses OP", 0);
    CHECK(!strcmp(ecat_cia402_state_str(0x0250), "switch on disabled") &&
          !strcmp(ecat_cia402_state_str(0x0637), "OPERATION ENABLED") &&
          !strcmp(ecat_cia402_state_str(0x0218), "FAULT"), "state text");
    printf(fails ? "%d CHECKS FAILED\n" : "ALL CIA402 START TESTS OK\n", fails);
    return fails != 0;
}
