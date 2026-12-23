/*
 * sim_unknown_test.c - an unknown slave that cannot be configured must not
 * block the I/O modules (ecat_slave_t.optional), on the simulated bus.
 *
 *   gcc -std=gnu11 -Wall -Wextra -Ilib/ethercat/src -Ilib/ethercat/tests \
 *       lib/ethercat/tests/sim_unknown_test.c lib/ethercat/tests/sim_hal.c \
 *       lib/ethercat/src/ecat_*.c -o sim_unknown_test && ./sim_unknown_test
 */
#include <stdio.h>
#include <string.h>
#include "ecat_master.h"
#include "ecat_io.h"
#include "sim_hal.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

enum { GOOD, BAD_PDO, REFUSE, SILENT };

static ecat_hal_t hal;
static ecat_master_t m;

/* EL2008 | unknown slave with CoE | EC2-IO16T */
static int setup(int fault, int optional)
{
    int r;
    sim_hal_open(&hal, 3);
    sim_make_do(0, 0x07D83052, 1, 0);
    sim_make_io(2, 0);
    if (fault == BAD_PDO) sim_od_set(1, 0x1600, 0, 7);    /* entry 7 does not exist */
    if (fault == REFUSE)  sim_refuse_safeop(1, 1);
    if (fault == SILENT)  sim_refuse_safeop(1, 2);
    ecat_init(&m, &hal);
    r = ecat_scan(&m);
    CHECK(r == 3, "scan %d", r);
    r = ecat_io_bind(&m);
    CHECK(r == 2, "bind: %d modules", r);
    m.slave[1].optional = (uint8_t)optional;
    return ecat_config_map(&m);
}

static void test(const char *name, int fault)
{
    int before = fails, i, r;

    if (fault != GOOD) {
        r = setup(fault, 0);
        CHECK(r < 0, "not optional: must give an error");
        ecat_stop(&m);
    }
    r = setup(fault, 1);
    CHECK(r == 0, "config_map: %s", ecat_strerror(r));
    CHECK((m.slave[1].skip_err < 0) == (fault != GOOD), "skip_err %d", m.slave[1].skip_err);
    r = ecat_start_op(&m, 1000);
    CHECK(r == 0, "OP: %s", ecat_strerror(r));
    CHECK(m.expected_wkc == (fault == GOOD ? 8 : 5), "expected WKC %d", m.expected_wkc);
    for (i = 0; i < 60; i++) {              /* longer than ECAT_RECOVER_INTERVAL_US */
        ecat_io_write(0, 0x5A);
        ecat_io_write(1, 0xC33C);
        ecat_wait_cycle(&m);
        r = ecat_pd_exchange(&m);
        CHECK(r == m.expected_wkc, "WKC %d/%d", r, m.expected_wkc);
        r = ecat_recover(&m);
        CHECK(r == 0, "recover %d", r);
        ecat_io_process();
    }
    CHECK((sim_io_do(0) & 0xFF) == 0x5A && sim_io_do(2) == 0xC33C, "outputs 0x%04X 0x%04X",
          sim_io_do(0), sim_io_do(2));
    CHECK(ecat_io_read(1) == 0xC33C, "inputs 0x%04lX", (unsigned long)ecat_io_read(1));
    CHECK(ecat_io_ok(0) == 1 && ecat_io_ok(1) == 1, "module not ok");
    CHECK((sim_reg16(1, 0x0130) & 0x0F) == (fault == GOOD ? ECAT_STATE_OP : ECAT_STATE_PREOP),
          "unknown slave: AL 0x%04X", sim_reg16(1, 0x0130));
    ecat_stop(&m);
    printf("%s: %s\n", name, fails == before ? "OK" : "FAILED");
}

/* The unknown slave refuses OP at once, the modules need a while. As in
 * firmware/main.c: ecat_start_op gives an error, but the modules must be in OP. */
static void test_op(const char *name, int to_init)
{
    int before = fails, i, r;

    r = setup(GOOD, 1);
    CHECK(r == 0, "config_map: %s", ecat_strerror(r));
    sim_refuse_op(1, to_init);
    sim_slow_op(0, 20);
    sim_slow_op(2, 40);
    r = ecat_start_op(&m, 1000);
    CHECK(r == ECAT_ERR_STATE, "start_op %d", r);
    CHECK(ecat_read_states(&m) >= 0, "read_states");
    for (i = 0; i < 3; i += 2)
        CHECK((m.slave[i].al_status & 0x1F) == ECAT_STATE_OP, "module at slave %d: AL 0x%02X",
              i, m.slave[i].al_status);
    for (i = 0; i < 100; i++) {
        ecat_io_write(0, 0x5A);
        ecat_io_write(1, 0xC33C);
        ecat_wait_cycle(&m);
        ecat_pd_exchange(&m);
        r = ecat_recover(&m);
        if (r < 0) break;                   /* would restart the whole bus */
        ecat_io_process();
    }
    CHECK(r == (to_init ? 0 : 1), "recover %d", r);
    CHECK(m.last_wkc == m.expected_wkc, "WKC %d/%d", m.last_wkc, m.expected_wkc);
    CHECK((sim_io_do(0) & 0xFF) == 0x5A && sim_io_do(2) == 0xC33C, "outputs 0x%04X 0x%04X",
          sim_io_do(0), sim_io_do(2));
    CHECK(ecat_io_ok(0) == 1 && ecat_io_ok(1) == 1, "module not ok");
    ecat_stop(&m);
    printf("%s: %s\n", name, fails == before ? "OK" : "FAILED");
}

/* A module that refuses OP must still give an error. */
static void test_op_module(void)
{
    int before = fails, r;
    r = setup(GOOD, 1);
    CHECK(r == 0, "config_map: %s", ecat_strerror(r));
    sim_refuse_op(2, 0);
    r = ecat_start_op(&m, 1000);
    CHECK(r == ECAT_ERR_STATE, "start_op %d", r);
    ecat_read_states(&m);
    CHECK((m.slave[2].al_status & 0x1F) != ECAT_STATE_OP, "module in OP");
    ecat_stop(&m);
    printf("I/O module refuses OP: %s\n", fails == before ? "OK" : "FAILED");
}

int main(void)
{
    test("unknown slave without a fault", GOOD);
    test("PDO mapping cannot be read", BAD_PDO);
    test("SAFEOP refused with an error", REFUSE);
    test("SAFEOP: no reaction (timeout)", SILENT);
    test_op("OP refused, back to SAFEOP", 0);
    test_op("OP refused, back to INIT", 1);
    test_op_module();
    printf(fails ? "%d CHECKS FAILED\n" : "ALL UNKNOWN SLAVE TESTS OK\n", fails);
    return fails != 0;
}
