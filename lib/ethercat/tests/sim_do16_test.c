/*
 * sim_do16_test.c - digital output terminals with two SyncManagers (EL2809,
 * EL2889, EL2872, EL2409, EL2489) against the simulated bus, between other modules.
 *
 *   gcc -std=gnu11 -Wall -Wextra -Ilib/ethercat/src -Ilib/ethercat/tests \
 *       lib/ethercat/tests/sim_do16_test.c lib/ethercat/tests/sim_hal.c \
 *       lib/ethercat/src/ecat_*.c -o sim_do16_test && ./sim_do16_test
 */
#include <stdio.h>
#include <string.h>
#include "ecat_master.h"
#include "ecat_io.h"
#include "sim_hal.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static ecat_hal_t hal;
static ecat_master_t m;

static void cycle(void)
{
    int wkc;
    ecat_wait_cycle(&m);
    wkc = ecat_pd_exchange(&m);
    CHECK(wkc == m.expected_wkc, "WKC %d/%d", wkc, m.expected_wkc);
    ecat_recover(&m);
    ecat_io_process();
}

static int start(int n_io)
{
    int r = ecat_scan(&m);
    CHECK(r > 0, "scan %s", ecat_strerror(r));
    if (r <= 0) return 0;
    r = ecat_io_bind(&m);
    CHECK(r == n_io, "bind: %d modules", r);
    r = ecat_config_map(&m);
    CHECK(r == 0, "config_map: %s", ecat_strerror(r));
    if (r) return 0;
    r = ecat_start_op(&m, 1000);
    CHECK(r == 0, "OP: %s", ecat_strerror(r));
    return r == 0;
}

/* EL28xx (SII length 1) | EL2008 | EL28xx (SII length 0) | EC2-IO16T */
static void test_type(const char *name, uint32_t product)
{
    static const uint16_t mask[4] = { 0xFFFF, 0x00FF, 0xFFFF, 0xFFFF };
    uint16_t want[4];
    int before = fails, i, k;

    sim_hal_open(&hal, 4);
    sim_make_do(0, product, 2, 1);
    sim_make_do(1, 0x07D83052, 1, 0);
    sim_make_do(2, product, 2, 0);
    sim_make_io(3, 0);
    ecat_init(&m, &hal);
    if (!start(4)) return;

    for (i = 0; i < 4; i++)
        CHECK(ecat_io_num_outputs(i) == (i == 1 ? 8 : 16), "io %d: %d DO", i, ecat_io_num_outputs(i));
    CHECK(ecat_io_do_count() == 56, "%d DO on the bus", ecat_io_do_count());
    CHECK(m.slave[0].out_bytes == 2 && m.slave[1].out_bytes == 1 && m.slave[2].out_bytes == 2,
          "out_bytes %u %u %u", m.slave[0].out_bytes, m.slave[1].out_bytes, m.slave[2].out_bytes);
    for (i = 0; i <= 2; i += 2) {           /* 2 SMs of 1 byte, 1 FMMU of 2 bytes */
        CHECK(sim_reg16(i, 0x0800) == 0x0F00 && sim_reg16(i, 0x0802) == 1, "slave %d SM0", i);
        CHECK(sim_reg16(i, 0x0808) == 0x0F01 && sim_reg16(i, 0x080A) == 1, "slave %d SM1", i);
        CHECK(sim_reg16(i, 0x0604) == 2 && sim_reg16(i, 0x0608) == 0x0F00, "slave %d FMMU0", i);
        CHECK(sim_reg16(i, 0x061C) == 0, "slave %d: FMMU1 used, the terminal has only 1", i);
    }

    /* every output on its own: exactly that one and no other */
    for (k = 0; k < 56; k++) {
        int ch, io = ecat_io_locate(1, 0, k, &ch);
        for (i = 0; i < 4; i++) { ecat_io_write(i, 0); want[i] = 0; }
        ecat_io_do_set(k, 1);
        want[io] = (uint16_t)(1u << ch);
        cycle();
        for (i = 0; i < 4; i++)
            CHECK((sim_io_do(i) & mask[i]) == want[i], "DO %d (io %d ch %d): module %d = 0x%04X, expected 0x%04X",
                  k, io, ch, i, sim_io_do(i) & mask[i], want[i]);
    }
    /* patterns on all modules at once, written in both orders */
    for (k = 0; k < 2; k++) {
        static const uint16_t pat[4] = { 0xA5C3, 0x003C, 0x5A96, 0xC33C };
        for (i = 0; i < 4; i++) {
            int io = k ? 3 - i : i;
            CHECK(ecat_io_write(io, pat[io]) == 0, "write");
        }
        cycle(); cycle();
        for (i = 0; i < 4; i++)
            CHECK((sim_io_do(i) & mask[i]) == pat[i], "pattern, order %d: module %d = 0x%04X", k, i,
                  sim_io_do(i) & mask[i]);
        CHECK(ecat_io_read(3) == pat[3], "DI of the EC2-IO16T 0x%04lX", (unsigned long)ecat_io_read(3));
    }
    for (i = 0; i < 4; i++) CHECK(ecat_io_ok(i) == 1, "io %d not ok", i);
    ecat_stop(&m);
    printf("%s: %s\n", name, fails == before ? "OK" : "FAILED");
}

/* next to a slave with CoE (PDO mapping over SDO) */
static void test_coe(void)
{
    int before = fails, wkc;
    sim_hal_open(&hal, 3);
    sim_make_do(0, 0x0AF93052, 2, 1);
    sim_make_do(2, 0x0AF93052, 2, 1);
    ecat_init(&m, &hal);
    if (!start(2)) return;
    ecat_io_write(0, 0x8001);
    ecat_io_write(1, 0xFF00);
    cycle();
    wkc = m.slave[1].wkc_last;
    CHECK(m.slave[1].out_bytes == 6 && wkc == 3, "drive: %u bytes, WKC %d", m.slave[1].out_bytes, wkc);
    CHECK(sim_io_do(0) == 0x8001 && sim_io_do(2) == 0xFF00, "0x%04X 0x%04X", sim_io_do(0), sim_io_do(2));
    ecat_stop(&m);
    printf("with a CoE drive in between: %s\n", fails == before ? "OK" : "FAILED");
}

int main(void)
{
    test_type("EL2809", 0x0AF93052);
    test_type("EL2889", 0x0B493052);
    test_type("EL2872", 0x0B383052);
    test_type("EL2409", 0x09693052);
    test_type("EL2489", 0x09B93052);
    test_coe();
    printf(fails ? "%d CHECKS FAILED\n" : "ALL DO16 TESTS OK\n", fails);
    return fails != 0;
}
