/*
 * sim_sdo_job_test.c - non-blocking SDO download (ecat_sdo_job_*) during cyclic
 * operation, on the simulated bus.
 *
 *   gcc -std=gnu11 -Wall -Wextra -Ilib/ethercat/src -Ilib/ethercat/tests \
 *       lib/ethercat/tests/sim_sdo_job_test.c lib/ethercat/tests/sim_hal.c \
 *       lib/ethercat/src/ecat_*.c -o sim_sdo_job_test && ./sim_sdo_job_test
 */
#include <stdio.h>
#include <string.h>
#include "ecat_master.h"
#include "ecat_coe.h"
#include "ecat_io.h"
#include "sim_hal.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static ecat_hal_t hal;
static ecat_master_t m;
static ecat_sdo_job_t job;
static int steps;

/* A cycle with process data between all steps, as in firmware/main.c */
static int run(int slave, uint16_t idx, const void *data, size_t len, int expedited, uint32_t timeout)
{
    int r = ecat_sdo_job_start(&m, &job, slave, idx, 0, data, len, expedited, timeout);
    for (steps = 0; !r; steps++) {
        uint32_t tx;
        ecat_wait_cycle(&m);
        CHECK(ecat_pd_exchange(&m) == m.expected_wkc, "WKC %d/%d", m.last_wkc, m.expected_wkc);
        CHECK(ecat_recover(&m) == 0, "recover");
        ecat_io_process();
        tx = m.link.stat_tx;
        r = ecat_sdo_job_step(&m, &job);
        CHECK(m.link.stat_tx - tx <= 2, "%u datagrams in one step", (unsigned)(m.link.stat_tx - tx));
        if (steps > 5000) { CHECK(0, "never finishes"); return -99; }
    }
    return r;
}

int main(void)
{
    uint8_t b[16] = { 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 }, got[8];
    int r;

    /* EC2-IO16T | drive | EL2008 */
    sim_hal_open(&hal, 3);
    sim_make_io(0, 0);
    sim_make_do(2, 0x07D83052, 1, 0);
    ecat_init(&m, &hal);
    r = ecat_scan(&m);
    CHECK(r == 3, "scan %d", r);
    ecat_io_bind(&m);
    r = ecat_config_map(&m);
    CHECK(r == 0, "config_map %d", r);
    r = ecat_start_op(&m, 1000);
    CHECK(r == 0, "start_op %d", r);

    r = run(1, 0x6081, b, 4, 1, 100000);
    CHECK(r == 1 && sim_od(1, 0x6081, 0) == 0x55667788, "4 bytes: %d, 0x%08X", r, (unsigned)sim_od(1, 0x6081, 0));
    printf("4 bytes: %d cycles\n", steps);
    r = run(1, 0x6066, b, 2, 1, 100000);
    CHECK(r == 1 && sim_od(1, 0x6066, 0) == 0x7788, "2 bytes: %d", r);
    r = run(1, 0x6060, b, 1, 1, 100000);
    CHECK(r == 1 && sim_od(1, 0x6060, 0) == 0x88, "1 byte: %d", r);
    r = run(1, 0x6083, b, 4, 0, 100000);
    CHECK(r == 1 && sim_sdo_download(1, got) == 4 && !memcmp(got, b, 4), "4 bytes, normal: %d", r);
    r = run(1, 0x6084, b, 8, 1, 100000);
    CHECK(r == 1 && sim_sdo_download(1, got) == 8 && !memcmp(got, b, 8), "8 bytes: %d", r);

    r = run(1, 0x5FFF, b, 4, 1, 100000);
    CHECK(r == ECAT_ERR_SDO_ABORT && job.abort_code == 0x06020000, "abort: %d 0x%08X", r, (unsigned)job.abort_code);

    sim_emergency(1, 0x7500);                       /* waiting in the mailbox */
    r = run(1, 0x6081, b + 4, 4, 1, 100000);
    CHECK(r == 1 && sim_od(1, 0x6081, 0) == 0x11223344, "with an emergency: %d", r);

    sim_sdo_mute(1, 1);
    r = run(1, 0x6081, b, 4, 1, 50000);
    CHECK(r == ECAT_ERR_TIMEOUT, "no reply: %d", r);
    sim_sdo_mute(1, 0);
    r = run(1, 0x6081, b, 4, 1, 100000);
    CHECK(r == 1, "after a timeout: %d", r);

    r = run(0, 0x6081, b, 4, 1, 100000);
    CHECK(r == ECAT_ERR_NOCOE, "slave without CoE: %d", r);
    r = run(7, 0x6081, b, 4, 1, 100000);
    CHECK(r == ECAT_ERR_PARAM, "no such slave: %d", r);
    r = run(1, 0x6081, b, 9, 1, 100000);
    CHECK(r == ECAT_ERR_SIZE, "9 bytes: %d", r);

    ecat_stop(&m);
    printf(fails ? "%d CHECKS FAILED\n" : "ALL SDO JOB TESTS OK\n", fails);
    return fails != 0;
}
