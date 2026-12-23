/*
 * io_image.c - shared image core 0 <-> core 1 and the log of both cores.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/sync.h"
#include "io_image.h"
#include "plc_config.h"

img_status_t io_status;

static spin_lock_t *lock;
static img_in_t     in_img;
static img_out_t    out_img;
static volatile int      out_run;
static volatile uint32_t out_t_us;            /* last put_outputs              */
static volatile uint32_t tick_us = PLC_TICK_DEFAULT_US;
static img_layout_t      layout;
static volatile int      layout_set;

void io_image_init(void)
{
    lock = spin_lock_init(spin_lock_claim_unused(true));
}

void io_image_set_layout(const img_layout_t *l)
{
    layout = *l;
    __dmb();
    layout_set = 1;
}

const img_layout_t *io_image_layout(void)
{
    if (!layout_set)
        return NULL;
    __dmb();
    return &layout;
}

void io_image_put_inputs(const img_in_t *in)
{
    uint32_t s = spin_lock_blocking(lock);
    memcpy(&in_img, in, sizeof in_img);
    spin_unlock(lock, s);
}

void io_image_get_inputs(img_in_t *in)
{
    uint32_t s = spin_lock_blocking(lock);
    memcpy(in, &in_img, sizeof in_img);
    spin_unlock(lock, s);
}

void io_image_put_outputs(const img_out_t *out, int run)
{
    uint32_t s = spin_lock_blocking(lock);
    memcpy(&out_img, out, sizeof out_img);
    out_run = run;
    out_t_us = time_us_32();
    spin_unlock(lock, s);
}

void io_image_set_tick(uint32_t t)
{
    tick_us = t;
}

int io_image_get_outputs(img_out_t *out)
{
    uint32_t s = spin_lock_blocking(lock);
    int ok = out_run;
    if (ok && time_us_32() - out_t_us > PLC_STALE_TICKS * tick_us + ECAT_CYCLE_US) {
        ok = 0;                                    /* core 0 hangs or lags behind  */
        io_status.stale++;
        out_run = 0;                               /* only again after a new put   */
    }
    if (ok)
        memcpy(out, &out_img, sizeof *out);
    spin_unlock(lock, s);
    if (!ok)
        memset(out, 0, sizeof *out);
    return ok;
}

/* ---------------- log ---------------- */

#define LOG_LEN 112
typedef struct {
    char (*buf)[LOG_LEN];
    uint32_t n;
    volatile uint32_t wr, rd, lost;
} log_ring_t;

static char log_buf0[96][LOG_LEN];   /* core 0: messages + command replies          */
static char log_buf1[64][LOG_LEN];   /* core 1: EtherCAT                              */
static log_ring_t ring[2] = {
    { log_buf0, 96, 0, 0, 0 },
    { log_buf1, 64, 0, 0, 0 },
};

void log_msg(const char *fmt, ...)
{
    log_ring_t *r = &ring[get_core_num()];    /* 1 writer per ring */
    uint32_t w = r->wr;
    va_list ap;

    if (w - r->rd >= r->n) { r->lost++; return; }
    va_start(ap, fmt);
    vsnprintf(r->buf[w % r->n], LOG_LEN, fmt, ap);
    va_end(ap);
    __dmb();
    r->wr = w + 1;
}

void log_flush(uint32_t budget_us)
{
    static uint32_t lost_seen[2];
    uint32_t t0 = time_us_32();
    int k;

    /* Without a terminal: keep the lines (until the ring is full), so the
     * startup messages can be seen when the monitor is opened later. */
    if (!stdio_usb_connected())
        return;
    for (k = 1; k >= 0; k--) {               /* core 1 (bus) first, then core 0 */
        log_ring_t *r = &ring[k];
        if (r->lost != lost_seen[k]) {
            printf("(%lu log lines from core %d lost)\n",
                   (unsigned long)(r->lost - lost_seen[k]), k);
            lost_seen[k] = r->lost;
        }
        while (r->rd != r->wr) {
            if (time_us_32() - t0 >= budget_us)
                return;
            __dmb();
            puts(r->buf[r->rd % r->n]);
            __dmb();
            r->rd = r->rd + 1;
        }
    }
}
