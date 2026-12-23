// plc_sdo.cpp - SDO writes from the PLC program: hands a request from the
// function blocks in lib/st/etc_co_sdo.st (core 0) to the EtherCAT master (core 1).
//
// One request at a time; a block that finds the slot taken tries again in the
// next scan. The state of the slot has one writer at a time:
//   core 0: FREE -> QUEUED, DONE -> FREE      core 1: QUEUED -> ACTIVE -> DONE
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "plc_sdo.h"
#if PLC_ETHERCAT
extern "C" {
#include "ecat_coe.h"
}
#endif

#define DEVICE_BASE     1001        // uiDevice of the first slave, as in CODESYS
#define DEFAULT_MS      1000u       // udiTimeOut = 0
#define ABANDONED_US    10000000    // result not collected this long: slot is free

// ETC_CO_ERROR
enum { E_SDO_ABORT = 1, E_OTHER = 2, E_OVERFLOW = 3, E_TIMEOUT = 4 };
enum { MODE_AUTO, MODE_EXPEDITED, MODE_SEGMENTED };
enum { FREE, QUEUED, ACTIVE, DONE };

static struct {
    volatile int      state;
    volatile bool     cancel;           // core 0: result no longer wanted
    // request (core 0)
    int32_t  ticket;
    uint32_t bus;                       // bus_run at the request
    int64_t  t_poll;
    int      slave;
    uint16_t index;
    uint8_t  sub, len;
    bool     segmented;
    uint32_t timeout_us;
    uint8_t  data[8];
    // result (core 1): 1 = done, < 0 = -ETC_CO_ERROR
    int      result;
    uint32_t abort_code;
} slot;

static volatile uint32_t bus_run;       // odd = bus running; changes at every start and stop

// ---------------------------------------------------------------- core 0

namespace strucpp {

int64_t etc_sdo_now_us(void) { return (int64_t)time_us_64(); }

void etc_sdo_cancel(int32_t ticket)
{
    if (ticket && ticket == slot.ticket && slot.state != FREE)
        slot.cancel = true;
}

static bool claim_slot(int64_t now)
{
    if (slot.state == DONE && (slot.cancel || now - slot.t_poll > ABANDONED_US))
        slot.state = FREE;
    return slot.state == FREE;
}

// Called by the function block every scan while busy. *ticket = 0: not handed over yet.
// Return 0 = busy, 1 = done, < 0 = -ETC_CO_ERROR.
int32_t etc_sdo_write(int32_t *ticket, int64_t t_start_us, uint8_t com, uint16_t device,
                      uint16_t index, uint8_t sub, uint32_t timeout_ms, const void *data,
                      uint32_t size, int32_t mode, uint32_t *abort_code, uint32_t *written)
{
    static int32_t last_ticket;
    int64_t now = etc_sdo_now_us();
    int64_t left = t_start_us + (int64_t)(timeout_ms ? timeout_ms : DEFAULT_MS) * 1000 - now;

    if (!*ticket) {
        uint32_t bus = bus_run;
        // An ARRAY has another layout in STruC++ than in CODESYS (every element
        // carries extra data) and its SIZEOF is never one of these sizes.
        if (size != 1 && size != 2 && size != 4 && size != 8) return size ? -E_OVERFLOW : -E_OTHER;
        if (mode == MODE_EXPEDITED && size > 4) return -E_OVERFLOW;
        if (com != 1 || device < DEVICE_BASE || !data || !(bus & 1)) return -E_OTHER;
        if (left <= 0) return -E_TIMEOUT;
        if (!claim_slot(now)) return 0;
        last_ticket = last_ticket == INT32_MAX ? 1 : last_ticket + 1;
        slot.ticket = *ticket = last_ticket;
        slot.bus = bus;
        slot.t_poll = now;
        slot.slave = device - DEVICE_BASE;
        slot.index = index;
        slot.sub = sub;
        slot.len = (uint8_t)size;
        slot.segmented = mode == MODE_SEGMENTED;
        slot.timeout_us = left > 600000000 ? 600000000u : (uint32_t)left;
        memcpy(slot.data, data, size);
        slot.cancel = false;
        __dmb();
        slot.state = QUEUED;
        return 0;
    }

    if (slot.ticket != *ticket) return -E_OTHER;       // not called for too long
    slot.t_poll = now;
    if (slot.state == DONE) {
        __dmb();
        int32_t r = slot.result;
        *abort_code = slot.abort_code;
        *written = r > 0 ? slot.len : 0;
        slot.state = FREE;
        return r;
    }
    if (slot.bus != bus_run) { slot.cancel = true; return -E_OTHER; }
    if (left <= 0)           { slot.cancel = true; return -E_TIMEOUT; }
    return 0;
}

} // namespace strucpp

// ---------------------------------------------------------------- core 1

#if PLC_ETHERCAT

static void finish(int result, uint32_t abort_code)
{
    slot.result = result;
    slot.abort_code = abort_code;
    __dmb();
    slot.state = DONE;
}

void plc_sdo_step(ecat_master_t *m)
{
    static ecat_sdo_job_t job;
    int r;

    if (!(bus_run & 1)) bus_run = bus_run + 1;
    if (slot.state != QUEUED && slot.state != ACTIVE) return;
    __dmb();
    if (slot.cancel || slot.bus != bus_run) { finish(-E_OTHER, 0); return; }
    if (slot.state == QUEUED) {
        slot.state = ACTIVE;
        r = ecat_sdo_job_start(m, &job, slot.slave, slot.index, slot.sub, slot.data, slot.len,
                               !slot.segmented, slot.timeout_us);
    } else
        r = ecat_sdo_job_step(m, &job);
    if (r > 0)                        finish(1, 0);
    else if (r == ECAT_ERR_SDO_ABORT) finish(-E_SDO_ABORT, job.abort_code);
    else if (r == ECAT_ERR_TIMEOUT)   finish(-E_TIMEOUT, 0);
    else if (r < 0)                   finish(-E_OTHER, 0);
}

void plc_sdo_bus_down(void)
{
    if (bus_run & 1) bus_run = bus_run + 1;
    if (slot.state == QUEUED || slot.state == ACTIVE) finish(-E_OTHER, 0);
}

#endif
