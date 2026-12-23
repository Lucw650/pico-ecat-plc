/*
 * ecat_axis_guard.h - guard between a program and a CiA402 drive.
 *
 * The program (the MC_ blocks of STruC++, plcopen-softmotion) makes a controlword
 * and expects a statusword. It runs in another cycle than the bus, may stop at
 * any moment and reads the status some scans late. The guard:
 *   - stops the drive with a quick stop when the program stops, hangs, the
 *     communication fails or the drive drops out, and then stays LOCKED until the
 *     program has switched off itself (never on again by itself);
 *   - never lets a moving axis coast: switching off = quick stop;
 *   - does the set-point handshake (bit 4 / 12) itself, one per rising edge of bit 4;
 *   - gives "done" only for the movement that was asked for;
 *   - refuses a target outside the limits, velocity 0, a start during a stop;
 *   - a movement that was stopped does not go on when the stop is released.
 * Modes: 1 (profile position) and 6 (homing). All values in units of the drive.
 *
 * It cannot do anything when the cable breaks or the controller loses power:
 * that needs the drive's own monitoring and a hardware emergency stop (STO).
 *
 * ecat_guard_put / _statusword: program side. ecat_guard_step: bus side. The
 * caller copies cmd and stat between the two (see firmware/plc_axis.cpp).
 */
#ifndef ECAT_AXIS_GUARD_H
#define ECAT_AXIS_GUARD_H

#include "ecat_cia402.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t  target;
    uint32_t velocity, acceleration, deceleration;   /* acc/dec 0 = value of the drive */
} ecat_guard_move_t;

/* program -> guard; start with all zeros */
typedef struct {
    /* settings, may change at any time */
    int32_t  min, max;                /* limits of the target, used when min < max   */
    uint32_t standstill_vel;          /* |velocity| up to this = standstill          */
    /* filled in by ecat_guard_put */
    uint16_t cw;
    int8_t   mode;
    uint32_t deceleration;
    uint32_t off_seq;                 /* counts "switched off by the program"        */
    uint32_t seq;                     /* counts rising edges of bit 4 */
    ecat_guard_move_t start;          /* ... with the values of that moment */
    int8_t   start_mode;
    uint8_t  start_relative;
    /* program side only */
    uint32_t locks_seen;
    uint8_t  pulse;
} ecat_guard_cmd_t;

enum { ECAT_GUARD_NONE, ECAT_GUARD_BUSY, ECAT_GUARD_DONE, ECAT_GUARD_ERROR };
enum { ECAT_LOCK_START, ECAT_LOCK_PROGRAM, ECAT_LOCK_COMM, ECAT_LOCK_FAULT, ECAT_LOCK_DROPPED };

/* guard -> program */
typedef struct {
    uint8_t  valid;                   /* in OP with valid data                       */
    uint8_t  locked, reason;          /* ECAT_LOCK_xxx                               */
    uint8_t  standstill;
    uint8_t  result;                  /* ECAT_GUARD_xxx of start number seq          */
    uint32_t seq, locks;              /* locks: number of times it locked            */
    ecat_cia402_in_t in;
} ecat_guard_stat_t;

typedef struct {
    ecat_guard_stat_t st;
    ecat_cia402_out_t out;
    int      phase, own, pending, cancel, tried, hold, bad, drop, was_fault, have_last;
    int      seen_low, dropping;
    int32_t  last_target;
    uint32_t off_ref, t_req, t_phase, t_min, t_moving, t_drop;
} ecat_guard_t;

/* ---- program side, every scan: first put, then statusword ---- */
void     ecat_guard_put(ecat_guard_cmd_t *c, uint16_t cw, int8_t mode, const ecat_guard_move_t *v);
/* Statusword for the program: see "done" above; bit 14 = standstill. */
uint16_t ecat_guard_statusword(ecat_guard_cmd_t *c, const ecat_guard_stat_t *s);

/* ---- bus side ---- */
/* After every ecat_cia402_start; locks counts on over restarts of the bus. */
void ecat_guard_init(ecat_guard_t *g, const ecat_cia402_t *ax, const ecat_guard_cmd_t *c);
/* Every cycle after ecat_pd_exchange. run = 0: program not running or silent. */
void ecat_guard_step(ecat_guard_t *g, ecat_cia402_t *ax, const ecat_guard_cmd_t *c, int run,
                     uint32_t now_us);
const char *ecat_guard_reason_str(int reason);

#ifdef __cplusplus
}
#endif

#endif
