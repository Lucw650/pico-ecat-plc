/*
 * ecat_axis_guard.c - see ecat_axis_guard.h. The handshake, the detection of
 * "target reached" and the waiting time after a halt come from the driver that
 * was tested on the StepperOnline AS715N.
 */
#include <string.h>
#include "ecat_axis_guard.h"

#define CW_ENABLE_OP   0x0008
#define CW_START       0x0010
#define CW_IMMEDIATE   0x0020
#define CW_RELATIVE    0x0040
#define CW_FAULT_RESET 0x0080
#define CW_HALT        0x0100
#define CW_QUICK_STOP  0x0002

#define SW_ENABLED     0x0004
#define SW_FAULT       0x0008
#define SW_REACHED     0x0400
#define SW_ACK         0x1000         /* homing: homing attained */
#define SW_ERROR       0x2000         /* following error, homing error */
#define SW_STANDSTILL  0x4000

#define MODE_PP        1
#define MODE_HOMING    6

#define ACK_US         100000u        /* set-point acknowledge                       */
#define START_US       1000000u       /* start -> drive enabled in the right mode    */
#define HOMING_MIN_US  50000u         /* bit 12/13 may still be of the last homing   */
#define STANDSTILL_US  50000u
#define DROP_US        100000u
#define BAD_CYCLES     10             /* consecutive bad cycles = communication lost */
#define DROP_CYCLES    10
#define HALT_HOLD      2              /* AS715N ignores a start right after a halt   */

enum { IDLE, WAIT_ACK, WAIT_CLR, MOVING, HOMING };

/* ---------------- program side ---------------- */

static int is_off(uint16_t cw) { return (cw & 0x000B) == 0; }

void ecat_guard_put(ecat_guard_cmd_t *c, uint16_t cw, int8_t mode, const ecat_guard_move_t *v)
{
    if (is_off(cw))
        c->off_seq++;
    if ((cw & CW_START) && !(c->cw & CW_START)) {
        c->seq++;
        c->start = *v;
        c->start_mode = mode;
        c->start_relative = (cw & CW_RELATIVE) != 0;
    }
    c->cw = cw;
    c->mode = mode;
    c->deceleration = v->deceleration;
}

uint16_t ecat_guard_statusword(ecat_guard_cmd_t *c, const ecat_guard_stat_t *s)
{
    uint16_t sw;

    if (s->locks != c->locks_seen) {       /* show a fault for some scans, so that */
        c->locks_seen = s->locks;          /* MC_Power notices it was switched off */
        c->pulse = 3;
    }
    if (!s->valid)
        return SW_FAULT;
    sw = (uint16_t)(s->in.statusword & ~(SW_REACHED | SW_ACK | SW_ERROR | SW_STANDSTILL));
    if (!(c->cw & CW_ENABLE_OP))           /* the drive may lag behind the command */
        sw &= (uint16_t)~SW_ENABLED;
    if (c->pulse) {
        c->pulse--;
        sw |= SW_FAULT;
    }
    if (s->standstill)
        sw |= SW_STANDSTILL;
    if (c->cw & CW_START) {
        int res = s->seq == c->seq ? s->result : ECAT_GUARD_BUSY;
        if (res == ECAT_GUARD_DONE)
            sw |= SW_REACHED | SW_ACK;
        else if (res == ECAT_GUARD_BUSY)
            sw |= c->mode == MODE_HOMING ? 0 : SW_ACK;
        else
            sw |= SW_ERROR;
    }
    return sw;
}

/* ---------------- bus side ---------------- */

void ecat_guard_init(ecat_guard_t *g, const ecat_cia402_t *ax, const ecat_guard_cmd_t *c)
{
    uint32_t locks = g->st.locks + 1;
    memset(g, 0, sizeof *g);
    g->st.locks = locks;
    g->st.locked = 1;
    g->st.reason = ECAT_LOCK_START;
    g->st.seq = c->seq;
    g->st.result = ECAT_GUARD_ERROR;       /* a start from before is lost */
    g->off_ref = c->off_seq;
    g->was_fault = 1;
    g->out.mode = MODE_PP;
    g->out.velocity = ax->vel0;
}

static void lock(ecat_guard_t *g, const ecat_guard_cmd_t *c, int reason)
{
    g->off_ref = c->off_seq;
    if (g->st.locked)
        return;
    g->st.locked = 1;
    g->st.locks++;
    g->st.reason = (uint8_t)reason;
}

/* The movement is over; a waiting or running one failed. */
static void abandon(ecat_guard_t *g)
{
    if (g->st.result == ECAT_GUARD_BUSY)
        g->st.result = ECAT_GUARD_ERROR;
    g->phase = IDLE;
    g->pending = 0;
    g->have_last = 0;
}

static void begin(ecat_guard_t *g, int phase, int own, uint32_t now)
{
    g->phase = phase;
    g->own = own;
    g->seen_low = 0;
    g->t_phase = now;
}

/* Values of the waiting start -> outputs. Return 0 = refused. */
static int take_start(ecat_guard_t *g, const ecat_guard_cmd_t *c, uint32_t now)
{
    const ecat_guard_move_t *s = &c->start;
    int64_t t = s->target, dist;

    if (c->start_mode == MODE_HOMING) {
        g->have_last = 0;
        begin(g, HOMING, 0, now);
        return 1;
    }
    if (c->start_relative)
        t += g->have_last ? g->last_target : g->st.in.position;
    if (!s->velocity || t > INT32_MAX || t < INT32_MIN ||
        (c->min < c->max && (t < c->min || t > c->max)))
        return 0;
    dist = t - g->st.in.position;
    if (dist < 0) dist = -dist;
    dist = dist * 1000000 / s->velocity;
    g->t_min = dist > 0x0FFFFFFF ? 0x0FFFFFFFu : (uint32_t)dist;
    g->out.target = (int32_t)t;
    g->out.velocity = s->velocity;
    g->out.acceleration = s->acceleration;
    g->out.deceleration = s->deceleration;
    g->have_last = 0;
    g->cancel = 0;
    begin(g, WAIT_ACK, 0, now);
    return 1;
}

/* Where is the running movement? */
static void run_phase(ecat_guard_t *g, const ecat_guard_cmd_t *c, uint32_t cycle_us, uint32_t now)
{
    uint16_t sw = g->st.in.statusword;
    uint32_t el = now - g->t_phase;

    if (!(sw & SW_REACHED))
        g->seen_low = 1;
    switch (g->phase) {
    case WAIT_ACK:
        if (sw & SW_ACK) {
            g->phase = WAIT_CLR;
            g->t_phase = now;
            if (g->own) g->cancel = 0;
        } else if (el > ACK_US) {
            if (g->own) g->phase = IDLE;
            else        abandon(g);
        }
        break;
    case WAIT_CLR:
        if (!(sw & SW_ACK)) {
            g->phase = g->own ? IDLE : MOVING;
            g->t_phase = now;
        } else if (el > ACK_US) {
            if (g->own) g->phase = IDLE;
            else        abandon(g);
        }
        break;
    case MOVING:
        if (sw & SW_ERROR)
            abandon(g);
        else if ((sw & SW_REACHED) && (g->seen_low || el >= g->t_min + 2 * cycle_us)) {
            g->phase = IDLE;
            g->have_last = 1;
            g->last_target = g->out.target;
            if (!g->pending)
                g->st.result = ECAT_GUARD_DONE;
        }
        break;
    case HOMING:
        if (!(c->cw & CW_START) || c->mode != MODE_HOMING)
            abandon(g);                    /* given up by the program */
        else if (el < HOMING_MIN_US)
            break;
        else if (sw & SW_ERROR)
            abandon(g);
        else if ((sw & SW_ACK) && (sw & SW_REACHED)) {
            g->phase = IDLE;
            g->st.result = ECAT_GUARD_DONE;
        }
        break;
    }
}

void ecat_guard_step(ecat_guard_t *g, ecat_cia402_t *ax, const ecat_guard_cmd_t *c, int run,
                     uint32_t now)
{
    ecat_guard_stat_t *st = &g->st;
    uint32_t cycle_us = ax->m->cycle_us;
    int oe, stopping, fault, moving;
    uint16_t cw, sw;

    /* 1. communication */
    if (!ecat_cia402_read(ax, &st->in)) {
        if (g->bad < BAD_CYCLES) g->bad++;
        if (st->valid && g->bad < BAD_CYCLES && ax->ready &&
            !ax->m->slave[ax->slave].skip_err && ax->m->slave[ax->slave].in_op && run)
            return;                        /* one lost frame: go on */
        lock(g, c, run ? ECAT_LOCK_COMM : ECAT_LOCK_PROGRAM);
        abandon(g);
        st->seq = c->seq;
        g->cancel = 0;
        st->valid = st->standstill = 0;
        g->out.controlword = CW_QUICK_STOP;  /* ready for the first good frame */
        ecat_cia402_write(ax, &g->out);
        return;
    }
    g->bad = 0;
    st->valid = 1;
    sw = st->in.statusword;
    oe = (sw & 0x6F) == 0x27;
    stopping = (sw & 0x6F) == 0x07;                       /* quick stop active */
    fault = (sw & 0x4F) == 0x08 || (sw & 0x4F) == 0x0F;

    /* 2. lock and unlock */
    if (!run)
        lock(g, c, ECAT_LOCK_PROGRAM);
    else if (fault && !g->was_fault)
        lock(g, c, ECAT_LOCK_FAULT);
    else if (st->locked && c->off_seq != g->off_ref)
        st->locked = 0;
    g->was_fault = fault;
    if (!st->locked && (c->cw & 0x0F) == 0x0F && !oe && (sw & 0x6F) != 0x23) {
        if (++g->drop >= DROP_CYCLES)
            lock(g, c, ECAT_LOCK_DROPPED);
    } else
        g->drop = 0;

    /* 3. standstill */
    if ((uint32_t)(st->in.velocity < 0 ? 0u - (uint32_t)st->in.velocity
                                       : (uint32_t)st->in.velocity) > c->standstill_vel)
        g->t_moving = now;
    moving = g->phase != IDLE && !g->own;
    st->standstill = !moving && now - g->t_moving >= STANDSTILL_US;

    /* 4. a new start */
    if (c->seq != st->seq) {
        st->seq = c->seq;
        st->result = ECAT_GUARD_ERROR;
        if (!st->locked && !(c->cw & CW_HALT) &&
            (c->start_mode == MODE_PP || c->start_mode == MODE_HOMING)) {
            st->result = ECAT_GUARD_BUSY;
            g->pending = 1;
            g->t_req = now;
        }
        if (g->phase == HOMING)
            g->phase = IDLE;
    }

    /* 5. off or locked: a running axis is braked, never left to coast */
    if (st->locked || is_off(c->cw)) {
        abandon(g);
        g->cancel = g->dropping = 0;
        cw = oe || stopping ? CW_QUICK_STOP : 0;
        if (fault)
            cw |= c->cw & CW_FAULT_RESET;
        g->out.target = st->in.position;
        g->out.controlword = cw;
        ecat_cia402_write(ax, &g->out);
        return;
    }

    cw = c->cw & 0x008F;
    if (!oe) {
        if (g->phase != IDLE)
            abandon(g);
        g->cancel = 0;
    }
    /* Bit 3 off while moving: MC_Power switches off (all bits follow in the next
     * scan) or another block changes the mode. The drive would coast (605C = 0). */
    if (oe && !(cw & CW_ENABLE_OP) && g->phase != IDLE) {
        if (!g->dropping) {
            g->dropping = 1;
            g->t_drop = now;
        }
        cw = now - g->t_drop < DROP_US && (cw & 0x07) == 0x07 ? cw | CW_ENABLE_OP
                                                              : (cw & 0x04 ? CW_QUICK_STOP : cw);
    } else
        g->dropping = 0;

    if (g->phase == IDLE && (c->mode == MODE_PP || c->mode == MODE_HOMING))
        g->out.mode = c->mode;
    if (!oe || (g->phase == IDLE && g->out.mode == MODE_HOMING))
        g->out.target = st->in.position;

    if (g->phase != IDLE)
        run_phase(g, c, cycle_us, now);

    /* 6. stop */
    if (c->cw & CW_HALT) {
        if (g->phase != IDLE && !g->own)
            g->cancel = g->phase != HOMING;
        if (g->pending || (g->phase != IDLE && !g->own))
            abandon(g);
        if (c->deceleration)
            g->out.deceleration = c->deceleration;
        cw |= CW_HALT;
        g->hold = HALT_HOLD;
    } else {
        g->tried = 0;
    }

    /* 7. send */
    if (g->hold && !(c->cw & CW_HALT)) {
        g->hold--;
    } else if (g->pending) {
        if (oe && (c->cw & CW_ENABLE_OP) && g->phase != WAIT_ACK &&
            st->in.mode == c->start_mode && g->out.mode == c->start_mode &&
            !(g->out.controlword & CW_START) && (c->start_mode == MODE_HOMING || !(sw & SW_ACK))) {
            g->pending = 0;
            if (!take_start(g, c, now))
                st->result = ECAT_GUARD_ERROR;
        } else if (now - g->t_req > START_US)
            abandon(g);
    } else if (g->cancel && oe && g->phase == IDLE && st->in.mode == MODE_PP && !(sw & SW_ACK) &&
               (!(c->cw & CW_HALT) || (st->standstill && !g->tried))) {
        /* The drive may still hold the old target: replace it by the position now. */
        g->tried = 1;
        g->out.target = st->in.position;
        begin(g, WAIT_ACK, 1, now);
    }

    if (g->out.mode == MODE_PP)
        cw |= CW_IMMEDIATE;
    if (g->phase == WAIT_ACK || g->phase == HOMING)
        cw |= CW_START;
    g->out.controlword = cw;
    ecat_cia402_write(ax, &g->out);
}

const char *ecat_guard_reason_str(int reason)
{
    switch (reason) {
    case ECAT_LOCK_START:   return "start";
    case ECAT_LOCK_PROGRAM: return "program stopped or silent";
    case ECAT_LOCK_COMM:    return "communication lost";
    case ECAT_LOCK_FAULT:   return "drive fault";
    case ECAT_LOCK_DROPPED: return "drive switched off by itself";
    }
    return "?";
}
