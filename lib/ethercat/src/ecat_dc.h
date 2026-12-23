/*
 * ecat_dc.h - distributed clocks.
 *
 * Full time synchronisation for a line topology:
 *   - reference clock = first DC slave on the bus,
 *   - propagation delays measured and written (0x0928),
 *   - offsets so that all system times run in step (0x0920),
 *   - static drift compensation (ECAT_DC_STATIC_FRAMES x FRMW),
 *   - every cycle an FRMW of the reference time in the PD frame
 *     (the ESCs adjust their clock themselves),
 *   - SYNC0 on all configured slaves with one common
 *     start time, so simultaneous,
 *   - the master locks its cycle to the reference clock (PI).
 *
 * Not supported: branches (port 2/3, junctions), 32-bit DC
 * slaves, SYNC1, redundancy.
 *
 * Usage (in PREOP, after ecat_scan):
 *   ecat_dc_config(m, drive, cycle_ns, cycle_ns / 2);   // per drive
 *   ecat_config_map(m);          // activates SYNC0 (common start)
 *   ecat_start_op(m, 0);         // locks the phase, then OP
 */
#ifndef ECAT_DC_H
#define ECAT_DC_H

#include <stdint.h>
#include "ecat_master.h"

/* Synchronise the clocks of all DC slaves (steps 1-4 above).
 * Called automatically by the first ecat_dc_config().
 * Takes ECAT_DC_STATIC_FRAMES frames (Pi: ~1-2 s). */
int  ecat_dc_init(ecat_master_t *m);

/* Prepare SYNC0 on one slave (in PREOP, before ecat_config_map):
 *   - 0x1C32/0x1C33 sync type 2 and cycle time (best effort; if 0x1C32:02
 *     is read-only, the cycle of the drive is used, see m->dc_cycle_ns),
 *   - SYNC0 cycle time in the ESC.
 * The activation (common start time) happens in ecat_config_map().
 * All slaves must have the same cycle time.
 * shift_ns: desired arrival of the frame after SYNC0 (typically cycle_ns/2). */
int  ecat_dc_config(ecat_master_t *m, int slave, uint32_t cycle_ns, uint32_t shift_ns);

/* Start SYNC0 on all configured slaves (by ecat_config_map).           */
int  ecat_dc_activate(ecat_master_t *m);

/* Read the difference of every DC slave with the reference clock (0x092C) into
 * slave[i].dc_diff_ns. Return: largest absolute value in ns, or <0.          */
int32_t ecat_dc_sync_diff(ecat_master_t *m);

/* Internal: called after every PD cycle with the reference time that was read. */
void ecat_dc_update(ecat_master_t *m, uint64_t ref_time, int32_t late_us);

/* Run cycles until the phase is stable. Used by ecat_start_op().             */
int  ecat_dc_lock(ecat_master_t *m, uint32_t timeout_us);

/* Switch off SYNC0 and clear the DC state (ecat_stop does this). */
void ecat_dc_disable(ecat_master_t *m);

#endif
