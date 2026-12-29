/*
 * drive.h - CiA 402 drives on the EtherCAT bus as PLC I/O (%..300 and up).
 *
 * The firmware only carries the raw CiA 402 objects; the state machine and the
 * motion are in the ST program (SM_Drive_GenericDS402, MC_Power, ... of the
 * library plcopen-softmotion of STruC++). Units: those of the drive.
 *
 * Drive d (0.. in cable order), b = 300 + 10 * d:
 *   %IW b    6041 statusword            %QW b    6040 controlword
 *   %IW b+1  603F error code            %QB b    6060 mode (0 = 1, profile position)
 *   %IB b    6061 mode display          %QD b    607A target position
 *   %IX b+1.0  1 = drive in OP and      %QD b+1  6081 profile velocity
 *              communication in order   %QD b+2  6083 acceleration  (0 = PLC_DRIVE_ACC)
 *   %ID b    6064 actual position       %QD b+3  6084 deceleration  (0 = PLC_DRIVE_ACC)
 *   %ID b+1  606C actual velocity       %QD b+4  60FF target velocity
 *   %ID b+2  60FD digital inputs
 *
 * PLC not in RUN, core 0 silent or setup mismatch: controlword = quick stop.
 * A drive never enables itself again after that: the program must go through
 * the CiA 402 state machine.
 *
 * All functions: core 1 only.
 */
#ifndef DRIVE_H
#define DRIVE_H

#include "ecat_master.h"
#include "io_image.h"

/* PREOP, after ecat_scan and before ecat_config_map: find the drives, write the
 * PDO mapping, prepare DC. Return the number of drives that are ready for use. */
int  drives_config(ecat_master_t *m);
/* After ecat_start_op: look up the process data. */
void drives_start(void);
int  drives_is_slave(int slave);     /* 1 = this slave is one of the drives */
int  drives_count(void);
/* Every cycle, after ecat_pd_exchange. ok = 0: outputs not valid, quick stop. */
void drives_read(img_in_t *in);
void drives_write(const img_out_t *out, int ok);

#endif
