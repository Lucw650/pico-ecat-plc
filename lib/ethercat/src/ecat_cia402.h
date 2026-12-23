/*
 * ecat_cia402.h - start-up and process data of a CiA402 drive.
 *
 * Only the coupling: PDO mapping, DC and the raw words. No state machine and no
 * scaling: all values are in the units of the drive (user units, set on the
 * drive itself). Taken from the driver tested on the StepperOnline AS715N.
 *
 * Order (one drive):
 *   ecat_scan(&m);
 *   m.dc_force_cycle = 1;                       // AS715N, see ecat_cia402_config
 *   if (ecat_is_cia402(&m, s)) ecat_cia402_config(&ax, &m, s, 4000000);
 *   ecat_config_map(&m);
 *   ecat_cia402_start(&ax);                     // safe outputs, before OP
 *   ecat_start_op(&m, 0);
 *   every cycle after ecat_pd_exchange: ecat_cia402_read / _write or _idle
 */
#ifndef ECAT_CIA402_H
#define ECAT_CIA402_H

#include "ecat_master.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t statusword;      /* 0x6041 */
    int32_t  position;        /* 0x6064 */
    int32_t  velocity;        /* 0x606C */
    int8_t   mode;            /* 0x6061 */
    uint16_t error;           /* 0x603F */
    uint32_t din;             /* 0x60FD */
} ecat_cia402_in_t;

typedef struct {
    uint16_t controlword;     /* 0x6040 */
    int32_t  target;          /* 0x607A */
    uint32_t velocity;        /* 0x6081 */
    uint32_t acceleration;    /* 0x6083, 0 = value the drive had at start-up */
    uint32_t deceleration;    /* 0x6084, idem                                */
    int8_t   mode;            /* 0x6060: 1 = profile position, 6 = homing    */
} ecat_cia402_out_t;

typedef struct {
    ecat_master_t *m;
    int      slave;
    int      ready;                      /* ecat_cia402_start succeeded       */
    uint32_t vel0, acc0, dec0;           /* 0x6081/83/84 of the drive at start-up */
    uint8_t *cw, *target, *vel, *acc, *dec, *mode;            /* -> drive */
    const uint8_t *sw, *pos, *actvel, *moded, *err, *din;     /* <- drive */
} ecat_cia402_t;

/* 1 = CiA402 drive (0x1000), 0 = not. In PREOP. */
int ecat_is_cia402(ecat_master_t *m, int slave);

/* In PREOP, before ecat_config_map: write the PDO mapping, read the profile
 * values of the drive, set up SYNC0. m->dc_force_cycle must be 1 for the
 * AS715N: it refuses 0x1C32:02 and remembers the last cycle that was forced.
 * Return 0 or error (<0); on an abort the code is in slave[].sdo_abort. */
int ecat_cia402_config(ecat_cia402_t *ax, ecat_master_t *m, int slave, uint32_t cycle_ns);

/* After ecat_config_map, before ecat_start_op: look up the PDO entries and fill
 * in safe outputs (controlword 0). Return 0 or error. */
int ecat_cia402_start(ecat_cia402_t *ax);

/* 1 = in OP and the data of this cycle is valid. */
int ecat_cia402_ok(const ecat_cia402_t *ax);

/* Inputs of this cycle. Return 1 = valid, 0 = no valid data (*in unchanged). */
int ecat_cia402_read(const ecat_cia402_t *ax, ecat_cia402_in_t *in);

/* Outputs for the next cycle. */
void ecat_cia402_write(ecat_cia402_t *ax, const ecat_cia402_out_t *out);

/* Power off: controlword 0, target = actual position. NOT a controlled stop. */
void ecat_cia402_idle(ecat_cia402_t *ax);

/* State from the statusword as text. */
const char *ecat_cia402_state_str(uint16_t statusword);

#ifdef __cplusplus
}
#endif

#endif
