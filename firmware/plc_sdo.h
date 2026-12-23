/*
 * plc_sdo.h - SDO writes from the PLC program (lib/st/etc_co_sdo.st), core 1 side.
 * See docs/how_it_works.txt, 12.
 */
#ifndef PLC_SDO_H
#define PLC_SDO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ecat_master.h"

/* Every cycle while the bus runs and the setup matches: at most two small
 * datagrams, never waits for the slave. */
void plc_sdo_step(ecat_master_t *m);
/* The bus stops: a write in progress ends with an error. */
void plc_sdo_bus_down(void);

#ifdef __cplusplus
}
#endif

#endif
