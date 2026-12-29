/*
 * plc_axis.h - CiA402 drives for the PLC program (lib/st/etc_axis.st), core 1 side.
 * See docs/how_it_works.txt, 13.
 */
#ifndef PLC_AXIS_H
#define PLC_AXIS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ecat_axis_guard.h"

/* Once, before core 1 starts. */
void plc_axis_init(void);
/* After ecat_cia402_start, at every start of the bus: the axis is locked.
 * alias: Alias ID of the drive, 0 = none (then only iAxis finds it). */
void plc_axis_start(int i, const ecat_cia402_t *ax, uint16_t alias);
/* The bus is in OP: from now on report a uiAlias that does not exist. */
void plc_axis_ready(void);
/* Every cycle after ecat_pd_exchange. run = 0: PLC not in RUN or silent. */
void plc_axis_step(int i, ecat_cia402_t *ax, int run);
/* The bus stops or the axis is not there: the program sees it as offline. */
void plc_axis_down(int i);
/* Last state, for messages (core 1). */
const ecat_guard_stat_t *plc_axis_stat(int i);

#ifdef __cplusplus
}
#endif

#endif
