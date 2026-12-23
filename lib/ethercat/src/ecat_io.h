/*
 * ecat_io.h - I/O modules: digital and analog inputs and outputs.
 *
 * An I/O module has outputs and/or inputs in the process data, without a
 * state machine. The API keeps a table of at most ECAT_IO_MAX modules on
 * 1 master, numbered 0, 1, ... in cable order.
 *
 * Recognition (ecat_io_bind):
 *   - AMSAMOTION EC2-IO16T (vendor 0x0B95, product 0x1002): 16 DO, 16 DI.
 *   - Beckhoff (vendor 0x0002) terminals with process data:
 *       EL1xxx digital inputs         EL3xxx analog inputs
 *       EL2xxx digital outputs        EL4xxx analog outputs
 *     Couplers (EK1100) have no process data and do not count.
 *     Other terminals (EL5xxx encoder, EL6xxx, ...) are ignored.
 *   - extra types with ecat_io_type_add() before ecat_io_bind() (digital).
 *
 * Channels are taken from the PDO mapping:
 *   digital:  every bit of a PDO entry is a channel (EL1004: 4 entries
 *             of 1 bit = 4 DI; EC2-IO16T: 1 entry of 16 bits = 16 DO).
 *             Without PDO info every bit of the process data is a channel.
 *   analog:   channel n = the n-th 16-bit PDO entry of that direction.
 *             Status of an analog input = the smaller entries with
 *             the same index, bit (sub-1) = sub. Works for both
 *             Beckhoff layouts:
 *               new:   value 0x6000+0x10*n:11, status 0x6000+0x10*n:01..10
 *               old:   value 0x3101+n:02, status byte 0x3101+n:01 (EL3162),
 *                      output 0x7000+0x10*n:01 (EL4002)
 *
 * Two ways to address a channel:
 *   1. per module:  ecat_io_set(io, channel, 1), ecat_io_ain_get(io, channel, &mv)
 *   2. continuous over all modules, as in a PLC: ecat_io_do_set(n, 1)
 *      DO n = n-th digital output of the whole bus (first module first).
 *      Likewise DI, AO (analog output), AI (analog input).
 *
 * Analog units: mV (voltage) or uA (current), derived from the type:
 *   EL30x/31x0..9 ±10 V | EL301x/304x 0..20 mA | EL302x/305x 4..20 mA |
 *   EL306x/316x 0..10 V | EL400x/410x 0..10 V | EL401x/411x 0..20 mA |
 *   EL402x/412x 4..20 mA | EL403x/413x ±10 V.  Others: raw value.
 *   Raw: 0x7FFF = full scale (10 V, 20 mA), for ±10 V -10 V = -0x7FFF.
 *   ecat_io_unit() tells which unit a module uses.
 *
 * Typical sequence:
 *   ecat_init, ecat_scan                         -> PREOP
 *   ecat_io_bind(&m)                             find modules (BEFORE config_map)
 *   ecat_config_map, ecat_start_op               -> OP
 *   for (;;) {
 *       ecat_wait_cycle(&m); ecat_pd_exchange(&m); ecat_recover(&m);
 *       ecat_io_process();                       EVERY cycle
 *       ecat_io_do_set(0, 1);                    first DO of the bus high
 *       ecat_io_ao_set(0, 5000);                 first AO to 5 V
 *       if (ecat_io_di_get(3) == 1) ...          fourth DI of the bus
 *       ecat_io_ai_get(1, &mv);                  second AI in mV
 *   }
 *
 * Non-blocking: writing puts the value in the process image, it goes out
 * with the next ecat_pd_exchange. Reading gives the inputs of the last
 * ecat_pd_exchange. Not thread-safe: call from the thread of the loop.
 *
 * Communication: ecat_io_ok() = slave in OP and fewer than ECAT_IO_BAD_CYCLES
 * consecutive bad cycles (WKC). The EC2-IO16T rejects ~1 in 3 writes
 * (never 2 in a row, measured); that is why 1 bad cycle is no error yet.
 * On a dropout the API does nothing with the outputs: the SM watchdog of the
 * module (usually 100 ms) switches them off itself.
 */
#ifndef ECAT_IO_H
#define ECAT_IO_H

#include <stdint.h>
#include "ecat_master.h"

#ifndef ECAT_IO_MAX
#define ECAT_IO_MAX          16     /* modules per master                    */
#endif
#ifndef ECAT_IO_USER_TYPES
#define ECAT_IO_USER_TYPES   4      /* extra types via ecat_io_type_add      */
#endif
#ifndef ECAT_IO_BAD_CYCLES
#define ECAT_IO_BAD_CYCLES   3      /* consecutive bad cycles -> not ok      */
#endif

/* kind of module (ecat_io_kind) */
#define ECAT_IO_DIGITAL      1      /* DO and/or DI                         */
#define ECAT_IO_ANALOG_IN    2      /* AI                                    */
#define ECAT_IO_ANALOG_OUT   3      /* AO                                    */

/* unit of the analog values (ecat_io_unit)      */
#define ECAT_IO_UNIT_RAW     0      /* raw 16-bit value                      */
#define ECAT_IO_UNIT_MV      1      /* millivolt                             */
#define ECAT_IO_UNIT_UA      2      /* microampere                           */

/* status bits of an analog input (Beckhoff: bit n = sub n+1)    */
#define ECAT_IO_AI_UNDERRANGE  0x0001
#define ECAT_IO_AI_OVERRANGE   0x0002
#define ECAT_IO_AI_LIMIT1      0x000C   /* 2 bits */
#define ECAT_IO_AI_LIMIT2      0x0030   /* 2 bits */
#define ECAT_IO_AI_ERROR       0x0040   /* wire break, short circuit, ...     */
#define ECAT_IO_AI_TXPDO_STATE 0x4000   /* 1 = value invalid                  */
#define ECAT_IO_AI_TOGGLE      0x8000   /* toggles with every new value       */
/* what ecat_io_ain_get returns as fault (not limits and toggle)     */
#define ECAT_IO_AI_FAULTS      (ECAT_IO_AI_UNDERRANGE | ECAT_IO_AI_OVERRANGE | \
                                ECAT_IO_AI_ERROR | ECAT_IO_AI_TXPDO_STATE)

/* ================= configuration (PREOP) ================= */

/* Extra digital module type. out_bytes/in_bytes: process data per direction,
 * used if the SII of a module without CoE gives length 0 (0 = keep
 * SII). product 0 = every product of this vendor.
 * Return ECAT_OK, ECAT_ERR_SIZE (table full) or ECAT_ERR_PARAM. */
int ecat_io_type_add(uint32_t vendor, uint32_t product, uint8_t out_bytes, uint8_t in_bytes);

/* After ecat_scan, BEFORE ecat_config_map: find modules and prepare their
 * process data. Clears the table first. Return number of modules (0 allowed),
 * or <0. More than ECAT_IO_MAX modules: the rest is ignored.
 * The number of channels is only certain after ecat_config_map (for terminals
 * with CoE the PDO mapping is read there). */
int ecat_io_bind(ecat_master_t *m);

/* ================= operation (non-blocking) =================  */

/* Every cycle, after ecat_pd_exchange: track the communication per module. */
void ecat_io_process(void);

/* ---- continuous numbering over all modules (PLC style) ----
 * Return as the functions per module; ECAT_ERR_NOTFOUND = no channel n.   */
int ecat_io_do_set(int n, int on);              /* digital output n          */
int ecat_io_do_get(int n);                      /* last set: 0/1 or <0       */
int ecat_io_di_get(int n);                      /* digital input n: 0/1      */
int ecat_io_ao_set(int n, int32_t value);       /* analog output, mV or uA   */
int ecat_io_ai_get(int n, int32_t *value);      /* analog input, see ain_get   */
int ecat_io_do_count(void);                     /* number of channels on the bus */
int ecat_io_di_count(void);
int ecat_io_ao_count(void);
int ecat_io_ai_count(void);
/* Which module and which channel belong to number n?
 *   out = 1: output (DO/AO), 0: input (DI/AI); analog = 1: AO/AI, 0: DO/DI.
 * Return io number and *ch = channel in that module, or ECAT_ERR_NOTFOUND. */
int ecat_io_locate(int out, int analog, int n, int *ch);

/* ---- digital, per module. Channel n = bit n of the value. ----
 * Return ECAT_OK, ECAT_ERR_NOTFOUND (unknown module) or ECAT_ERR_PARAM
 * (channel out of range or not a digital module). */
int      ecat_io_write(int io, uint32_t value);                 /* all DO       */
int      ecat_io_write_mask(int io, uint32_t mask, uint32_t value); /* mask only  */
int      ecat_io_set(int io, int ch, int on);                   /* 1 DO         */
int      ecat_io_toggle(int io, int ch);
uint32_t ecat_io_get_outputs(int io);                           /* last set     */
uint32_t ecat_io_read(int io);                                  /* all DI       */
int      ecat_io_get(int io, int ch);                           /* 0/1 of <0    */
int      ecat_io_num_outputs(int io);   /* number of DO, or <0               */
int      ecat_io_num_inputs(int io);    /* number of DI, or <0               */

/* ---- analog, per module ----  */
/* Set an analog output in the unit of the module (mV/uA), limited to
 * the 16-bit range. Return ECAT_OK, ECAT_ERR_NOTFOUND or ECAT_ERR_PARAM.  */
int ecat_io_aout_set(int io, int ch, int32_t value);
int ecat_io_aout_raw(int io, int ch, int16_t raw);
int ecat_io_aout_get(int io, int ch, int32_t *value);           /* last set     */

/* Read an analog input (mV/uA or raw). Return:
 *   0                  value in order
 *   >0                 value read, but status bits from ECAT_IO_AI_FAULTS
 *                      are set (e.g. ECAT_IO_AI_OVERRANGE)
 *   ECAT_ERR_STATE     communication not in order (value is the last one)
 *   ECAT_ERR_NOTFOUND / ECAT_ERR_PARAM */
int ecat_io_ain_get(int io, int ch, int32_t *value);
int ecat_io_ain_raw(int io, int ch, int16_t *raw);
int ecat_io_ain_status(int io, int ch);         /* full status word, or <0     */

int ecat_io_num_aout(int io);           /* number of AO, or <0               */
int ecat_io_num_ain(int io);            /* number of AI, or <0               */
int ecat_io_unit(int io);               /* ECAT_IO_UNIT_*, or <0             */

/* ---- status ---- */
int      ecat_io_ok(int io);            /* 1 = communication in order        */
uint32_t ecat_io_errors(int io);        /* total bad cycles                  */

/* ---- table ---- */
int      ecat_io_count(void);
int      ecat_io_slave(int io);          /* slave index, or ECAT_ERR_NOTFOUND */
int      ecat_io_kind(int io);           /* ECAT_IO_DIGITAL/..., or <0       */
/* EC2-IO16T (AX58100): 1 = outputs directly at 0x0F02 (register 0x0152
 * = 0xFF00), 0 = setting from the SII. ecat_io_dio_cfg gives register 0x0152,
 * ECAT_ERR_WKC if it could not be read, ECAT_ERR_PARAM for other modules.    */
int      ecat_io_out_direct(int io);
int32_t  ecat_io_dio_cfg(int io);
/* Name for messages: "EL2004", "EC2-IO16T" or "0x00000002:0x...".
 * Return buf (empty for an unknown module). */
const char *ecat_io_name(int io, char *buf, int len);
int      ecat_io_find_alias(uint16_t alias); /* io number with this Alias ID
                                                (register 0x0012), or
                                                ECAT_ERR_NOTFOUND            */
uint8_t       *ecat_io_out_ptr(int io);  /* raw process data, NULL = none    */
const uint8_t *ecat_io_in_ptr(int io);

#endif
