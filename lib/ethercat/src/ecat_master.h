/*
 * ecat_master.h - simple EtherCAT master (without distributed clocks).
 *
 * Typical usage:
 *   ecat_init(&m, &hal);
 *   ecat_scan(&m);                 // count slaves, address them, SII, -> PREOP
 *   ... SDO configuration / PDO mapping (in PREOP) ...
 *   ecat_config_map(&m);           // read PDO layout, SM/FMMU, -> SAFEOP
 *   ecat_start_op(&m, 2000);       // start process data, -> OP
 *   while (1) { ecat_pd_exchange(&m); ...; wait cycle; }
 */
#ifndef ECAT_MASTER_H
#define ECAT_MASTER_H

#include <stdint.h>
#include "ecat_config.h"
#include "ecat_frame.h"
#include "ecat_proto.h"

#define ECAT_DIR_OUT  0   /* master -> slave (RxPDO, SM2) */
#define ECAT_DIR_IN   1   /* slave -> master (TxPDO, SM3) */

/* Make a PDO mapping entry: index, subindex, number of bits */
#define ECAT_PDO_ENTRY(idx, sub, bits) \
    (((uint32_t)(idx) << 16) | ((uint32_t)(sub) << 8) | (uint32_t)(bits))

typedef struct {
    uint16_t index;
    uint8_t  sub;
    uint8_t  bits;
    uint16_t bitoff;          /* offset within the out or in area of the slave    */
} ecat_pdo_entry_t;

typedef struct {
    uint16_t addr, len;
    uint8_t  ctrl, enable, type;
    uint16_t pdo_bits;                /* bits of the PDOs assigned to it (SII) */
} ecat_sm_info_t;

typedef struct {
    uint16_t station;         /* configured station address */
    uint32_t vendor_id, product_code, revision;
    uint32_t device_type;     /* 0x1000 (0 = not read / no CoE); low word 402 = drive         */

    /* Alias ID (see ecat_alias.h) */
    uint16_t alias;           /* 0 = no alias                           */
    uint8_t  alias_src;       /* ECAT_ALIAS_SRC_NONE / _SDO / _REG       */

    /* mailbox */
    uint16_t mbx_out_addr, mbx_out_size;   /* SM0: master -> slave */
    uint16_t mbx_in_addr,  mbx_in_size;    /* SM1: slave -> master */
    uint16_t mbx_proto;
    uint8_t  mbx_cnt;

    /* SyncManagers according to SII */
    ecat_sm_info_t sm[ECAT_MAX_SM];
    uint8_t  sm_count;

    /* PDO layout */
    ecat_pdo_entry_t out_entries[ECAT_MAX_PDO_ENTRIES];
    ecat_pdo_entry_t in_entries[ECAT_MAX_PDO_ENTRIES];
    uint8_t  n_out, n_in;
    uint16_t out_bytes, in_bytes;
    uint16_t out_offset, in_offset;   /* offset in m->iomap */
    /* Output register of an ESC in Digital I/O mode (0x0F00..0x0F03), 0 =
     * normal. Then the FMMU goes here and an SM of 1 byte on the last byte: an
     * SM of 2 bytes alternates between 3 buffers and writes past the register.
     * Set by ecat_io_bind, used by ecat_config_map.           */
    uint16_t out_phys;
    /* WKC per slave: every slave has its own datagram in the PD frame    */
    uint8_t  wkc_exp;                 /* expected: 2 per outputs + 1 per inputs */
    uint8_t  wkc_last;                /* last received                          */
    uint32_t wkc_err;                 /* number of cycles with wkc_last != wkc_exp */
    uint8_t  in_op;                   /* last known: in OP without error        */

    /* Set optional = 1 after ecat_scan, before ecat_config_map: if the PDO
     * mapping of this slave cannot be read or it refuses SAFEOP, ecat_config_map
     * leaves it in PREOP without process data instead of failing. skip_err is
     * then the reason (<0), otherwise 0. If it refuses OP, ecat_start_op first
     * waits for the other slaves and then returns ECAT_ERR_STATE. In INIT/BOOT
     * ecat_recover skips it (skip_err) instead of asking for a restart.  */
    uint8_t  optional;
    int      skip_err;

    /* status */
    uint16_t al_status, al_code;
    uint32_t sdo_abort;               /* last SDO abort code    */
    uint16_t emcy_code;               /* last emergency code    */
    uint32_t emcy_count;

    /* distributed clocks */
    uint8_t  dc_capable;              /* ESC supports DC (0x0008 bit 2)      */
    uint8_t  dc_sync0;                /* SYNC0 configured on this slave      */
    uint16_t dl_status;               /* 0x0110: link/loop per port          */
    uint32_t dc_rx_port0, dc_rx_port1;/* latched receive times               */
    uint64_t dc_rx_local;             /* 0x0918 when latching                */
    uint32_t dc_delay;                /* propagation delay relative to the reference */
    int32_t  dc_diff_ns;              /* 0x092C: difference with the reference */
} ecat_slave_t;

typedef struct {
    ecat_link_t  link;
    ecat_slave_t slave[ECAT_MAX_SLAVES];
    int          slave_count;

    uint8_t  iomap[ECAT_IOMAP_MAX];   /* contiguous per slave: [out][in]     */
    uint16_t iomap_size;
    int      expected_wkc, last_wkc;

    int      pd_active;               /* process data running (SAFEOP/OP) */
    uint32_t cycle_us, last_pd_us;
    uint32_t next_pd_us;              /* scheduled time of the next cycle */
    int32_t  sched_frac_ns;

    /* distributed clocks (see ecat_dc.h) */
    int      dc_inited;               /* clocks synchronised: FRMW per cycle       */
    int      dc_active;               /* SYNC0 running: master follows the phase */
    int      dc_ref;                  /* index of the reference clock slave  */
    uint32_t dc_cycle_ns, dc_shift_ns;
    uint64_t dc_start;                /* common SYNC0 start time             */
    uint64_t dc_time;                 /* last reference time read            */
    int32_t  dc_err_ns;               /* phase error relative to the desired shift */
    int32_t  dc_corr_ns;              /* correction of the master cycle     */
    int64_t  dc_integ;
    int      dc_lock_count;
    uint32_t recover_t;               /* last action of ecat_recover         */
    uint32_t recover_count;           /* number of times a slave dropped out of OP */
    int      recover_err;             /* last register error in ecat_recover   */
    int      recover_err_slave;       /* ... at this slave                     */
    int      dc_force_cycle;          /* 1 = keep the requested cycle time, even if
                                         0x1C32:02 of the drive is read-only   */
    int      dc_locked;               /* phase has been locked before        */
    int      dc_outliers;             /* consecutive ignored measurements    */

    int      aliases_read;            /* ecat_read_aliases() succeeded         */
    int      alias_err_slave[2];      /* on an alias error: slaves involved    */

    uint8_t  mbx[ECAT_MBX_MAX];       /* work buffer for the mailbox */
} ecat_master_t;

/* ---- basics ---- */
int  ecat_init(ecat_master_t *m, const ecat_hal_t *hal);
uint32_t ecat_time_us(ecat_master_t *m);

/* Find slaves, reset them to INIT, assign addresses, read SII,
 * configure the mailbox and go to PREOP. Return: number of slaves or error. */
int  ecat_scan(ecat_master_t *m);

/* Read the type number ("EL2004") and name ("EL2004 4K. Dig. Ausgang ...") of a
 * slave directly from its EEPROM; also works without CoE. Is not stored.
 * type/name always get a terminating 0, text that is too long is truncated and
 * non-ASCII becomes '?'. Empty = not in the EEPROM. type or name may be
 * NULL. After ecat_scan and before ecat_start_op: with process data running it
 * returns ECAT_ERR_STATE (tens to hundreds of reads). Return: 0 or error.  */
int  ecat_read_name(ecat_master_t *m, int slave, char *type, int type_len,
                    char *name, int name_len);

/* Serial number (0 = not filled in) and E-bus current in mA from the EEPROM.
 * Positive = consumption, negative = the slave supplies (e.g. a coupler).
 * serial or ebus_ma may be NULL. Same conditions as ecat_read_name.
 * Return: 0, ECAT_ERR_NOTFOUND if the EEPROM holds no E-bus current (serial is
 * then still filled in and ebus_ma = 0), or another error. */
int  ecat_read_info(ecat_master_t *m, int slave, uint32_t *serial, int16_t *ebus_ma);

/* Request a state for one slave (slave >= 0) or all (slave = -1) and wait.
 * Process data keeps running during the wait if active.        */
int  ecat_set_state(ecat_master_t *m, int slave, uint16_t state, uint32_t timeout_us);

/* Read the AL status of all slaves. Return: lowest state, or <0 error.  */
int  ecat_read_states(ecat_master_t *m);

/* Read the PDO mapping (via CoE) or SII defaults, build the process image,
 * configure SM2/SM3 + FMMUs and go to SAFEOP. Slaves with optional = 1 that
 * refuse are skipped (skip_err), the others give an error.   */
int  ecat_config_map(ecat_master_t *m);

/* Start process data and go to OP. cycle_us = interval at which
 * internal wait loops (SDO, state) keep the process data alive.   */
int  ecat_start_op(ecat_master_t *m, uint32_t cycle_us);

/* Everything back to INIT and stop process data. */
int  ecat_stop(ecat_master_t *m);

/* Recovery after a dropout: non-blocking, call from the cyclic loop
 * (after ecat_pd_exchange). Brings slaves that dropped out of OP back step by
 * step: acknowledge error -> SAFEOP -> OP. Acts at most every
 * ECAT_RECOVER_INTERVAL_US by itself, so it may be called every cycle.
 * Skipped slaves (skip_err) do not count and are left alone.
 * Return: number of slaves not (yet) in OP (0 = all in order),
 *         <0 if a slave that is not optional is in INIT/BOOT (full restart needed)
 *         or no longer answers at its station address while all slaves
 *         answer a BRD (lost power, address gone).
 * Failed register accesses are retried in the next round
 * (last error in m->recover_err / recover_err_slave).
 * After recovery a CiA402 drive is in Fault or Switch On Disabled and
 * is NOT enabled again automatically (see cia402.h).          */
int  ecat_recover(ecat_master_t *m);

/* One process data cycle (LRW over the whole image). Return: WKC or error.
 * With DC active the same frame also reads the DC time.                 */
int  ecat_pd_exchange(ecat_master_t *m);

/* Wait until the scheduled time of the next cycle (through the HAL).
 * With DC this time follows the clock of the drive. Typical loop:
 *   for (;;) { ecat_wait_cycle(&m); ecat_pd_exchange(&m); ... } */
void ecat_wait_cycle(ecat_master_t *m);

/* Called internally in wait loops: does a PD cycle if it is
 * running behind. May also be used by the application.      */
void ecat_keepalive(ecat_master_t *m);

/* Pointer to a PDO entry in the process image (byte-aligned only).
 * Return NULL if not mapped.   */
uint8_t *ecat_pdo_ptr(ecat_master_t *m, int slave, int dir,
                      uint16_t index, uint8_t sub, uint8_t *bits);

/* Raw register access (configured address)   */
int  ecat_fprd(ecat_master_t *m, uint16_t station, uint16_t reg, void *data, uint16_t len);
int  ecat_fpwr(ecat_master_t *m, uint16_t station, uint16_t reg, const void *data, uint16_t len);

#endif
