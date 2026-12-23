/*
 * ecat_coe.h - mailbox + CoE (SDO upload/download, PDO mapping).
 *
 * All functions are blocking. While process data is active
 * (after ecat_start_op) the LRW cycle keeps running during the wait,
 * so that the SM watchdog of the slaves does not expire.
 */
#ifndef ECAT_COE_H
#define ECAT_COE_H

#include <stddef.h>
#include <stdint.h>
#include "ecat_master.h"

/* SDO upload (read). buf/size: destination, *outlen: actual size.
 * Supports expedited, normal and segmented transfer.   */
int ecat_sdo_read(ecat_master_t *m, int slave, uint16_t index, uint8_t sub,
                  void *buf, size_t size, size_t *outlen);

/* SDO download (write). Expedited (<=4 bytes) or normal (fits in the mailbox). */
int ecat_sdo_write(ecat_master_t *m, int slave, uint16_t index, uint8_t sub,
                   const void *data, size_t len);

/* Convenience variants (little-endian conversion included) */
int ecat_sdo_write_u8 (ecat_master_t *m, int slave, uint16_t idx, uint8_t sub, uint8_t v);
int ecat_sdo_write_u16(ecat_master_t *m, int slave, uint16_t idx, uint8_t sub, uint16_t v);
int ecat_sdo_write_u32(ecat_master_t *m, int slave, uint16_t idx, uint8_t sub, uint32_t v);
/* Reads an integer of 1..4 bytes (zero-extended)   */
int ecat_sdo_read_uint(ecat_master_t *m, int slave, uint16_t idx, uint8_t sub, uint32_t *v);

/* ---- non-blocking SDO download, for use during cyclic operation ----
 * ecat_sdo_job_start prepares it, ecat_sdo_job_step is called once per cycle after
 * ecat_pd_exchange until it returns something other than 0. A step sends at most
 * two datagrams and never waits for the slave. One job at a time per master, and no
 * other SDO functions in between. At most 8 bytes; expedited = 1: use an
 * expedited transfer for up to 4 bytes.
 * Return: start 0 or <0; step 0 = busy, 1 = done, <0 = error
 * (ECAT_ERR_SDO_ABORT: reason in job->abort_code). After ECAT_ERR_TIMEOUT the
 * slave may still have taken the value. */
typedef struct {
    int      slave;
    uint16_t index;
    uint8_t  sub, len, data[8];
    uint8_t  expedited, state, cnt;
    uint32_t t0, timeout_us;
    uint32_t abort_code;
} ecat_sdo_job_t;

int ecat_sdo_job_start(ecat_master_t *m, ecat_sdo_job_t *j, int slave, uint16_t index,
                       uint8_t sub, const void *data, size_t len, int expedited,
                       uint32_t timeout_us);
int ecat_sdo_job_step(ecat_master_t *m, ecat_sdo_job_t *j);

/* Read the PDO mapping from 0x1C12/0x1C13 and fill in the slave structure. */
int ecat_read_pdo_mapping(ecat_master_t *m, int slave);

/* Fill one PDO (e.g. 0x1600) with entries and assign it as the only one to
 * assign_idx (0x1C12 for outputs, 0x1C13 for inputs). Only in PREOP.    */
int ecat_write_pdo_mapping(ecat_master_t *m, int slave, uint16_t assign_idx,
                           uint16_t pdo_idx, const uint32_t *entries, int n);

#endif
