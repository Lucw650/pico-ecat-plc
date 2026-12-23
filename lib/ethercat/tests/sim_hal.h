#ifndef SIM_HAL_H
#define SIM_HAL_H
#include "ecat_hal.h"
#define SIM_MAX_SLAVES 4
void sim_hal_open(ecat_hal_t *hal, int slaves);
void sim_sync_error(int slave);
int  sim_drive_pos(int slave);
int  sim_drive_coasts(int slave);                /* power went off while moving */
void sim_drive_off(int slave);                   /* as with STO, without a fault */
void sim_homing_fail(int slave, int on);
void sim_od_set(int slave, uint16_t idx, uint8_t sub, uint32_t v);
void sim_od_new(int slave, uint16_t idx, uint8_t sub, uint32_t v);
void sim_following_error(int slave, int on);
int  sim_drive_mode(int slave);
uint32_t sim_od(int slave, uint16_t idx, uint8_t sub);
int  sim_sync0_active(int slave);
int32_t  sim_ref_ppm(void);
uint32_t sim_dc_delay(int slave);
uint64_t sim_sync0_start(int slave);
int64_t  sim_systime_diff(int slave);
void sim_make_io(int slave, int reject_every);   /* EC2-IO16T, DI = DO */
/* Beckhoff digital output terminal without mailbox: blocks x 8 channels, each
 * block its own SyncManager (0x0F00, 0x0F01). sii_len = 0: SM length 0 in SII. */
void sim_make_do(int slave, uint32_t product, int blocks, int sii_len);
void sim_refuse_safeop(int slave, int how);      /* 1 = with an error, 2 = no reaction */
void sim_refuse_op(int slave, int to_init);      /* error; falls back to SAFEOP or INIT */
void sim_slow_op(int slave, int reads);          /* OP after this many AL status reads  */
void sim_sdo_mute(int slave, int on);            /* SDOs are carried out without a reply */
uint32_t sim_sdo_download(int slave, uint8_t *buf8);  /* last normal download; returns its length */
void sim_emergency(int slave, uint16_t code);
void sim_io_reject(int slave, int reject_every);
uint16_t sim_io_do(int slave);
uint16_t sim_reg16(int slave, uint16_t reg);
void sim_reg16_set(int slave, uint16_t reg, uint16_t v);
void sim_sii_name(int slave, const char *type, const char *name);  /* GENERAL + STRINGS */
void sim_sii_info(int slave, uint32_t serial, int ebus_ma);        /* after sim_sii_name */
#endif
