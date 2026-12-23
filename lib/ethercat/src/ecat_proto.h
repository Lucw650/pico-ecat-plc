/*
 * ecat_proto.h - EtherCAT protocol constants, registers and helpers.
 */
#ifndef ECAT_PROTO_H
#define ECAT_PROTO_H

#include <stdint.h>

#define ECAT_ETHERTYPE          0x88A4

/* Datagram commands   */
#define ECAT_CMD_NOP   0
#define ECAT_CMD_APRD  1
#define ECAT_CMD_APWR  2
#define ECAT_CMD_APRW  3
#define ECAT_CMD_FPRD  4
#define ECAT_CMD_FPWR  5
#define ECAT_CMD_FPRW  6
#define ECAT_CMD_BRD   7
#define ECAT_CMD_BWR   8
#define ECAT_CMD_BRW   9
#define ECAT_CMD_LRD   10
#define ECAT_CMD_LWR   11
#define ECAT_CMD_LRW   12
#define ECAT_CMD_ARMW  13
#define ECAT_CMD_FRMW  14

/* Address for AP/FP/B commands: ADP (slave) + ADO (register)  */
#define ECAT_ADDR(adp, ado)  ((uint32_t)(uint16_t)(adp) | ((uint32_t)(uint16_t)(ado) << 16))

/* ESC registers */
#define ECAT_REG_TYPE          0x0000
#define ECAT_REG_STADR         0x0010
#define ECAT_REG_ALCTL         0x0120
#define ECAT_REG_ALSTAT        0x0130
#define ECAT_REG_ALSTATCODE    0x0134
#define ECAT_REG_SII_CFG       0x0500
#define ECAT_REG_SII_CTL       0x0502
#define ECAT_REG_SII_ADDR      0x0504
#define ECAT_REG_SII_DATA      0x0508
#define ECAT_REG_PDICTL        0x0140      /* 0x04 = Digital I/O             */
#define ECAT_REG_PDIEXT        0x0152      /* Digital I/O: direction per 2 IO */
#define ECAT_REG_FMMU0         0x0600
#define ECAT_REG_SM0           0x0800
#define ECAT_REG_SM_STAT(n)    (0x0805 + 8 * (n))
#define ECAT_REG_FEATURES      0x0008
#define ECAT_REG_DL_STATUS     0x0110
#define ECAT_REG_DC_RXTIME     0x0900   /* receive time port 0..3 (4x32)    */
#define ECAT_REG_DC_SYSTIME    0x0910   /* 64 bit system time (ns)           */
#define ECAT_REG_DC_RXLOCAL    0x0918   /* 64 bit local receive time ECAT    */
#define ECAT_REG_DC_OFFSET     0x0920   /* 64 bit system time offset         */
#define ECAT_REG_DC_DELAY      0x0928   /* 32 bit system time delay          */
#define ECAT_REG_DC_DIFF       0x092C   /* 32 bit system time difference     */
#define ECAT_REG_DC_SPEEDSTART 0x0930   /* speed counter start (reset loop)  */
#define ECAT_REG_DC_CYCUNIT    0x0980   /* cyclic unit control               */
#define ECAT_REG_DC_SYNCACT    0x0981   /* bit0 cyclic on, bit1 SYNC0        */
#define ECAT_REG_DC_START0     0x0990   /* 64 bit start time SYNC0           */
#define ECAT_REG_DC_CYCLE0     0x09A0   /* SYNC0 cycle time (ns)             */
#define ECAT_REG_DC_CYCLE1     0x09A4
#define ECAT_FEAT_DC           0x0004

/* AL states */
#define ECAT_STATE_INIT    0x01
#define ECAT_STATE_PREOP   0x02
#define ECAT_STATE_BOOT    0x03
#define ECAT_STATE_SAFEOP  0x04
#define ECAT_STATE_OP      0x08
#define ECAT_STATE_ACK     0x10   /* error acknowledge (control) */
#define ECAT_STATE_ERROR   0x10   /* error indication (status)   */

/* SII word addresses */
#define SII_VENDOR        0x0008
#define SII_PRODUCT       0x000A
#define SII_REVISION      0x000C
#define SII_SERIAL        0x000E
#define SII_RXMBX_OFS     0x0018   /* master -> slave (SM0) */
#define SII_RXMBX_SIZE    0x0019
#define SII_TXMBX_OFS     0x001A   /* slave -> master (SM1) */
#define SII_TXMBX_SIZE    0x001B
#define SII_MBX_PROTO     0x001C
#define SII_CAT_START     0x0040
#define SII_CAT_STRINGS   10
#define SII_CAT_GENERAL   30
#define SII_CAT_SM        41
#define SII_CAT_TXPDO     50       /* slave -> master (inputs)  */
#define SII_CAT_RXPDO     51       /* master -> slave (outputs) */
#define SII_CAT_END       0xFFFF

/* SM types (SII) */
#define ECAT_SM_UNUSED    0
#define ECAT_SM_MBX_OUT   1
#define ECAT_SM_MBX_IN    2
#define ECAT_SM_PD_OUT    3
#define ECAT_SM_PD_IN     4

/* Mailbox */
#define ECAT_MBX_HDR      6
#define ECAT_MBX_ERR      0x00
#define ECAT_MBX_COE      0x03
#define ECAT_MBXPROTO_COE 0x0004

/* CoE services */
#define COE_EMERGENCY     1
#define COE_SDO_REQ       2
#define COE_SDO_RESP      3

/* ---- little-endian helpers (work on any CPU endianness) ----    */
static inline uint16_t ecat_get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t ecat_get32(const uint8_t *p)
{ return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline void ecat_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void ecat_put32(uint8_t *p, uint32_t v)
{ p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static inline uint64_t ecat_get64(const uint8_t *p)
{ return (uint64_t)ecat_get32(p) | ((uint64_t)ecat_get32(p + 4) << 32); }
static inline void ecat_put64(uint8_t *p, uint64_t v)
{ ecat_put32(p, (uint32_t)v); ecat_put32(p + 4, (uint32_t)(v >> 32)); }

#endif
