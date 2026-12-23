/*
 * ecat_frame.h - datagram layer: builds EtherCAT frames, sends them through
 * the HAL and waits for the reply. One datagram per frame, synchronous.
 */
#ifndef ECAT_FRAME_H
#define ECAT_FRAME_H

#include <stdint.h>
#include "ecat_config.h"
#include "ecat_hal.h"
#include "ecat_proto.h"

/* Max data in one datagram: 1514 - eth(14) - ecat hdr(2) - dg hdr(10) - wkc(2) */
#define ECAT_DG_MAX_DATA  (ECAT_FRAME_MAX - 14 - 2 - 10 - 2)

/* Error codes (negative) */
#define ECAT_OK              0
#define ECAT_ERR_TIMEOUT    -1
#define ECAT_ERR_WKC        -2
#define ECAT_ERR_PARAM      -3
#define ECAT_ERR_NOSLAVES   -4
#define ECAT_ERR_SII        -5
#define ECAT_ERR_STATE      -6
#define ECAT_ERR_MBX        -7
#define ECAT_ERR_SDO_ABORT  -8
#define ECAT_ERR_SIZE       -9
#define ECAT_ERR_HAL        -10
#define ECAT_ERR_NOCOE      -11
#define ECAT_ERR_NOTFOUND   -12
#define ECAT_ERR_DC         -13
#define ECAT_ERR_ALIAS_DUP  -14   /* same Alias ID on two slaves        */
#define ECAT_ERR_ALIAS_RANGE -15  /* Alias ID of a drive outside 1..255   */

/* One datagram in a frame with several datagrams     */
typedef struct {
    uint8_t  cmd;
    uint32_t addr;
    void    *data;      /* in/out, may be NULL */
    uint16_t len;
    int      wkc;       /* out */
} ecat_dgreq_t;

typedef struct {
    const ecat_hal_t *hal;
    uint8_t  idx;
    uint32_t rx_timeout_us;
    uint32_t stat_tx, stat_timeout;
    uint32_t t_send_us;     /* time just before the last send()     */
    /* reply time diagnostics  */
    uint32_t t_sent[8];     /* send time per frame index (idx & 7)            */
    uint32_t stat_stale;    /* replies that only arrived after the timeout    */
    uint32_t stale_max_us;  /* ... how late the last of those was (max)       */
    uint32_t rtt_max_us;    /* longest valid reply time                       */
    uint32_t rtt_hist[6];   /* <100, <250, <500, <1000, <2000, >=2000 us      */
    uint8_t  tx[ECAT_FRAME_MAX];
    uint8_t  rx[ECAT_FRAME_MAX];
} ecat_link_t;

int ecat_link_init(ecat_link_t *l, const ecat_hal_t *hal);

/* Send one datagram and wait for the reply.
 * data: is sent and then overwritten with the returned data
 *       (may be NULL -> send zeros, copy nothing back).
 * Return: working counter (>=0) or a negative error code. */
int ecat_dg(ecat_link_t *l, uint8_t cmd, uint32_t addr, void *data, uint16_t len);

/* Send n datagrams in one frame. Return ECAT_OK (wkc per datagram
 * in r[i].wkc) or a negative error code. */
int ecat_dg_multi(ecat_link_t *l, ecat_dgreq_t *r, int n);

const char *ecat_strerror(int err);

#endif
