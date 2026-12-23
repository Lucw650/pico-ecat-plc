/*
 * ecat_config.h - compile-time configuration (everything static, no malloc).
 * Adapt these values to the microcontroller (RAM usage!).
 */
#ifndef ECAT_CONFIG_H
#define ECAT_CONFIG_H

#ifndef ECAT_MAX_SLAVES
#define ECAT_MAX_SLAVES          16   /* 8 axes + ASIX/I-O modules  */
#endif

/* Max number of PDO entries per direction per slave (Beckhoff EL3162: 18 in).
 * More entries are allowed: the process data stays correct, only the entries
 * beyond this limit cannot be looked up (ecat_pdo_ptr). */
#ifndef ECAT_MAX_PDO_ENTRIES
#define ECAT_MAX_PDO_ENTRIES     32
#endif

/* Max number of SyncManagers from SII per slave */
#ifndef ECAT_MAX_SM
#define ECAT_MAX_SM              8
#endif

/* Largest supported mailbox (SM0/SM1), in bytes              */
#ifndef ECAT_MBX_MAX
#define ECAT_MBX_MAX             512
#endif

/* Size of the process image (outputs + inputs of all slaves)       */
#ifndef ECAT_IOMAP_MAX
#define ECAT_IOMAP_MAX           512
#endif

/* Ethernet frame buffer (without FCS) */
#define ECAT_FRAME_MAX           1514

/* Timeouts in microseconds  */
#ifndef ECAT_RX_TIMEOUT_US
#define ECAT_RX_TIMEOUT_US       500u       /* reply to a frame (per attempt).
                                               Normally < 100 us; keep it short: the
                                               Pi 5 (RP1) holds back ~1% of the replies
                                               until something is sent again.       */
#endif
#ifndef ECAT_STATE_TIMEOUT_US
#define ECAT_STATE_TIMEOUT_US    5000000u   /* AL state transition        */
#endif
#ifndef ECAT_MBX_TIMEOUT_US
#define ECAT_MBX_TIMEOUT_US      1000000u   /* mailbox / SDO response     */
#endif
#ifndef ECAT_SII_TIMEOUT_US
#define ECAT_SII_TIMEOUT_US      20000u     /* EEPROM read                */
#endif

/* Number of retries for a lost frame        */
#ifndef ECAT_RETRIES
#define ECAT_RETRIES             3
#endif

/* DC: number of frames for static drift compensation at startup
 * (recommended by the ESC datasheet: 15000) */
#ifndef ECAT_DC_STATIC_FRAMES
#define ECAT_DC_STATIC_FRAMES    15000
#endif

/* Configured station address of slave 0; slave i gets BASE + i    */
/* ecat_recover: minimum time between two recovery actions */
#ifndef ECAT_RECOVER_INTERVAL_US
#define ECAT_RECOVER_INTERVAL_US 20000u
#endif

#define ECAT_STATION_BASE        0x1001

#endif
