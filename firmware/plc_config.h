/*
 * plc_config.h - firmware settings (PLC runtime + EtherCAT I/O).
 * See docs/how_it_works.txt.
 */
#ifndef PLC_CONFIG_H
#define PLC_CONFIG_H

/* ---- Board: set by CMake (PLC_BOARD), do not change here ----
 *   PLC_ETHERCAT   1 = EtherCAT and GPIO   0 = GPIO only
 *   PLC_EXT_W5500  1 = Pico 2 W with an external W5500 (EtherCAT, no LED)
 *   PLC_W6300      1 = W6300-EVB-Pico2 (EtherCAT through a W6300)
 *   PLC_PICO2W     1 = Pico 2 W without EtherCAT (LED through the Wi-Fi chip) */
#ifndef PLC_ETHERCAT
#define PLC_ETHERCAT         1
#define PLC_PICO2W           0
#define PLC_EXT_W5500        0
#define PLC_W6300            0
#define PLC_BOARD_NAME       "W55RP20"
#endif

/* ---- EtherCAT (core 1) ---- */
#define ECAT_CYCLE_US        2000u      /* free-running cycle, no DC needed for I/O */
#define ECAT_DRIVE_CYCLE_NS  4000000u   /* with a CiA402 drive on the bus: cycle of the
                                           whole bus, with DC (AS715N: only 4 ms)   */
#define ECAT_AXES_MAX        4          /* CiA402 drives, in cable order            */
#define ECAT_SPI_HZ          15625000u  /* PIO SPI to the W5500, at most (12.5 MHz
                                           on the RP2350: whole divider of 150 MHz) */
#define ECAT_QSPI_HZ         18750000u  /* PIO QSPI to the W6300 (4 lines), at most; the
                                           chip can do 75 MHz                       */
#define ECAT_RESTART_US      2000000u   /* this long ecat_recover < 0: full
                                           restart of the bus                       */
#define ECAT_SETTLE_US       500000u    /* after OP: this long no messages about
                                           the communication per module             */

/* ---- CiA 402 drives (drive.h), only when there is one on the bus ---- */
/* Units. The firmware writes these to the drive at every start when they differ,
 * and refuses the drive when it does not accept them: the distances would be wrong.
 * 131072 encoder counts : 2000 units per motor revolution; at 20 mm/rev 1 unit = 10 um,
 * 100 units = 1 mm. The other values are in these units: change them along. */
#define PLC_DRIVE_GEAR_MOTOR 131072u    /* 0x6091:01                                */
#define PLC_DRIVE_GEAR_SHAFT 2000u      /* 0x6091:02                                */
#define PLC_DRIVE_QSTOP_DEC  500000u    /* 0x6085 quick stop: 5000 mm/s2; 25 mm from 500 mm/s */
#define PLC_DRIVE_FOLLOW_WIN 6554u      /* 0x6065 following error window: 65.5 mm   */
#define PLC_DRIVE_POS_WIN    1u         /* 0x6067 target reached window: 10 um      */
#define PLC_DRIVE_HOME_METHOD 35u       /* 0x6098 for MC_Home, with home offset 0x607C = 0:
                                           35 = the present position becomes 0, no motion.
                                           Other methods search a switch: THE MOTOR MOVES.
                                           A drive that does not accept it is refused */
#define PLC_DRIVE_ACC        10000u     /* acceleration and deceleration in drive units/s2
                                           when the program gives 0                 */

/* ---- PLC (core 0) ---- */
#define PLC_AUTOSTART        1   /* 1 = RUN by itself when the addresses match;
                                    0 = wait for 'r'                               */
/* Start without EtherCAT:
 *   1 = a program with bus addresses waits PLC_BUS_WAIT_MS for the bus and then
 *       starts without it: bus inputs and %IX90.0 are 0. When the bus comes up
 *       later it is used from then on (its addresses are checked at that
 *       moment; an error stops the PLC).
 *   0 = a program with bus addresses only starts when the bus is in OP
 * A program without bus addresses always starts at once. */
#define PLC_START_WITHOUT_BUS 1
#define PLC_BUS_WAIT_MS      5000u
#define PLC_TICK_MIN_US      1000u  /* smallest tick; the tick is the GCD of the
                                       task intervals (task of 0 = every tick)     */
#define PLC_TICK_DEFAULT_US  10000u /* tick when all tasks have interval 0         */
#define PLC_STALE_TICKS      3   /* core 1 sets the outputs to 0 when core 0 gave
                                    no output image for this many ticks            */

/* Address check at startup:
 *   1 = a %IX/%QX/%IW/%QW that does not exist (bus or local GPIO), or %M, %IB, %ID, ...: the program
 *       does not start (STOP with a message)
 *   0 = only a warning; such a variable reads 0 and writes nowhere */
#define PLC_ADDRESS_CHECK    1

/* Expected setup: the I/O modules (without couplers such as the EK1100) in
 * cable order, as { vendor, product }. If the bus differs, all outputs stay
 * off and the PLC does not start. Empty = the setup of the first start
 * applies; a later restart must match it.
 * At startup the firmware prints the table it found, ready to paste here.
 * Every line ends with a comma (the last one too). Example:
 *   #define PLC_EXPECTED_MODULES \
 *       { 0x00000002, 0x03EC3052 },  \
 *       { 0x00000B95, 0x00001002 },
 */
#define PLC_EXPECTED_MODULES /* empty */

#endif
