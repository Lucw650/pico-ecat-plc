/*
 * io_image.h - shared image between core 0 (PLC) and core 1 (EtherCAT).
 *
 * Numbering (docs/how_it_works.txt, 6): continuous over the I/O modules in
 * cable order; every module starts on a new byte (digital) or a new word
 * (analog). Places 0..IMG_BUS_MAX-1 are for the bus.
 *
 * Status (read-only for the program):
 *   %IX90.0          bus in OP, all modules OK and setup matches
 *   %IX91.0..92.7    ecat_io_ok(io) of module 0..15
 *   %IW90 + n        fault bits of analog input n (ECAT_IO_AI_FAULTS),
 *                    IMG_AI_NOCOMM = no communication with the module.
 *                    Reserved: %IW90..%IW179 (one per possible analog input)
 *   %IB93            clock byte (core 0, from the IEC time, 50 % duty):
 *                      bit  .0    .1    .2    .3    .4    .5    .6    .7
 *                      Hz   10    5     2.5   2     1.25  1     0.625 0.5
 *                    in ST: VAR_GLOBAL CLOCK AT %IB93 : BYTE in the
 *                    CONFIGURATION, VAR_EXTERNAL CLOCK : BYTE where it is used
 *
 *   %IX94.0..94.7    switches operated from the USB console: key 0..7 toggles one.
 *                    All off in STOP and when the serial monitor disconnects.
 *
 * %IX/%QX/%IW 200 and up: GPIO pins of the board itself, not in this image
 * (local_io.h).
 *
 * Access: core 1 writes the input image and reads the output image; core 0
 * the other way round. Every copy is done under a hardware spinlock (only a
 * memcpy).
 */
#ifndef IO_IMAGE_H
#define IO_IMAGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMG_BUS_MAX     90          /* bytes / words for the modules            */
#define IMG_DI_BYTES    95          /* + %IX90.0, %IX91.x, %IX92.x, %IB93, %IB94 */
#define IMG_DO_BYTES    IMG_BUS_MAX
#define IMG_AI_WORDS    (IMG_BUS_MAX + IMG_BUS_MAX) /* + %IW90.. fault bits     */
#define IMG_AO_WORDS    IMG_BUS_MAX
#define IMG_STAT_BYTE   90          /* %IX90.0                                 */
#define IMG_MODOK_BYTE  91          /* %IX91.0 = module 0                      */
#define IMG_CLOCK_BYTE  93          /* %IB93 clock byte (set by core 0)        */
#define IMG_KEYS_BYTE   94          /* %IX94.0..7: keys 0..7 in the USB console */
#define IMG_AI_FAULT    90          /* %IW90 = fault bits of AI 0              */
#define IMG_AI_NOCOMM   ((int16_t)0x8000)
#define IMG_MOD_MAX     16          /* = ECAT_IO_MAX                           */
#define IMG_DRV_BASE    300         /* CiA 402 drives: %..300 + 10 * d, drive.h */
#define IMG_DRV_STEP    10
#define IMG_DRIVES      4
#define IMG_DRV_ID      3           /* %ID per drive                           */
#define IMG_DRV_QD      5           /* %QD per drive                           */

typedef struct {
    uint16_t status, error;         /* %IW b, b+1                              */
    uint8_t  mode, online;          /* %IB b, %IX b+1.0                        */
    uint32_t d[IMG_DRV_ID];         /* %ID b..: position, velocity, inputs     */
} img_drive_in_t;

typedef struct {
    uint16_t control;               /* %QW b                                   */
    uint8_t  mode;                  /* %QB b                                   */
    uint32_t d[IMG_DRV_QD];         /* %QD b..: position, velocity, acc, dec, target velocity */
} img_drive_out_t;

typedef struct {
    uint8_t di[IMG_DI_BYTES];
    int16_t ai[IMG_AI_WORDS];
    img_drive_in_t drv[IMG_DRIVES];
} img_in_t;

typedef struct {
    uint8_t dq[IMG_DO_BYTES];
    int16_t aq[IMG_AO_WORDS];
    img_drive_out_t drv[IMG_DRIVES];
} img_out_t;

typedef struct {
    char     name[24];
    uint16_t slave;
    uint32_t vendor, product;
    uint8_t  ndi, ndo, nai, nao;              /* number of channels          */
    uint8_t  di_byte, do_byte, ai_word, ao_word; /* first place in the image   */
} img_module_t;

typedef struct {
    int          n_modules;
    int          n_drives;
    img_module_t mod[IMG_MOD_MAX];
    uint8_t      di_bytes, do_bytes, ai_words, ao_words;
    uint8_t      di_mask[IMG_BUS_MAX], do_mask[IMG_BUS_MAX]; /* existing bits   */
} img_layout_t;

/* bus state (core 1) */
#define BUS_START   0   /* not in OP yet                                      */
#define BUS_RUN     1   /* in OP, setup matches: image is valid               */
#define BUS_RESTART 2   /* full restart in progress (outputs 0)               */
#define BUS_ERROR   3   /* setup mismatch (outputs 0), see bus_error          */

typedef struct {
    volatile int      bus_state;
    volatile uint32_t cycles, wkc_err, restarts;
    volatile uint32_t cycle_us, max_cycle_us;   /* measured duration of 1 cycle */
    volatile uint32_t max_cycle_at;             /* number of the longest cycle  */
    volatile uint32_t late_us, late_at, late_n; /* longest interval between 2 cycles, cycle
                                                   number, times > 1.25 x the cycle time */
    volatile int32_t  dc_err, dc_min, dc_max;   /* DC phase error (ns), after ECAT_SETTLE_US */
    volatile uint32_t stale;                    /* times core 0 was too late    */
    char              bus_error[96];
} img_status_t;

extern img_status_t io_status;

void io_image_init(void);

/* Layout: core 1 sets it once, before the first BUS_RUN. */
void                io_image_set_layout(const img_layout_t *l);
const img_layout_t *io_image_layout(void);       /* NULL = not set yet */

/* core 1 */
void io_image_put_inputs(const img_in_t *in);
/* Outputs for the bus. Return 1 = valid; 0 = PLC not in RUN or core 0 silent
 * for too long: *out is then 0. */
int  io_image_get_outputs(img_out_t *out);

/* core 0 */
void io_image_get_inputs(img_in_t *in);
void io_image_put_outputs(const img_out_t *out, int run);
void io_image_set_tick(uint32_t tick_us);

/* Log: each core has its own ring buffer; core 0 prints (USB). */
void log_msg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/* Lines to USB until there are none left or the time (us) is up. */
void log_flush(uint32_t budget_us);

#ifdef __cplusplus
}
#endif

#endif
