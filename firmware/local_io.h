/*
 * local_io.h - GPIO pins of the board as PLC I/O.
 *
 * The address in the ST program decides what a pin does; there is no table in
 * the firmware. Pins without a variable are left alone.
 *
 *   %IX200.0..202.3   GPIO0..19   digital input, always with pull-up
 *   %QX200.0..202.3   GPIO0..19   digital output
 *   %IB / %QB 200..202            the same, 8 pins at once (202: GPIO16..19)
 *   %IW200..202       GPIO26..28  analog input, 0..3300 mV
 *
 *   W55RP20: GPIO20..25 belong to the internal W5500.
 *   RP2040 (Raspberry Pi Pico) and Pico 2 W have in addition:
 *   %IX202.4..202.6   GPIO20..22  digital input
 *   %QX202.4..202.6   GPIO20..22  digital output
 *   %QX203.1          LED on the board, output only
 *                     (RP2040: GPIO25; Pico 2 W: pin of the Wi-Fi chip, set by
 *                     core 1, only started when the program uses the LED)
 *   GPIO23, 24, 25 and 29 are used on the board itself.
 *   Pico 2 W with an external W5500: GPIO0..15, 21 and 22; GPIO16..20 go to the
 *   W5500 (CMakeLists.txt), no LED.
 *   W6300-EVB-Pico2: GPIO0..14 and the LED (%QX203.1, GPIO25); GPIO15..22 go to
 *   the W6300.
 *
 * 3.3 V only: the pins do not withstand 5 V or 24 V.
 *
 * Core 0 reads and writes the pins. A timer on core 1 sets the outputs to 0
 * when core 0 is silent for too long (as for the bus outputs), also when the
 * program hangs in an endless loop.
 */
#ifndef LOCAL_IO_H
#define LOCAL_IO_H

#include <stdint.h>
#include "plc_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LOCAL_IO_BASE    200   /* first byte (digital) / word (analog)        */
#if PLC_EXT_W5500
#define LOCAL_IO_BYTES   3             /* 200..202                            */
#define LOCAL_IO_IN_MASK  0x0060FFFFu  /* GPIO0..15, 21 and 22                */
#define LOCAL_IO_OUT_MASK 0x0060FFFFu
#elif PLC_W6300
#define LOCAL_IO_BYTES   4             /* 200..203                            */
#define LOCAL_IO_IN_MASK  0x00007FFFu  /* GPIO0..14                           */
#define LOCAL_IO_OUT_MASK 0x02007FFFu  /* GPIO0..14 and the LED on GPIO25     */
#elif PLC_ETHERCAT
#define LOCAL_IO_BYTES   3             /* 200..202                            */
#define LOCAL_IO_IN_MASK  0x000FFFFFu  /* usable pins, bit = GPIO: GPIO0..19  */
#define LOCAL_IO_OUT_MASK 0x000FFFFFu
#elif PLC_PICO2W
#define LOCAL_IO_BYTES   4             /* 200..203                            */
#define LOCAL_IO_IN_MASK  0x007FFFFFu  /* GPIO0..22                           */
#define LOCAL_IO_OUT_MASK 0x027FFFFFu  /* GPIO0..22 and bit 25 = the LED      */
#define LOCAL_IO_WIFI_LED 0x02000000u  /* this bit is not a GPIO              */
#else
#define LOCAL_IO_BYTES   4             /* 200..203                            */
#define LOCAL_IO_IN_MASK  0x007FFFFFu  /* GPIO0..22                           */
#define LOCAL_IO_OUT_MASK 0x027FFFFFu  /* GPIO0..22 and the LED on GPIO25     */
#endif
#ifndef LOCAL_IO_WIFI_LED
#define LOCAL_IO_WIFI_LED 0u
#endif
#define LOCAL_IO_AIN     3     /* GPIO26..28                                  */

typedef struct {
    uint8_t di[LOCAL_IO_BYTES];
    int16_t ai[LOCAL_IO_AIN];      /* mV */
} local_in_t;

/* Which pins does the program use? First reset, then claim every variable.
 * offset = address - LOCAL_IO_BASE; mask = bits within the byte.
 * Return NULL = ok, or an error message (the claim is then refused). */
void        local_io_claim_reset(void);
const char *local_io_claim_digital(unsigned offset, uint8_t mask, int output);
const char *local_io_claim_analog(unsigned offset);

/* Set up the claimed pins (once, at startup). Outputs start at 0. */
void     local_io_configure(void);
uint32_t local_io_input_pins(void);            /* configured pins, bit = GPIO */
uint32_t local_io_output_pins(void);

void local_io_read(local_in_t *in);
/* run = 0: all outputs 0. */
void local_io_write(const uint8_t dq[LOCAL_IO_BYTES], int run);

/* Guard on the outputs: after timeout_us without local_io_write they go to 0. */
void     local_io_set_timeout(uint32_t timeout_us);
void     local_io_guard_start(void);           /* call on core 1              */
uint32_t local_io_guard_trips(void);

/* LED on the Wi-Fi chip (LOCAL_IO_WIFI_LED), for core 1. */
int      local_io_wifi_led_used(void);         /* 1 = the program uses it     */
int      local_io_wifi_led(void);              /* wanted state; 0 in STOP and
                                                  after the guard             */

#ifdef __cplusplus
}
#endif

#endif
