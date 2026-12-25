/*
 * local_io.c - GPIO pins of the board as PLC I/O (see local_io.h).
 */
#include <stddef.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "local_io.h"

#define ADC_PIN0     26
#define ADC_SAMPLES  4           /* average, about 2 us per sample */
#define ADC_REF_MV   3300
#define GUARD_US     5000

static uint32_t claim_in, claim_out, claim_ain;       /* from the program     */
static uint32_t in_pins, ain_ch;                      /* configured           */
static volatile uint32_t out_pins;                    /* only real GPIOs      */
static volatile int      led_used, led_on;            /* LED on the Wi-Fi chip */

static volatile uint32_t out_t_us, timeout_us = 100000;
static volatile int      out_run;
static volatile uint32_t trips;

/* ---------------- claims ---------------- */

void local_io_claim_reset(void)
{
    claim_in = claim_out = claim_ain = 0;
}

const char *local_io_claim_digital(unsigned offset, uint8_t mask, int output)
{
    uint32_t pins;

    if (offset >= LOCAL_IO_BYTES)
        return "no local GPIO at this address";
    pins = ((uint32_t)mask << (8 * offset)) &
           (output ? LOCAL_IO_OUT_MASK : LOCAL_IO_IN_MASK);
    if (!pins)
#if PLC_EXT_W5500
        return "GPIO16..20 belong to the W5500, GPIO23 to the board";
#elif PLC_W6300
        return "GPIO15..22 belong to the W6300, 23 and 24 to the board; the LED (203.1) is output only";
#elif PLC_ETHERCAT
        return "GPIO20..23 belong to the W5500";
#else
        return "pin not available (the LED, 203.1, is output only)";
#endif
    if (pins & (output ? claim_in : claim_out))
        return "GPIO used as input and as output";
    if (output) claim_out |= pins;
    else        claim_in  |= pins;
    return NULL;
}

const char *local_io_claim_analog(unsigned offset)
{
    if (offset >= LOCAL_IO_AIN)
        return "no local analog input at this address";
    claim_ain |= 1u << offset;
    return NULL;
}

/* ---------------- pins ---------------- */

void local_io_configure(void)
{
    unsigned p;

    for (p = 0; p < 8 * LOCAL_IO_BYTES; p++) {
        if (claim_in >> p & 1) {
            gpio_init(p);                      /* input */
            gpio_pull_up(p);
        } else if ((claim_out & ~LOCAL_IO_WIFI_LED) >> p & 1) {
            gpio_init(p);                      /* output latch 0 */
            gpio_disable_pulls(p);
            gpio_set_dir(p, GPIO_OUT);
        }
    }
    if (claim_ain) {
        adc_init();
        for (p = 0; p < LOCAL_IO_AIN; p++)
            if (claim_ain >> p & 1)
                adc_gpio_init(ADC_PIN0 + p);
    }
    in_pins  = claim_in;
    ain_ch   = claim_ain;
    out_pins = claim_out & ~LOCAL_IO_WIFI_LED;
    led_used = (claim_out & LOCAL_IO_WIFI_LED) != 0;
}

uint32_t local_io_input_pins(void)  { return in_pins; }
uint32_t local_io_output_pins(void) { return out_pins | (led_used ? LOCAL_IO_WIFI_LED : 0); }

void local_io_read(local_in_t *in)
{
    uint32_t v = gpio_get_all() & in_pins;
    unsigned i, k;

    memset(in, 0, sizeof *in);
    for (i = 0; i < LOCAL_IO_BYTES; i++)
        in->di[i] = (uint8_t)(v >> (8 * i));
    for (i = 0; i < LOCAL_IO_AIN; i++) {
        uint32_t sum = 0;
        if (!(ain_ch >> i & 1))
            continue;
        adc_select_input(i);
        for (k = 0; k < ADC_SAMPLES; k++)
            sum += adc_read();
        in->ai[i] = (int16_t)((sum * ADC_REF_MV + ADC_SAMPLES * 4095 / 2) / (ADC_SAMPLES * 4095));
    }
}

void local_io_write(const uint8_t dq[LOCAL_IO_BYTES], int run)
{
    uint32_t v = 0;
    unsigned i;

    if (run)
        for (i = 0; i < LOCAL_IO_BYTES; i++)
            v |= (uint32_t)dq[i] << (8 * i);
    led_on = (v & LOCAL_IO_WIFI_LED) != 0;
    v &= out_pins;
    out_t_us = time_us_32();
    __dmb();
    out_run = run;
    /* Separate set and clear: atomic, also with the guard on core 1
     * (gpio_put_masked is read-modify-write). */
    gpio_set_mask(v);
    gpio_clr_mask(out_pins & ~v);
}

/* ---------------- guard (core 1) ---------------- */

static bool guard(repeating_timer_t *rt)
{
    uint32_t t;

    (void)rt;
    if (!out_run)
        return true;
    __dmb();
    t = out_t_us;                 /* before reading the clock: never negative */
    __dmb();
    if (time_us_32() - t > timeout_us) {
        out_run = 0;              /* only again after a new write */
        gpio_clr_mask(out_pins);
        led_on = 0;
        trips++;
    }
    return true;
}

int local_io_wifi_led_used(void) { return led_used; }
int local_io_wifi_led(void)      { return led_on; }

void local_io_set_timeout(uint32_t t) { timeout_us = t; }
uint32_t local_io_guard_trips(void)   { return trips; }

void local_io_guard_start(void)
{
    static repeating_timer_t rt;
    /* The pool's interrupt runs on the core that creates it. */
    alarm_pool_t *pool = alarm_pool_create_with_unused_hardware_alarm(2);
    alarm_pool_add_repeating_timer_us(pool, -GUARD_US, guard, NULL, &rt);
}
