/*
 * ecat_hal_w6300_pico.c - PIO QSPI + W6300 glue for the W6300-EVB-Pico2.
 */
#include <string.h>
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"

#include "ecat_hal_w6300_pico.h"
#include "ecat_qspi.pio.h"

#define MOD_QUAD   0x80         /* instruction bits 7:6 */
#define HDR_LEN    7            /* 4 instruction, 2 address, 1 dummy */

static PIO      g_pio;
static uint     g_sm;
static uint32_t g_hz;
static ecat_w6300_ctx_t g_w6300;

static void qspi_init(uint32_t hz)
{
    uint offset, p;
    pio_sm_config c;
    uint32_t sys = clock_get_hz(clk_sys);
    uint32_t div = (sys + 4u * hz - 1u) / (4u * hz);           /* round up */
    const uint32_t io = 0xFu << W6300_PIN_IO0, sclk = 1u << W6300_PIN_SCLK;

    if (div < 1) div = 1;
    g_hz = sys / (4u * div);

    g_pio = pio1;
    if (!pio_can_add_program(g_pio, &ecat_qspi_program))
        g_pio = pio0;
    offset = pio_add_program(g_pio, &ecat_qspi_program);
    g_sm = (uint)pio_claim_unused_sm(g_pio, true);

    c = ecat_qspi_program_get_default_config(offset);
    sm_config_set_out_pins(&c, W6300_PIN_IO0, 4);
    sm_config_set_set_pins(&c, W6300_PIN_IO0, 4);
    sm_config_set_in_pins(&c, W6300_PIN_IO0);
    sm_config_set_sideset_pins(&c, W6300_PIN_SCLK);
    /* MSB first, autopull/autopush per 8 bits */
    sm_config_set_out_shift(&c, false, true, 8);
    sm_config_set_in_shift(&c, false, true, 8);
    sm_config_set_clkdiv_int_frac(&c, (uint16_t)div, 0);

    pio_sm_set_pins_with_mask(g_pio, g_sm, 0, io | sclk);
    pio_sm_set_pindirs_with_mask(g_pio, g_sm, sclk, io | sclk);
    pio_gpio_init(g_pio, W6300_PIN_SCLK);
    for (p = W6300_PIN_IO0; p < W6300_PIN_IO0 + 4; p++) {
        pio_gpio_init(g_pio, p);
        /* Nobody drives the lines between two frames. Pull-up, not pull-down:
         * erratum E9 of the RP2350. */
        gpio_pull_up(p);
    }
    /* no 2-cycle input synchronizer: needed at a high clock */
    hw_set_bits(&g_pio->input_sync_bypass, io);

    pio_sm_init(g_pio, g_sm, offset, &c);
    pio_sm_set_enabled(g_pio, g_sm, true);
}

/* The instruction goes out one bit per clock on IO0, also in quad mode: 1 bit
 * per nibble. Address, dummy and data use all 4 lines. */
static void make_header(uint8_t h[HDR_LEN], uint8_t instr, uint16_t addr)
{
    int i;
    instr |= MOD_QUAD;
    for (i = 0; i < 4; i++)
        h[i] = (uint8_t)((instr >> (7 - 2 * i) & 1) << 4 | (instr >> (6 - 2 * i) & 1));
    h[4] = (uint8_t)(addr >> 8);
    h[5] = (uint8_t)addr;
    h[6] = 0;
}

static void io_xfer(void *u, uint8_t instr, uint16_t addr,
                    const uint8_t *tx, uint8_t *rx, uint16_t n)
{
    io_rw_8 *txf = (io_rw_8 *)&g_pio->txf[g_sm];      /* a byte write is replicated */
    uint8_t hdr[HDR_LEN];
    uint32_t nw = HDR_LEN + (tx ? n : 0u), i;

    (void)u;
    make_header(hdr, instr, addr);
    gpio_put(W6300_PIN_CS, 0);
    pio_sm_put_blocking(g_pio, g_sm, 2u * nw - 1u);
    pio_sm_put_blocking(g_pio, g_sm, rx ? 2u * n : 0u);
    for (i = 0; i < nw; i++) {
        while (pio_sm_is_tx_fifo_full(g_pio, g_sm))
            tight_loop_contents();
        *txf = i < HDR_LEN ? hdr[i] : tx[i - HDR_LEN];
    }
    if (rx)
        for (i = 0; i < n; i++)
            rx[i] = (uint8_t)pio_sm_get_blocking(g_pio, g_sm);
    (void)pio_sm_get_blocking(g_pio, g_sm);           /* end mark: SCLK is low again */
    gpio_put(W6300_PIN_CS, 1);
    busy_wait_at_least_cycles(16);                    /* CS high: at least 2 SYS_CLK,
                                                         80 ns at 25 MHz */
}

static uint32_t io_time_us(void *u)           { (void)u; return time_us_32(); }
static void io_delay_us(void *u, uint32_t us) { (void)u; busy_wait_us_32(us); }

int ecat_hal_w6300_pico_open(ecat_hal_t *hal, uint32_t sclk_hz)
{
    w6300_io_t io;
    pico_unique_board_id_t id;
    uint8_t mac[6];

    gpio_init(W6300_PIN_CS);
    gpio_put(W6300_PIN_CS, 1);
    gpio_set_dir(W6300_PIN_CS, GPIO_OUT);
    gpio_init(W6300_PIN_INT);                         /* output of the W6300 */

    qspi_init(sclk_hz);

    gpio_init(W6300_PIN_RST);
    gpio_put(W6300_PIN_RST, 0);
    gpio_set_dir(W6300_PIN_RST, GPIO_OUT);
    sleep_ms(2);
    gpio_put(W6300_PIN_RST, 1);
    sleep_ms(70);                                     /* stable after at most 60.3 ms */

    /* locally administered, unicast MAC from the unique flash ID */
    pico_get_unique_board_id(&id);
    mac[0] = 0x02;
    memcpy(mac + 1, id.id + PICO_UNIQUE_BOARD_ID_SIZE_BYTES - 5, 5);

    io.user     = NULL;
    io.xfer     = io_xfer;
    io.time_us  = io_time_us;
    io.delay_us = io_delay_us;
    return ecat_hal_w6300_open(hal, &g_w6300, &io, mac);
}

uint32_t ecat_hal_w6300_pico_hz(void) { return g_hz; }

ecat_w6300_ctx_t *ecat_hal_w6300_pico_ctx(void) { return &g_w6300; }
