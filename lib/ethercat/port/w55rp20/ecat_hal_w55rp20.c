/*
 * ecat_hal_w55rp20.c - PIO SPI + W5500 glue for the W55RP20.
 */
#include <string.h>
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"

#include "ecat_hal_w55rp20.h"
#include "ecat_hal_w5500.h"
#include "ecat_spi.pio.h"

static PIO      g_pio;
static uint     g_sm;
static uint32_t g_spi_hz;
static ecat_w5500_ctx_t g_w5500;

/* ---------------- PIO SPI ---------------- */

static void spi_pio_init(uint32_t spi_hz)
{
    uint offset;
    pio_sm_config c;
    uint32_t sys = clock_get_hz(clk_sys);
    uint32_t div = (sys + 4u * spi_hz - 1u) / (4u * spi_hz);   /* round up            */
    const uint32_t pins = (1u << W55RP20_PIN_SCK) | (1u << W55RP20_PIN_MOSI);

    if (div < 1) div = 1;
    g_spi_hz = sys / (4u * div);

    g_pio = pio1;
    if (!pio_can_add_program(g_pio, &ecat_spi_program))
        g_pio = pio0;
    offset = pio_add_program(g_pio, &ecat_spi_program);
    g_sm = (uint)pio_claim_unused_sm(g_pio, true);

    c = ecat_spi_program_get_default_config(offset);
    sm_config_set_out_pins(&c, W55RP20_PIN_MOSI, 1);
    sm_config_set_in_pins(&c, W55RP20_PIN_MISO);
    sm_config_set_sideset_pins(&c, W55RP20_PIN_SCK);
    /* MSB first, autopull/autopush per 8 bits */
    sm_config_set_out_shift(&c, false, true, 8);
    sm_config_set_in_shift(&c, false, true, 8);
    sm_config_set_clkdiv_int_frac(&c, (uint16_t)div, 0);

    pio_sm_set_pins_with_mask(g_pio, g_sm, 0, pins);
    pio_sm_set_pindirs_with_mask(g_pio, g_sm, pins, pins | (1u << W55RP20_PIN_MISO));
    pio_gpio_init(g_pio, W55RP20_PIN_MOSI);
    pio_gpio_init(g_pio, W55RP20_PIN_MISO);
    pio_gpio_init(g_pio, W55RP20_PIN_SCK);
    /* no 2-cycle input synchronizer on MISO: needed at a high clock */
    hw_set_bits(&g_pio->input_sync_bypass, 1u << W55RP20_PIN_MISO);

    pio_sm_init(g_pio, g_sm, offset, &c);
    pio_sm_set_enabled(g_pio, g_sm, true);
}

/* Full duplex: tx may be NULL (sends 0), rx may be NULL (discard).
 * A byte write to the TX FIFO is replicated over the 32-bit word, so
 * with shift-left the byte ends up in bits 31..24.    */
static void spi_xfer(const uint8_t *tx, uint8_t *rx, uint16_t n)
{
    io_rw_8 *txf = (io_rw_8 *)&g_pio->txf[g_sm];
    io_rw_8 *rxf = (io_rw_8 *)&g_pio->rxf[g_sm];
    uint16_t tn = n, rn = n;

    while (tn || rn) {
        if (tn && !pio_sm_is_tx_fifo_full(g_pio, g_sm)) {
            *txf = tx ? *tx++ : 0;
            tn--;
        }
        if (rn && !pio_sm_is_rx_fifo_empty(g_pio, g_sm)) {
            uint8_t b = (uint8_t)*rxf;
            if (rx) *rx++ = b;
            rn--;
        }
    }
}

/* ---------------- w5500_io_t callbacks ---------------- */

static void io_cs(void *u, int active)
{
    (void)u;
    gpio_put(W55RP20_PIN_CS, active ? 0 : 1);
}

static void io_write(void *u, const uint8_t *d, uint16_t n) { (void)u; spi_xfer(d, NULL, n); }
static void io_read(void *u, uint8_t *d, uint16_t n)        { (void)u; spi_xfer(NULL, d, n); }
static uint32_t io_time_us(void *u)                         { (void)u; return time_us_32(); }
static void io_delay_us(void *u, uint32_t us)               { (void)u; busy_wait_us_32(us); }

/* ---------------- public ----------------  */

int ecat_hal_w55rp20_open(ecat_hal_t *hal, uint32_t spi_hz)
{
    w5500_io_t io;
    pico_unique_board_id_t id;
    uint8_t mac[6];

    gpio_init(W55RP20_PIN_CS);
    gpio_set_dir(W55RP20_PIN_CS, GPIO_OUT);
    gpio_put(W55RP20_PIN_CS, 1);

#if W55RP20_PIN_INT >= 0
    gpio_init(W55RP20_PIN_INT);
    gpio_set_dir(W55RP20_PIN_INT, GPIO_IN);
#endif

    /* hardware reset W5500 (low for at least 500 µs, then wait for PLL lock) */
    gpio_init(W55RP20_PIN_RST);
    gpio_set_dir(W55RP20_PIN_RST, GPIO_OUT);
    gpio_put(W55RP20_PIN_RST, 0);
    sleep_ms(10);
    gpio_put(W55RP20_PIN_RST, 1);
    sleep_ms(50);

    spi_pio_init(spi_hz ? spi_hz : 15625000u);

    /* locally administered, unicast MAC from the unique flash ID */
    pico_get_unique_board_id(&id);
    mac[0] = 0x02;
    memcpy(mac + 1, id.id + PICO_UNIQUE_BOARD_ID_SIZE_BYTES - 5, 5);

    io.user      = NULL;
    io.cs        = io_cs;
    io.spi_write = io_write;
    io.spi_read  = io_read;
    io.time_us   = io_time_us;
    io.delay_us  = io_delay_us;
    return ecat_hal_w5500_open(hal, &g_w5500, &io, mac);
}

uint32_t ecat_hal_w55rp20_probe(uint32_t spi_hz, uint8_t rx[4])
{
    static const uint8_t tx[4] = { 0x00, 0x39, 0x00, 0x00 };    /* read VERSIONR  */
    uint32_t sys = clock_get_hz(clk_sys);
    uint32_t div = (sys + 4u * spi_hz - 1u) / (4u * spi_hz);

    if (div < 1) div = 1;
    pio_sm_set_clkdiv_int_frac(g_pio, g_sm, (uint16_t)div, 0);
    busy_wait_us_32(10);
    io_cs(NULL, 1);
    busy_wait_us_32(1);
    spi_xfer(tx, rx, 4);
    busy_wait_us_32(1);
    io_cs(NULL, 0);
    return sys / (4u * div);
}

int ecat_hal_w55rp20_miso_floating(void)
{
    int up, down;

    io_cs(NULL, 1);
    gpio_pull_up(W55RP20_PIN_MISO);
    busy_wait_us_32(100);
    up = gpio_get(W55RP20_PIN_MISO);
    gpio_pull_down(W55RP20_PIN_MISO);
    busy_wait_us_32(100);
    down = gpio_get(W55RP20_PIN_MISO);
    io_cs(NULL, 0);
    return up && !down;
}

uint32_t ecat_hal_w55rp20_spi_hz(void) { return g_spi_hz; }

ecat_w5500_ctx_t *ecat_hal_w55rp20_ctx(void) { return &g_w5500; }

int ecat_hal_w55rp20_link(void) { return ecat_hal_w5500_link(&g_w5500); }
