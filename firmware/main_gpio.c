/*
 * main_gpio.c - boards without EtherCAT (Raspberry Pi Pico, Pico 2 W): PLC
 *               program with local GPIO only. Replaces main.c, see PLC_BOARD in
 *               CMakeLists.txt.
 *
 * Core 1: only the guard on the outputs (local_io.c): sets them to 0 when
 *         core 0 hangs. Pico 2 W: also the LED, which is on the Wi-Fi chip;
 *         a change takes too long there for the PLC scan.
 * Core 0: PLC runtime (plc_runtime.cpp) and the USB output.
 */
#include "pico/stdlib.h"
#include "pico/multicore.h"

#if PLC_PICO2W
#include "pico/cyw43_arch.h"
#endif

#include "io_image.h"
#include "local_io.h"
#include "plc_config.h"

void plc_main(void);                 /* plc_runtime.cpp, does not return */

#if PLC_PICO2W
static void led_loop(void)
{
    int on = -1, want, r;

    while (!local_io_wifi_led_used())      /* leave the chip off if not needed */
        sleep_ms(10);
    r = cyw43_arch_init();
    if (r) {
        log_msg("LED: Wi-Fi chip does not start (error %d)", r);
        return;
    }
    for (;;) {
        want = local_io_wifi_led();
        if (want != on) {
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, want);
            on = want;
        }
        sleep_ms(1);
    }
}
#endif

static void core1_main(void)
{
    local_io_guard_start();          /* its timer interrupt runs on this core */
#if PLC_PICO2W
    led_loop();
#endif
    for (;;)
        __wfi();
}

/* The Wi-Fi driver needs more than the default core 1 stack. */
static uint32_t core1_stack[0x2000 / sizeof(uint32_t)];

int main(void)
{
    stdio_init_all();
    io_image_init();
    log_msg("PLC with local GPIO on " PLC_BOARD_NAME " (no EtherCAT)");
    multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof core1_stack);
    plc_main();
}
