/*
 * ecat_hal.h - Hardware Abstraction Layer.
 *
 * THIS is the only link between the EtherCAT stack and the hardware.
 * All network and time functions go through this struct; the rest of the
 * library never calls a socket, SPI or OS function directly.
 *
 * Implementations:
 *   port/linux/ecat_hal_linux.c   - raw socket (AF_PACKET), for testing
 *   port/w55rp20/ecat_hal_w55rp20.c - WIZnet W55RP20 (RP2040 + internal W5500,
 *                                   MACRAW via port/w55rp20/ecat_hal_w5500.c)
 *   port/w6300/ecat_hal_w6300_pico.c - WIZnet W6300 on an RP2350 (QSPI, MACRAW)
 */
#ifndef ECAT_HAL_H
#define ECAT_HAL_H

#include <stdint.h>

typedef struct ecat_hal {
    void *ctx;              /* private data of the port                 */
    uint8_t mac[6];         /* source MAC for outgoing frames           */

    /* Send a complete Ethernet frame (without FCS).
     * Return: 0 = ok, <0 = error. */
    int (*send)(void *ctx, const uint8_t *frame, uint16_t len);

    /* Receive one Ethernet frame with EtherType 0x88A4 (others are allowed,
     * the stack filters). Waits at most timeout_us.
     * Return: >0 = length, 0 = nothing received within the timeout, <0 = error.
     * Own transmitted frames must NOT be returned.           */
    int (*recv)(void *ctx, uint8_t *buf, uint16_t maxlen, uint32_t timeout_us);

    /* Free-running microsecond counter (wrap-around at 32 bits is ok). */
    uint32_t (*time_us)(void *ctx);

    /* Optional (may be NULL): short pause during polling loops. */
    void (*delay_us)(void *ctx, uint32_t us);
} ecat_hal_t;

#endif
