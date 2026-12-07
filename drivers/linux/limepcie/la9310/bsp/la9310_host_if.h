/* SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
 * Copyright 2017-2024 NXP
 */

#ifndef __LA9310_HOST_IF_H__
#define __LA9310_HOST_IF_H__

/* The parts of the M4 firmware's host interface (FW/arm-m4/include/la9310_host_if.h) that the driver uses. The rest
 * (boot handshake, host commands, host interface table) is used only by liblimesuiteng, which has its own copy in
 * src/chips/LA9310/firmware/la9310_host_if.h. */

/* Events that the M4 signals to the host, identified only by their index. What an event means is agreed between the M4
 * firmware and the host application, the transport below doesn't depend on it.
 *
 * The interface is struct la9310_msi_events, in the M4's TCMU (host BAR2). On startup the M4 firmware initializes it,
 * with every event masked and the MSI configuration read from its PCIe controller, and then publishes its M4 address in
 * scratch register LA9310_SCRATCH_MSI_EVENTS_ADDR. The bootloader clears that register when the M4 firmware is
 * reloaded, so the host has to look the interface up again after a reload (the driver's LIMEPCIE_IOCTL_EVENT_REINIT).
 *
 * Every event has an 8-bit counter. Only the M4 writes them, it increments the counter and then sends an MSI:
 *  - if the host enabled N > 1 MSI vectors (MSI Multiple Message Enable), events 1..N-1 are sent on the vector of the
 *    same number,
 *  - event 0 and events >= N are sent on vector LA9310_EVENT_MUX_VECTOR. Its handler finds which of them happened by
 *    comparing the counters with the values it saw last time.
 * The M4 sends MSIs with the cached MSI configuration (msi_*), it doesn't read its PCIe controller again. A host that
 * changes the MSI configuration while the firmware is running (e.g. its driver is reloaded) updates the cache, with
 * every event masked meanwhile.
 * The host owns the mask: the M4 neither counts nor sends the events whose bit is set in it. */
#define LA9310_EVENT_COUNT 16 /* events that the M4 firmware signals */
#define LA9310_EVENT_MAX_COUNT 32 /* the width of the mask */
#define LA9310_EVENT_MUX_VECTOR 0
#define LA9310_SCRATCH_MSI_EVENTS_ADDR 2 /* M4 address of struct la9310_msi_events */

/* The counters are last, so they can grow with the event count */
struct la9310_msi_events {
    uint32_t mask; /* written by the host, events that the M4 doesn't signal */
    uint32_t event_count; /* LA9310_EVENT_COUNT of the firmware */
    uint32_t msi_count; /* total number of MSIs that the M4 sent, for debugging */
    /* MSI configuration cache */
    uint32_t msi_addr; /* M4 address that MSIs are written to: LA9310_EP_TOHOST_MSI_PHY_ADDR page + offset of the
                          host's MSI address in its 4K page, 0 if MSI is disabled */
    uint32_t msi_data; /* message data of vector 0, vector v is sent as msi_data | v */
    uint32_t msi_vector_count; /* vectors that the host enabled, a power of 2 */
    uint8_t counters[LA9310_EVENT_MAX_COUNT]; /* counters[i]: number of times event i happened, modulo 256 */
};

#endif
