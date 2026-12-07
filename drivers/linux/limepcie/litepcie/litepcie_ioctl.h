/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * User space interface of the limepcie driver's LitePCIe backend (FPGA based boards), see also ../limepcie.h.
 *
 * The device node /dev/limepcie<N> carries:
 *  - the CSR window: BAR0 of the device, the memory resource "bar0" (LIMEPCIE_IOCTL_RESOURCE_INFO in ../limepcie.h), also
 *    accessible with LIMEPCIE_IOCTL_RESOURCE_RW,
 *  - the DMA channels, each one a pair of DMA engines, one for each direction. The number of channels is in
 *    LITEPCIE_IOCTL_DMA_INFO and in the node's sysfs attribute "dma_channels".
 *
 * Control packets (LMS64C) are run by user space, through the control registers in the CSR window: write the request,
 * 32 bit words from LITEPCIE_CONTROL_CSR_OFFSET in order, then read the first word until its status byte
 * (LITEPCIE_CONTROL_STATUS_MASK) isn't 0, and read the response from the same registers. Hold a claim of an interface
 * that stands for the control registers (LIMEPCIE_IOCTL_CLAIM in ../limepcie.h, liblimesuiteng uses interface 0) from
 * the request until the response has been read, so that programs
 * that share the device don't mix up their packets.
 *
 * The DMA engines are programmed by user space, through their registers in the CSR window. The driver only delivers
 * their interrupts as events and makes sure that they stop when their user is gone. Streaming:
 *  1. Claim the engine with LITEPCIE_IOCTL_DMA_CLAIM, it returns the offset of the engine's register block in the CSR
 *     window (LITEPCIE_DMA_REG_*) and the event of its interrupt. The engine belongs to the file until it's released,
 *     or the file is closed. The driver resets the engine when it's claimed, and stops it when it's released.
 *  2. Enable the engine's event with LIMEPCIE_IOCTL_EVENT_ENABLE (../limepcie.h), the engine raises its interrupt
 *     only while some file has the event enabled.
 *  3. Allocate buffers from the cached dma-buf heap (LIMEPCIE_DMA_HEAP_CACHED), mmap() them and attach them
 *     with LIMEPCIE_IOCTL_DMABUF_ATTACH (../limepcie.h). A buffer can be split into several descriptors,
 *     LITEPCIE_IOCTL_DMA_INFO tells the suggested descriptor size.
 *  4. Write the descriptors (length | LITEPCIE_DMA_DESC_* flags, the buffer's host_bus) into the engine's table,
 *     either all of them followed by LITEPCIE_DMA_REG_LOOP_PROG_N = 1 for the engine to loop over them, or one by one
 *     while it runs. Start it with LITEPCIE_DMA_REG_ENABLE = 1.
 *  5. LITEPCIE_DMA_REG_LOOP_STATUS has the engine's progress (loops << 16 | index), LIMEPCIE_IOCTL_EVENT_WAIT waits
 *     for the engine's interrupt, the descriptors without LITEPCIE_DMA_DESC_IRQ_DISABLE raise it. The wait's count
 *     tells how many interrupts there were.
 *  Sync the buffers with LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU/DEVICE around CPU accesses.
 *
 * Events: the device has 2 * channel_count events, one for each DMA engine, litepcie_dma_claim.event tells which.
 *
 * The device reaches any buffer whose address is written into a descriptor. Stop the engine (or release it) before
 * the buffers in its table are detached: the driver can't tell which buffers the engine uses. It stops the engines that
 * a file has claimed when the file is closed, before the file's dma-bufs are detached; and when a file that has mapped the
 * CSR window is closed, also every engine that no other file has claimed.
 */
#ifndef LITEPCIE_UAPI_H
#define LITEPCIE_UAPI_H

#include "../limepcie.h"

/* The control packet registers: the byte offset in the CSR window, and their size (the largest packet) */
#define LITEPCIE_CONTROL_CSR_OFFSET 0xd000
#define LITEPCIE_CONTROL_SIZE 64
/* In the first word of the response: bits that are 0 until the response is ready (the LMS64C status byte) */
#define LITEPCIE_CONTROL_STATUS_MASK 0xFF00

/* The gateware's number of DMA channels, a read only 32 bit register in the CSR window. The driver sets up at most
 * LITEPCIE_MAX_DMA_CHANNELS of them, it rejects larger values; LITEPCIE_IOCTL_DMA_INFO tells how many it has set up. */
#define LITEPCIE_CSR_DMA_CHANNELS_OFFSET 0xd048
#define LITEPCIE_MAX_DMA_CHANNELS 16

/* A DMA engine's registers, byte offsets from litepcie_dma_claim.csr_offset, 32 bit wide */
#define LITEPCIE_DMA_REG_ENABLE 0x00 /* 1: run, 0: stop */
#define LITEPCIE_DMA_REG_TABLE_VALUE 0x04 /* descriptor: length | LITEPCIE_DMA_DESC_* flags */
#define LITEPCIE_DMA_REG_TABLE_ADDR_LSB 0x08 /* descriptor: address bits 31:0 */
#define LITEPCIE_DMA_REG_TABLE_WE 0x0c /* descriptor: address bits 63:32, the write adds the descriptor to the table */
#define LITEPCIE_DMA_REG_LOOP_PROG_N 0x10 /* 1: loop over the table, 0: every descriptor is used once */
#define LITEPCIE_DMA_REG_LOOP_STATUS 0x14 /* loops << 16 | index, read only */
#define LITEPCIE_DMA_REG_TABLE_LEVEL 0x18 /* descriptors in the table, read only */
#define LITEPCIE_DMA_REG_TABLE_FLUSH 0x1c /* write 1: empty the table */

/* LITEPCIE_DMA_REG_TABLE_VALUE */
#define LITEPCIE_DMA_DESC_LENGTH_MASK 0x00FFFFFF
#define LITEPCIE_DMA_DESC_IRQ_DISABLE (1 << 24) /* no interrupt when the descriptor is done */
#define LITEPCIE_DMA_DESC_LAST_DISABLE (1 << 25) /* the transfer doesn't end the packet */

struct litepcie_dma_info {
    uint32_t channel_count; /* DMA channels, 0 if the device can't stream */
    uint32_t max_ring_entries; /* the DMA engines' descriptor table size */
    uint32_t max_transfer_size; /* the largest transfer of a single descriptor */
    uint32_t entry_size_hint; /* suggested size of a descriptor's buffer for this host */
    uint32_t reserved[4];
};

/* LITEPCIE_IOCTL_DMA_CLAIM, it works like LIMEPCIE_IOCTL_CLAIM (../limepcie.h) on a DMA engine:
 * claim = 1: claims the engine, waiting up to timeout_ms (0: not at all) while another file holds it. Claiming it again
 * while the file holds it does nothing. Fails with EBUSY (timeout_ms = 0) or ETIMEDOUT if another file holds it,
 * owner_pid then tells which process claimed it; EINTR on a signal, ENODEV if the device is removed.
 * claim = 0: releases the engine, fails with EPERM if the file doesn't hold it.
 * Both fail with EINVAL if the channel doesn't exist, direction isn't LIMEPCIE_DMA_TO_DEVICE or
 * LIMEPCIE_DMA_FROM_DEVICE, claim isn't 0 or 1, or reserved isn't 0. */
struct litepcie_dma_claim {
    uint32_t channel; /* below litepcie_dma_info.channel_count */
    /* enum limepcie_dma_direction: LIMEPCIE_DMA_TO_DEVICE (the engine reads host memory, LiteX "reader") or
     * LIMEPCIE_DMA_FROM_DEVICE (the engine writes host memory, LiteX "writer") */
    uint32_t direction;
    uint32_t claim; /* 1: claim, 0: release */
    uint32_t timeout_ms;
    uint32_t csr_offset; /* output: the engine's register block in the CSR window */
    uint32_t event; /* output: the event of the engine's interrupt (LIMEPCIE_IOCTL_EVENT_*) */
    uint32_t owner_pid; /* output: the process that holds the claim (in the caller's PID namespace), 0 if nobody does */
    uint32_t reserved; /* must be 0 */
};

#define LITEPCIE_IOCTL_DMA_INFO _IOR(LIMEPCIE_IOCTL_MAGIC, 0x40, struct litepcie_dma_info)
#define LITEPCIE_IOCTL_DMA_CLAIM _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x45, struct litepcie_dma_claim)

#endif /* LITEPCIE_UAPI_H */
