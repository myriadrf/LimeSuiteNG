/* SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0) */
/*
 * User space interface of the limepcie driver's LA9310 backend (LimeSDR-Micro), the common interface is ../limepcie.h.
 *
 * Memory resources (LIMEPCIE_IOCTL_RESOURCE_INFO), all of them device memory (LIMEPCIE_RESOURCE_FLAG_IO), readable,
 * writable and accessible with LIMEPCIE_IOCTL_RESOURCE_RW (LIMEPCIE_RESOURCE_FLAG_RW):
 *  - "bar0": CCSR, the SoC's registers,
 *  - "bar1": the M4's TCML,
 *  - "bar2": the M4's TCMU, followed by the VSPA DMEM at LA9310_BAR2_VSPA_OFFSET. The VSPA DMEM must not be accessed
 *    before the RCW has completed (RCW_COMPLETION_DONE, the M4 firmware completes it): its clock is gated and the access
 *    can reboot the host. Until then a mapping of it raises SIGBUS on access instead of reaching the device
 *    (LIMEPCIE_RESOURCE_FLAG_MAY_FAULT), and LIMEPCIE_IOCTL_RESOURCE_RW fails with EAGAIN.
 *
 * Host DMA memory (limepcie.h): the LA9310 reaches host memory through the outbound regions of its PCIe controller's
 * iATU, each one maps a range of the LA9310's address space to one contiguous range of host memory. The driver keeps
 * region 0 for itself, it maps only the host's MSI page for the M4 (at 0x5FFF_0000). Every other region gets a fixed
 * 256 MiB slot of 0xA000_0000 - 0xDFFF_FFFF, LA9310_IOCTL_OUTBOUND_INFO describes them. User space maps a dma-buf into a free region with
 * LA9310_IOCTL_OUTBOUND_MAP, which attaches it to the device like LIMEPCIE_IOCTL_DMABUF_ATTACH (so a part of it can be
 * synced with LIMEPCIE_IOCTL_DMA_SYNC_*), and gives its address to the LA9310 (VSPA DMA, M4). A region belongs to the
 * file that mapped it until LA9310_IOCTL_OUTBOUND_UNMAP or until the file is closed. The regions are few, so a program
 * typically maps one larger buffer per heap and divides it itself.
 *
 * Events (limepcie.h): the M4 firmware signals them, their indexes are agreed between the firmware and user space. Call
 * LIMEPCIE_IOCTL_EVENT_REINIT after the M4 firmware has been (re)loaded, no events arrive until then.
 */
#ifndef LA9310_UAPI_H
#define LA9310_UAPI_H

#include "../limepcie.h"

#define LA9310_RESOURCE_BAR0 "bar0"
#define LA9310_RESOURCE_BAR1 "bar1"
#define LA9310_RESOURCE_BAR2 "bar2"

/* The VSPA DMEM window inside "bar2" */
#define LA9310_BAR2_VSPA_OFFSET 0x400000UL
#define LA9310_BAR2_VSPA_SIZE 0x400000UL

/* The most iATU outbound regions that the interface describes */
#define LA9310_OUTBOUND_REGION_MAX 16

/* la9310_outbound_info.flags */
#define LA9310_OUTBOUND_FLAG_AVAILABLE (1 << 0) /* user space can map a dma-buf into the region */
#define LA9310_OUTBOUND_FLAG_MAPPED (1 << 1) /* a file has mapped a dma-buf into the region */
#define LA9310_OUTBOUND_FLAG_DRIVER (1 << 2) /* the driver uses the region itself (MSI) */

/* LA9310_IOCTL_OUTBOUND_INFO: describes an outbound region. Fails with EINVAL if region isn't below region_count (which
 * is filled in anyway) or reserved isn't 0. */
struct la9310_outbound_info {
    uint32_t region; /* input: the iATU outbound region index */
    uint32_t region_count; /* output: the number of the iATU's outbound regions */
    uint32_t flags; /* output: LA9310_OUTBOUND_FLAG_* */
    uint32_t owner_pid; /* output: the process that mapped the dma-buf (in the caller's PID namespace), 0 if none */
    uint64_t device_addr; /* output: the LA9310 address that the region starts at */
    uint64_t max_size; /* output: the largest buffer that the region can map, 0 if it isn't available */
    uint64_t size; /* output: the size of the mapped dma-buf, 0 if none */
    uint32_t reserved[4]; /* input: must be 0 */
};

/* LA9310_IOCTL_OUTBOUND_MAP: maps the whole dma-buf fd into the region, the LA9310 then reaches it from device_addr.
 * Fails with EINVAL if the region doesn't exist, flags, direction or reserved are invalid, or the device doesn't see
 * the buffer as one contiguous range; EPERM if the region isn't available to user space, EBUSY if a dma-buf is mapped
 * into it already, E2BIG if the buffer is larger than the region's max_size, EEXIST if this file has attached the
 * dma-buf with another direction (LIMEPCIE_IOCTL_DMABUF_ATTACH), EBADF if fd isn't open.
 * LA9310_IOCTL_OUTBOUND_UNMAP: unmaps the dma-buf that this file has mapped into the region, only region, flags and
 * reserved are used. Fails with EINVAL if the region doesn't exist, EPERM if this file hasn't mapped a dma-buf into it.
 * The LA9310 must not use the buffer any more. */
struct la9310_outbound_map {
    uint32_t region; /* the iATU outbound region index */
    int32_t fd; /* the dma-buf file descriptor */
    uint32_t direction; /* enum limepcie_dma_direction */
    uint32_t flags; /* none defined, must be 0 */
    uint64_t device_addr; /* output: the LA9310 address of the buffer's first byte */
    uint64_t host_bus; /* output: the host bus address of the buffer's first byte (LIMEPCIE_IOCTL_DMA_SYNC_*) */
    uint64_t size; /* output: the size of the buffer */
    uint32_t reserved[4]; /* must be 0 */
};

/* ioctl numbers 0x80-0xBF belong to this backend (limepcie.h) */
#define LA9310_IOCTL_OUTBOUND_INFO _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x80, struct la9310_outbound_info)
#define LA9310_IOCTL_OUTBOUND_MAP _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x81, struct la9310_outbound_map)
#define LA9310_IOCTL_OUTBOUND_UNMAP _IOW(LIMEPCIE_IOCTL_MAGIC, 0x82, struct la9310_outbound_map)

#endif /* LA9310_UAPI_H */
