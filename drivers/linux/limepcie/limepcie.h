/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * The user space interface that is common to every limepcie device, whichever backend serves it.
 *
 * Memory resources:
 * A device has up to LIMEPCIE_RESOURCE_MAX_COUNT memory resources that user space can map, such as its BARs.
 * limepcie_device_info.resource_count tells how many, LIMEPCIE_IOCTL_RESOURCE_INFO describes the resource of the given index:
 * its short name ("bar0", "bar1", ...), size, access flags and the offset it's mapped at with mmap() (MAP_SHARED only).
 * A mapping can cover any whole pages of a resource: offset mmap_offset + n * page size, up to the end of the resource.
 * The resource indexes and the mmap offsets are assigned when the device is probed and don't change while it's present,
 * but they aren't fixed: look the resources up by name. LIMEPCIE_IOCTL_RESOURCE_RW makes the driver do a single register
 * access in a resource instead, for resources that it can access itself (LIMEPCIE_RESOURCE_FLAG_RW).
 *
 * Events:
 * Devices that can signal events (limepcie_device_info.event_count > 0) number them 0..event_count-1. What an event
 * means is agreed between the device (its firmware) and user space, or defined by the backend (the LitePCIe DMA
 * engines' interrupts), the driver only counts them. A file enables the events it wants with LIMEPCIE_IOCTL_EVENT_ENABLE
 * and waits for them with LIMEPCIE_IOCTL_EVENT_WAIT. The device signals an event only while some file has it enabled.
 * Closing the file disables its events. Every file keeps its own record of the events it has seen: one file's waits
 * and clears don't affect the others.
 *
 * Claims:
 * LIMEPCIE_IOCTL_CLAIM is an advisory lock on one of the device's interfaces, that serializes their use between all the
 * files that have the device open, in any process. An interface is just a number, 0..LIMEPCIE_CLAIM_MAX_INTERFACES-1:
 * which part of the device it stands for (such as the control packets of LitePCIe devices, or the M4 host commands of
 * LA9310 devices) is agreed between the programs that use the device, the driver doesn't know or enforce it. Each
 * interface is claimed separately, by at most one file at a time, a file can hold several. A claim belongs to the
 * file that took it until that file releases it or is closed.
 *
 * Host DMA memory:
 * The host memory that devices reach comes from the module's dma-buf heaps, which have the user space interface of the
 * kernel's heaps (<linux/dma-heap.h>): /dev/limepcie_dma_heap/contiguous-cached and contiguous-uncached
 * (LIMEPCIE_DMA_HEAP_*), common to all devices. User space allocates a buffer with DMA_HEAP_IOCTL_ALLOC on the heap's
 * node, which returns a dma-buf file descriptor, maps it with mmap() on that descriptor (MAP_SHARED) and then attaches
 * it to the device: LIMEPCIE_IOCTL_DMABUF_ATTACH for devices that address host memory
 * by its bus address (LitePCIe), or a backend's own ioctl (LA9310: an outbound window, la9310/la9310_ioctl.h). Any
 * dma-buf that the device sees as one contiguous range can be attached, whichever heap or exporter it comes from. An
 * attachment belongs to the file that made it and keeps the dma-buf alive, it's detached with
 * LIMEPCIE_IOCTL_DMABUF_DETACH or when the file is closed.
 * Cached buffers have to be synced around CPU accesses: all of it with the dma-buf's DMA_BUF_IOCTL_SYNC, or a part of
 * an attached one with LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU/DEVICE. Uncached buffers need no syncing.
 *
 * Reserved fields:
 * Fields named reserved are there for later extensions. In a structure that user space passes in they must be 0, the
 * ioctl fails with EINVAL otherwise; in one that the driver fills they are returned as 0. Clear the whole structure
 * before filling it in.
 */
#ifndef LIMEPCIE_UAPI_H
#define LIMEPCIE_UAPI_H

#ifdef __KERNEL__
    #include <linux/ioctl.h>
    #include <linux/types.h>
#else
    #include <stdint.h>
    #include <sys/ioctl.h>
#endif

/* Changes whenever the interface changes incompatibly, user space checks it with LIMEPCIE_IOCTL_GET_INFO */
#define LIMEPCIE_API_VERSION 1

enum limepcie_backend_type {
    LIMEPCIE_BACKEND_UNKNOWN = 0,
    LIMEPCIE_BACKEND_LITEPCIE = 1,
    LIMEPCIE_BACKEND_LA9310 = 2,
};

struct limepcie_device_info {
    uint32_t api_version; /* LIMEPCIE_API_VERSION */
    uint32_t backend; /* enum limepcie_backend_type */
    uint16_t vendor; /* PCI IDs */
    uint16_t device;
    uint16_t subsystem_vendor;
    uint16_t subsystem_device;
    char name[32]; /* name of the device node, e.g. "limepcie0" */
    uint32_t resource_count; /* memory resources, LIMEPCIE_IOCTL_RESOURCE_INFO */
    uint32_t event_count; /* events, 0 if the device doesn't signal any */
    uint32_t reserved[8];
};

#define LIMEPCIE_RESOURCE_MAX_COUNT 16
#define LIMEPCIE_RESOURCE_NAME_SIZE 16

/* limepcie_resource_info.flags */
#define LIMEPCIE_RESOURCE_FLAG_READ (1 << 0) /* can be mapped with PROT_READ */
#define LIMEPCIE_RESOURCE_FLAG_WRITE (1 << 1) /* can be mapped with PROT_WRITE */
/* Device memory, mapped uncached: every access reaches the device, in program order, as wide as the CPU made it.
 * Access it with aligned loads and stores of the width that the device expects (usually 32 bit), not memcpy(). */
#define LIMEPCIE_RESOURCE_FLAG_IO (1 << 2)
/* Some parts of the resource can't be accessed in some device states; accessing them then raises SIGBUS instead of
 * reaching the device. See the backend's documentation. */
#define LIMEPCIE_RESOURCE_FLAG_MAY_FAULT (1 << 3)
/* LIMEPCIE_IOCTL_RESOURCE_RW works on the resource */
#define LIMEPCIE_RESOURCE_FLAG_RW (1 << 4)

struct limepcie_resource_info {
    uint32_t index; /* input: 0 .. limepcie_device_info.resource_count - 1 */
    uint32_t flags; /* LIMEPCIE_RESOURCE_FLAG_* */
    uint64_t size; /* bytes, a mapping can't go past it (it's rounded up to whole pages) */
    uint64_t mmap_offset; /* mmap() offset of the start of the resource, a multiple of the page size */
    char name[LIMEPCIE_RESOURCE_NAME_SIZE]; /* short name, e.g. "bar0", null terminated */
    uint32_t reserved[4]; /* input: must be 0 */
};

/* limepcie_resource_rw.flags */
#define LIMEPCIE_RESOURCE_RW_WRITE (1 << 0) /* write value, otherwise read into value */

/* LIMEPCIE_IOCTL_RESOURCE_RW: a single 32 bit access to a resource, done by the driver. Fails with EINVAL if the resource
 * doesn't exist, the offset isn't inside it or a multiple of 4, flags or reserved have unknown bits set; EOPNOTSUPP if
 * the resource doesn't have LIMEPCIE_RESOURCE_FLAG_RW, EPERM if it isn't readable or writable as asked; EAGAIN if that part
 * of the resource can't be accessed in the device's current state (LIMEPCIE_RESOURCE_FLAG_MAY_FAULT). */
struct limepcie_resource_rw {
    uint32_t resource; /* limepcie_resource_info.index */
    uint32_t flags; /* LIMEPCIE_RESOURCE_RW_* */
    uint64_t offset; /* byte offset in the resource, a multiple of 4 */
    uint32_t value; /* written, or the value read */
    uint32_t reserved; /* must be 0 */
};

#define LIMEPCIE_CLAIM_MAX_INTERFACES 16

/* LIMEPCIE_IOCTL_CLAIM
 * claim = 1: claims the interface, waiting up to timeout_ms (0: not at all) while another file holds it. Claiming it
 * again while the file holds it does nothing. Fails with EBUSY (timeout_ms = 0) or ETIMEDOUT if another file holds it,
 * owner_pid then tells which process claimed it; EINTR on a signal, ENODEV if the device is removed.
 * claim = 0: releases the interface, fails with EPERM if the file doesn't hold it.
 * Both fail with EINVAL if interface isn't below LIMEPCIE_CLAIM_MAX_INTERFACES, claim isn't 0 or 1, or reserved isn't 0. */
struct limepcie_claim {
    uint32_t interface; /* 0 .. LIMEPCIE_CLAIM_MAX_INTERFACES - 1, its meaning is up to user space */
    uint32_t claim; /* 1: claim, 0: release */
    uint32_t timeout_ms;
    uint32_t owner_pid; /* output: the process that holds the claim (in the caller's PID namespace), 0 if nobody does */
    uint32_t reserved; /* must be 0 */
};

/* Events, bit i of a mask is event i */
#define LIMEPCIE_EVENT_MAX_COUNT 32

/* LIMEPCIE_IOCTL_EVENT_ENABLE: enables (bit set in bits) or disables (bit clear) the events selected by mask for this
 * file, returns the events that the file has enabled in enabled. On failure the events that the call would have
 * enabled stay disabled. Fails with EINVAL if mask selects events that the device doesn't have.
 * LIMEPCIE_IOCTL_EVENT_CLEAR: discards this file's pending events (bits & mask), so its next wait for them blocks until
 * they happen again. enabled is ignored.
 * Both fail with EINVAL if reserved isn't 0. */
struct limepcie_event_mask {
    uint32_t bits;
    uint32_t mask;
    uint32_t enabled; /* output */
    uint32_t reserved; /* must be 0 */
};

/* LIMEPCIE_IOCTL_EVENT_WAIT: waits until the event happens, the file must have enabled it. An event that happened since
 * this file's previous wait for it returned (or since the file enabled or cleared it) makes it return at once.
 * count tells how many times the event has happened: it counts while some file has the event enabled (it's the same
 * for every file), from the probe of the device, and wraps around. The difference between the counts of two waits is
 * the number of events in between, more than 1 if the waiter missed some. It's returned on success and on ETIMEDOUT.
 * Fails with EINVAL if the file hasn't enabled the event or reserved isn't 0, ETIMEDOUT if it didn't happen in time,
 * ECANCELED if the file disables it during the wait, EINTR on a signal, ENODEV if the device is removed. */
struct limepcie_event_wait {
    uint32_t event;
    uint32_t timeout_ms;
    uint32_t count; /* output */
    uint32_t reserved; /* must be 0 */
};

/* The dma-buf heaps that the host DMA memory comes from, LIMEPCIE_DMA_HEAP_DIR + the heap's name (class
 * limepcie_dma_heap). They exist while the module is loaded and are common to all devices. Every buffer is physically
 * contiguous, allocated when user space asks for it and freed when its dma-buf is released.
 * Cached: bulk data that the CPU processes, such as samples, synced by user space. Uncached: data that the device posts
 * and the CPU polls. DMA_HEAP_IOCTL_ALLOC fails with EINVAL if the size is 0 or larger than the page allocator's
 * largest allocation (4 MiB with 4 KiB pages), ENOMEM if there's no contiguous memory of that size. */
#define LIMEPCIE_DMA_HEAP_DIR "/dev/limepcie_dma_heap/"
#define LIMEPCIE_DMA_HEAP_CACHED "contiguous-cached"
#define LIMEPCIE_DMA_HEAP_UNCACHED "contiguous-uncached"

/* The direction that the data of a DMA buffer moves in, a hint for the cache maintenance: buffers that only one side
 * writes are synced cheaper (e.g. a buffer that the device only reads needs no work in LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU,
 * one that it only writes needs no write back of the CPU caches). It doesn't restrict the accesses of either side, but
 * the CPU's writes to a LIMEPCIE_DMA_FROM_DEVICE buffer may be lost, and so may the device's writes to a
 * LIMEPCIE_DMA_TO_DEVICE buffer. */
enum limepcie_dma_direction {
    LIMEPCIE_DMA_BIDIRECTIONAL = 0, /* both sides write the buffer */
    LIMEPCIE_DMA_TO_DEVICE = 1, /* the CPU writes, the device reads, e.g. TX samples */
    LIMEPCIE_DMA_FROM_DEVICE = 2, /* the device writes, the CPU reads, e.g. RX samples */
};

/* LIMEPCIE_IOCTL_DMABUF_ATTACH: attaches the dma-buf to the device for this file, the device reaches it at host_bus.
 * Fails with EBADF or EINVAL if fd isn't a dma-buf, EINVAL if direction or reserved are invalid or the device doesn't
 * see the buffer as one contiguous range, EEXIST if this file has attached it already, or has attached it through a
 * backend ioctl with another direction.
 * LIMEPCIE_IOCTL_DMABUF_DETACH: detaches a dma-buf that this file has attached with LIMEPCIE_IOCTL_DMABUF_ATTACH, only
 * fd and reserved are used. Fails with ENOENT if it isn't attached. The device must not use the buffer any more. */
struct limepcie_dmabuf_attach {
    int32_t fd; /* the dma-buf file descriptor */
    uint32_t direction; /* enum limepcie_dma_direction */
    uint64_t host_bus; /* output: the bus address of the buffer's first byte */
    uint64_t size; /* output: the size of the buffer */
    uint32_t reserved[4]; /* must be 0 */
};

/* LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU/DEVICE: a range (host_bus, size) within one dma-buf that this file has attached
 * (directly or through a backend ioctl). direction is the range's data flow, it can be narrower than the attachment's:
 * e.g. the parts of a bidirectional buffer that only the device writes are synced LIMEPCIE_DMA_FROM_DEVICE. Fails with
 * EINVAL if the range isn't within one such buffer, direction or reserved are invalid. */
struct limepcie_dma_range {
    uint64_t host_bus;
    uint64_t size;
    uint32_t direction; /* enum limepcie_dma_direction */
    uint32_t reserved; /* must be 0 */
};

#define LIMEPCIE_IOCTL_MAGIC 'L'

/* Every ioctl structure, the backends' too, is built from fixed width fields that are aligned to their size, with no
 * implicit padding: its layout is the same for 32 and 64 bit user space, which the driver serves with the same code. */

/* ioctl numbers 0x00-0x3F are common, the backends use 0x40-0x7F (litepcie) and 0x80-0xBF (la9310) */
#define LIMEPCIE_IOCTL_GET_INFO _IOR(LIMEPCIE_IOCTL_MAGIC, 0x00, struct limepcie_device_info)
#define LIMEPCIE_IOCTL_DMABUF_ATTACH _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x01, struct limepcie_dmabuf_attach)
#define LIMEPCIE_IOCTL_DMABUF_DETACH _IOW(LIMEPCIE_IOCTL_MAGIC, 0x02, struct limepcie_dmabuf_attach)
/* Cache maintenance of a range inside a dma-buf that this file has attached */
#define LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU _IOW(LIMEPCIE_IOCTL_MAGIC, 0x04, struct limepcie_dma_range)
#define LIMEPCIE_IOCTL_DMA_SYNC_FOR_DEVICE _IOW(LIMEPCIE_IOCTL_MAGIC, 0x05, struct limepcie_dma_range)
/* Fails with EINVAL if the index is not below limepcie_device_info.resource_count */
#define LIMEPCIE_IOCTL_RESOURCE_INFO _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x06, struct limepcie_resource_info)
#define LIMEPCIE_IOCTL_RESOURCE_RW _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x07, struct limepcie_resource_rw)
#define LIMEPCIE_IOCTL_CLAIM _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x08, struct limepcie_claim)
#define LIMEPCIE_IOCTL_EVENT_ENABLE _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x10, struct limepcie_event_mask)
#define LIMEPCIE_IOCTL_EVENT_CLEAR _IOW(LIMEPCIE_IOCTL_MAGIC, 0x11, struct limepcie_event_mask)
#define LIMEPCIE_IOCTL_EVENT_WAIT _IOWR(LIMEPCIE_IOCTL_MAGIC, 0x12, struct limepcie_event_wait)
/* Makes the backend look up the device's event source again, e.g. after its firmware has been (re)loaded. The events
 * that files have enabled stay enabled, pending events stay pending. Fails with ENODEV if the device can't signal
 * events now (e.g. its firmware isn't running), the events don't arrive until a later call succeeds. Does nothing on
 * devices whose events don't depend on firmware. */
#define LIMEPCIE_IOCTL_EVENT_REINIT _IO(LIMEPCIE_IOCTL_MAGIC, 0x13)

#endif /* LIMEPCIE_UAPI_H */
