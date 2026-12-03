#ifndef _LINUX_LA9310_IOCTL_H
#define _LINUX_LA9310_IOCTL_H

#if defined(__KERNEL__) || defined(__linux__)
    #include <linux/types.h>
#else
    // user space is also compiled on other systems (macOS), where the device isn't available
    #include <stdint.h>
typedef uint8_t __u8;
typedef uint32_t __u32;
typedef uint64_t __u64;
#endif

/*
 * The ioctl structures use only fixed-width types with explicit padding, so they have the same layout for 32-bit and
 * 64-bit user space (i386 aligns __u64 to 4 bytes, hence the padding), and 32-bit user space can use the driver of a
 * 64-bit kernel without translation (compat_ptr_ioctl). The layout is the same as that of the original size_t/enum/bool
 * structures on 64-bit architectures, so 64-bit binaries built against them still work.
 * Window ids are la9310_window_t values.
 */

typedef enum {
    LA9310_WINDOW_BAR0,
    LA9310_WINDOW_BAR1,
    LA9310_WINDOW_BAR2,
    LA9310_WINDOW_PERSISTENT, // uncached DMA memory that lives as long as the device
    LA9310_WINDOW_MSI,
    // DMA memory pools, their window_size is the pool size. They can't be mapped as a whole, map the buffers that
    // LA9310_IOCTL_DMA_ALLOC returns instead.
    LA9310_WINDOW_UNCACHED_POOL,
    LA9310_WINDOW_CACHED_POOL,
    LA9310_WINDOW_COUNT
} la9310_window_t;

// Size of LA9310_WINDOW_PERSISTENT. The device reaches it at LA9310_EP_DMA_BUF_PHYS_ADDR (la9310_host_if.h).
// It's coherent and shared by every user of the device, for data that has to outlive the applications, such as logs
// or firmware overlays. Nothing uses it yet.
#define LA9310_PERSISTENT_SIZE 0x20000

// offsets within mmap'ed regions
struct la9310_vm_layout {
    __u32 window_id; // which memory window, la9310_window_t
    __u32 reserved; // padding, 0
    __u64 start_offset;
    __u64 size;
};

struct LA9310_IOCTL_memory_layout {
    __u64 window_size[LA9310_WINDOW_COUNT];
    struct la9310_vm_layout host_interface; // struct la9310_legacy_hif, for older user space
};

struct LA9310_IOCTL_CSR_op {
    __u32 window_id; // which memory window, la9310_window_t
    __u32 reserved; // padding, 0
    __u64 offset;
    __u32 value;
    __u8 write; // 1: write value, 0: read into value
    __u8 reserved2[3]; // padding, 0
};

// LA9310_IOCTL_EVENT_WAIT: waits for an event that the M4 firmware signals, the file must have enabled it with
// LA9310_IOCTL_EVENT_ENABLE. The meaning of the event index is agreed between the M4 firmware and user space.
// Fails with EINVAL if the event isn't enabled, ECANCELED if the file disables it during the wait.
struct LA9310_IOCTL_EVENT {
    __u32 event;
    __u32 timeout_ms;
};

// LA9310_IOCTL_EVENT_CLEAR: discards pending events (clear_bits & clear_mask), enable_bits/enable_mask are ignored, use
// LA9310_IOCTL_EVENT_ENABLE
struct LA9310_IOCTL_EVENT_CTRL {
    __u32 enable_bits;
    __u32 enable_mask;
    __u32 clear_bits;
    __u32 clear_mask;
};

// LA9310_IOCTL_EVENT_ENABLE: enables (bit set in enable_bits) or disables (bit clear) the events selected by enable_mask
// for this file, bit i is event i (< the driver's max_events). The M4 signals an event only while some file (or kernel user)
// has it enabled. Closing the file disables its events. Returns the events that the file has enabled in enabled.
struct LA9310_IOCTL_EVENT_MASK {
    __u32 enable_bits;
    __u32 enable_mask;
    __u32 enabled; // output
};

// LA9310_IOCTL_EVENT_REINIT: looks up the events interface of the running M4 firmware, call it after the firmware has been
// (re)loaded. The events that files have enabled stay enabled, pending events stay pending. Fails with ENODEV if the
// firmware isn't running, the device doesn't signal events until a later call succeeds.

// A DMA buffer, as seen by the host (host_bus) and by the LA9310 (ep_pa)
struct la9310_atu {
    __u64 host_bus;
    __u64 ep_pa;
    __u64 size;
    __u64 flags; // LA9310_DMA_FLAG_*
    __u64 mmap_offset;
};

// LA9310_IOCTL_DMA_ALLOC input: allocate from the uncached pool instead of the cached one
#define LA9310_DMA_FLAG_UNCACHED (1 << 0)
// LA9310_IOCTL_DMA_ALLOC output: the buffer is coherent, it needs no LA9310_IOCTL_CACHE_SYNC_* calls
#define LA9310_DMA_FLAG_COHERENT (1 << 1)

// The sizes are part of the ioctl numbers, they must not change
#ifdef __cplusplus
    #define LA9310_IOCTL_STATIC_ASSERT static_assert
#else
    #define LA9310_IOCTL_STATIC_ASSERT _Static_assert
#endif
LA9310_IOCTL_STATIC_ASSERT(sizeof(struct la9310_vm_layout) == 24, "ioctl ABI");
LA9310_IOCTL_STATIC_ASSERT(sizeof(struct LA9310_IOCTL_memory_layout) == 80, "ioctl ABI");
LA9310_IOCTL_STATIC_ASSERT(sizeof(struct LA9310_IOCTL_CSR_op) == 24, "ioctl ABI");
LA9310_IOCTL_STATIC_ASSERT(sizeof(struct la9310_atu) == 40, "ioctl ABI");
#undef LA9310_IOCTL_STATIC_ASSERT

#define LA9310_IOCTL 'S'

#define LA9310_IOCTL_GET_MEMORY_LAYOUT _IOR(LA9310_IOCTL, 25, struct LA9310_IOCTL_memory_layout)
#define LA9310_IOCTL_CSR_OP _IOR(LA9310_IOCTL, 28, struct LA9310_IOCTL_CSR_op)
// 29 was LA9310_IOCTL_LOAD_M4_FW, the Arm M4 firmware is loaded from user space
// 30 was LA9310_IOCTL_LOAD_VSPA_FW, the VSPA firmware is loaded from user space
// #define LA9310_IOCTL_WAIT_FOR_DATA _IOW(LA9310_IOCTL, 31, unsigned int)
#define LA9310_IOCTL_EVENT_WAIT _IOW(LA9310_IOCTL, 32, struct LA9310_IOCTL_EVENT)
#define LA9310_IOCTL_EVENT_CLEAR _IOW(LA9310_IOCTL, 33, struct LA9310_IOCTL_EVENT_CTRL)
#define LA9310_IOCTL_EVENT_ENABLE _IOWR(LA9310_IOCTL, 34, struct LA9310_IOCTL_EVENT_MASK)
// Cache maintenance of a range (host_bus, size) inside a buffer that this file has allocated
#define LA9310_IOCTL_CACHE_SYNC_FOR_CPU _IOW(LA9310_IOCTL, 35, struct la9310_atu)
#define LA9310_IOCTL_CACHE_SYNC_FOR_DEVICE _IOW(LA9310_IOCTL, 36, struct la9310_atu)
// Allocates a buffer from a DMA pool. Set size and flags, the size is rounded up to whole pages, all of the fields are
// filled on return. Map the buffer with mmap_offset, on the same file descriptor. The buffer belongs to the file and is
// valid only for its lifetime, it's freed when the file is closed.
#define LA9310_IOCTL_DMA_ALLOC _IOWR(LA9310_IOCTL, 37, struct la9310_atu)
// Frees the buffer identified by host_bus. Its memory is reused only after all of its mappings are gone.
#define LA9310_IOCTL_DMA_FREE _IOW(LA9310_IOCTL, 38, struct la9310_atu)
#define LA9310_IOCTL_EVENT_REINIT _IO(LA9310_IOCTL, 39)

long la9310_ioctl(struct file* file, unsigned int cmd, unsigned long arg);

#endif /* _LINUX_LIMEPCIE_H */
