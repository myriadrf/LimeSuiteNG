/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LIMEPCIE_HEAP_H
#define LIMEPCIE_HEAP_H

#include <linux/types.h>

struct device;
struct dma_buf;

/*
 * dma-buf heaps that the module can remove: the same interface as the kernel's dma-buf heaps (<linux/dma-heap.h>), but
 * a heap goes away with the module that added it, which the kernel's heaps can't do (dma_heap_add() has no counterpart
 * that removes a heap, so the module could never be unloaded).
 *
 * User space sees the same ABI as /dev/dma_heap/<name>: a heap is a character device, /dev/limepcie_dma_heap/<name>
 * (class limepcie_dma_heap), and DMA_HEAP_IOCTL_ALLOC on it returns a dma-buf file descriptor. The kernel side mirrors
 * dma_heap_add(): struct limepcie_heap_ops.allocate has the signature of struct dma_heap_ops.allocate, so an exporter
 * can be moved to a dma_heap without changes.
 *
 * Lifetime: limepcie_heap_remove() removes the device node, open files of it fail their allocations with ENODEV
 * afterwards. Once it returns no allocate() runs or will run. The open files and the exported dma-bufs hold the module,
 * so at module exit there are none of either.
 */
struct limepcie_heap;

struct limepcie_heap_ops {
    /* As struct dma_heap_ops.allocate: len is page aligned and not 0, fd_flags and heap_flags are validated already */
    struct dma_buf *(*allocate)(struct limepcie_heap *heap, unsigned long len, u32 fd_flags, u64 heap_flags);
};

struct limepcie_heap_export_info {
    const char *name; /* name of the device node, /dev/limepcie_dma_heap/<name> */
    const struct limepcie_heap_ops *ops;
    void *priv; /* limepcie_heap_get_drvdata() */
    struct device *parent; /* the sysfs parent of the node, NULL for a virtual device */
};

/* As dma_heap_add() */
struct limepcie_heap *limepcie_heap_add(const struct limepcie_heap_export_info *exp_info);
/* Removes the heap, see the lifetime notes above */
void limepcie_heap_remove(struct limepcie_heap *heap);

void *limepcie_heap_get_drvdata(struct limepcie_heap *heap);
const char *limepcie_heap_get_name(struct limepcie_heap *heap);
/* The heap's device node: a device without DMA translation (DMA mask 64 bit), it exists while allocate() runs */
struct device *limepcie_heap_get_dev(struct limepcie_heap *heap);

/* Module init/exit: the device class and the character device numbers */
int limepcie_heap_class_init(void);
void limepcie_heap_class_exit(void);

#endif /* LIMEPCIE_HEAP_H */
