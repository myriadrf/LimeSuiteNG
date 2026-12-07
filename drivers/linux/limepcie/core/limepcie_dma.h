/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LIMEPCIE_DMA_H
#define LIMEPCIE_DMA_H

#include <linux/dma-mapping.h>
#include <linux/list.h>

#include "core/limepcie_device.h"

struct dma_buf;
struct dma_buf_attachment;
struct sg_table;

/*
 * Host DMA memory: dma-bufs that user space allocates (from the module's heaps, core/limepcie_contig_heap.h, or any heap whose buffers the
 * device sees as one contiguous range) and attaches to the device (limepcie.h).
 *
 * A file's attachment of a dma-buf is a struct limepcie_dma_buf on the file's list. It's used by the file's
 * LIMEPCIE_IOCTL_DMABUF_ATTACH and by the backends (e.g. an LA9310 outbound window), each of them holds a use, and it's
 * detached when the last use is dropped or the file is closed. While it exists it keeps the dma-buf referenced and
 * mapped for the device, so the memory can't go away while the device may still reach it.
 */
struct limepcie_dma_buf {
    struct list_head node; /* on limepcie_file.dma_bufs */
    struct limepcie_file *file;
    struct dma_buf *dmabuf;
    struct dma_buf_attachment *attach;
    struct sg_table *sgt;
    enum dma_data_direction dir;
    dma_addr_t bus; /* the device sees the buffer contiguous from here */
    size_t size;
    unsigned int users; /* the attach ioctl's and the backends', protected by limepcie_file.dma_lock */
    bool attached; /* LIMEPCIE_IOCTL_DMABUF_ATTACH holds one of the uses */
};

void limepcie_dma_file_init(struct limepcie_file *file);
/* Called when the file is closed, after the backend's release: detaches everything the file still has attached */
void limepcie_dma_file_release(struct limepcie_file *file);

/* The common DMA ioctls (limepcie.h), -ENOIOCTLCMD for others */
long limepcie_dma_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg);

/*
 * For the backends: takes a use of the file's attachment of the dma-buf fd, attaching it if the file hasn't yet.
 * direction is an enum limepcie_dma_direction. Fails with -EEXIST if the file has attached it with another direction,
 * -EINVAL if the device doesn't see it as one contiguous range.
 */
int limepcie_dma_buf_import(struct limepcie_file *file, int fd, u32 direction, struct limepcie_dma_buf **buf);
/* Drops a use taken by limepcie_dma_buf_import(), the buffer is detached when it was the last one. No hardware access. */
void limepcie_dma_buf_put(struct limepcie_dma_buf *buf);

#endif /* LIMEPCIE_DMA_H */
