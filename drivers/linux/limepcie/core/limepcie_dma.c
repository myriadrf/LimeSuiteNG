// SPDX-License-Identifier: GPL-2.0
#include "core/limepcie_dma.h"

#include <linux/dma-buf.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/version.h>

/* The dma-buf functions are exported in the DMA_BUF namespace since 5.16, the name is a string literal since 6.13 */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
MODULE_IMPORT_NS("DMA_BUF");
#elif LINUX_VERSION_CODE >= KERNEL_VERSION(5, 16, 0)
MODULE_IMPORT_NS(DMA_BUF);
#endif

/* Before 6.2 the attachment's (un)map functions didn't take the reservation lock and had no _unlocked variants */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
    #define dma_buf_map_attachment_unlocked dma_buf_map_attachment
    #define dma_buf_unmap_attachment_unlocked dma_buf_unmap_attachment
#endif

void limepcie_dma_file_init(struct limepcie_file *file)
{
    mutex_init(&file->dma_lock);
    INIT_LIST_HEAD(&file->dma_bufs);
}

static int limepcie_dma_direction_to_kernel(u32 direction, enum dma_data_direction *dir)
{
    switch (direction)
    {
    case LIMEPCIE_DMA_BIDIRECTIONAL:
        *dir = DMA_BIDIRECTIONAL;
        return 0;
    case LIMEPCIE_DMA_TO_DEVICE:
        *dir = DMA_TO_DEVICE;
        return 0;
    case LIMEPCIE_DMA_FROM_DEVICE:
        *dir = DMA_FROM_DEVICE;
        return 0;
    default:
        return -EINVAL;
    }
}

/*
 * The device has to see the buffer as one range: the DMA segments follow each other. The syncs (limepcie_dma_sync())
 * also need the CPU segments to follow each other in the same order, which page aligned segments do.
 */
static int limepcie_dma_buf_check(struct limepcie_dma_buf *buf)
{
    struct device *dev = buf->file->ldev->dev;
    struct scatterlist *sg;
    size_t size = 0;
    unsigned int i;

    for_each_sgtable_dma_sg(buf->sgt, sg, i)
    {
        if (i == 0)
            buf->bus = sg_dma_address(sg);
        else if (sg_dma_address(sg) != buf->bus + size)
        {
            dev_err(
                dev, "dma-buf: the device doesn't see the buffer contiguous (segment %u at 0x%llx)\n", i, (u64)sg_dma_address(sg));
            return -EINVAL;
        }
        size += sg_dma_len(sg);
    }

    if (buf->sgt->orig_nents > 1)
    {
        for_each_sgtable_sg(buf->sgt, sg, i)
        {
            if ((i > 0 && sg->offset != 0) || (i + 1 < buf->sgt->orig_nents && !PAGE_ALIGNED(sg->offset + sg->length)))
            {
                dev_err(dev, "dma-buf: segment %u isn't page aligned\n", i);
                return -EINVAL;
            }
        }
    }

    if (size != buf->dmabuf->size)
    {
        dev_err(dev, "dma-buf: the device's mapping has %zu bytes of the buffer's %zu\n", size, buf->dmabuf->size);
        return -EINVAL;
    }
    buf->size = size;
    return 0;
}

/* Called with dma_lock held */
static struct limepcie_dma_buf *limepcie_dma_buf_attach(
    struct limepcie_file *file, struct dma_buf *dmabuf, enum dma_data_direction dir)
{
    struct limepcie_dma_buf *buf;
    int rc;

    buf = kzalloc(sizeof(*buf), GFP_KERNEL);
    if (!buf)
        return ERR_PTR(-ENOMEM);
    buf->file = file;
    buf->dmabuf = dmabuf;
    buf->dir = dir;

    buf->attach = dma_buf_attach(dmabuf, file->ldev->dev);
    if (IS_ERR(buf->attach))
    {
        rc = PTR_ERR(buf->attach);
        goto free;
    }
    buf->sgt = dma_buf_map_attachment_unlocked(buf->attach, dir);
    if (IS_ERR(buf->sgt))
    {
        rc = PTR_ERR(buf->sgt);
        goto detach;
    }
    rc = limepcie_dma_buf_check(buf);
    if (rc)
        goto unmap;

    list_add_tail(&buf->node, &file->dma_bufs);
    dev_dbg(file->ldev->dev, "dma-buf attached: bus 0x%llx size 0x%zx dir %u\n", (u64)buf->bus, buf->size, dir);
    return buf;

unmap:
    dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt, dir);
detach:
    dma_buf_detach(dmabuf, buf->attach);
free:
    kfree(buf);
    return ERR_PTR(rc);
}

/* Called with dma_lock held, the buffer is off the list. The device must not use it any more. */
static void limepcie_dma_buf_detach(struct limepcie_dma_buf *buf)
{
    struct limepcie_device *ldev = buf->file->ldev;

    if (ldev->dma_leak)
    {
        /* Unmapping would make the IOMMU time out on the device's ATS invalidations (see la9310_ats_check). The
         * dma-buf stays referenced and mapped, its memory isn't reused until the host reboots. */
        dev_warn_ratelimited(ldev->dev, "dma-buf: intentionally leaking %zu bytes at bus 0x%llx\n", buf->size, (u64)buf->bus);
        kfree(buf);
        return;
    }

    dev_dbg(ldev->dev, "dma-buf detached: bus 0x%llx size 0x%zx\n", (u64)buf->bus, buf->size);
    dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt, buf->dir);
    dma_buf_detach(buf->dmabuf, buf->attach);
    dma_buf_put(buf->dmabuf);
    kfree(buf);
}

/* Called with dma_lock held */
static void limepcie_dma_buf_put_locked(struct limepcie_dma_buf *buf)
{
    if (WARN_ON(buf->users == 0) || --buf->users > 0)
        return;
    list_del(&buf->node);
    limepcie_dma_buf_detach(buf);
}

void limepcie_dma_buf_put(struct limepcie_dma_buf *buf)
{
    struct limepcie_file *file = buf->file;

    mutex_lock(&file->dma_lock);
    limepcie_dma_buf_put_locked(buf);
    mutex_unlock(&file->dma_lock);
}

/* Called with dma_lock held */
static struct limepcie_dma_buf *limepcie_dma_buf_lookup(struct limepcie_file *file, const struct dma_buf *dmabuf)
{
    struct limepcie_dma_buf *buf;

    list_for_each_entry(buf, &file->dma_bufs, node)
    {
        if (buf->dmabuf == dmabuf)
            return buf;
    }
    return NULL;
}

/* A use of the file's attachment of the dma-buf, by the attach ioctl (explicit) or by a backend */
static int limepcie_dma_buf_get(struct limepcie_file *file, int fd, u32 direction, bool explicit, struct limepcie_dma_buf **out)
{
    struct limepcie_dma_buf *buf;
    enum dma_data_direction dir;
    struct dma_buf *dmabuf;
    int rc = 0;

    if (limepcie_dma_direction_to_kernel(direction, &dir))
        return -EINVAL;

    dmabuf = dma_buf_get(fd);
    if (IS_ERR(dmabuf))
        return PTR_ERR(dmabuf);

    mutex_lock(&file->dma_lock);
    buf = limepcie_dma_buf_lookup(file, dmabuf);
    if (buf)
    {
        /* the existing attachment holds its own reference */
        dma_buf_put(dmabuf);
        if (buf->dir != dir || (explicit && buf->attached))
            rc = -EEXIST;
    }
    else
    {
        buf = limepcie_dma_buf_attach(file, dmabuf, dir);
        if (IS_ERR(buf))
        {
            rc = PTR_ERR(buf);
            dma_buf_put(dmabuf);
        }
    }
    if (!rc)
    {
        ++buf->users;
        if (explicit)
            buf->attached = true;
        *out = buf;
    }
    mutex_unlock(&file->dma_lock);
    return rc;
}

int limepcie_dma_buf_import(struct limepcie_file *file, int fd, u32 direction, struct limepcie_dma_buf **buf)
{
    return limepcie_dma_buf_get(file, fd, direction, false, buf);
}

/* Each VMA of the file keeps it referenced, so this can't run while the file's mmap()s are in use */
void limepcie_dma_file_release(struct limepcie_file *file)
{
    struct limepcie_dma_buf *buf, *tmp;
    unsigned int count = 0;

    mutex_lock(&file->dma_lock);
    list_for_each_entry_safe(buf, tmp, &file->dma_bufs, node)
    {
        list_del(&buf->node);
        limepcie_dma_buf_detach(buf);
        ++count;
    }
    mutex_unlock(&file->dma_lock);
    if (count)
        dev_dbg(file->ldev->dev, "detached %u dma-bufs left by a closed file\n", count);
    mutex_destroy(&file->dma_lock);
}

static int limepcie_dma_attach_ioctl(struct limepcie_file *file, struct limepcie_dmabuf_attach *req)
{
    struct limepcie_dma_buf *buf;
    int rc;

    if (memchr_inv(req->reserved, 0, sizeof(req->reserved)))
        return -EINVAL;
    rc = limepcie_dma_buf_get(file, req->fd, req->direction, true, &buf);
    if (rc)
        return rc;
    req->host_bus = buf->bus;
    req->size = buf->size;
    return 0;
}

static int limepcie_dma_detach_ioctl(struct limepcie_file *file, const struct limepcie_dmabuf_attach *req)
{
    struct limepcie_dma_buf *buf;
    struct dma_buf *dmabuf;
    int rc = -ENOENT;

    if (memchr_inv(req->reserved, 0, sizeof(req->reserved)))
        return -EINVAL;
    dmabuf = dma_buf_get(req->fd);
    if (IS_ERR(dmabuf))
        return PTR_ERR(dmabuf);

    mutex_lock(&file->dma_lock);
    buf = limepcie_dma_buf_lookup(file, dmabuf);
    if (buf && buf->attached)
    {
        buf->attached = false;
        limepcie_dma_buf_put_locked(buf);
        rc = 0;
    }
    mutex_unlock(&file->dma_lock);
    dma_buf_put(dmabuf);
    return rc;
}

/* Cache maintenance of [offset, offset + size) of the buffer, one physically contiguous CPU segment at a time */
static void limepcie_dma_buf_sync(
    const struct limepcie_dma_buf *buf, size_t offset, size_t size, enum dma_data_direction dir, bool for_cpu)
{
    struct device *dev = buf->file->ldev->dev;
    struct scatterlist *sg;
    size_t seg_start = 0;
    unsigned int i;

    for_each_sgtable_sg(buf->sgt, sg, i)
    {
        const size_t seg_end = seg_start + sg->length;

        if (seg_end > offset)
        {
            const size_t start = max(offset, seg_start);
            const size_t end = min(offset + size, seg_end);
            /* The attachment is mapped in buf->dir, a narrower direction leaves out the maintenance that the range's
             * data flow doesn't need */
            if (for_cpu)
                dma_sync_single_for_cpu(dev, buf->bus + start, end - start, dir);
            else
                dma_sync_single_for_device(dev, buf->bus + start, end - start, dir);
            if (end == offset + size)
                break;
        }
        seg_start = seg_end;
    }
}

static int limepcie_dma_sync_ioctl(struct limepcie_file *file, const struct limepcie_dma_range *range, bool for_cpu)
{
    struct limepcie_dma_buf *buf;
    enum dma_data_direction dir;
    int rc = -EINVAL;
    u64 end;

    if (range->reserved || range->size == 0 || check_add_overflow(range->host_bus, range->size, &end) ||
        limepcie_dma_direction_to_kernel(range->direction, &dir))
        return -EINVAL;

    /* Under the lock, so the buffer can't be detached while it's synced */
    mutex_lock(&file->dma_lock);
    list_for_each_entry(buf, &file->dma_bufs, node)
    {
        if (range->host_bus >= buf->bus && end <= (u64)buf->bus + buf->size)
        {
            limepcie_dma_buf_sync(buf, range->host_bus - buf->bus, range->size, dir, for_cpu);
            rc = 0;
            break;
        }
    }
    mutex_unlock(&file->dma_lock);
    return rc;
}

long limepcie_dma_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg)
{
    void __user *uarg = (void __user *)arg;
    long ret;

    switch (cmd)
    {
    case LIMEPCIE_IOCTL_DMABUF_ATTACH: {
        struct limepcie_dmabuf_attach req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        ret = limepcie_dma_attach_ioctl(file, &req);
        if (ret)
            return ret;
        if (copy_to_user(uarg, &req, sizeof(req)))
        {
            limepcie_dma_detach_ioctl(file, &req);
            return -EFAULT;
        }
        return 0;
    }
    case LIMEPCIE_IOCTL_DMABUF_DETACH: {
        struct limepcie_dmabuf_attach req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        return limepcie_dma_detach_ioctl(file, &req);
    }
    case LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU:
    case LIMEPCIE_IOCTL_DMA_SYNC_FOR_DEVICE: {
        struct limepcie_dma_range range;

        if (copy_from_user(&range, uarg, sizeof(range)))
            return -EFAULT;
        return limepcie_dma_sync_ioctl(file, &range, cmd == LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU);
    }
    default:
        return -ENOIOCTLCMD;
    }
}
