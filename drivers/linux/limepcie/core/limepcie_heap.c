// SPDX-License-Identifier: GPL-2.0
/*
 * Device nodes of the module's dma-buf heaps (core/limepcie_heap.h), with the user space interface of the kernel's
 * dma-buf heaps (drivers/dma-buf/dma-heap.c).
 */
#include "core/limepcie_heap.h"

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/fcntl.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/module.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <uapi/linux/dma-heap.h>

#define LIMEPCIE_HEAP_CLASS_NAME "limepcie_dma_heap"
#define LIMEPCIE_HEAP_MINOR_COUNT 16

/* As the kernel's dma-buf heaps (DMA_HEAP_VALID_*) */
#define LIMEPCIE_HEAP_VALID_FD_FLAGS (O_CLOEXEC | O_ACCMODE)
#define LIMEPCIE_HEAP_VALID_HEAP_FLAGS (0ULL)

struct limepcie_heap {
    struct device dev; /* the node's device, frees this structure when the last open file is gone */
    struct cdev cdev;
    const struct limepcie_heap_ops *ops;
    void *priv;
    struct rw_semaphore lock; /* allocations hold it for reading, the removal for writing */
    bool removed;
};

static struct class *limepcie_heap_class;
static dev_t limepcie_heap_devt_base;
static DEFINE_IDA(limepcie_heap_minor_ida);

void *limepcie_heap_get_drvdata(struct limepcie_heap *heap)
{
    return heap->priv;
}

const char *limepcie_heap_get_name(struct limepcie_heap *heap)
{
    return dev_name(&heap->dev);
}

struct device *limepcie_heap_get_dev(struct limepcie_heap *heap)
{
    return &heap->dev;
}

static int limepcie_heap_open(struct inode *inode, struct file *filp)
{
    /* the open file keeps the cdev, and so the device and this structure, alive */
    filp->private_data = container_of(inode->i_cdev, struct limepcie_heap, cdev);
    nonseekable_open(inode, filp);
    return 0;
}

/* As dma_heap_buffer_alloc() */
static int limepcie_heap_buffer_alloc(struct limepcie_heap *heap, size_t len, u32 fd_flags, u64 heap_flags)
{
    struct dma_buf *dmabuf;
    int fd;

    len = PAGE_ALIGN(len);
    if (!len)
        return -EINVAL;

    down_read(&heap->lock);
    if (heap->removed)
        dmabuf = ERR_PTR(-ENODEV);
    else
        dmabuf = heap->ops->allocate(heap, len, fd_flags, heap_flags);
    up_read(&heap->lock);
    if (IS_ERR(dmabuf))
        return PTR_ERR(dmabuf);

    fd = dma_buf_fd(dmabuf, fd_flags);
    if (fd < 0)
        dma_buf_put(dmabuf);
    return fd;
}

/* DMA_HEAP_IOCTL_ALLOC, with the kernel's handling of other versions of the structure (dma_heap_ioctl()) */
static long limepcie_heap_ioctl(struct file *filp, unsigned int ucmd, unsigned long arg)
{
    struct limepcie_heap *heap = filp->private_data;
    struct dma_heap_allocation_data data;
    const unsigned int ksize = sizeof(data);
    unsigned int in_size, out_size;
    int fd;

    if (_IOC_TYPE(ucmd) != _IOC_TYPE(DMA_HEAP_IOCTL_ALLOC) || _IOC_NR(ucmd) != _IOC_NR(DMA_HEAP_IOCTL_ALLOC))
        return -ENOTTY;

    in_size = out_size = _IOC_SIZE(ucmd);
    if (!(ucmd & IOC_IN))
        in_size = 0;
    if (!(ucmd & IOC_OUT))
        out_size = 0;

    memset(&data, 0, sizeof(data));
    if (copy_from_user(&data, (void __user *)arg, min(in_size, ksize)))
        return -EFAULT;

    if (data.fd)
        return -EINVAL;
    if (data.fd_flags & ~LIMEPCIE_HEAP_VALID_FD_FLAGS)
        return -EINVAL;
    if (data.heap_flags & ~LIMEPCIE_HEAP_VALID_HEAP_FLAGS)
        return -EINVAL;

    fd = limepcie_heap_buffer_alloc(heap, data.len, data.fd_flags, data.heap_flags);
    if (fd < 0)
        return fd;
    data.fd = fd;

    if (copy_to_user((void __user *)arg, &data, min(out_size, ksize)))
    {
        /* the descriptor is installed already, user space owns it (as with the kernel's heaps) */
        return -EFAULT;
    }
    return 0;
}

static const struct file_operations limepcie_heap_fops = {
    .owner = THIS_MODULE,
    .open = limepcie_heap_open,
    .unlocked_ioctl = limepcie_heap_ioctl,
    .compat_ioctl = compat_ptr_ioctl,
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
    .llseek = no_llseek,
#endif
};

static void limepcie_heap_dev_release(struct device *dev)
{
    struct limepcie_heap *heap = container_of(dev, struct limepcie_heap, dev);

    ida_free(&limepcie_heap_minor_ida, MINOR(dev->devt) - MINOR(limepcie_heap_devt_base));
    kfree(heap);
}

struct limepcie_heap *limepcie_heap_add(const struct limepcie_heap_export_info *exp_info)
{
    struct limepcie_heap *heap;
    int minor, rc;

    if (!exp_info->name || !exp_info->name[0] || !exp_info->ops || !exp_info->ops->allocate)
        return ERR_PTR(-EINVAL);

    minor = ida_alloc_max(&limepcie_heap_minor_ida, LIMEPCIE_HEAP_MINOR_COUNT - 1, GFP_KERNEL);
    if (minor < 0)
        return ERR_PTR(minor);

    heap = kzalloc(sizeof(*heap), GFP_KERNEL);
    if (!heap)
    {
        ida_free(&limepcie_heap_minor_ida, minor);
        return ERR_PTR(-ENOMEM);
    }
    heap->ops = exp_info->ops;
    heap->priv = exp_info->priv;
    init_rwsem(&heap->lock);

    device_initialize(&heap->dev);
    heap->dev.class = limepcie_heap_class;
    heap->dev.parent = exp_info->parent;
    heap->dev.devt = MKDEV(MAJOR(limepcie_heap_devt_base), MINOR(limepcie_heap_devt_base) + minor);
    heap->dev.release = limepcie_heap_dev_release;
    dev_set_drvdata(&heap->dev, heap);
    /* After this put_device() frees everything */
    rc = dev_set_name(&heap->dev, "%s", exp_info->name);
    if (rc)
        goto fail;
    /* The exporter uses the node's device for cache maintenance, it has no DMA translation */
    rc = dma_coerce_mask_and_coherent(&heap->dev, DMA_BIT_MASK(64));
    if (rc)
        goto fail;

    cdev_init(&heap->cdev, &limepcie_heap_fops);
    heap->cdev.owner = THIS_MODULE;
    rc = cdev_device_add(&heap->cdev, &heap->dev);
    if (rc)
        goto fail;
    return heap;

fail:
    put_device(&heap->dev);
    return ERR_PTR(rc);
}

void limepcie_heap_remove(struct limepcie_heap *heap)
{
    /* waits for the allocations in progress, the later ones fail */
    down_write(&heap->lock);
    heap->removed = true;
    heap->priv = NULL;
    up_write(&heap->lock);

    cdev_device_del(&heap->cdev, &heap->dev);
    put_device(&heap->dev);
}

/* /dev/limepcie_dma_heap/<name>, as /dev/dma_heap/<name> */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 2, 0)
static char *limepcie_heap_devnode(const struct device *dev, umode_t *mode)
#else
static char *limepcie_heap_devnode(struct device *dev, umode_t *mode)
#endif
{
    return kasprintf(GFP_KERNEL, LIMEPCIE_HEAP_CLASS_NAME "/%s", dev_name(dev));
}

int limepcie_heap_class_init(void)
{
    int rc;

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
    limepcie_heap_class = class_create(THIS_MODULE, LIMEPCIE_HEAP_CLASS_NAME);
#else
    limepcie_heap_class = class_create(LIMEPCIE_HEAP_CLASS_NAME);
#endif
    if (IS_ERR(limepcie_heap_class))
    {
        rc = PTR_ERR(limepcie_heap_class);
        pr_err(LIMEPCIE_HEAP_CLASS_NAME ": failed to create the device class (%i)\n", rc);
        return rc;
    }
    limepcie_heap_class->devnode = limepcie_heap_devnode;

    rc = alloc_chrdev_region(&limepcie_heap_devt_base, 0, LIMEPCIE_HEAP_MINOR_COUNT, LIMEPCIE_HEAP_CLASS_NAME);
    if (rc)
    {
        pr_err(LIMEPCIE_HEAP_CLASS_NAME ": failed to allocate character device numbers (%i)\n", rc);
        class_destroy(limepcie_heap_class);
        return rc;
    }
    return 0;
}

void limepcie_heap_class_exit(void)
{
    unregister_chrdev_region(limepcie_heap_devt_base, LIMEPCIE_HEAP_MINOR_COUNT);
    class_destroy(limepcie_heap_class);
    ida_destroy(&limepcie_heap_minor_ida);
}
