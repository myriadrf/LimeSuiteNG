// SPDX-License-Identifier: GPL-2.0
#include "core/limepcie_device.h"

#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/version.h>

#include "core/limepcie_dma.h"

#define LIMEPCIE_MINOR_COUNT 256

struct class *limepcie_class;
static dev_t limepcie_devt_base;
static DEFINE_IDA(limepcie_minor_ida);

static struct limepcie_device *limepcie_cdev_to_ldev(struct device *dev)
{
    return container_of(dev, struct limepcie_cdev, dev)->ldev;
}

static ssize_t backend_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    return sysfs_emit(buf, "%s\n", limepcie_cdev_to_ldev(dev)->backend->name);
}

static ssize_t vendor_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    return sysfs_emit(buf, "0x%04x\n", limepcie_cdev_to_ldev(dev)->pdev->vendor);
}

static ssize_t product_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    return sysfs_emit(buf, "0x%04x\n", limepcie_cdev_to_ldev(dev)->pdev->device);
}

static ssize_t dma_channels_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    return sysfs_emit(buf, "%u\n", limepcie_cdev_to_ldev(dev)->dma_channels);
}

/* The device's UARTs are exposed as /dev/limeuart* (core/limepcie_uart.h) while it's 1 */
static ssize_t uart_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    return sysfs_emit(buf, "%u\n", READ_ONCE(limepcie_cdev_to_ldev(dev)->uart_enabled));
}

static ssize_t uart_enable_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
    struct limepcie_device *ldev = limepcie_cdev_to_ldev(dev);
    bool enable;
    int rc;

    rc = kstrtobool(buf, &enable);
    if (rc)
        return rc;

    mutex_lock(&ldev->uart_lock);
    const int token = limepcie_device_enter(ldev);
    if (limepcie_device_dead(ldev))
        rc = -ENODEV;
    else if (enable != ldev->uart_enabled)
    {
        rc = ldev->backend->uart_enable(ldev, enable);
        if (!rc)
            WRITE_ONCE(ldev->uart_enabled, enable);
    }
    limepcie_device_exit(ldev, token);
    mutex_unlock(&ldev->uart_lock);
    return rc ? rc : count;
}

static DEVICE_ATTR_RO(backend);
static DEVICE_ATTR_RW(uart_enable);
static DEVICE_ATTR_RO(dma_channels);
static DEVICE_ATTR_RO(vendor);
static DEVICE_ATTR_RO(product);

static struct attribute *limepcie_cdev_attrs[] = {
    &dev_attr_backend.attr,
    &dev_attr_dma_channels.attr,
    &dev_attr_vendor.attr,
    &dev_attr_product.attr,
    &dev_attr_uart_enable.attr,
    NULL,
};

static umode_t limepcie_cdev_attr_visible(struct kobject *kobj, struct attribute *attr, int n)
{
    const struct limepcie_device *ldev = limepcie_cdev_to_ldev(kobj_to_dev(kobj));

    if (attr == &dev_attr_uart_enable.attr && !ldev->backend->uart_enable)
        return 0;
    return attr->mode;
}

static const struct attribute_group limepcie_cdev_group = {
    .attrs = limepcie_cdev_attrs,
    .is_visible = limepcie_cdev_attr_visible,
};

static const struct attribute_group *limepcie_cdev_groups[] = {
    &limepcie_cdev_group,
    NULL,
};

static int limepcie_open(struct inode *inode, struct file *filp)
{
    struct limepcie_cdev *cdev = container_of(inode->i_cdev, struct limepcie_cdev, cdev);
    struct limepcie_device *ldev = cdev->ldev;
    struct limepcie_file *file;
    int rc = 0;

    file = kzalloc(sizeof(*file), GFP_KERNEL);
    if (!file)
        return -ENOMEM;
    file->ldev = limepcie_device_get(ldev);
    file->cdev = cdev;
    limepcie_dma_file_init(file);

    const int token = limepcie_device_enter(ldev);
    if (limepcie_device_dead(ldev))
        rc = -ENODEV;
    else if (cdev->ops->open)
        rc = cdev->ops->open(file);
    limepcie_device_exit(ldev, token);
    if (rc)
    {
        limepcie_dma_file_release(file);
        limepcie_device_put(ldev);
        kfree(file);
        return rc;
    }

    filp->private_data = file;
    dev_dbg(ldev->dev, "Open by %s (PID: %d)\n", current->comm, current->pid);
    return 0;
}

static int limepcie_release(struct inode *inode, struct file *filp)
{
    struct limepcie_file *file = filp->private_data;
    struct limepcie_device *ldev = file->ldev;

    const int token = limepcie_device_enter(ldev);
    limepcie_events_file_release(file);
    limepcie_claims_file_release(file);
    if (file->cdev->ops->release)
        file->cdev->ops->release(file);
    limepcie_device_exit(ldev, token);

    limepcie_dma_file_release(file);
    filp->private_data = NULL;
    kfree(file);
    limepcie_device_put(ldev);
    return 0;
}

static long limepcie_common_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg)
{
    struct limepcie_device *ldev = file->ldev;

    switch (cmd)
    {
    case LIMEPCIE_IOCTL_GET_INFO: {
        struct limepcie_device_info info;

        memset(&info, 0, sizeof(info));
        info.api_version = LIMEPCIE_API_VERSION;
        info.backend = ldev->backend->type;
        info.vendor = ldev->pdev->vendor;
        info.device = ldev->pdev->device;
        info.subsystem_vendor = ldev->pdev->subsystem_vendor;
        info.subsystem_device = ldev->pdev->subsystem_device;
        strscpy(info.name, ldev->name, sizeof(info.name));
        info.resource_count = ldev->resources.count;
        info.event_count = READ_ONCE(ldev->events.count);
        if (copy_to_user((void __user *)arg, &info, sizeof(info)))
            return -EFAULT;
        return 0;
    }
    case LIMEPCIE_IOCTL_RESOURCE_INFO:
        return limepcie_resource_info(ldev, (struct limepcie_resource_info __user *)arg);
    case LIMEPCIE_IOCTL_RESOURCE_RW:
        return limepcie_resource_rw(ldev, (struct limepcie_resource_rw __user *)arg);
    default: {
        long ret = limepcie_dma_ioctl(file, cmd, arg);

        if (ret == -ENOIOCTLCMD)
            ret = limepcie_events_ioctl(file, cmd, arg);
        if (ret == -ENOIOCTLCMD)
            ret = limepcie_claims_ioctl(file, cmd, arg);
        return ret;
    }
    }
}

static long limepcie_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct limepcie_file *file = filp->private_data;
    struct limepcie_device *ldev = file->ldev;
    long ret;

    const int token = limepcie_device_enter(ldev);
    if (limepcie_device_dead(ldev))
        ret = -ENODEV;
    else
    {
        ret = limepcie_common_ioctl(file, cmd, arg);
        if (ret == -ENOIOCTLCMD)
            ret = file->cdev->ops->ioctl ? file->cdev->ops->ioctl(file, cmd, arg) : -ENOTTY;
    }
    limepcie_device_exit(ldev, token);
    return ret == -ENOIOCTLCMD ? -ENOTTY : ret;
}

static int limepcie_mmap(struct file *filp, struct vm_area_struct *vma)
{
    struct limepcie_file *file = filp->private_data;
    struct limepcie_device *ldev = file->ldev;
    int ret;

    const int token = limepcie_device_enter(ldev);
    if (limepcie_device_dead(ldev))
        ret = -ENODEV;
    else
        ret = limepcie_resource_mmap(file, vma);
    limepcie_device_exit(ldev, token);
    return ret;
}

static ssize_t limepcie_read(struct file *filp, char __user *buf, size_t count, loff_t *offset)
{
    struct limepcie_file *file = filp->private_data;
    struct limepcie_device *ldev = file->ldev;
    ssize_t ret;

    const int token = limepcie_device_enter(ldev);
    if (limepcie_device_dead(ldev))
        ret = -ENODEV;
    else
        ret = file->cdev->ops->read ? file->cdev->ops->read(file, buf, count, offset) : -EINVAL;
    limepcie_device_exit(ldev, token);
    return ret;
}

static ssize_t limepcie_write(struct file *filp, const char __user *buf, size_t count, loff_t *offset)
{
    struct limepcie_file *file = filp->private_data;
    struct limepcie_device *ldev = file->ldev;
    ssize_t ret;

    const int token = limepcie_device_enter(ldev);
    if (limepcie_device_dead(ldev))
        ret = -ENODEV;
    else
        ret = file->cdev->ops->write ? file->cdev->ops->write(file, buf, count, offset) : -EINVAL;
    limepcie_device_exit(ldev, token);
    return ret;
}

static const struct file_operations limepcie_fops = {
    .owner = THIS_MODULE,
    .open = limepcie_open,
    .release = limepcie_release,
    .unlocked_ioctl = limepcie_ioctl,
    /* The ioctl structures have the same layout for 32 bit user space (limepcie.h), only the pointer is converted */
    .compat_ioctl = compat_ptr_ioctl,
    .mmap = limepcie_mmap,
    .read = limepcie_read,
    .write = limepcie_write,
};

static void limepcie_cdev_dev_release(struct device *dev)
{
    struct limepcie_cdev *cdev = container_of(dev, struct limepcie_cdev, dev);

    ida_free(&limepcie_minor_ida, MINOR(dev->devt) - MINOR(limepcie_devt_base));
    limepcie_device_put(cdev->ldev);
    kfree(cdev);
}

int limepcie_cdev_create(struct limepcie_device *ldev, const struct limepcie_cdev_ops *ops)
{
    struct limepcie_cdev *cdev;
    int minor, rc;

    if (WARN_ON(ldev->cdev))
        return -EEXIST;

    minor = ida_alloc_max(&limepcie_minor_ida, LIMEPCIE_MINOR_COUNT - 1, GFP_KERNEL);
    if (minor < 0)
    {
        dev_err(ldev->dev, "No free minor numbers for %s\n", ldev->name);
        return minor;
    }

    cdev = kzalloc(sizeof(*cdev), GFP_KERNEL);
    if (!cdev)
    {
        ida_free(&limepcie_minor_ida, minor);
        return -ENOMEM;
    }
    cdev->ldev = limepcie_device_get(ldev);
    cdev->ops = ops;

    device_initialize(&cdev->dev);
    cdev->dev.class = limepcie_class;
    cdev->dev.parent = ldev->dev;
    cdev->dev.devt = MKDEV(MAJOR(limepcie_devt_base), MINOR(limepcie_devt_base) + minor);
    cdev->dev.groups = limepcie_cdev_groups;
    cdev->dev.release = limepcie_cdev_dev_release;
    dev_set_drvdata(&cdev->dev, cdev);
    rc = dev_set_name(&cdev->dev, "%s", ldev->name);
    if (rc)
        goto fail;

    cdev_init(&cdev->cdev, &limepcie_fops);
    cdev->cdev.owner = THIS_MODULE;
    /* the cdev keeps the device (and so this structure) alive while files are open */
    rc = cdev_device_add(&cdev->cdev, &cdev->dev);
    if (rc)
    {
        dev_err(ldev->dev, "Failed to add /dev/%s (%i)\n", ldev->name, rc);
        goto fail;
    }

    ldev->cdev = cdev;
    dev_info(ldev->dev, "Created /dev/%s\n", ldev->name);
    return 0;

fail:
    put_device(&cdev->dev);
    return rc;
}

void limepcie_cdev_destroy(struct limepcie_device *ldev)
{
    struct limepcie_cdev *cdev = ldev->cdev;

    if (!cdev)
        return;
    ldev->cdev = NULL;
    cdev_device_del(&cdev->cdev, &cdev->dev);
    put_device(&cdev->dev);
}

int limepcie_cdev_region_init(void)
{
    int rc;

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
    limepcie_class = class_create(THIS_MODULE, LIMEPCIE_DRIVER_NAME);
#else
    limepcie_class = class_create(LIMEPCIE_DRIVER_NAME);
#endif
    if (IS_ERR(limepcie_class))
    {
        rc = PTR_ERR(limepcie_class);
        pr_err(LIMEPCIE_DRIVER_NAME ": failed to create the device class (%i)\n", rc);
        return rc;
    }

    rc = alloc_chrdev_region(&limepcie_devt_base, 0, LIMEPCIE_MINOR_COUNT, LIMEPCIE_DRIVER_NAME);
    if (rc)
    {
        pr_err(LIMEPCIE_DRIVER_NAME ": failed to allocate character device numbers (%i)\n", rc);
        class_destroy(limepcie_class);
        return rc;
    }
    return 0;
}

void limepcie_cdev_region_exit(void)
{
    unregister_chrdev_region(limepcie_devt_base, LIMEPCIE_MINOR_COUNT);
    class_destroy(limepcie_class);
    ida_destroy(&limepcie_minor_ida);
}
