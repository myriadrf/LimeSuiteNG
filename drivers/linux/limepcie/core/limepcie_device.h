/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The core of the limepcie driver: the PCI driver, the device's lifetime, its character devices and the dma-bufs that
 * files attach to it. The device specific functionality is in the backends (litepcie/, la9310/).
 *
 * Every device has a single character device node, /dev/limepcie<instance>, the instance numbers are shared by all
 * backends. The dma-buf heaps that the devices' DMA memory comes from are common to all of them
 * (core/limepcie_contig_heap.h).
 *
 * Lifetime: struct limepcie_device is reference counted. The PCI device holds one reference until it's removed, every
 * character device node and every open file holds one, so the structure (and the backend's data, see
 * limepcie_backend.release) can outlive the PCI device. Every file operation that reaches the backend runs inside a
 * limepcie_device_enter()/limepcie_device_exit() section (SRCU, it doesn't order against mmap_lock), and does nothing
 * if the device is dead. When the device is removed it's marked dying, the backend's unplug() wakes up the blocking
 * operations (they check limepcie_device_dying()), then it's marked dead and the removal waits for the sections in
 * progress before the backend's remove() runs. So no backend operation, except release(), runs on a removed device.
 */
#ifndef LIMEPCIE_DEVICE_H
#define LIMEPCIE_DEVICE_H

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/srcu.h>

#include "limepcie.h"
#include "core/limepcie_claim.h"
#include "core/limepcie_events.h"
#include "core/limepcie_resource.h"

#define LIMEPCIE_DRIVER_NAME "limepcie"

struct limepcie_device;
struct limepcie_file;

/* mmap() page offsets of the memory resources (core/limepcie_resource.h) end below this, so they fit a 32 bit off_t */
#define LIMEPCIE_RESOURCE_PGOFF_END 0x30000UL

/* File operations of the device node, handled by its backend. All of them are optional. */
struct limepcie_cdev_ops {
    int (*open)(struct limepcie_file *file);
    /* Also called on a dead device, it must not access the hardware then */
    void (*release)(struct limepcie_file *file);
    /* ioctls that aren't common (limepcie.h) */
    long (*ioctl)(struct limepcie_file *file, unsigned int cmd, unsigned long arg);
    ssize_t (*read)(struct limepcie_file *file, char __user *buf, size_t count, loff_t *offset);
    ssize_t (*write)(struct limepcie_file *file, const char __user *buf, size_t count, loff_t *offset);
};

/* The device node, /dev/limepcie<instance> */
struct limepcie_cdev {
    struct device dev; /* holds a reference to the limepcie_device, freed when the last open file is gone */
    struct cdev cdev;
    struct limepcie_device *ldev;
    const struct limepcie_cdev_ops *ops;
};

struct limepcie_backend {
    const char *name; /* sysfs "backend" attribute */
    enum limepcie_backend_type type;
    /* Module init/exit, optional */
    int (*init)(void);
    void (*exit)(void);
    /* Sets up the device. On failure it must undo what it has done, remove() isn't called. */
    int (*probe)(struct limepcie_device *ldev, const struct pci_device_id *id);
    /* Optional, the device is going away: wakes up whoever waits in a backend operation */
    void (*unplug)(struct limepcie_device *ldev);
    /* The device is going away, it's marked dead and no backend operation is in progress. The device must not access
     * host memory once it returns, its DMA memory is freed when the last user is gone. */
    void (*remove)(struct limepcie_device *ldev);
    /* Optional, the last reference to the device is gone: frees the backend data */
    void (*release)(struct limepcie_device *ldev);
    /* Optional, LIMEPCIE_IOCTL_EVENT_REINIT: looks up the device's event source again */
    int (*events_reinit)(struct limepcie_device *ldev);
    /* Optional, the sysfs attribute "uart_enable": registers (enable) or unregisters the device's UARTs
     * (core/limepcie_uart.h). Called only when the state changes, serialized, never on a dead device. remove() has to
     * unregister the UARTs that are registered. */
    int (*uart_enable)(struct limepcie_device *ldev, bool enable);
};

struct limepcie_device {
    struct kref ref;
    struct pci_dev *pdev;
    struct device *dev; /* &pdev->dev, referenced as long as this structure exists */
    const struct limepcie_backend *backend;
    void *priv; /* backend data */
    int instance; /* number in the device node names */
    char name[32]; /* limepcie<instance>, the name of the device node */

    struct srcu_struct srcu; /* see the lifetime notes at the top */
    bool dying; /* removal has started */
    bool dead; /* removed, checked inside limepcie_device_enter() sections */

    struct limepcie_cdev *cdev; /* the device node, created by the backend */
    u32 dma_channels; /* streaming DMA channels, sysfs attribute "dma_channels", set by the backend */
    struct limepcie_resources resources; /* mappable memory, added by the backend's probe */
    struct limepcie_events events; /* attached by the backend */
    struct limepcie_claims claims; /* LIMEPCIE_IOCTL_CLAIM */
    struct mutex uart_lock; /* serializes the backend's uart_enable() */
    bool uart_enabled; /* sysfs attribute "uart_enable" */
    /* Don't unmap DMA memory, the IOMMU would time out on the device's ATS invalidations (see la9310_ats_check) */
    bool dma_leak;
};

/* Per open file state, file->private_data */
struct limepcie_file {
    struct limepcie_device *ldev;
    struct limepcie_cdev *cdev;
    struct mutex dma_lock; /* protects dma_bufs */
    struct list_head dma_bufs; /* dma-bufs this file has attached to the device, struct limepcie_dma_buf */
    unsigned long enabled_events; /* events this file has enabled, protected by limepcie_events.user_lock */
    u32 event_seen[LIMEPCIE_EVENT_MAX_COUNT]; /* the count of each event that this file has seen */
    void *priv; /* backend data, freed by the backend's release */
};

static inline bool limepcie_device_dying(const struct limepcie_device *ldev)
{
    return READ_ONCE(ldev->dying);
}

static inline bool limepcie_device_dead(const struct limepcie_device *ldev)
{
    return READ_ONCE(ldev->dead);
}

/* Starts a section that uses the device, returns the token for limepcie_device_exit(). Check limepcie_device_dead()
 * inside it. */
static inline int limepcie_device_enter(struct limepcie_device *ldev)
{
    return srcu_read_lock(&ldev->srcu);
}

static inline void limepcie_device_exit(struct limepcie_device *ldev, int token)
{
    srcu_read_unlock(&ldev->srcu, token);
}

struct limepcie_device *limepcie_device_get(struct limepcie_device *ldev);
void limepcie_device_put(struct limepcie_device *ldev);

/* Creates the device node, /dev/<ldev->name>, served by the backend's ops */
int limepcie_cdev_create(struct limepcie_device *ldev, const struct limepcie_cdev_ops *ops);
/* Removes the device node, open files keep working until they are closed (on a dead device) */
void limepcie_cdev_destroy(struct limepcie_device *ldev);

int limepcie_cdev_region_init(void);
void limepcie_cdev_region_exit(void);
extern struct class *limepcie_class;

/* Sets the widest DMA mask from the list that works. With map_check a test buffer is mapped and unmapped to check
 * that its bus address fits the mask; pass false when unmapping must be avoided (see limepcie_device.dma_leak). */
int limepcie_set_dma_mask(struct device *dev, const unsigned int *bit_counts, int count, bool map_check);

extern const struct limepcie_backend litepcie_backend;
extern const struct limepcie_backend la9310_backend;

#endif /* LIMEPCIE_DEVICE_H */
