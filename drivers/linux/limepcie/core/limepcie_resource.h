/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The memory resources that user space maps from the device node (limepcie.h, LIMEPCIE_IOCTL_RESOURCE_INFO).
 *
 * The backend's probe adds them with limepcie_resource_add(), in the order of their indexes. Each resource gets its own
 * range of mmap() page offsets, they are laid out one after the other from 0, below LIMEPCIE_RESOURCE_PGOFF_END. The
 * core checks a mapping's flags and bounds and then maps it with the resource's mmap(), or, by default, maps the
 * physical memory at phys uncached. A resource that the backend has mapped into the kernel (vaddr) also serves
 * LIMEPCIE_IOCTL_RESOURCE_RW, after its access() has allowed the access.
 */
#ifndef LIMEPCIE_RESOURCE_H
#define LIMEPCIE_RESOURCE_H

#include <linux/mm_types.h>
#include <linux/types.h>

#include "limepcie.h"

struct limepcie_device;
struct limepcie_file;
struct limepcie_resource;

/* Maps the resource, or a part of it: vma->vm_pgoff is the page offset within the resource, the mapping is within the
 * resource, shared, and VM_IO | VM_DONTEXPAND | VM_DONTDUMP are set. Runs inside a limepcie_device_enter() section, on a
 * device that isn't dead. */
typedef int (*limepcie_resource_mmap_t)(
    struct limepcie_file *file, const struct limepcie_resource *resource, struct vm_area_struct *vma);

/* Tells whether the 32 bit access at offset (inside the resource, aligned) can be done in the device's current state: 0
 * or a negative error, such as -EAGAIN. Runs inside a limepcie_device_enter() section, on a device that isn't dead. */
typedef int (*limepcie_resource_access_t)(struct limepcie_device *ldev, const struct limepcie_resource *resource, u64 offset);

/* A resource's callbacks, all of them optional */
struct limepcie_resource_ops {
    limepcie_resource_mmap_t mmap; /* NULL: the default, uncached, see limepcie_resource_mmap_io() */
    limepcie_resource_access_t access; /* NULL: every access is allowed */
};

struct limepcie_resource {
    char name[LIMEPCIE_RESOURCE_NAME_SIZE];
    u32 flags; /* LIMEPCIE_RESOURCE_FLAG_* */
    phys_addr_t phys; /* physical address, for the default mmap */
    void __iomem *vaddr; /* kernel mapping, for LIMEPCIE_IOCTL_RESOURCE_RW, NULL if there's none */
    u64 size;
    unsigned long pgoff; /* first mmap() page offset */
    const struct limepcie_resource_ops *ops; /* NULL: the defaults */
};

struct limepcie_resources {
    unsigned int count;
    struct limepcie_resource resource[LIMEPCIE_RESOURCE_MAX_COUNT];
};

/* Adds a resource, returns its index or a negative error. vaddr is the backend's kernel mapping of the whole resource, it has
 * to stay valid until the backend's remove(); NULL if there's none, then the resource doesn't serve
 * LIMEPCIE_IOCTL_RESOURCE_RW. ops can be NULL. LIMEPCIE_RESOURCE_FLAG_RW is set from vaddr. */
int limepcie_resource_add(struct limepcie_device *ldev,
    const char *name,
    phys_addr_t phys,
    void __iomem *vaddr,
    u64 size,
    u32 flags,
    const struct limepcie_resource_ops *ops);

/* Maps [vma->vm_pgoff, + size) of the resource's physical memory uncached, the default mmap */
int limepcie_resource_mmap_io(struct limepcie_file *file, const struct limepcie_resource *resource, struct vm_area_struct *vma);

/* mmap() of the node at page offsets below LIMEPCIE_RESOURCE_PGOFF_END */
int limepcie_resource_mmap(struct limepcie_file *file, struct vm_area_struct *vma);

/* LIMEPCIE_IOCTL_RESOURCE_INFO */
long limepcie_resource_info(struct limepcie_device *ldev, struct limepcie_resource_info __user *uinfo);

/* LIMEPCIE_IOCTL_RESOURCE_RW */
long limepcie_resource_rw(struct limepcie_device *ldev, struct limepcie_resource_rw __user *urw);

#endif /* LIMEPCIE_RESOURCE_H */
