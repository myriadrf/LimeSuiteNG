// SPDX-License-Identifier: GPL-2.0
#include "core/limepcie_resource.h"

#include <linux/io.h>
#include <linux/mm.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/version.h>

#include "core/limepcie_device.h"

int limepcie_resource_add(struct limepcie_device *ldev,
    const char *name,
    phys_addr_t phys,
    void __iomem *vaddr,
    u64 size,
    u32 flags,
    const struct limepcie_resource_ops *ops)
{
    struct limepcie_resources *resources = &ldev->resources;
    struct limepcie_resource *resource;
    unsigned long pgoff = 0;
    const u64 pages = PAGE_ALIGN(size) >> PAGE_SHIFT;

    if (resources->count)
    {
        const struct limepcie_resource *last = &resources->resource[resources->count - 1];

        pgoff = last->pgoff + (PAGE_ALIGN(last->size) >> PAGE_SHIFT);
    }
    if (resources->count >= LIMEPCIE_RESOURCE_MAX_COUNT || size == 0 || pages > LIMEPCIE_RESOURCE_PGOFF_END - pgoff ||
        strlen(name) >= LIMEPCIE_RESOURCE_NAME_SIZE)
    {
        dev_err(ldev->dev, "Can't add memory resource %s (0x%llx bytes)\n", name, size);
        return -EINVAL;
    }

    resource = &resources->resource[resources->count];
    strscpy(resource->name, name, sizeof(resource->name));
    resource->flags = vaddr ? flags | LIMEPCIE_RESOURCE_FLAG_RW : flags & ~LIMEPCIE_RESOURCE_FLAG_RW;
    resource->phys = phys;
    resource->vaddr = vaddr;
    resource->size = size;
    resource->pgoff = pgoff;
    resource->ops = ops;
    dev_dbg(ldev->dev,
        "resource %u %s: phys 0x%llx size 0x%llx mmap offset 0x%llx\n",
        resources->count,
        name,
        (u64)phys,
        size,
        (u64)pgoff << PAGE_SHIFT);
    return resources->count++;
}

static const struct vm_operations_struct limepcie_resource_io_vm_ops = {
#ifdef CONFIG_HAVE_IOREMAP_PROT
    .access = generic_access_phys, /* ptrace/gdb access to the mapping */
#endif
};

int limepcie_resource_mmap_io(struct limepcie_file *file, const struct limepcie_resource *resource, struct vm_area_struct *vma)
{
    const unsigned long size = vma->vm_end - vma->vm_start;

    vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
    vma->vm_ops = &limepcie_resource_io_vm_ops;
    return io_remap_pfn_range(vma, vma->vm_start, (resource->phys >> PAGE_SHIFT) + vma->vm_pgoff, size, vma->vm_page_prot);
}

static inline void limepcie_vma_set_flags(struct vm_area_struct *vma, vm_flags_t set, vm_flags_t clear)
{
// https://github.com/torvalds/linux/commit/bc292ab00f6c7a661a8a605c714e8a148f629ef6
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 3, 0)
    vma->vm_flags = (vma->vm_flags | set) & ~clear;
#else
    vm_flags_mod(vma, set, clear);
#endif
}

int limepcie_resource_mmap(struct limepcie_file *file, struct vm_area_struct *vma)
{
    const struct limepcie_resources *resources = &file->ldev->resources;
    const unsigned long pages = vma_pages(vma);
    const struct limepcie_resource *resource = NULL;
    unsigned long first;

    for (unsigned int i = 0; i < resources->count; ++i)
    {
        const struct limepcie_resource *r = &resources->resource[i];

        if (vma->vm_pgoff >= r->pgoff && vma->vm_pgoff - r->pgoff < (PAGE_ALIGN(r->size) >> PAGE_SHIFT))
        {
            resource = r;
            break;
        }
    }
    if (!resource)
    {
        dev_err(file->ldev->dev, "mmap: no memory resource at offset 0x%llx\n", (u64)vma->vm_pgoff << PAGE_SHIFT);
        return -EINVAL;
    }

    first = vma->vm_pgoff - resource->pgoff;
    if (pages > (PAGE_ALIGN(resource->size) >> PAGE_SHIFT) - first)
    {
        dev_err(file->ldev->dev,
            "mmap: 0x%lx bytes at offset 0x%llx are outside of resource %s (0x%llx bytes)\n",
            pages << PAGE_SHIFT,
            (u64)first << PAGE_SHIFT,
            resource->name,
            resource->size);
        return -EINVAL;
    }
    /* A private mapping would turn into a copy on write */
    if (!(vma->vm_flags & VM_SHARED))
        return -EINVAL;
    if (((vma->vm_flags & VM_READ) && !(resource->flags & LIMEPCIE_RESOURCE_FLAG_READ)) ||
        ((vma->vm_flags & VM_WRITE) && !(resource->flags & LIMEPCIE_RESOURCE_FLAG_WRITE)))
        return -EPERM;

    limepcie_vma_set_flags(vma,
        VM_IO | VM_DONTEXPAND | VM_DONTDUMP,
        ((resource->flags & LIMEPCIE_RESOURCE_FLAG_READ) ? 0 : VM_MAYREAD) |
            ((resource->flags & LIMEPCIE_RESOURCE_FLAG_WRITE) ? 0 : VM_MAYWRITE));
    vma->vm_pgoff = first;
    return resource->ops && resource->ops->mmap ? resource->ops->mmap(file, resource, vma)
                                                : limepcie_resource_mmap_io(file, resource, vma);
}

long limepcie_resource_info(struct limepcie_device *ldev, struct limepcie_resource_info __user *uinfo)
{
    struct limepcie_resource_info info;
    const struct limepcie_resource *resource;

    if (copy_from_user(&info, uinfo, sizeof(info)))
        return -EFAULT;
    if (info.index >= ldev->resources.count || memchr_inv(info.reserved, 0, sizeof(info.reserved)))
        return -EINVAL;

    resource = &ldev->resources.resource[info.index];
    memset(&info.name, 0, sizeof(info.name));
    strscpy(info.name, resource->name, sizeof(info.name));
    info.flags = resource->flags;
    info.size = resource->size;
    info.mmap_offset = (u64)resource->pgoff << PAGE_SHIFT;
    if (copy_to_user(uinfo, &info, sizeof(info)))
        return -EFAULT;
    return 0;
}

long limepcie_resource_rw(struct limepcie_device *ldev, struct limepcie_resource_rw __user *urw)
{
    struct limepcie_resource_rw rw;
    const struct limepcie_resource *resource;
    bool write;
    int rc;

    if (copy_from_user(&rw, urw, sizeof(rw)))
        return -EFAULT;
    if (rw.resource >= ldev->resources.count || (rw.flags & ~(u32)LIMEPCIE_RESOURCE_RW_WRITE) || rw.reserved)
        return -EINVAL;

    resource = &ldev->resources.resource[rw.resource];
    write = rw.flags & LIMEPCIE_RESOURCE_RW_WRITE;
    if (resource->size < sizeof(u32) || rw.offset > resource->size - sizeof(u32) || !IS_ALIGNED(rw.offset, sizeof(u32)))
        return -EINVAL;
    if (!resource->vaddr)
        return -EOPNOTSUPP;
    if (!(resource->flags & (write ? LIMEPCIE_RESOURCE_FLAG_WRITE : LIMEPCIE_RESOURCE_FLAG_READ)))
        return -EPERM;
    if (resource->ops && resource->ops->access)
    {
        rc = resource->ops->access(ldev, resource, rw.offset);
        if (rc)
            return rc;
    }

    /* writel()/readl() are ordered against the other device accesses and memory accesses around them */
    if (write)
    {
        writel(rw.value, resource->vaddr + rw.offset);
        return 0;
    }
    rw.value = readl(resource->vaddr + rw.offset);
    if (copy_to_user(urw, &rw, sizeof(rw)))
        return -EFAULT;
    return 0;
}
