// SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
/* The LA9310 device node: its memory resources and outbound regions, the rest is common (core/) */

#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/sched.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/version.h>

#include "la9310/bsp/la9310_pci_def.h"
#include "la9310/la9310_base.h"
#include "la9310/la9310_ioctl.h"

// VSPA memory on BAR2 must not be touched before RCW_COMPLETION_DONE is set, the clock is gated and core won't work
// attempts to access that memory resource while core is disabled can cause reboot of the host. The host library maps
// every resource when it opens the device, which can be before the M4 firmware is loaded. In that state only the VSPA
// DMEM part of a BAR2 mapping is left unpopulated, the rest of BAR2 (TCM) is mapped up front. VSPA pages are inserted
// on fault, once the RCW has completed; until then a fault raises SIGBUS instead of reaching the device. The flag is
// sticky, so mappings made after it is set are populated directly.
static vm_fault_t la9310_bar2_fault(struct vm_fault* vmf)
{
    struct vm_area_struct* vma = vmf->vma;
    struct limepcie_file* file = vma->vm_private_data;
    struct la9310_dev* la9310_dev;
    vm_fault_t ret;

    /* The VMA keeps the file, and so the device structure, alive. The device can be gone though. */
    const int token = limepcie_device_enter(file->ldev);
    if (limepcie_device_dead(file->ldev))
    {
        limepcie_device_exit(file->ldev, token);
        return VM_FAULT_SIGBUS;
    }
    la9310_dev = to_la9310(file->ldev);

    // vm_pgoff is the page offset within BAR2
    const unsigned long offset = vmf->pgoff << PAGE_SHIFT;
    if (la9310_bar2_overlaps_vspa(offset, PAGE_SIZE) && !la9310_rcw_completed(la9310_dev))
    {
        dev_err_ratelimited(la9310_dev->dev,
            "%s (PID: %d): BAR2 VSPA memory access at offset 0x%lx before RCW completion, sending SIGBUS\n",
            current->comm,
            current->pid,
            offset);
        ret = VM_FAULT_SIGBUS;
    }
    else
    {
        const unsigned long pfn = (la9310_dev->mem_resources[LA9310_MEM_RESOURCE_TCMU].phys_addr >> PAGE_SHIFT) + vmf->pgoff;
        ret = vmf_insert_pfn(vma, vmf->address, pfn);
    }
    limepcie_device_exit(file->ldev, token);
    return ret;
}

static const struct vm_operations_struct bar2_lazy_mem_ops = {
    .fault = la9310_bar2_fault,
#ifdef CONFIG_HAVE_IOREMAP_PROT
    .access = generic_access_phys /* only reaches pages that have been inserted, i.e. after RCW completion */
#endif
};

static inline void la9310_vma_add_flags(struct vm_area_struct* vma, vm_flags_t flags)
{
// https://github.com/torvalds/linux/commit/bc292ab00f6c7a661a8a605c714e8a148f629ef6
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 3, 0)
    vma->vm_flags |= flags;
#else
    vm_flags_set(vma, flags);
#endif
}

// mmap() of the "bar2" resource, vm_pgoff is the page offset within BAR2. Until the RCW has completed, the VSPA DMEM
// pages of the mapping are inserted on fault.
static int la9310_bar2_mmap(struct limepcie_file* file, const struct limepcie_resource* resource, struct vm_area_struct* vma)
{
    struct la9310_dev* la9310_dev = to_la9310(file->ldev);
    const unsigned long start = vma->vm_pgoff << PAGE_SHIFT;
    const unsigned long size = vma->vm_end - vma->vm_start;
    const unsigned long end = start + size;
    const unsigned long pfn = (resource->phys >> PAGE_SHIFT) + vma->vm_pgoff;
    int rc = 0;

    if (!la9310_bar2_overlaps_vspa(start, size) || la9310_rcw_completed(la9310_dev))
        return limepcie_resource_mmap_io(file, resource, vma);

    const unsigned long lazy_start = max(start, LA9310_BAR2_VSPA_OFFSET);
    const unsigned long lazy_end = min(end, LA9310_BAR2_VSPA_OFFSET + LA9310_BAR2_VSPA_SIZE);
    dev_dbg(la9310_dev->dev, "mmap bar2: RCW not completed, VSPA pages 0x%lx-0x%lx are inserted on fault\n", lazy_start, lazy_end);

    vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
    la9310_vma_add_flags(vma, VM_PFNMAP);
    vma->vm_private_data = file;
    vma->vm_ops = &bar2_lazy_mem_ops;

    // TCM before the VSPA window
    if (lazy_start > start)
        rc = io_remap_pfn_range(vma, vma->vm_start, pfn, lazy_start - start, vma->vm_page_prot);
    // whatever follows the VSPA window
    if (!rc && end > lazy_end)
        rc = io_remap_pfn_range(
            vma, vma->vm_start + (lazy_end - start), pfn + ((lazy_end - start) >> PAGE_SHIFT), end - lazy_end, vma->vm_page_prot);
    if (rc)
        dev_err(la9310_dev->dev, "mmap bar2 failed (%i)\n", rc);
    return rc;
}

/* LIMEPCIE_IOCTL_RESOURCE_RW in "bar2": the VSPA DMEM can't be accessed before the RCW has completed */
static int la9310_bar2_access(struct limepcie_device* ldev, const struct limepcie_resource* resource, u64 offset)
{
    struct la9310_dev* la9310_dev = to_la9310(ldev);

    if (la9310_bar2_overlaps_vspa(offset, sizeof(u32)) && !la9310_rcw_completed(la9310_dev))
    {
        dev_err_ratelimited(la9310_dev->dev, "BAR2 VSPA memory access at 0x%08llX refused: RCW not completed\n", offset);
        return -EAGAIN;
    }
    return 0;
}

static const struct limepcie_resource_ops la9310_bar2_ops = {
    .mmap = la9310_bar2_mmap,
    .access = la9310_bar2_access,
};

int la9310_resources_add(struct la9310_dev* la9310_dev)
{
    static const char* const names[LA9310_MEM_RESOURCE_BAR_END] = {
        [LA9310_MEM_RESOURCE_CCSR] = LA9310_RESOURCE_BAR0,
        [LA9310_MEM_RESOURCE_TCML] = LA9310_RESOURCE_BAR1,
        [LA9310_MEM_RESOURCE_TCMU] = LA9310_RESOURCE_BAR2,
    };
    const u32 flags = LIMEPCIE_RESOURCE_FLAG_READ | LIMEPCIE_RESOURCE_FLAG_WRITE | LIMEPCIE_RESOURCE_FLAG_IO;

    for (int i = 0; i < LA9310_MEM_RESOURCE_BAR_END; ++i)
    {
        const struct la9310_mem_resource_info* bar = &la9310_dev->mem_resources[i];
        const bool bar2 = i == LA9310_MEM_RESOURCE_TCMU;

        if (!bar->size)
            continue;
        const int index = limepcie_resource_add(la9310_dev->ldev,
            names[i],
            bar->phys_addr,
            bar->vaddr,
            bar->size,
            bar2 ? flags | LIMEPCIE_RESOURCE_FLAG_MAY_FAULT : flags,
            bar2 ? &la9310_bar2_ops : NULL);
        if (index < 0)
            return index;
    }
    return 0;
}

static long la9310_ioctl(struct limepcie_file* file, unsigned int cmd, unsigned long arg)
{
    struct la9310_dev* la9310_dev = to_la9310(file->ldev);
    void __user* uarg = (void __user*)arg;
    long ret;

    switch (cmd)
    {
    case LA9310_IOCTL_OUTBOUND_INFO: {
        struct la9310_outbound_info info;

        if (copy_from_user(&info, uarg, sizeof(info)))
            return -EFAULT;
        ret = la9310_outbound_info(la9310_dev, &info);
        /* region_count is filled in also when the region doesn't exist */
        if ((ret == 0 || ret == -EINVAL) && copy_to_user(uarg, &info, sizeof(info)))
            return -EFAULT;
        return ret;
    }
    case LA9310_IOCTL_OUTBOUND_MAP: {
        struct la9310_outbound_map req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        ret = la9310_outbound_map(la9310_dev, file, &req);
        if (ret)
            return ret;
        if (copy_to_user(uarg, &req, sizeof(req)))
        {
            la9310_outbound_unmap(la9310_dev, file, req.region);
            return -EFAULT;
        }
        return 0;
    }
    case LA9310_IOCTL_OUTBOUND_UNMAP: {
        struct la9310_outbound_map req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        if (req.flags || memchr_inv(req.reserved, 0, sizeof(req.reserved)))
            return -EINVAL;
        return la9310_outbound_unmap(la9310_dev, file, req.region);
    }
    default:
        return -ENOIOCTLCMD;
    }
}

static void la9310_release_file(struct limepcie_file* file)
{
    la9310_outbound_file_release(to_la9310(file->ldev), file);
}

const struct limepcie_cdev_ops la9310_control_ops = {
    .ioctl = la9310_ioctl,
    .release = la9310_release_file,
};
