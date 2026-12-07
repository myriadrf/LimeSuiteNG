/* SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
 * Copyright 2017-2024 NXP
 */

// #define DEBUG

#include <linux/kernel.h>
#include <linux/pci.h>
#include <linux/iommu.h>
#include <linux/of_device.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/init.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/module.h>
#include <linux/version.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/sizes.h>

#include "la9310/bsp/la9310_host_if.h"
#include "la9310/bsp/la9310_pci_def.h"
#include "la9310/la9310_base.h"
#include "la9310/la9310_pci.h"
#include "core/limepcie_uart.h"

#define DCR_OFFSET 0x1e00000

bool la9310_rcw_completed(struct la9310_dev* la9310_dev)
{
    if (READ_ONCE(la9310_dev->rcw_done))
        return true;

    const u32 val = ioread32((u8 __iomem*)la9310_dev->mem_resources[LA9310_MEM_RESOURCE_CCSR].vaddr + RCW_COMPLETIONR_ADDR);
    if (!(val & RCW_COMPLETION_DONE))
        return false;

    // Once set, it stays set for the rest of the power cycle, so the register doesn't have to be read again */
    WRITE_ONCE(la9310_dev->rcw_done, true);
    return true;
}

void* endpoint_pa_to_va(struct la9310_dev* la9310_dev, uint32_t ep_pa)
{
    const uint32_t valid_addr_ranges[3][3] = { { 0x1F800000, 0x1F81FFFF, LA9310_MEM_RESOURCE_TCML },
        { 0x20000000, 0x2000FFFF, LA9310_MEM_RESOURCE_TCMU },
        { 0x20400000, 0x207FFFFF, LA9310_MEM_RESOURCE_TCMU } };

    for (int i = 0; i < 3; ++i)
    {
        if (ep_pa >= valid_addr_ranges[i][0] && ep_pa <= valid_addr_ranges[i][1])
        {
            uint8_t __iomem* va =
                (uint8_t __iomem*)la9310_dev->mem_resources[valid_addr_ranges[i][2]].vaddr + (ep_pa - valid_addr_ranges[i][0]);
            return va;
        }
    }
    return NULL;
}

int la9310_map_mem_resources(struct la9310_dev* la9310_dev)
{
    struct la9310_mem_resource_info* mem_resource;
    phys_addr_t phys_addr;
    u8 __iomem* vaddr;
    int i, rc = 0, size;

    for (i = 0; i < LA9310_MEM_RESOURCE_BAR_END; i++)
    {
        mem_resource = &la9310_dev->mem_resources[i];
        phys_addr = mem_resource->phys_addr;
        size = mem_resource->size;
        size = ALIGN(size, PAGE_SIZE);

        if (phys_addr && size)
        {
            vaddr = ioremap(phys_addr, size);
            if (!vaddr)
            {
                dev_err(la9310_dev->dev, "ioremap failed, adr %llx, size %d", phys_addr, size);
                rc = -ENOMEM;
                goto out;
            }
            dev_info(la9310_dev->dev, "mem[%d] phy %llx, vaddr %px\n", i, phys_addr, vaddr);
            mem_resource->vaddr = vaddr;
        }
    }

out:
    return rc;
}

void la9310_unmap_mem_resources(struct la9310_dev* la9310_dev)
{
    struct la9310_mem_resource_info* mem_resource;
    u8 __iomem* vaddr;
    int i;

    for (i = 0; i < LA9310_MEM_RESOURCE_BAR_END; i++)
    {
        mem_resource = &la9310_dev->mem_resources[i];
        vaddr = mem_resource->vaddr;
        if (vaddr)
        {
            dev_info(la9310_dev->dev, "unmap: resource %d, vaddr %p, phys %llx", i, vaddr, mem_resource->phys_addr);
            iounmap(vaddr);
            mem_resource->vaddr = NULL;
        }
    }
}

static void ls_pcie_iatu_outbound_set(void __iomem* dbi, int idx, int type, u64 cpu_addr, u64 pci_addr, u32 size)
{
    writel(PCIE_ATU_REGION_OUTBOUND | idx, dbi + PCIE_ATU_VIEWPORT);
    writel(lower_32_bits(cpu_addr), dbi + PCIE_ATU_LOWER_BASE);
    writel(upper_32_bits(cpu_addr), dbi + PCIE_ATU_UPPER_BASE);
    writel(lower_32_bits(cpu_addr + size - 1), dbi + PCIE_ATU_LIMIT);
    writel(lower_32_bits(pci_addr), dbi + PCIE_ATU_LOWER_TARGET);
    writel(upper_32_bits(pci_addr), dbi + PCIE_ATU_UPPER_TARGET);
    writel(type, dbi + PCIE_ATU_CR1);
    writel(PCIE_ATU_ENABLE, dbi + PCIE_ATU_CR2);
}

static void ls_pcie_iatu_outbound_disable(void __iomem* dbi, int idx)
{
    writel(PCIE_ATU_REGION_OUTBOUND | idx, dbi + PCIE_ATU_VIEWPORT);
    writel(0, dbi + PCIE_ATU_CR2);
}

static void __iomem* la9310_dbi(struct la9310_dev* la9310_dev)
{
    return la9310_dev->mem_resources[LA9310_MEM_RESOURCE_CCSR].vaddr + PCIE_RHOM_DBI_BASE;
}

/* Called with atu_lock held */
static void la9310_create_outbound_msi(struct la9310_dev* la9310_dev)
{
    struct la9310_mem_resource_info* ccsr_resource;
    u64 msi_msg_addr = 0;

    ccsr_resource = &la9310_dev->mem_resources[LA9310_MEM_RESOURCE_CCSR];

    dev_info(la9310_dev->dev, "CCSR: vaddr %px, size %d\n", ccsr_resource->vaddr, (int)ccsr_resource->size);

    /* out bound for MSI */
    const uint32_t pcie_offset = PCIE_RHOM_DBI_BASE + PCIE_MSI_MSG_ADDR_OFF;
    msi_msg_addr = readl(ccsr_resource->vaddr + pcie_offset) | (((u64)readl(ccsr_resource->vaddr + pcie_offset + 4)) << 32);

    /* outbound iATU for MSI. From LA9310 to host */
    ls_pcie_iatu_outbound_set(la9310_dbi(la9310_dev),
        LA9310_MSI_OUTBOUND_WIN,
        PCIE_ATU_TYPE_MEM,
        LA9310_EP_TOHOST_MSI_PHY_ADDR,
        msi_msg_addr,
        PCIE_MSI_OB_SIZE);
    dev_info(la9310_dev->dev,
        "MSI:ATU: DBI 0x%px, DMA %llx, EP %x\n",
        (ccsr_resource->vaddr + pcie_offset),
        msi_msg_addr,
        LA9310_EP_TOHOST_MSI_PHY_ADDR);
}

/*
 * The number of the iATU's outbound regions, the way the DesignWare driver finds it (dw_pcie_iatu_detect): the viewport
 * reads back the highest region index, and a region exists if its target address is writable. Regions that are enabled
 * (e.g. left by a previous driver instance, the device may be using them) aren't written to.
 */
static u32 la9310_outbound_detect(struct la9310_dev* la9310_dev)
{
    void __iomem* dbi = la9310_dbi(la9310_dev);
    u32 max, count;

    writel(PCIE_ATU_REGION_OUTBOUND | 0xFF, dbi + PCIE_ATU_VIEWPORT);
    max = (readl(dbi + PCIE_ATU_VIEWPORT) & 0xFF) + 1;
    max = min_t(u32, max, LA9310_OUTBOUND_REGION_MAX);

    for (count = 0; count < max; ++count)
    {
        u32 saved, value;

        writel(PCIE_ATU_REGION_OUTBOUND | count, dbi + PCIE_ATU_VIEWPORT);
        if (readl(dbi + PCIE_ATU_CR2) & PCIE_ATU_ENABLE)
            continue;
        saved = readl(dbi + PCIE_ATU_LOWER_TARGET);
        writel(0x11110000, dbi + PCIE_ATU_LOWER_TARGET);
        value = readl(dbi + PCIE_ATU_LOWER_TARGET);
        writel(saved, dbi + PCIE_ATU_LOWER_TARGET);
        if (value != 0x11110000)
            break;
    }

    /* the MSI region and at least one for user space */
    if (count < 2)
    {
        dev_warn(la9310_dev->dev, "iATU: found %u outbound regions, assuming 4\n", count);
        count = 4;
    }
    return count;
}

/* Finds the regions. Region LA9310_MSI_OUTBOUND_WIN is the driver's, for the M4's MSIs only (la9310_create_outbound_msi),
 * the others get a slot of the outbound address space each (la9310_pci_def.h). User space's regions are disabled: a
 * previous driver instance may have left them mapping host memory that is gone. */
static void la9310_outbound_init(struct la9310_dev* la9310_dev)
{
    u32 used = 0;

    mutex_lock(&la9310_dev->atu_lock);
    la9310_dev->outbound_count = la9310_outbound_detect(la9310_dev);
    for (u32 i = 0; i < la9310_dev->outbound_count; ++i)
    {
        struct la9310_outbound_region* region = &la9310_dev->outbound[i];

        if (i == LA9310_MSI_OUTBOUND_WIN)
        {
            region->device_addr = LA9310_EP_TOHOST_MSI_PHY_ADDR;
            region->driver = true;
            continue;
        }

        ls_pcie_iatu_outbound_disable(la9310_dbi(la9310_dev), i);
        if (used == LA9310_EP_OUTBOUND_SLOT_COUNT)
            continue;
        region->device_addr = PCI_OUTBOUND_WINDOW_BASE_ADDR + used * LA9310_EP_OUTBOUND_SLOT_SIZE;
        region->max_size = LA9310_EP_OUTBOUND_SLOT_SIZE;
        ++used;
        dev_dbg(la9310_dev->dev, "iATU outbound region %u: 0x%08x, up to 0x%x bytes\n", i, region->device_addr, region->max_size);
    }
    mutex_unlock(&la9310_dev->atu_lock);
    dev_info(la9310_dev->dev, "iATU: %u outbound regions, %u for user space\n", la9310_dev->outbound_count, used);
}

/* The device must not reach user space's buffers any more, the files still hold them until they are closed. The MSI
 * region stays, as it always has: the M4 firmware may still be running and signalling. */
static void la9310_outbound_disable_all(struct la9310_dev* la9310_dev)
{
    mutex_lock(&la9310_dev->atu_lock);
    for (u32 i = 0; i < la9310_dev->outbound_count; ++i)
    {
        if (!la9310_dev->outbound[i].driver)
            ls_pcie_iatu_outbound_disable(la9310_dbi(la9310_dev), i);
    }
    mutex_unlock(&la9310_dev->atu_lock);
}

int la9310_outbound_info(struct la9310_dev* la9310_dev, struct la9310_outbound_info* info)
{
    const struct la9310_outbound_region* region;

    if (memchr_inv(info->reserved, 0, sizeof(info->reserved)))
        return -EINVAL;
    info->region_count = la9310_dev->outbound_count;
    if (info->region >= la9310_dev->outbound_count)
        return -EINVAL;

    region = &la9310_dev->outbound[info->region];
    mutex_lock(&la9310_dev->atu_lock);
    info->flags = (region->max_size ? LA9310_OUTBOUND_FLAG_AVAILABLE : 0) | (region->buf ? LA9310_OUTBOUND_FLAG_MAPPED : 0) |
                  (region->driver ? LA9310_OUTBOUND_FLAG_DRIVER : 0);
    info->owner_pid = region->owner_pid ? pid_vnr(region->owner_pid) : 0;
    info->device_addr = region->device_addr;
    info->max_size = region->max_size;
    info->size = region->buf ? region->buf->size : 0;
    mutex_unlock(&la9310_dev->atu_lock);
    return 0;
}

int la9310_outbound_map(struct la9310_dev* la9310_dev, struct limepcie_file* file, struct la9310_outbound_map* req)
{
    struct la9310_outbound_region* region;
    struct limepcie_dma_buf* buf;
    int rc;

    if (req->flags || memchr_inv(req->reserved, 0, sizeof(req->reserved)) || req->region >= la9310_dev->outbound_count)
        return -EINVAL;
    region = &la9310_dev->outbound[req->region];
    if (!region->max_size)
        return -EPERM;

    rc = limepcie_dma_buf_import(file, req->fd, req->direction, &buf);
    if (rc)
        return rc;
    if (buf->size > region->max_size)
    {
        rc = -E2BIG;
        goto put;
    }
    /* the iATU translates whole 4 KiB pages */
    if (!IS_ALIGNED(buf->bus, SZ_4K) || !IS_ALIGNED(buf->size, SZ_4K))
    {
        dev_err(la9310_dev->dev, "iATU: dma-buf at bus 0x%llx size 0x%zx isn't 4 KiB aligned\n", (u64)buf->bus, buf->size);
        rc = -EINVAL;
        goto put;
    }

    mutex_lock(&la9310_dev->atu_lock);
    if (region->buf)
    {
        mutex_unlock(&la9310_dev->atu_lock);
        rc = -EBUSY;
        goto put;
    }
    region->buf = buf;
    region->owner = file;
    region->owner_pid = get_pid(task_tgid(current));
    ls_pcie_iatu_outbound_set(la9310_dbi(la9310_dev), req->region, PCIE_ATU_TYPE_MEM, region->device_addr, buf->bus, buf->size);
    mutex_unlock(&la9310_dev->atu_lock);

    dev_dbg(la9310_dev->dev,
        "iATU[%u]: 0x%08x[LA9310] - 0x%llx[host], size %zu\n",
        req->region,
        region->device_addr,
        (u64)buf->bus,
        buf->size);
    req->device_addr = region->device_addr;
    req->host_bus = buf->bus;
    req->size = buf->size;
    return 0;

put:
    limepcie_dma_buf_put(buf);
    return rc;
}

/* Called with atu_lock held, returns the region's buffer for the caller to put once the lock is dropped */
static struct limepcie_dma_buf* la9310_outbound_clear(struct la9310_dev* la9310_dev, u32 index, bool disable)
{
    struct la9310_outbound_region* region = &la9310_dev->outbound[index];
    struct limepcie_dma_buf* buf = region->buf;

    if (disable)
        ls_pcie_iatu_outbound_disable(la9310_dbi(la9310_dev), index);
    put_pid(region->owner_pid);
    region->owner_pid = NULL;
    region->owner = NULL;
    region->buf = NULL;
    return buf;
}

int la9310_outbound_unmap(struct la9310_dev* la9310_dev, struct limepcie_file* file, u32 index)
{
    struct limepcie_dma_buf* buf = NULL;

    if (index >= la9310_dev->outbound_count)
        return -EINVAL;

    mutex_lock(&la9310_dev->atu_lock);
    if (la9310_dev->outbound[index].owner == file)
        buf = la9310_outbound_clear(la9310_dev, index, true);
    mutex_unlock(&la9310_dev->atu_lock);
    if (!buf)
        return -EPERM;
    limepcie_dma_buf_put(buf);
    return 0;
}

void la9310_outbound_file_release(struct la9310_dev* la9310_dev, struct limepcie_file* file)
{
    struct limepcie_dma_buf* bufs[LA9310_OUTBOUND_REGION_MAX];
    unsigned int count = 0;

    /* A dead device's regions were disabled by its removal, the iATU can't be reached any more */
    const bool disable = !limepcie_device_dead(la9310_dev->ldev);

    mutex_lock(&la9310_dev->atu_lock);
    for (u32 i = 0; i < la9310_dev->outbound_count; ++i)
    {
        if (la9310_dev->outbound[i].owner == file)
            bufs[count++] = la9310_outbound_clear(la9310_dev, i, disable);
    }
    mutex_unlock(&la9310_dev->atu_lock);

    for (unsigned int i = 0; i < count; ++i)
        limepcie_dma_buf_put(bufs[i]);
}

/*
 * The LA9310 advertises the ATS capability, but doesn't answer the IOMMU's ATS Invalidate Requests.
 * When the device is behind a translating IOMMU domain with ATS enabled, every unmap of its DMA
 * memory ends in IOTLB invalidation timeouts (AMD-Vi: "Completion-Wait loop timed out", IOTLB_INV_TIMEOUT)
 * These timeouts can affect other PCIe devices work that are on the same IOMMU group, and can result in problems like
 * the file system cache failing to flush into NVME SSD.
 * Therefore to avoid causing such problems the dma-bufs that user space attaches are intentionally never unmapped:
 * when they are detached they stay referenced and their memory is leaked until the host reboots.
 * Without an IOMMU, or with an identity (passthrough) domain, unmapping touches no IOVAs and no invalidations are sent.
 */
static bool la9310_ats_check(struct la9310_dev* la9310_dev)
{
    struct pci_dev* pdev = la9310_dev->pdev;
    const int pos = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_ATS);
    struct iommu_domain* domain = iommu_get_domain_for_dev(&pdev->dev);
    u16 ctrl;

    if (!domain)
        dev_info(la9310_dev->dev, "IOMMU: not used, DMA addresses are physical\n");
    else if (domain->type & __IOMMU_DOMAIN_PAGING)
        dev_info(la9310_dev->dev, "IOMMU: translating domain (type 0x%x)\n", domain->type);
    else
        dev_info(la9310_dev->dev, "IOMMU: non translating domain (type 0x%x), e.g. identity/passthrough\n", domain->type);

    if (!pos)
        return false;
    if (pci_read_config_word(pdev, pos + PCI_ATS_CTRL, &ctrl) || !(ctrl & PCI_ATS_CTRL_ENABLE))
    {
        dev_info(la9310_dev->dev, "ATS capability present, not enabled\n");
        return false;
    }
    if (!domain || !(domain->type & __IOMMU_DOMAIN_PAGING))
    {
        dev_info(la9310_dev->dev, "ATS is enabled, but DMA addresses are not translated, no ATS invalidations expected\n");
        return false;
    }

    dev_warn(la9310_dev->dev,
        "ATS is enabled by the IOMMU, the LA9310 doesn't respond to ATS invalidations. Unmapping its DMA memory would "
        "cause IOTLB invalidation timeouts. To avoid that the driver will intentionally not unmap DMA memory: every dma-buf "
        "that is detached from the device is leaked until reboot.\n");
    dev_warn(la9310_dev->dev,
        "Workarounds: boot with 'pci=noats' (disables ATS for all devices) or 'iommu=pt', or with the driver unbound "
        "set this device's IOMMU domain to identity: echo identity > /sys/bus/pci/devices/%s/iommu_group/type\n",
        pci_name(pdev));
    return true;
}

static int la9310_init_irq(struct la9310_dev* la9310_dev)
{
    struct la9310_ccsr_dcr* ccsr_dcr =
        (struct la9310_ccsr_dcr*)(la9310_dev->mem_resources[LA9310_MEM_RESOURCE_CCSR].vaddr + DCR_OFFSET);

    int rc = la9310_events_init(la9310_dev, ccsr_dcr->scratchrw);
    if (rc)
        return rc;
    // window for the M4 to send MSIs through, the vectors are allocated now so the host's MSI address is known
    if (la9310_dev->events.vector_count)
    {
        mutex_lock(&la9310_dev->atu_lock);
        la9310_create_outbound_msi(la9310_dev);
        mutex_unlock(&la9310_dev->atu_lock);
    }
    return 0;
}

int la9310_uart_enable(struct la9310_dev* la9310, bool enable)
{
    void __iomem* regs = la9310->mem_resources[LA9310_MEM_RESOURCE_CCSR].vaddr + 0x21c0000;

    if (!enable)
    {
        if (la9310->uart)
            platform_device_unregister(la9310->uart);
        la9310->uart = NULL;
        return 0;
    }
    if (la9310->uart)
        return 0;

    la9310->uart = limepcie_uart_register_device(la9310->dev, "la9310uart", regs);
    if (IS_ERR(la9310->uart))
    {
        const int rc = PTR_ERR(la9310->uart);

        dev_err(la9310->dev, "Failed to register UART (%i)\n", rc);
        la9310->uart = NULL;
        return rc;
    }
    return 0;
}

int la9310_base_probe(struct la9310_dev* la9310_dev)
{
    int rc = 0;

    la9310_dev->ldev->dma_leak = la9310_ats_check(la9310_dev);

    la9310_outbound_init(la9310_dev);

    /* Errata A-008822 */
    uint32_t pci_abserr = PCIE_RHOM_DBI_BASE + PCIE_ABSERR;
    struct la9310_mem_resource_info* ccsr_resource = &la9310_dev->mem_resources[LA9310_MEM_RESOURCE_CCSR];
    writel(PCIE_ABSERR_SETTING, ccsr_resource->vaddr + pci_abserr);

    rc = la9310_init_irq(la9310_dev);
    if (rc)
        la9310_outbound_disable_all(la9310_dev);
    return rc;
}

void la9310_base_remove(struct la9310_dev* la9310_dev)
{
    dev_info(la9310_dev->dev, "Removing LA9310 dev\n");

    la9310_events_destroy(la9310_dev);

    la9310_uart_enable(la9310_dev, false);

    la9310_outbound_disable_all(la9310_dev);
}
