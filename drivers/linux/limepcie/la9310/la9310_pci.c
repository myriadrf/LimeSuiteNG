// SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
/* The limepcie driver's backend for LA9310 based boards (LimeSDR-Micro) */

// #define DEBUG

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "la9310/bsp/la9310_pci_def.h"
#include "la9310/la9310_base.h"
#include "la9310/la9310_pci.h"
#include "la9310/la9310_uart.h"

static bool rom_boot_reenumerate = true;
module_param(rom_boot_reenumerate, bool, 0644);
MODULE_PARM_DESC(
    rom_boot_reenumerate, "LA9310 booted from ROM: apply PCI descriptor fixes (class, no ATS) and re-enumerate it (default: true)");

static int FixBARResources(struct pci_dev* pciContext)
{
    // LA9310 ROM bootloader PCI descriptor has a PCI class type of 00
    // Linux skips devices with undefined class when assigning resources
    // https://github.com/torvalds/linux/blob/113fb03ed1d4c1877cc8817e500867616b222380/drivers/pci/setup-bus.c#L184-L186
    // hence the device is enumerated, but BARs are left unassigned.

    int ret = 0;
    // Depending on host system, artificially reducing BAR size, can result in "Imprecise bus access" fault on the LA9310 M4 core during firmware boot.
    // struct resource* bar0 = &pciContext->resource[0];
    // if (bar0->start == 0) // BAR is unassigned
    //     bar0->end = 0x3ffffff; // Default BAR0 size is 256MB, some systems can't map that much, so reduce BAR0 size to 64MB,

    for (int i = 0; i < 3; ++i)
    {
        struct resource* res = &pciContext->resource[i];
        if (res->start != 0)
            continue;

        ret = pci_assign_resource(pciContext, i);
        if (ret)
            return ret;
    }
    return ret;
}

/*
 * LA9310 booted from ROM (no EEPROM, or an EEPROM without the bootloader), its PCI descriptor is the ROM's default:
 *  - Class code 0. Linux doesn't assign or claim the BARs of classless devices when it rescans a bus, see
 *    FixBARResources().
 *  - The ATS capability, which the LA9310 doesn't implement: the IOMMU enables ATS and every unmap of the device's
 *    DMA memory ends in IOTLB invalidation timeouts (see la9310_ats_check()).
 *  - 256MB BAR0 and a 16MB expansion ROM BAR.
 * The EEPROM bootloader's plugin sets the descriptor before the link comes up (FW/arm-m4/bootloader/pcie_init.c).
 * The host can make the same changes through the PCIe controller's DBI, which is in CCSR (BAR0), but they take effect
 * for the kernel and the IOMMU only once the device is enumerated again: the probe sets the descriptor, fails, and a
 * work item removes the device and rescans its bus.
 * The vendor, device and revision IDs stay the ROM's, the device isn't necessarily a LimeSDR-Micro. Its class code
 * marks the descriptor as set, so the rescanned device isn't set again.
 * The changes last until the next PERST or link down, after which the device is back to the ROM descriptor.
 */

/* PCIe controller registers in the DBI, as FW/arm-m4/bootloader/pcie_init.c names them */
#define DBI_MAP_SIZE 0x2000 /* DBI and the BAR mask registers at DBI + 0x1000 */
#define DBI_MSI_MCR 0x52
#define DBI_MSI_MCR_MMC_MASK 0x000e
#define DBI_MSI_MCR_MMC_8 0x0006 /* Multiple Message Capable: 8 vectors */
#define DBI_MISC_CONTROL_1 0x8BC
#define DBI_RO_WR_EN 0x1
#define DBI_COHERENCY_CONTROL_1 0x8E0
#define DBI_COHERENCY_CONTROL_2 0x8E4
#define DBI_COHERENCY_CONTROL_3 0x8E8
#define DBI_BAR0_MASK 0x1010
#define DBI_EXP_ROM_BAR_MASK 0x1030
#define LA9310_BAR0_MASK_64MB 0x3FFFFFF
#define LA9310_DEVICE_CLASS 0x0D1000 /* Wireless Controller / RF Controller */
/* DCFG PORSR1 in CCSR (BAR0): PCIe Gen3 not enabled (Gen2 at most) when bit 12 is clear */
#define DCFG_PORSR1_OFFSET 0x1E00000
#define DCFG_PORSR1_PCIE_GEN3 (1u << 12)

/* Unlinks ATS, and the Secondary PCI Express capability on a Gen2 controller (it's for Gen3 equalization), from the
 * extended capability list. DBI read-only registers must be write enabled. */
static void la9310_dbi_hide_ext_caps(struct device* dev, void __iomem* dbi, bool gen2)
{
    u32 prev = 0; /* the last capability that stays in the list */
    u32 pos = PCI_CFG_SPACE_SIZE;
    int ttl = (PCI_CFG_SPACE_EXP_SIZE - PCI_CFG_SPACE_SIZE) / 8;

    while (pos >= PCI_CFG_SPACE_SIZE && ttl-- > 0)
    {
        const u32 header = ioread32(dbi + pos);
        const u32 next = PCI_EXT_CAP_NEXT(header);
        const u16 id = PCI_EXT_CAP_ID(header);

        if (header == 0 || header == ~0u)
            break;
        if (id == PCI_EXT_CAP_ID_ATS || (gen2 && id == PCI_EXT_CAP_ID_SECPCI))
        {
            if (prev)
            {
                const u32 prev_header = ioread32(dbi + prev);
                iowrite32((prev_header & ~(0xFFFu << 20)) | (next << 20), dbi + prev);
                dev_info(dev, "hiding extended capability 0x%04x at 0x%03x\n", id, pos);
            }
            else
                dev_warn(dev, "can't hide extended capability 0x%04x, it's the first one\n", id);
        }
        else
            prev = pos;
        pos = next;
    }
}

/* Sets the descriptor of a device booted from ROM like the EEPROM bootloader does.
 * Returns true if the host sees the new descriptor, then the device has to be enumerated again. */
static bool la9310_set_rom_boot_descriptor(struct pci_dev* pdev)
{
    struct device* dev = &pdev->dev;
    void __iomem* dbi = NULL;
    void __iomem* porsr1 = NULL;
    bool changed = false;
    u32 class_rev = 0;

    // classless device: its BARs may be unassigned (FixBARResources) and memory decoding off
    if (FixBARResources(pdev) || pci_enable_device_mem(pdev))
    {
        dev_warn(dev, "can't access BAR0 to set the PCI descriptor\n");
        return false;
    }
    dbi = pci_iomap_range(pdev, 0, PCIE_RHOM_DBI_BASE, DBI_MAP_SIZE);
    porsr1 = pci_iomap_range(pdev, 0, DCFG_PORSR1_OFFSET, sizeof(u32));
    if (!dbi || !porsr1)
    {
        dev_warn(dev, "can't map the PCIe controller's DBI to set the PCI descriptor\n");
        goto out;
    }

    iowrite32(DBI_RO_WR_EN, dbi + DBI_MISC_CONTROL_1);

    iowrite16((ioread16(dbi + DBI_MSI_MCR) & ~DBI_MSI_MCR_MMC_MASK) | DBI_MSI_MCR_MMC_8, dbi + DBI_MSI_MCR);
    iowrite32((LA9310_DEVICE_CLASS << 8) | (ioread32(dbi + PCI_CLASS_REVISION) & 0xFF), dbi + PCI_CLASS_REVISION);
    la9310_dbi_hide_ext_caps(dev, dbi, !(ioread32(porsr1) & DCFG_PORSR1_PCIE_GEN3));

    iowrite32(0x0, dbi + DBI_COHERENCY_CONTROL_3);
    iowrite32(0x0, dbi + DBI_COHERENCY_CONTROL_2);
    iowrite32(0x4000000, dbi + DBI_COHERENCY_CONTROL_1);
    // BAR0 still decodes its current address, which is 256MB aligned, after it shrinks
    iowrite32(LA9310_BAR0_MASK_64MB, dbi + DBI_BAR0_MASK);
    iowrite32(0x0, dbi + DBI_EXP_ROM_BAR_MASK); // no expansion ROM

    iowrite32(0x0, dbi + DBI_MISC_CONTROL_1);
    ioread32(dbi + DBI_MISC_CONTROL_1); // flush the posted writes

    // what the host's config accesses, and so the next enumeration, see
    pci_read_config_dword(pdev, PCI_CLASS_REVISION, &class_rev);
    changed = (class_rev >> 8) == LA9310_DEVICE_CLASS;
    if (!changed)
        dev_warn(dev, "PCI descriptor didn't change (class/revision %08x), continuing with the ROM's\n", class_rev);

out:
    if (porsr1)
        pci_iounmap(pdev, porsr1);
    if (dbi)
        pci_iounmap(pdev, dbi);
    pci_disable_device(pdev);
    return changed;
}

static struct workqueue_struct* la9310_reenumerate_wq;

struct la9310_reenumerate {
    struct work_struct work;
    struct pci_dev* pdev; /* referenced, which also keeps its bus */
};

static void la9310_reenumerate_work(struct work_struct* work)
{
    struct la9310_reenumerate* re = container_of(work, struct la9310_reenumerate, work);
    struct pci_dev* pdev = re->pdev;
    bool unbound;

    pci_lock_rescan_remove();
    // The driver core sets dev->driver before it calls probe() and clears it after the probe fails, so the device
    // lock is needed to wait for the probe that queued this to finish. Same lock order as a sysfs remove.
    device_lock(&pdev->dev);
    unbound = !pdev->dev.driver;
    device_unlock(&pdev->dev);
    // skip it if it's gone meanwhile, or some other driver was bound to it
    if (!device_is_registered(&pdev->dev))
        dev_info(&pdev->dev, "removed before it could be rescanned\n");
    else if (!unbound)
        dev_info(&pdev->dev, "bound to a driver, not rescanning it\n");
    else
    {
        struct pci_bus* bus = pdev->bus;
        struct pci_dev* bridge = bus->self; // NULL on a root bus

        dev_info(&pdev->dev, "removing and rescanning the device for its new PCI descriptor\n");
        // Without children the bridge runtime suspends to D3hot, and the rescan can't read the config space below
        // it: keep it resumed, like a whole bus rescan does (pci_scan_bridge_extend())
        if (bridge)
            pm_runtime_get_sync(&bridge->dev);
        pci_stop_and_remove_bus_device(pdev);
        pci_rescan_bus(bus);
        if (bridge)
            pm_runtime_put(&bridge->dev);
    }
    pci_unlock_rescan_remove();

    pci_dev_put(pdev);
    kfree(re);
}

/* Can't remove the device from its own probe, which holds the device lock, so the work item does it once the probe
 * has failed. A probe of the rescanned device runs in the work item and sees the new descriptor. */
static int la9310_schedule_reenumerate(struct pci_dev* pdev)
{
    struct la9310_reenumerate* re = kzalloc(sizeof(*re), GFP_KERNEL);

    if (!re)
        return -ENOMEM;
    INIT_WORK(&re->work, la9310_reenumerate_work);
    re->pdev = pci_dev_get(pdev);
    queue_work(la9310_reenumerate_wq, &re->work);
    return 0;
}

static int pcidev_tune_caps(struct pci_dev* pdev)
{
    struct pci_dev* parent;
    u16 pcaps, ecaps, ctl;
    int rc_sup, ep_sup;

    /* Find out supported and configured values for parent (root) */
    parent = pdev->bus->self;
    if (!parent || parent->bus->parent)
    {
        dev_info(&pdev->dev, "Parent not root\n");
        return -EINVAL;
    }

    if (!pci_is_pcie(parent) || !pci_is_pcie(pdev))
        return -EINVAL;

    pcie_capability_read_word(parent, PCI_EXP_DEVCAP, &pcaps);
    pcie_capability_read_word(pdev, PCI_EXP_DEVCAP, &ecaps);

    /* Find max payload supported by root, endpoint */
    rc_sup = pcaps & PCI_EXP_DEVCAP_PAYLOAD;
    ep_sup = ecaps & PCI_EXP_DEVCAP_PAYLOAD;
    dev_info(&pdev->dev, "max payload size    rc:%d ep:%d\n", 128 * (1 << rc_sup), 128 * (1 << ep_sup));
    if (rc_sup > ep_sup)
        rc_sup = ep_sup;

    pcie_capability_clear_and_set_word(parent, PCI_EXP_DEVCTL, PCI_EXP_DEVCTL_PAYLOAD, rc_sup << 5);

    pcie_capability_clear_and_set_word(pdev, PCI_EXP_DEVCTL, PCI_EXP_DEVCTL_PAYLOAD, rc_sup << 5);

    pcie_capability_read_word(pdev, PCI_EXP_DEVCTL, &ctl);
    dev_dbg(&pdev->dev,
        "MAX payload size is %dB, MAX read size is %dB.\n",
        128 << ((ctl & PCI_EXP_DEVCTL_PAYLOAD) >> 5),
        128 << ((ctl & PCI_EXP_DEVCTL_READRQ) >> 12));

    return 0;
}

static int la9310_configure_pci(struct pci_dev* pciContext, bool dma_leak)
{
    WARN_ON(pciContext == NULL);
    struct device* sysDev = &pciContext->dev;
    int ret = 0;

    if ((ret = FixBARResources(pciContext)))
    {
        dev_err(sysDev, "Failed to assign BAR resources");
        return ret;
    }

    // enable device only after BARs are assigned
    if ((ret = pcim_enable_device(pciContext)))
    {
        dev_err(sysDev, "Cannot enable device (%i)\n", ret);
        return ret;
    }

    // Without the test mapping when ATS is broken: unmapping it would already cause an IOTLB invalidation timeout
    const unsigned int bitCountOrder[] = { 64, 32 };
    if ((ret = limepcie_set_dma_mask(sysDev, bitCountOrder, ARRAY_SIZE(bitCountOrder), !dma_leak)))
        return ret;

    pcidev_tune_caps(pciContext);
    pci_set_master(pciContext);

    pcie_print_link_status(pciContext);
    return 0;
}

static void la9310_read_bars(struct la9310_dev* la9310_dev)
{
    struct pci_dev* pdev = la9310_dev->pdev;

    for (int i = 0; i < LA9310_MEM_RESOURCE_BAR_END; i++)
    {
        la9310_dev->mem_resources[i].phys_addr = pci_resource_start(pdev, i);
        la9310_dev->mem_resources[i].size = pci_resource_len(pdev, i);
        dev_info(la9310_dev->dev,
            "BAR:%d  addr:0x%llx len:0x%llx\n",
            i,
            (u64)la9310_dev->mem_resources[i].phys_addr,
            (u64)la9310_dev->mem_resources[i].size);
    }
}

static int la9310_probe(struct limepcie_device* ldev, const struct pci_device_id* id)
{
    struct pci_dev* pdev = ldev->pdev;
    struct device* sysDev = &pdev->dev;
    struct la9310_dev* la9310_dev;
    int ret;

    // ROM's descriptor: NXP IDs and no class code
    if (pdev->vendor == PCI_VENDOR_ID_FREESCALE && (pdev->class >> 8) == PCI_CLASS_NOT_DEFINED)
    {
        if (!rom_boot_reenumerate)
            dev_info(sysDev, "booted from ROM, keeping its PCI descriptor (rom_boot_reenumerate=0)\n");
        else if (la9310_set_rom_boot_descriptor(pdev) && la9310_schedule_reenumerate(pdev) == 0)
        {
            dev_info(sysDev, "booted from ROM, applied PCI descriptor fixes, re-enumerating\n");
            return -ENODEV;
        }
    }

    la9310_dev = kzalloc(sizeof(*la9310_dev), GFP_KERNEL);
    if (!la9310_dev)
        return -ENOMEM;
    la9310_dev->ldev = ldev;
    la9310_dev->pdev = pdev;
    la9310_dev->dev = sysDev;
    mutex_init(&la9310_dev->atu_lock);
    ldev->priv = la9310_dev;

    ldev->dma_leak = la9310_ats_check(la9310_dev);
    if ((ret = la9310_configure_pci(pdev, ldev->dma_leak)))
        return ret;

    if ((ret = pci_request_regions(pdev, LIMEPCIE_DRIVER_NAME)))
    {
        dev_err(sysDev, "failed to request pci regions (%i)\n", ret);
        return ret;
    }
    la9310_dev->regions_requested = true;

    /* Get the BAR resources and remap them into the driver memory */
    la9310_read_bars(la9310_dev);
    ret = la9310_map_mem_resources(la9310_dev);
    if (ret)
    {
        dev_err(sysDev, "Failed to map mem resources, err %d\n", ret);
        goto fail;
    }

    ret = la9310_resources_add(la9310_dev);
    if (ret)
        goto fail;

    ret = la9310_base_probe(la9310_dev);
    if (ret)
    {
        dev_err(sysDev, "la9310_base_probe failed, err %d\n", ret);
        goto fail;
    }

    ret = limepcie_cdev_create(ldev, &la9310_control_ops);
    if (ret)
    {
        la9310_base_remove(la9310_dev);
        goto fail;
    }
    return 0;

fail:
    la9310_unmap_mem_resources(la9310_dev);
    pci_release_regions(pdev);
    la9310_dev->regions_requested = false;
    return ret;
}

static void la9310_remove(struct limepcie_device* ldev)
{
    struct la9310_dev* la9310_dev = to_la9310(ldev);

    la9310_base_remove(la9310_dev);
    la9310_unmap_mem_resources(la9310_dev);
    if (la9310_dev->regions_requested)
        pci_release_regions(la9310_dev->pdev);
    la9310_dev->regions_requested = false;
}

static void la9310_release(struct limepcie_device* ldev)
{
    struct la9310_dev* la9310_dev = to_la9310(ldev);

    if (la9310_dev)
        mutex_destroy(&la9310_dev->atu_lock);
    kfree(ldev->priv);
    ldev->priv = NULL;
}

static int la9310_backend_events_reinit(struct limepcie_device* ldev)
{
    return la9310_events_reinit(to_la9310(ldev));
}

static int la9310_backend_uart_enable(struct limepcie_device* ldev, bool enable)
{
    return la9310_uart_enable(to_la9310(ldev), enable);
}

static int la9310_init(void)
{
    int rc;

    la9310_reenumerate_wq = alloc_ordered_workqueue("la9310_reenumerate", 0);
    if (!la9310_reenumerate_wq)
        return -ENOMEM;
    rc = la9310uart_init();
    if (rc)
        destroy_workqueue(la9310_reenumerate_wq);
    return rc;
}

/* Runs after the PCI driver is unregistered, so no new work is queued */
static void la9310_exit(void)
{
    destroy_workqueue(la9310_reenumerate_wq);
    la9310uart_exit();
}

const struct limepcie_backend la9310_backend = {
    .name = "la9310",
    .type = LIMEPCIE_BACKEND_LA9310,
    .init = la9310_init,
    .exit = la9310_exit,
    .probe = la9310_probe,
    .remove = la9310_remove,
    .release = la9310_release,
    .events_reinit = la9310_backend_events_reinit,
    .uart_enable = la9310_backend_uart_enable,
};
