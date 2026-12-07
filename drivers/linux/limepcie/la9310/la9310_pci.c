// SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
/* The limepcie driver's backend for LA9310 based boards (LimeSDR-Micro) */

// #define DEBUG

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/slab.h>

#include "la9310/bsp/la9310_pci_def.h"
#include "la9310/la9310_base.h"
#include "la9310/la9310_pci.h"
#include "la9310/la9310_uart.h"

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
    return la9310uart_init();
}

static void la9310_exit(void)
{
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
