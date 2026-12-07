// SPDX-License-Identifier: GPL-2.0
#include <linux/dma-mapping.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/slab.h>

#include "version.h"
#include "core/limepcie_device.h"
#include "core/limepcie_contig_heap.h"
#include "core/limepcie_dma.h"
#include "core/limepcie_heap.h"
#include "core/limepcie_uart.h"

#include "litepcie/litepcie.h"
#include "la9310/la9310_pci.h"
#include "litepcie/litepcie_ioctl.h"
#include "la9310/la9310_ioctl.h"

/* .compat_ioctl hands 32 bit user space's structures to the same code (limepcie.h): a 64 bit field must be 8 byte aligned
 * and every structure that has one a multiple of 8 bytes, as i386 aligns them to 4 bytes only. */
#define LIMEPCIE_UAPI_U64(type, field) static_assert(offsetof(struct type, field) % 8 == 0 && sizeof(struct type) % 8 == 0)
LIMEPCIE_UAPI_U64(limepcie_resource_info, size);
LIMEPCIE_UAPI_U64(limepcie_resource_info, mmap_offset);
LIMEPCIE_UAPI_U64(limepcie_resource_rw, offset);
LIMEPCIE_UAPI_U64(limepcie_dmabuf_attach, host_bus);
LIMEPCIE_UAPI_U64(limepcie_dmabuf_attach, size);
LIMEPCIE_UAPI_U64(limepcie_dma_range, host_bus);
LIMEPCIE_UAPI_U64(limepcie_dma_range, size);
static_assert(sizeof(struct limepcie_claim) == 20);
static_assert(sizeof(struct limepcie_device_info) == 88);
static_assert(sizeof(struct limepcie_event_mask) == 16);
static_assert(sizeof(struct limepcie_event_wait) == 16);
static_assert(sizeof(struct litepcie_dma_info) == 32);
static_assert(sizeof(struct litepcie_dma_claim) == 32);
LIMEPCIE_UAPI_U64(la9310_outbound_info, device_addr);
LIMEPCIE_UAPI_U64(la9310_outbound_info, max_size);
LIMEPCIE_UAPI_U64(la9310_outbound_info, size);
LIMEPCIE_UAPI_U64(la9310_outbound_map, device_addr);
LIMEPCIE_UAPI_U64(la9310_outbound_map, host_bus);
LIMEPCIE_UAPI_U64(la9310_outbound_map, size);
#undef LIMEPCIE_UAPI_U64

MODULE_INFO(version, LIMEPCIE_VERSION);
MODULE_INFO(githash, LIMEPCIE_GIT_HASH);
MODULE_AUTHOR("Lime Microsystems");
MODULE_DESCRIPTION("PCIe driver for LimeSDR devices");
MODULE_LICENSE("GPL");

static DEFINE_IDA(limepcie_instance_ida);

static const struct limepcie_backend *const limepcie_backends[] = {
    &litepcie_backend,
    &la9310_backend,
};

/* driver_data of each entry is its struct limepcie_backend */
static const struct pci_device_id limepcie_pci_ids[] = {
    LITEPCIE_PCI_DEVICE_IDS,
    LA9310_PCI_DEVICE_IDS,
    {0},
};
MODULE_DEVICE_TABLE(pci, limepcie_pci_ids);

static void limepcie_device_release(struct kref *ref)
{
    struct limepcie_device *ldev = container_of(ref, struct limepcie_device, ref);

    if (ldev->backend->release)
        ldev->backend->release(ldev);
    limepcie_events_destroy(ldev);
    mutex_destroy(&ldev->uart_lock);
    cleanup_srcu_struct(&ldev->srcu);
    if (ldev->instance >= 0)
        ida_free(&limepcie_instance_ida, ldev->instance);
    put_device(ldev->dev);
    kfree(ldev);
}

struct limepcie_device *limepcie_device_get(struct limepcie_device *ldev)
{
    kref_get(&ldev->ref);
    return ldev;
}

void limepcie_device_put(struct limepcie_device *ldev)
{
    kref_put(&ldev->ref, limepcie_device_release);
}

/* Sets the mask and, if map_check, checks that buffers can be mapped within it */
static int limepcie_try_dma_mask(struct device *dev, unsigned int bit_count, bool map_check)
{
    const u64 mask = DMA_BIT_MASK(bit_count);
    dma_addr_t bus;
    void *buffer;
    int rc;

    rc = dma_set_mask_and_coherent(dev, mask);
    if (rc)
    {
        dev_warn(dev, "Failed dma_set_mask_and_coherent %ubit\n", bit_count);
        return rc;
    }
    if (!map_check)
        return 0;

    buffer = kmalloc(PAGE_SIZE, GFP_KERNEL);
    if (!buffer)
        return -ENOMEM;
    bus = dma_map_single(dev, buffer, PAGE_SIZE, DMA_FROM_DEVICE);
    if (dma_mapping_error(dev, bus))
    {
        dev_err(dev, "%ubit DMA mask: dma_map_single failed\n", bit_count);
        kfree(buffer);
        return -EIO;
    }
    rc = (bus & ~mask) ? -ERANGE : 0;
    if (rc)
        dev_err(dev, "%ubit DMA mask: bus address 0x%llx is outside of the mask\n", bit_count, (u64)bus);
    dma_unmap_single(dev, bus, PAGE_SIZE, DMA_FROM_DEVICE);
    kfree(buffer);
    return rc;
}

int limepcie_set_dma_mask(struct device *dev, const unsigned int *bit_counts, int count, bool map_check)
{
    dev_dbg(dev, "dma_get_required_mask: %llx\n", dma_get_required_mask(dev));
    for (int i = 0; i < count; ++i)
    {
        if (limepcie_try_dma_mask(dev, bit_counts[i], map_check) == 0)
        {
            dev_info(dev, "using %ubit DMA mask\n", bit_counts[i]);
            return 0;
        }
    }
    dev_err(dev, "Failed to set a DMA mask\n");
    return -EIO;
}

static int limepcie_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
    const struct limepcie_backend *backend = (const struct limepcie_backend *)id->driver_data;
    struct limepcie_device *ldev;
    int rc;

    dev_info(&pdev->dev, "[probe] vid:%04X pid:%04X, %s backend\n", id->vendor, id->device, backend->name);

    ldev = kzalloc(sizeof(*ldev), GFP_KERNEL);
    if (!ldev)
        return -ENOMEM;
    rc = init_srcu_struct(&ldev->srcu);
    if (rc)
    {
        kfree(ldev);
        return rc;
    }
    kref_init(&ldev->ref);
    ldev->pdev = pdev;
    ldev->dev = get_device(&pdev->dev);
    ldev->backend = backend;
    mutex_init(&ldev->uart_lock);
    limepcie_events_init(ldev);
    limepcie_claims_init(ldev);

    ldev->instance = ida_alloc(&limepcie_instance_ida, GFP_KERNEL);
    if (ldev->instance < 0)
    {
        rc = ldev->instance;
        goto fail;
    }
    snprintf(ldev->name, sizeof(ldev->name), LIMEPCIE_DRIVER_NAME "%d", ldev->instance);

    pci_set_drvdata(pdev, ldev);
    rc = backend->probe(ldev, id);
    if (rc)
    {
        dev_err(&pdev->dev, "%s probe failed (%i)\n", backend->name, rc);
        pci_set_drvdata(pdev, NULL);
        WRITE_ONCE(ldev->dying, true);
        WRITE_ONCE(ldev->dead, true);
        synchronize_srcu(&ldev->srcu);
        limepcie_cdev_destroy(ldev);
        goto fail;
    }
    return 0;

fail:
    limepcie_device_put(ldev);
    return rc;
}

static void limepcie_pci_remove(struct pci_dev *pdev)
{
    struct limepcie_device *ldev = pci_get_drvdata(pdev);

    dev_info(&pdev->dev, "[remove] vid:%04X pid:%04X\n", pdev->vendor, pdev->device);

    WRITE_ONCE(ldev->dying, true);
    limepcie_events_unplug(ldev);
    limepcie_claims_unplug(ldev);
    if (ldev->backend->unplug)
        ldev->backend->unplug(ldev);

    /* Waits for the file operations in progress, the ones that follow see the device dead */
    WRITE_ONCE(ldev->dead, true);
    synchronize_srcu(&ldev->srcu);
    ldev->backend->remove(ldev);

    limepcie_cdev_destroy(ldev);
    pci_set_drvdata(pdev, NULL);
    limepcie_device_put(ldev);
}

static pci_ers_result_t limepcie_error_detected(struct pci_dev *pdev, pci_channel_state_t state)
{
    switch (state)
    {
    case pci_channel_io_normal:
        dev_err(&pdev->dev, "PCI error detected, channel state: normal\n");
        break;
    case pci_channel_io_frozen:
        dev_err(&pdev->dev, "PCI error detected, channel state: frozen\n");
        break;
    case pci_channel_io_perm_failure:
        dev_err(&pdev->dev, "PCI error detected, channel state: dead\n");
        break;
    default:
        dev_err(&pdev->dev, "PCI error detected\n");
    }
    return PCI_ERS_RESULT_NONE;
}

static pci_ers_result_t limepcie_slot_reset(struct pci_dev *pdev)
{
    dev_err(&pdev->dev, "PCI slot reset\n");
    return PCI_ERS_RESULT_NONE;
}

static const struct pci_error_handlers limepcie_error_handlers = {
    .error_detected = limepcie_error_detected,
    .slot_reset = limepcie_slot_reset,
};

static struct pci_driver limepcie_pci_driver = {
    .name = LIMEPCIE_DRIVER_NAME,
    .id_table = limepcie_pci_ids,
    .probe = limepcie_pci_probe,
    .remove = limepcie_pci_remove,
    .err_handler = &limepcie_error_handlers,
};

static void limepcie_backends_exit(int count)
{
    while (count-- > 0)
    {
        if (limepcie_backends[count]->exit)
            limepcie_backends[count]->exit();
    }
}

static int __init limepcie_module_init(void)
{
    int initialized = 0;
    int rc;

    pr_info(LIMEPCIE_DRIVER_NAME ": v%s-g%s\n", LIMEPCIE_VERSION, LIMEPCIE_GIT_HASH);

    rc = limepcie_cdev_region_init();
    if (rc)
        return rc;
    rc = limepcie_heap_class_init();
    if (rc)
        goto fail_cdev;
    /* the heaps exist before any device node, for as long as the module is loaded */
    rc = limepcie_contig_heaps_init();
    if (rc)
        goto fail_heap_class;
    rc = limepcie_uart_init();
    if (rc)
    {
        pr_err(LIMEPCIE_DRIVER_NAME ": failed to register the UART driver (%i)\n", rc);
        goto fail_heaps;
    }

    for (; initialized < ARRAY_SIZE(limepcie_backends); ++initialized)
    {
        const struct limepcie_backend *backend = limepcie_backends[initialized];

        if (!backend->init)
            continue;
        rc = backend->init();
        if (rc)
        {
            pr_err(LIMEPCIE_DRIVER_NAME ": %s backend init failed (%i)\n", backend->name, rc);
            goto fail;
        }
    }

    rc = pci_register_driver(&limepcie_pci_driver);
    if (rc)
    {
        pr_err(LIMEPCIE_DRIVER_NAME ": failed to register the PCI driver (%i)\n", rc);
        goto fail;
    }
    return 0;

fail:
    limepcie_backends_exit(initialized);
    limepcie_uart_exit();
fail_heaps:
    limepcie_contig_heaps_exit();
fail_heap_class:
    limepcie_heap_class_exit();
fail_cdev:
    limepcie_cdev_region_exit();
    return rc;
}

static void __exit limepcie_module_exit(void)
{
    pci_unregister_driver(&limepcie_pci_driver);
    limepcie_backends_exit(ARRAY_SIZE(limepcie_backends));
    limepcie_uart_exit();
    limepcie_contig_heaps_exit();
    limepcie_heap_class_exit();
    limepcie_cdev_region_exit();
    ida_destroy(&limepcie_instance_ida);
    pr_info(LIMEPCIE_DRIVER_NAME ": exit\n");
}

module_init(limepcie_module_init);
module_exit(limepcie_module_exit);
