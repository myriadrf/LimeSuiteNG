/* SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
 * Copyright 2017-2018, 2021-2024 NXP
 */
#ifndef __LA9310_BASE_H__
#define __LA9310_BASE_H__

#include "core/limepcie_device.h"
#include "core/limepcie_dma.h"
#include "la9310/bsp/la9310_host_if.h"
#include "la9310/la9310_events.h"
#include "la9310/la9310_ioctl.h"

/**
 *  LA9310 mem resource types
 *  NOTE:XXX: Bar resources should be defined
 *  before LA9310_MEM_RESOURCE_BAR_END. these resources
 *  are stored in la9310_dev->mem_resources
 *  NOTE:XXX: DMA BUF regions must be defined
 *  after LA9310_MEM_RESOURCE_BARD_END. these
 *  regions are stored in la9310_dev->dma_info
 */
enum la9310_mem_resource_t {
    LA9310_MEM_RESOURCE_CCSR = 0,
    LA9310_MEM_RESOURCE_TCML,
    LA9310_MEM_RESOURCE_TCMU,
    LA9310_MEM_RESOURCE_BAR_END,
};

/* A BAR */
struct la9310_mem_resource_info {
    phys_addr_t phys_addr;
    u8 __iomem* vaddr;
    size_t size;
};

struct la9310_ccsr_dcr {
    u32 porsr1; /* POR status 1 */
    u32 porsr2; /* POR status 2 */
    u8 res_008[0x70 - 0x08];
    u32 devdisr1; /* Device disable control 1 */
    u32 devdisr2; /* Device disable control 2 */
    u32 devdisr3; /* Device disable control 3 */
    u32 devdisr4; /* Device disable control 4 */
    u32 devdisr5; /* Device disable control 5 */
    u8 res_084[0x94 - 0x84];
    u32 coredisr; /* core disable register */
    u8 res_098[0xa4 - 0x98];
    u32 svr; /* System version */
    u8 res_0a8[0x200 - 0xa8];
    /*
     * Scratch Read/Write, The host and the M4 firmware use them to communicate (only 2 is the driver's, the names of
     * the others are in liblimesuiteng's copy of la9310_host_if.h):
     *   0      LA9310 ROM/bootloader error code
     *   1      LA9310_BOOT_HSHAKE_SCRATCH_REG: boot handshake state (enum la9310_boot_fsm)
     *   2      LA9310_SCRATCH_MSI_EVENTS_ADDR: M4 address of struct la9310_msi_events for events reporting
     *   3      LA9310_SCRATCH_HIF_TABLE_ADDR: M4 address of the host interface table (struct la9310_hif_entry[])
     *   4      LA9310_SCRATCH_LEGACY_HIF_SIZE: sizeof(struct la9310_legacy_hif), for software that predates the table
     *   5-30   unused
     *   31     M4 address of the VSPA debug proxy
     * The M4 bootloader clears 0-8 and 31 when the M4 firmware is reloaded.
     */
    u32 scratchrw[32];
    u8 res_280[0x300 - 0x280];
    u32 scratchw1r[4]; /* Scratch Read (Write once) */
    u8 res_858[0xbfc - 0x310];
};

/* An iATU outbound region (la9310_ioctl.h) */
struct la9310_outbound_region {
    u32 device_addr; /* where it starts in the LA9310's address space */
    u32 max_size; /* 0: not available to user space */
    bool driver; /* used by the driver (MSI) */
    struct limepcie_file* owner; /* the file that mapped buf */
    struct pid* owner_pid;
    struct limepcie_dma_buf* buf; /* the owner's attachment of the mapped dma-buf, NULL if none */
};

/**
 * struct la9310_dev - The LA9310 device private structure (limepcie_device.priv)
 *
 * The LA9310 reaches host memory through its iATU outbound regions: the MSI region, and the dma-bufs that user space
 * maps (la9310_ioctl.h). atu_lock serializes the iATU accesses (they go through the viewport register) and protects
 * outbound[].
 */
struct la9310_dev {
    struct limepcie_device* ldev;
    struct pci_dev* pdev;
    struct device* dev;
    struct la9310_mem_resource_info mem_resources[LA9310_MEM_RESOURCE_BAR_END];
    bool regions_requested;
    struct platform_device* uart;
    struct la9310_events events;
    bool rcw_done; // sticky: RCW_COMPLETION_DONE stays set until the device is power cycled
    struct mutex atu_lock;
    u32 outbound_count; /* the iATU's outbound regions, at most LA9310_OUTBOUND_REGION_MAX */
    struct la9310_outbound_region outbound[LA9310_OUTBOUND_REGION_MAX];
};

static inline struct la9310_dev* to_la9310(struct limepcie_device* ldev)
{
    return ldev->priv;
}

int la9310_map_mem_resources(struct la9310_dev* la9310_dev);
void la9310_unmap_mem_resources(struct la9310_dev* la9310_dev);
/* True if the IOMMU sends ATS invalidations that the LA9310 doesn't answer: its DMA memory must not be unmapped */
bool la9310_ats_check(struct la9310_dev* la9310_dev);
int la9310_base_probe(struct la9310_dev* la9310_dev);
void la9310_base_remove(struct la9310_dev* la9310_dev);

/* The device node's file operations (la9310_ioctl.c) */
extern const struct limepcie_cdev_ops la9310_control_ops;
/* Adds the BARs as the device's memory resources (la9310_ioctl.c) */
int la9310_resources_add(struct la9310_dev* la9310_dev);
/* Registers or unregisters the UART, the backend's uart_enable() */
int la9310_uart_enable(struct la9310_dev* la9310_dev, bool enable);

/* The outbound regions' ioctls (la9310_ioctl.h), the structures are in kernel memory */
int la9310_outbound_info(struct la9310_dev* la9310_dev, struct la9310_outbound_info* info);
int la9310_outbound_map(struct la9310_dev* la9310_dev, struct limepcie_file* file, struct la9310_outbound_map* req);
int la9310_outbound_unmap(struct la9310_dev* la9310_dev, struct limepcie_file* file, u32 region);
/* Unmaps what the file has mapped, the file is being closed. Also called on a dead device, it doesn't touch the
 * hardware then. */
void la9310_outbound_file_release(struct la9310_dev* la9310_dev, struct limepcie_file* file);

void la9310_set_host_ready(struct la9310_dev* la9310_dev, u32 set_bit);

void* endpoint_pa_to_va(struct la9310_dev* la9310_dev, uint32_t ep_pa);

// RCW completion register in CCSR (BAR0). Until RCW_COMPLETION_DONE is set, accessing VSPA registers or VSPA memory reboots the host.
#define RCW_COMPLETIONR_ADDR (0x1E60000 + 0x104)
#define RCW_COMPLETION_DONE 0x1
bool la9310_rcw_completed(struct la9310_dev* la9310_dev);

// VSPA DMEM window inside BAR2 (endpoint 0x20400000 - 0x207FFFFF), LA9310_BAR2_VSPA_OFFSET/SIZE in la9310_ioctl.h. The
// rest of BAR2 (TCM) is safe to access before RCW completion.

// true if BAR2 byte range [offset, offset + len) overlaps the VSPA DMEM window
static inline bool la9310_bar2_overlaps_vspa(unsigned long offset, unsigned long len)
{
    return offset < LA9310_BAR2_VSPA_OFFSET + LA9310_BAR2_VSPA_SIZE && offset + len > LA9310_BAR2_VSPA_OFFSET;
}
#endif
