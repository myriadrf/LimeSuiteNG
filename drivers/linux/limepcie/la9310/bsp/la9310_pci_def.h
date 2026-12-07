/* SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
 * Copyright 2017-2024 NXP
 */

#ifndef __LA9310_PCI_DEF_H__
#define __LA9310_PCI_DEF_H__

/* The parts of the M4 firmware's la9310_pci_def.h (FW/arm-m4/la9310/la9310_pci_def.h) that the driver uses, plus the
 * driver's outbound slots. liblimesuiteng has its own copy of the parts it uses, src/chips/LA9310/la9310_pci_def.h. */

#define PCI_DEVICE_ID_LA9310 0x1c10
#define PCI_DEVICE_ID_LA9310_DISABLE_CIP 0x1c12

/* Synopsis specific PCIE configuration registers */
#define PCIE_ATU_VIEWPORT 0x900
#define PCIE_ATU_REGION_OUTBOUND (0x0 << 31)
#define PCIE_ATU_CR1 0x904
#define PCIE_ATU_TYPE_MEM (0x0 << 0)
#define PCIE_ATU_CR2 0x908
#define PCIE_ATU_ENABLE (0x1 << 31)
#define PCIE_ATU_LOWER_BASE 0x90C
#define PCIE_ATU_UPPER_BASE 0x910
#define PCIE_ATU_LIMIT 0x914
#define PCIE_ATU_LOWER_TARGET 0x918
#define PCIE_ATU_UPPER_TARGET 0x91C

/* MSIs Registers */
#define PCIE_MSI_BASE 0x50
#define PCIE_MSI_MSG_ADDR_OFF 0x54
#define PCIE_MSI_MSG_DATA_OFF 0x5c

#define PCIE_RHOM_DBI_BASE 0x3400000

#define PCIE_MSI_OB_SIZE (4 * 1024) /* 4K */
/* The iATU outbound region that maps the host's MSI page */
#define LA9310_MSI_OUTBOUND_WIN 0
#define LA9310_MSI_MAX_CNT 8

/* LA9310 NIC-301's PCIe MSI allocation which iATU outbound region LA9310_MSI_OUTBOUND_WIN maps to the host's MSI page. */
#define LA9310_EP_TOHOST_MSI_PHY_ADDR 0x5FFF0000
/* PCIe outbound window base address for host memory */
#define PCI_OUTBOUND_WINDOW_BASE_ADDR 0xA0000000
/* The outbound address space for host DMA memory, 0xA000_0000 - 0xDFFF_FFFF, which the iATU outbound regions other
 * than LA9310_MSI_OUTBOUND_WIN map to host memory. The driver gives every one of them a slot of
 * LA9310_EP_OUTBOUND_SLOT_SIZE. */
#define LA9310_EP_OUTBOUND_SIZE 0x40000000
#define LA9310_EP_OUTBOUND_SLOT_SIZE 0x10000000
#define LA9310_EP_OUTBOUND_SLOT_COUNT (LA9310_EP_OUTBOUND_SIZE / LA9310_EP_OUTBOUND_SLOT_SIZE)

#endif /* __LA9310_PCI_DEF_H__ */
