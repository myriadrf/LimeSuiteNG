/* SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
 * Copyright 2017-2024 NXP
 */

#ifndef LIME_LA9310_PCI_DEF_H
#define LIME_LA9310_PCI_DEF_H

// Copy of the M4 firmware's la9310_pci_def.h (FW/arm-m4/la9310/la9310_pci_def.h), the parts that liblimesuiteng uses.
// The limepcie driver has its own copy of the parts that it uses.

/* PCIe controller's DBI registers in CCSR (BAR0) */
#define PCIE_RHOM_DBI_BASE 0x3400000

#define AMBA_ERROR_RESPONSE_DEFAULT_OFF 0x8D0
#define AMBA_ERROR_RESPONSE_DEFAULT_VALUE 0x9401

/* PCIe outbound window base address for host memory */
#define PCI_OUTBOUND_WINDOW_BASE_ADDR 0xA0000000

#endif // LIME_LA9310_PCI_DEF_H
