/* SPDX-License-Identifier: (BSD-3-Clause OR GPL-2.0)
 * Copyright 2017, 2021-2024 NXP
 */

#ifndef LA9310_PCI_H
#define LA9310_PCI_H

#include <linux/pci.h>

#include "core/limepcie_device.h"

#define PCIE_ABSERR 0x8d0
#define PCIE_ABSERR_SETTING 0x9401

#define PCI_VENDOR_ID_LIMEMICROSYSTEMS 0x2058
#define PCI_DEVICE_ID_LIMESDR_MICRO 0x001D
#define PCI_DEVICE_ID_LA9310 0x1c10
#define PCI_DEVICE_ID_LA9310_DISABLE_CIP 0x1c12

// clang-format off
#define LA9310_PCI_DEVICE(vendor, device) { PCI_DEVICE(vendor, device), .driver_data = (kernel_ulong_t)&la9310_backend }

#define LA9310_PCI_DEVICE_IDS \
    LA9310_PCI_DEVICE(PCI_VENDOR_ID_FREESCALE, PCI_DEVICE_ID_LA9310), \
    LA9310_PCI_DEVICE(PCI_VENDOR_ID_FREESCALE, PCI_DEVICE_ID_LA9310_DISABLE_CIP), \
    LA9310_PCI_DEVICE(PCI_VENDOR_ID_LIMEMICROSYSTEMS, PCI_DEVICE_ID_LIMESDR_MICRO)
// clang-format on

#endif
