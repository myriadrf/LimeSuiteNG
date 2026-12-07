/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LIMEPCIE_CONTIG_HEAP_H
#define LIMEPCIE_CONTIG_HEAP_H

/*
 * The dma-buf heaps of physically contiguous host memory that user space takes the devices' DMA buffers from
 * (limepcie.h): /dev/limepcie_dma_heap/contiguous-cached and contiguous-uncached (core/limepcie_heap.h). They are common
 * to all devices and exist as long as the module is loaded.
 */

/* Module init: adds the heaps */
int limepcie_contig_heaps_init(void);
/* Module exit: removes them */
void limepcie_contig_heaps_exit(void);

#endif /* LIMEPCIE_CONTIG_HEAP_H */
