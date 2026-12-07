// SPDX-License-Identifier: GPL-2.0
/*
 * The heaps of physically contiguous host memory (core/limepcie_contig_heap.h, limepcie.h):
 *
 *  /dev/limepcie_dma_heap/contiguous-cached    cacheable memory for bulk data, user space syncs it around CPU accesses
 *                                              (DMA_BUF_IOCTL_SYNC, or LIMEPCIE_IOCTL_DMA_SYNC_* for a part of it)
 *  /dev/limepcie_dma_heap/contiguous-uncached  mapped uncached where the host's DMA isn't cache coherent, needs no
 *                                              syncing
 *
 * Every buffer is physically contiguous, so a device reaches it as one range (an LA9310 outbound region maps a single
 * range). The buffers are allocated from the page allocator when user space asks for them and freed when their dma-buf
 * is released, so a buffer is at most as large as the page allocator's largest allocation (4 MiB with 4 KiB pages).
 * The dma-bufs hold the module (dma_buf_export()).
 */
#include "core/limepcie_contig_heap.h"

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/gfp.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include "limepcie.h"
#include "core/limepcie_heap.h"

/* The largest piece of contiguous memory: MAX_ORDER became inclusive in 6.4 and MAX_PAGE_ORDER in 6.8 */
#if defined(MAX_PAGE_ORDER)
    #define LIMEPCIE_HEAP_MAX_ORDER MAX_PAGE_ORDER
#else
    #define LIMEPCIE_HEAP_MAX_ORDER (MAX_ORDER - 1)
#endif
#define LIMEPCIE_HEAP_MAX_BUFFER (PAGE_SIZE << LIMEPCIE_HEAP_MAX_ORDER)

/* Hosts whose DMA isn't cache coherent need cache maintenance, and map the uncached heap uncached */
#if defined(CONFIG_ARCH_HAS_SYNC_DMA_FOR_DEVICE) || defined(CONFIG_ARCH_HAS_SYNC_DMA_FOR_CPU)
    #define LIMEPCIE_HEAP_NONCOHERENT_DMA 1
#else
    #define LIMEPCIE_HEAP_NONCOHERENT_DMA 0
#endif

struct limepcie_contig_heap {
    const char *name; /* LIMEPCIE_DMA_HEAP_*, also the dma-bufs' exporter name */
    bool cached;
    struct limepcie_heap *heap; /* the device node, while the module is loaded */
};

static struct limepcie_contig_heap limepcie_contig_heaps[] = {
    {.name = LIMEPCIE_DMA_HEAP_CACHED, .cached = true},
    {.name = LIMEPCIE_DMA_HEAP_UNCACHED, .cached = false},
};

struct limepcie_heap_buffer {
    const struct limepcie_contig_heap *heap;
    void *vaddr; /* linear map address of the first byte, the memory is physically contiguous */
    size_t size;
    struct mutex lock; /* protects attachments */
    struct list_head attachments;
};

struct limepcie_heap_attachment {
    struct device *dev;
    struct sg_table table;
    struct list_head node;
    bool mapped;
};

static int limepcie_heap_attach(struct dma_buf *dmabuf, struct dma_buf_attachment *attachment)
{
    struct limepcie_heap_buffer *buffer = dmabuf->priv;
    struct limepcie_heap_attachment *a;
    int rc;

    a = kzalloc(sizeof(*a), GFP_KERNEL);
    if (!a)
        return -ENOMEM;
    rc = sg_alloc_table(&a->table, 1, GFP_KERNEL);
    if (rc)
    {
        kfree(a);
        return rc;
    }
    sg_set_page(a->table.sgl, virt_to_page(buffer->vaddr), buffer->size, 0);
    a->dev = attachment->dev;
    INIT_LIST_HEAD(&a->node);
    attachment->priv = a;

    mutex_lock(&buffer->lock);
    list_add(&a->node, &buffer->attachments);
    mutex_unlock(&buffer->lock);
    return 0;
}

static void limepcie_heap_detach(struct dma_buf *dmabuf, struct dma_buf_attachment *attachment)
{
    struct limepcie_heap_buffer *buffer = dmabuf->priv;
    struct limepcie_heap_attachment *a = attachment->priv;

    mutex_lock(&buffer->lock);
    list_del(&a->node);
    mutex_unlock(&buffer->lock);
    sg_free_table(&a->table);
    kfree(a);
}

/* Uncached memory needs no cache maintenance when it's mapped for a device */
static unsigned long limepcie_heap_map_attrs(const struct limepcie_heap_buffer *buffer)
{
    return buffer->heap->cached ? 0 : DMA_ATTR_SKIP_CPU_SYNC;
}

static struct sg_table *limepcie_heap_map_dma_buf(struct dma_buf_attachment *attachment, enum dma_data_direction direction)
{
    struct limepcie_heap_buffer *buffer = attachment->dmabuf->priv;
    struct limepcie_heap_attachment *a = attachment->priv;
    int rc;

    rc = dma_map_sgtable(attachment->dev, &a->table, direction, limepcie_heap_map_attrs(buffer));
    if (rc)
        return ERR_PTR(rc);
    mutex_lock(&buffer->lock);
    a->mapped = true;
    mutex_unlock(&buffer->lock);
    return &a->table;
}

static void limepcie_heap_unmap_dma_buf(
    struct dma_buf_attachment *attachment, struct sg_table *table, enum dma_data_direction direction)
{
    struct limepcie_heap_buffer *buffer = attachment->dmabuf->priv;
    struct limepcie_heap_attachment *a = attachment->priv;

    mutex_lock(&buffer->lock);
    a->mapped = false;
    mutex_unlock(&buffer->lock);
    dma_unmap_sgtable(attachment->dev, table, direction, limepcie_heap_map_attrs(buffer));
}

/* DMA_BUF_IOCTL_SYNC: the whole buffer, for every device that has it mapped */
static int limepcie_heap_sync(struct dma_buf *dmabuf, enum dma_data_direction direction, bool for_cpu)
{
    struct limepcie_heap_buffer *buffer = dmabuf->priv;
    struct limepcie_heap_attachment *a;

    if (!buffer->heap->cached)
        return 0;

    mutex_lock(&buffer->lock);
    list_for_each_entry(a, &buffer->attachments, node)
    {
        if (!a->mapped)
            continue;
        if (for_cpu)
            dma_sync_sgtable_for_cpu(a->dev, &a->table, direction);
        else
            dma_sync_sgtable_for_device(a->dev, &a->table, direction);
    }
    mutex_unlock(&buffer->lock);
    return 0;
}

static int limepcie_heap_begin_cpu_access(struct dma_buf *dmabuf, enum dma_data_direction direction)
{
    return limepcie_heap_sync(dmabuf, direction, true);
}

static int limepcie_heap_end_cpu_access(struct dma_buf *dmabuf, enum dma_data_direction direction)
{
    return limepcie_heap_sync(dmabuf, direction, false);
}

static int limepcie_heap_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
    struct limepcie_heap_buffer *buffer = dmabuf->priv;
    const unsigned long size = vma->vm_end - vma->vm_start;

    /* A private mapping would turn into a copy on write, that the devices don't see */
    if (!(vma->vm_flags & VM_SHARED))
        return -EINVAL;
    /* The dma-buf core checks this too */
    if (vma->vm_pgoff > (buffer->size >> PAGE_SHIFT) || size > buffer->size - (vma->vm_pgoff << PAGE_SHIFT))
        return -EINVAL;

#if LIMEPCIE_HEAP_NONCOHERENT_DMA
    if (!buffer->heap->cached)
        vma->vm_page_prot = pgprot_dmacoherent(vma->vm_page_prot);
#endif
    return remap_pfn_range(vma, vma->vm_start, PHYS_PFN(virt_to_phys(buffer->vaddr)) + vma->vm_pgoff, size, vma->vm_page_prot);
}

static void limepcie_heap_buffer_free(struct limepcie_heap_buffer *buffer)
{
    free_pages_exact(buffer->vaddr, buffer->size);
    mutex_destroy(&buffer->lock);
    kfree(buffer);
}

static void limepcie_heap_release(struct dma_buf *dmabuf)
{
    limepcie_heap_buffer_free(dmabuf->priv);
}

static const struct dma_buf_ops limepcie_heap_buf_ops = {
    .attach = limepcie_heap_attach,
    .detach = limepcie_heap_detach,
    .map_dma_buf = limepcie_heap_map_dma_buf,
    .unmap_dma_buf = limepcie_heap_unmap_dma_buf,
    .begin_cpu_access = limepcie_heap_begin_cpu_access,
    .end_cpu_access = limepcie_heap_end_cpu_access,
    .mmap = limepcie_heap_mmap,
    .release = limepcie_heap_release,
};

/*
 * The new buffer is zeroed through the cacheable linear map. Uncached memory is accessed only through uncached
 * mappings, so on hosts whose DMA isn't coherent its cache lines are written back and invalidated now: a dirty line,
 * from the zeroing or from the memory's previous user, would otherwise be written back later over what the device or
 * an uncached mapping has written. Cached buffers get their maintenance when a device maps them. dev has no DMA
 * translation, so mapping it only does the cache maintenance.
 */
static int limepcie_heap_buffer_clean(struct limepcie_heap_buffer *buffer, struct device *dev)
{
#if LIMEPCIE_HEAP_NONCOHERENT_DMA
    dma_addr_t addr;

    if (buffer->heap->cached)
        return 0;
    addr = dma_map_page(dev, virt_to_page(buffer->vaddr), 0, buffer->size, DMA_BIDIRECTIONAL);
    if (dma_mapping_error(dev, addr))
        return -ENOMEM;
    dma_unmap_page(dev, addr, buffer->size, DMA_BIDIRECTIONAL);
#endif
    return 0;
}

/* struct dma_heap_ops.allocate */
static struct dma_buf *limepcie_contig_heap_allocate(struct limepcie_heap *node, unsigned long len, u32 fd_flags, u64 heap_flags)
{
    const struct limepcie_contig_heap *heap = limepcie_heap_get_drvdata(node);
    DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
    struct limepcie_heap_buffer *buffer;
    struct dma_buf *dmabuf;
    const size_t size = PAGE_ALIGN(len);
    int rc;

    if (size == 0 || size > LIMEPCIE_HEAP_MAX_BUFFER)
        return ERR_PTR(-EINVAL);

    buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
    if (!buffer)
        return ERR_PTR(-ENOMEM);
    buffer->heap = heap;
    buffer->size = size;
    mutex_init(&buffer->lock);
    INIT_LIST_HEAD(&buffer->attachments);

    buffer->vaddr = alloc_pages_exact(size, GFP_KERNEL | __GFP_NOWARN | __GFP_RETRY_MAYFAIL);
    if (!buffer->vaddr)
    {
        mutex_destroy(&buffer->lock);
        kfree(buffer);
        return ERR_PTR(-ENOMEM);
    }

    memset(buffer->vaddr, 0, size);
    rc = limepcie_heap_buffer_clean(buffer, limepcie_heap_get_dev(node));
    if (rc)
        goto free;

    exp_info.exp_name = heap->name;
    exp_info.ops = &limepcie_heap_buf_ops;
    exp_info.size = size;
    exp_info.flags = fd_flags;
    exp_info.priv = buffer;
    dmabuf = dma_buf_export(&exp_info);
    if (IS_ERR(dmabuf))
    {
        rc = PTR_ERR(dmabuf);
        goto free;
    }
    return dmabuf;

free:
    limepcie_heap_buffer_free(buffer);
    return ERR_PTR(rc);
}

static const struct limepcie_heap_ops limepcie_contig_heap_ops = {
    .allocate = limepcie_contig_heap_allocate,
};

void limepcie_contig_heaps_exit(void)
{
    for (int i = ARRAY_SIZE(limepcie_contig_heaps) - 1; i >= 0; --i)
    {
        struct limepcie_contig_heap *heap = &limepcie_contig_heaps[i];

        if (!heap->heap)
            continue;
        limepcie_heap_remove(heap->heap);
        heap->heap = NULL;
    }
}

int limepcie_contig_heaps_init(void)
{
    for (int i = 0; i < ARRAY_SIZE(limepcie_contig_heaps); ++i)
    {
        struct limepcie_contig_heap *heap = &limepcie_contig_heaps[i];
        const struct limepcie_heap_export_info exp_info = {
            .name = heap->name,
            .ops = &limepcie_contig_heap_ops,
            .priv = heap,
        };

        heap->heap = limepcie_heap_add(&exp_info);
        if (IS_ERR(heap->heap))
        {
            const int rc = PTR_ERR(heap->heap);

            heap->heap = NULL;
            pr_err("limepcie: failed to add the %s heap (%i)\n", heap->name, rc);
            limepcie_contig_heaps_exit();
            return rc;
        }
    }
    pr_info("limepcie: /dev/limepcie_dma_heap/{%s,%s}, buffers of up to %lu bytes\n",
        LIMEPCIE_DMA_HEAP_CACHED,
        LIMEPCIE_DMA_HEAP_UNCACHED,
        (unsigned long)LIMEPCIE_HEAP_MAX_BUFFER);
    return 0;
}
