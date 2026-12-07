// SPDX-License-Identifier: BSD-2-Clause
/* The limepcie driver's backend for FPGA based boards with the LitePCIe core */

// #define DEBUG

#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pid.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/wait.h>

#include "core/limepcie_device.h"
#include "core/limepcie_dma.h"
#include "litepcie/litepcie.h"
#include "litepcie/litepcie_ioctl.h"
#include "litepcie/bsp/csr.h"
#include "litepcie/bsp/config.h"
#include "litepcie/boards.h"
#include "litepcie/limeuart.h"

/* User space runs the control packets itself, at the offsets that the interface gives */
static_assert(CSR_CNTRL_CNTRL_ADDR - CSR_BASE == LITEPCIE_CONTROL_CSR_OFFSET);
static_assert(CSR_CNTRL_CNTRL_SIZE * sizeof(uint32_t) == LITEPCIE_CONTROL_SIZE);
static_assert(CSR_CNTRL_NDMA_ADDR - CSR_BASE == LITEPCIE_CSR_DMA_CHANNELS_OFFSET);
#include "core/limepcie_uart.h"

#define LITEPCIE_IRQ_NAME "limepcie-litepcie"

#define EXPECTED_PCI_REVISION_ID 1

#define MAX_DMA_BUFFER_COUNT DMA_BUFFER_COUNT /* DMA engine descriptor table size */
#define MAX_DMA_CHANNEL_COUNT LITEPCIE_MAX_DMA_CHANNELS
#define MAX_UART_COUNT 8
#define LITEPCIE_MAX_TRANSFER_SIZE (DMA_IRQ_DISABLE - 1)

// #define DEBUG_CSR
// #define DEBUG_MSI
// #define DEBUG_REQUEST

struct litepcie_device;

struct deviceInfo {
    uint64_t serialNumber;
    uint32_t firmware;
    uint8_t boardId;
    uint8_t protocol;
    uint8_t hardwareVer;
    char devName[256];
};

/* One direction of a DMA channel. User space programs the engine through the CSR window, the driver only claims it,
 * delivers its interrupts as an event and stops it. */
struct litepcie_dma {
    struct litepcie_device *owner;
    struct mutex lock; /* claimed_by, owner_pid; stops */
    enum dma_data_direction direction;
    u8 id;
    u8 interrupt_vector_index; /* bit in the MSI enable/vector registers */
    u8 event; /* the event of the engine's interrupt, hwirq in litepcie_device.domain */
    wait_queue_head_t claim_wait; /* files waiting for the claim */

    struct limepcie_file *claimed_by; /* NULL if nobody has claimed the engine */
    struct pid *owner_pid; /* the process that claimed it */
    u32 csr_offset; /* the engine's register block, from the start of BAR0 */

    struct {
        uint32_t enable;
        uint32_t table_loop_prog_n;
        uint32_t table_loop_status;
        uint32_t table_flush;
    } csr_addr;
};

/* Per open file state, limepcie_file.priv */
struct litepcie_file {
    bool csr_mapped; /* the file has mapped the CSR window, it may have programmed any engine */
};

struct litepcie_trx {
    struct litepcie_dma to_device;
    struct litepcie_dma from_device;
    u8 index;
};

struct litepcie_device {
    struct limepcie_device *ldev;
    struct pci_dev *pdev;
    u8 __iomem *bar0_addr;
    resource_size_t bar0_phys;
    resource_size_t bar0_size;

    struct litepcie_trx *trx; /* trx_count entries */
    int trx_count;
    u32 entry_size_hint;

    /* The DMA engines' interrupts, an event each (core/limepcie_events.h): event 2 * channel is the channel's
     * TO_DEVICE engine, 2 * channel + 1 its FROM_DEVICE one. Masking an event's IRQ disables its MSI. */
    struct fwnode_handle *fwnode;
    struct irq_domain *domain;
    unsigned int event_virq[LIMEPCIE_EVENT_MAX_COUNT];
    unsigned int event_count;

    int irq_count;
    u32 irq_enabled_mask; /* MSI enable register, protected by irq_lock */
    raw_spinlock_t irq_lock; /* raw: taken by the event irq_chip callbacks */
    struct deviceInfo info;

    struct platform_device *uart[MAX_UART_COUNT];
    int uart_count;
};

static inline struct litepcie_device *to_litepcie(struct limepcie_device *ldev)
{
    return ldev->priv;
}

static const char *dma_dir_str(enum dma_data_direction direction)
{
    switch (direction)
    {
    case DMA_FROM_DEVICE:
        return "FROM_DEVICE";
    case DMA_TO_DEVICE:
        return "TO_DEVICE";
    default:
        return "NONE";
    }
}

static inline uint32_t litepcie_readl(struct litepcie_device *s, uint32_t addr)
{
    uint32_t val = readl(s->bar0_addr + addr - CSR_BASE);
#ifdef DEBUG_CSR
    dev_dbg(&s->pdev->dev, "csr_read: 0x%08x @ 0x%08x", val, addr);
#endif
    return val;
}

static inline void litepcie_writel(struct litepcie_device *s, uint32_t addr, uint32_t val)
{
#ifdef DEBUG_CSR
    dev_dbg(&s->pdev->dev, "csr_write: 0x%08x @ 0x%08x", val, addr);
#endif
    writel(val, s->bar0_addr + addr - CSR_BASE);
}

static int TestCSR(struct litepcie_device *s)
{
    const uint32_t testValue = 0xC0DEAA55;
    litepcie_writel(s, CSR_CNTRL_TEST_ADDR, testValue);
    uint32_t testReadback = litepcie_readl(s, CSR_CNTRL_TEST_ADDR);
    if (testReadback != testValue)
    {
        dev_err(&s->pdev->dev, "Test register failed. Written (0x%08X), read (0x%08X).\n", testValue, testReadback);
        return -EIO;
    }
    return 0;
}

static void litepcie_set_interrupt(struct litepcie_device *s, int irq_num, bool enable)
{
    unsigned long flags;

    raw_spin_lock_irqsave(&s->irq_lock, flags);
    if (enable)
        s->irq_enabled_mask |= BIT(irq_num);
    else
        s->irq_enabled_mask &= ~BIT(irq_num);
    litepcie_writel(s, CSR_PCIE_MSI_ENABLE_ADDR, s->irq_enabled_mask);
    raw_spin_unlock_irqrestore(&s->irq_lock, flags);
}

static void litepcie_dma_init(
    struct litepcie_dma *dma, struct litepcie_device *owner, uint8_t moduleIndex, enum dma_data_direction direction)
{
    dma->owner = owner;
    dma->id = moduleIndex;
    dma->direction = direction;
    dma->event = moduleIndex * 2 + (direction == DMA_FROM_DEVICE ? 1 : 0);
    mutex_init(&dma->lock);
    init_waitqueue_head(&dma->claim_wait);

    uint32_t base;
    switch (moduleIndex)
    {
#define CASE_DMA(x) \
    case x: { \
        base = CSR_PCIE_DMA##x##_BASE; \
        dma->interrupt_vector_index = \
            (direction == DMA_FROM_DEVICE) ? PCIE_DMA##x##_WRITER_INTERRUPT : PCIE_DMA##x##_READER_INTERRUPT; \
        break; \
    }

        CASE_DMA(7);
        CASE_DMA(6);
        CASE_DMA(5);
        CASE_DMA(4);
        CASE_DMA(3);
        CASE_DMA(2);
        CASE_DMA(1);
    default:
        CASE_DMA(0);
#undef CASE_DMA
    }

    /* The writer and reader register blocks have the same layout, LITEPCIE_DMA_REG_* */
    const uint32_t block = base + (direction == DMA_FROM_DEVICE ? PCIE_DMA_WRITER_ENABLE_OFFSET : PCIE_DMA_READER_ENABLE_OFFSET);
    dma->csr_offset = block - CSR_BASE;
    dma->csr_addr.enable = block + LITEPCIE_DMA_REG_ENABLE;
    dma->csr_addr.table_loop_prog_n = block + LITEPCIE_DMA_REG_LOOP_PROG_N;
    dma->csr_addr.table_loop_status = block + LITEPCIE_DMA_REG_LOOP_STATUS;
    dma->csr_addr.table_flush = block + LITEPCIE_DMA_REG_TABLE_FLUSH;
}

/* Stops the engine and empties its table, whoever has programmed it. Called with dma->lock held. */
static void litepcie_dma_stop(struct litepcie_dma *dma)
{
    struct litepcie_device *s = dma->owner;

    const uint32_t enabled = litepcie_readl(s, dma->csr_addr.enable);
    const uint32_t status = litepcie_readl(s, dma->csr_addr.table_loop_status);
    // Flush and stop DMA, a running engine gets time to finish its transfer
    litepcie_writel(s, dma->csr_addr.table_loop_prog_n, 0);
    litepcie_writel(s, dma->csr_addr.table_flush, 1);
    if (enabled & 1)
        usleep_range(1000, 2000);
    litepcie_writel(s, dma->csr_addr.enable, 0);
    litepcie_writel(s, dma->csr_addr.table_flush, 1);
    if (enabled & 1)
        dev_info(&s->pdev->dev,
            "DMA%i %s stop, loops: %u, index: %u\n",
            dma->id,
            dma_dir_str(dma->direction),
            status >> 16,
            status & 0xFFFF);
}

/* Called with dma->lock held */
static int litepcie_dma_claim(struct litepcie_dma *dma, struct limepcie_file *file)
{
    struct litepcie_device *s = dma->owner;

    if (dma->claimed_by)
        return dma->claimed_by == file ? 0 : -EBUSY;
    litepcie_dma_stop(dma); /* it might have been programmed by a file that didn't claim it */
    dma->owner_pid = get_pid(task_tgid(current));
    WRITE_ONCE(dma->claimed_by, file);
    dev_dbg(&s->pdev->dev, "DMA%i %s claimed, event %u\n", dma->id, dma_dir_str(dma->direction), dma->event);
    return 0;
}

/* Called with dma->lock held */
static void litepcie_dma_release(struct litepcie_dma *dma)
{
    litepcie_dma_stop(dma);
    WRITE_ONCE(dma->claimed_by, NULL);
    put_pid(dma->owner_pid);
    dma->owner_pid = NULL;
    wake_up_interruptible(&dma->claim_wait);
}

static struct litepcie_dma *litepcie_event_dma(struct litepcie_device *s, irq_hw_number_t hwirq)
{
    struct litepcie_trx *trx = &s->trx[hwirq / 2];

    return (hwirq & 1) ? &trx->from_device : &trx->to_device;
}

static void litepcie_event_mask(struct irq_data *d)
{
    struct litepcie_device *s = irq_data_get_irq_chip_data(d);

    litepcie_set_interrupt(s, litepcie_event_dma(s, irqd_to_hwirq(d))->interrupt_vector_index, false);
}

static void litepcie_event_unmask(struct irq_data *d)
{
    struct litepcie_device *s = irq_data_get_irq_chip_data(d);

    litepcie_set_interrupt(s, litepcie_event_dma(s, irqd_to_hwirq(d))->interrupt_vector_index, true);
}

static struct irq_chip litepcie_event_chip = {
    .name = "litepcie-dma",
    .irq_mask = litepcie_event_mask,
    .irq_unmask = litepcie_event_unmask,
    /* not lazy, disable_irq() stops the device from signalling the event */
    .irq_disable = litepcie_event_mask,
    .irq_enable = litepcie_event_unmask,
};

static int litepcie_event_domain_map(struct irq_domain *domain, unsigned int virq, irq_hw_number_t hwirq)
{
    irq_set_chip_data(virq, domain->host_data);
    irq_set_chip_and_handler(virq, &litepcie_event_chip, handle_simple_irq);
    irq_set_noprobe(virq);
    return 0;
}

static const struct irq_domain_ops litepcie_event_domain_ops = {
    .map = litepcie_event_domain_map,
    .xlate = irq_domain_xlate_onecell,
};

/* Detaches the events from the core and removes their IRQs. The MSI handlers must be gone already. */
static void litepcie_events_destroy(struct litepcie_device *s)
{
    /* Frees the user space handlers, before the IRQs go away */
    limepcie_events_detach(s->ldev);
    for (unsigned int i = 0; i < s->event_count; ++i)
    {
        if (s->event_virq[i])
            irq_dispose_mapping(s->event_virq[i]);
        s->event_virq[i] = 0;
    }
    s->event_count = 0;
    if (s->domain)
        irq_domain_remove(s->domain);
    s->domain = NULL;
    if (s->fwnode)
        irq_domain_free_fwnode(s->fwnode);
    s->fwnode = NULL;
}

/* An event for each DMA engine of the channels in s->trx */
static int litepcie_events_init(struct litepcie_device *s, unsigned int channels)
{
    const unsigned int count = channels * 2;
    char name[64];
    int rc;

    if (count > LIMEPCIE_EVENT_MAX_COUNT)
        return -EINVAL;
    snprintf(name, sizeof(name), "litepcie-events-%s", dev_name(&s->pdev->dev));
    s->fwnode = irq_domain_alloc_named_fwnode(name);
    if (!s->fwnode)
        return -ENOMEM;
    s->domain = irq_domain_create_linear(s->fwnode, count, &litepcie_event_domain_ops, s);
    if (!s->domain)
    {
        rc = -ENOMEM;
        goto err;
    }
    for (unsigned int i = 0; i < count; ++i)
    {
        s->event_virq[i] = irq_create_mapping(s->domain, i);
        if (!s->event_virq[i])
        {
            dev_err(&s->pdev->dev, "event %u: irq_create_mapping failed\n", i);
            rc = -EINVAL;
            goto err;
        }
        s->event_count = i + 1;
        rc = limepcie_event_attach(s->ldev, i, s->event_virq[i]);
        if (rc)
            goto err;
    }
    return 0;

err:
    litepcie_events_destroy(s);
    return rc;
}

static irqreturn_t litepcie_handle_interrupt(int irq, void *data)
{
    struct litepcie_device *s = data;
    uint32_t irq_enable = READ_ONCE(s->irq_enabled_mask);
    if (!irq_enable)
        return IRQ_NONE;

    uint32_t irq_vector;
// Single MSI
#ifdef CSR_PCIE_MSI_CLEAR_ADDR
    irq_vector = litepcie_readl(s, CSR_PCIE_MSI_VECTOR_ADDR);
// Multi-Vector MSI
#else
    irq_vector = 0;
    for (int index = 0; index < s->irq_count; ++index)
    {
        if (irq == pci_irq_vector(s->pdev, index))
        {
            irq_vector = (1 << index);
            break;
        }
    }
#endif

#ifdef DEBUG_MSI
    dev_dbg(&s->pdev->dev, "MSI: 0x%x , enabled: 0x%x\n", irq_vector, irq_enable);
#endif
    irq_vector &= irq_enable;
    if (irq_vector == 0)
        return IRQ_NONE;

    uint32_t clear_mask = 0;
    for (unsigned int i = 0; i < s->event_count; ++i)
    {
        struct litepcie_dma *dma = litepcie_event_dma(s, i);
        if (!(irq_vector & (1 << dma->interrupt_vector_index)))
            continue;

#ifdef DEBUG_MSI
        dev_dbg(&s->pdev->dev, "MSI DMA%d %s event %u\n", dma->id, dma_dir_str(dma->direction), dma->event);
#endif
        generic_handle_domain_irq(s->domain, dma->event);
        clear_mask |= (1 << dma->interrupt_vector_index);
    }

#ifdef CSR_PCIE_MSI_CLEAR_ADDR
    if (clear_mask)
        litepcie_writel(s, CSR_PCIE_MSI_CLEAR_ADDR, clear_mask);
#endif
    return IRQ_HANDLED;
}

/* Only the channels that have their events, litepcie_dma_info.channel_count */
static struct litepcie_dma *litepcie_get_dma(struct litepcie_device *s, uint32_t channel, uint32_t direction)
{
    if (channel >= s->event_count / 2)
        return NULL;
    switch (direction)
    {
    case LIMEPCIE_DMA_TO_DEVICE:
        return &s->trx[channel].to_device;
    case LIMEPCIE_DMA_FROM_DEVICE:
        return &s->trx[channel].from_device;
    default:
        return NULL;
    }
}

/* LITEPCIE_IOCTL_DMA_CLAIM, the same semantics as LIMEPCIE_IOCTL_CLAIM (core/limepcie_claim.c) */
static long litepcie_dma_claim_ioctl(struct litepcie_dma *dma, struct limepcie_file *file, struct litepcie_dma_claim *req)
{
    struct limepcie_device *ldev = dma->owner->ldev;
    long remaining = msecs_to_jiffies(req->timeout_ms);
    long rc;

    if (!req->claim)
    {
        mutex_lock(&dma->lock);
        rc = dma->claimed_by == file ? 0 : -EPERM;
        if (rc == 0)
            litepcie_dma_release(dma);
        mutex_unlock(&dma->lock);
        req->owner_pid = 0;
        return rc;
    }

    for (;;)
    {
        mutex_lock(&dma->lock);
        rc = litepcie_dma_claim(dma, file);
        req->owner_pid = dma->owner_pid ? pid_vnr(dma->owner_pid) : 0;
        mutex_unlock(&dma->lock);
        if (rc != -EBUSY)
            return rc;
        if (req->timeout_ms == 0)
            return -EBUSY;
        if (remaining == 0)
            return -ETIMEDOUT;
        remaining = wait_event_interruptible_timeout(
            dma->claim_wait, !READ_ONCE(dma->claimed_by) || limepcie_device_dying(ldev), remaining);
        if (limepcie_device_dying(ldev))
            return -ENODEV;
        if (remaining < 0)
            return -EINTR;
        /* the claim is free, or the time is up: one more try */
    }
}

static long litepcie_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg)
{
    struct litepcie_device *s = to_litepcie(file->ldev);
    void __user *uarg = (void __user *)arg;
    struct litepcie_dma *dma;
    long ret = 0;

    switch (cmd)
    {
    case LITEPCIE_IOCTL_DMA_INFO: {
        struct litepcie_dma_info info = {
            .channel_count = s->event_count / 2,
            .max_ring_entries = MAX_DMA_BUFFER_COUNT,
            .max_transfer_size = LITEPCIE_MAX_TRANSFER_SIZE,
            .entry_size_hint = s->entry_size_hint,
        };
        if (copy_to_user(uarg, &info, sizeof(info)))
            return -EFAULT;
        return 0;
    }
    case LITEPCIE_IOCTL_DMA_CLAIM: {
        struct litepcie_dma_claim req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        dma = litepcie_get_dma(s, req.channel, req.direction);
        if (!dma || req.claim > 1 || req.reserved)
            return -EINVAL;
        ret = litepcie_dma_claim_ioctl(dma, file, &req);
        if (ret != 0 && ret != -EBUSY && ret != -ETIMEDOUT)
            return ret;
        req.csr_offset = dma->csr_offset;
        req.event = dma->event;
        /* The owner is reported on success and when another file holds the claim */
        if (copy_to_user(uarg, &req, sizeof(req)))
        {
            if (ret == 0 && req.claim)
            {
                mutex_lock(&dma->lock);
                if (dma->claimed_by == file)
                    litepcie_dma_release(dma);
                mutex_unlock(&dma->lock);
            }
            return -EFAULT;
        }
        return ret;
    }
    default:
        return -ENOTTY;
    }
}

/* The engines that the file has claimed stop. If it has mapped the CSR window, so do the ones that nobody has claimed,
 * the file might have programmed them. It runs before the file's DMA buffers are freed. */
static void litepcie_release_file(struct limepcie_file *file)
{
    struct litepcie_device *s = to_litepcie(file->ldev);
    struct litepcie_file *lfile = file->priv;

    /* On a dead device remove() has already stopped them */
    if (!limepcie_device_dead(file->ldev))
    {
        for (int i = 0; i < s->trx_count * 2; ++i)
        {
            struct litepcie_dma *dma = (i & 1) ? &s->trx[i / 2].from_device : &s->trx[i / 2].to_device;

            mutex_lock(&dma->lock);
            if (dma->claimed_by == file)
                litepcie_dma_release(dma);
            else if (!dma->claimed_by && lfile && lfile->csr_mapped)
                litepcie_dma_stop(dma);
            mutex_unlock(&dma->lock);
        }
    }
    kfree(lfile);
    file->priv = NULL;
}

static int litepcie_open(struct limepcie_file *file)
{
    int rc = TestCSR(to_litepcie(file->ldev));

    if (rc)
        return rc;
    file->priv = kzalloc(sizeof(struct litepcie_file), GFP_KERNEL);
    return file->priv ? 0 : -ENOMEM;
}

/* mmap() of the CSR window, the "bar0" resource */
static int litepcie_csr_mmap(struct limepcie_file *file, const struct limepcie_resource *resource, struct vm_area_struct *vma)
{
    struct litepcie_file *lfile = file->priv;

    /* Before the mapping exists, the release stops the engines that the file may have programmed */
    lfile->csr_mapped = true;
    return limepcie_resource_mmap_io(file, resource, vma);
}

static const struct limepcie_resource_ops litepcie_csr_resource_ops = {
    .mmap = litepcie_csr_mmap,
};

static const struct limepcie_cdev_ops litepcie_ops = {
    .open = litepcie_open,
    .release = litepcie_release_file,
    .ioctl = litepcie_ioctl,
};

static void FreeIRQs(struct litepcie_device *s)
{
    if (s->irq_count <= 0)
        return;

    for (int index = 0; index < s->irq_count; ++index)
        free_irq(pci_irq_vector(s->pdev, index), s);
    s->irq_count = 0;
    pci_free_irq_vectors(s->pdev);
}

static int AllocateIRQs(struct litepcie_device *s)
{
    struct pci_dev *pdev = s->pdev;
    int irq_count = pci_alloc_irq_vectors(pdev, 1, 32, PCI_IRQ_MSI);
    if (irq_count < 0)
    {
        dev_err(&pdev->dev, "Failed to enable MSI\n");
        return irq_count;
    }
    dev_info(&pdev->dev, "%d MSI IRQs allocated.\n", irq_count);

    s->irq_count = 0;
    for (int index = 0; index < irq_count; ++index)
    {
        int irq = pci_irq_vector(pdev, index);
        /* It only dispatches into the event domain, IRQF_NO_THREAD keeps it in hard IRQ context with forced IRQ
         * threading too, the event handlers get threaded instead. The MSI vectors aren't shared. */
        int ret = request_irq(irq, litepcie_handle_interrupt, IRQF_NO_THREAD, LITEPCIE_IRQ_NAME, s);
        if (ret < 0)
        {
            dev_err(&pdev->dev, " Failed to allocate IRQ %d\n", irq);
            /* free_irq() only the ones requested so far */
            if (s->irq_count > 0)
                FreeIRQs(s);
            else
                pci_free_irq_vectors(pdev);
            return ret;
        }
        ++s->irq_count;
    }
    return 0;
}

struct LMS64CPacket {
    uint8_t cmd;
    uint8_t status;
    uint8_t blockCount;
    uint8_t periphID;
    uint8_t reserved[4];
    uint8_t payload[56];
};

static int ReadInfo(struct litepcie_device *s)
{
    memset(&s->info, 0, sizeof(s->info));

    struct LMS64CPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.cmd = 0x00; // GET_INFO
    uint8_t *buffer = (uint8_t *)&pkt;
    const int count = 64;
    uint32_t value;
    for (int i = 0; i < count; i += sizeof(uint32_t))
    {
        memcpy(&value, buffer + i, sizeof(value));
        litepcie_writel(s, CSR_CNTRL_BASE + i, value);
    }

    for (int n = 0; n < 10; ++n)
    {
        value = litepcie_readl(s, CSR_CNTRL_BASE);
        memcpy(buffer, &value, sizeof(value));
        if (pkt.status != 0)
            break;
        mdelay(10); // wait between reads until MCU gives answer
    }
    if (pkt.status == 0)
        return -EIO;

    for (int i = 0; i < count; i += sizeof(uint32_t))
    {
        value = litepcie_readl(s, CSR_CNTRL_BASE + i);
        memcpy(buffer + i, &value, sizeof(value));
    }

    s->info.firmware = (pkt.payload[9] << 16) | pkt.payload[0];
    s->info.boardId = pkt.payload[1];
    s->info.protocol = pkt.payload[2];
    s->info.hardwareVer = pkt.payload[3];
    uint64_t serialNumber = 0;
    for (int i = 10; i < 18; ++i)
    {
        serialNumber <<= 8;
        serialNumber |= pkt.payload[i];
    }
    s->info.serialNumber = serialNumber;

    snprintf(s->info.devName, sizeof(s->info.devName), "%s", GetDeviceName(s->info.boardId));

    dev_info(&s->pdev->dev,
        "[device info] %s FW:%u HW:%u PROTOCOL:%u S/N:0x%016llX \n",
        s->info.devName,
        s->info.firmware,
        s->info.hardwareVer,
        s->info.protocol,
        s->info.serialNumber);
    return 0;
}

static bool ValidIdentifier(const char *identifier)
{
    return strncmp("Lime", identifier, 4) == 0;
}

static bool ValidChar(char c)
{
    return isalnum(c) || c == '-' || c == '_' || c == ' ';
}

static void SanitizeIdentifier(const char *identifier, char *destination, const size_t dstSize)
{
    size_t size = 0;
    while (size < dstSize - 1 && ValidChar(identifier[size]))
        size++;

    while (size > 0 && identifier[size - 1] == ' ')
        size--;

    memcpy(destination, identifier, size);
    destination[size] = '\0';

    for (size_t i = 0; i < size; i++)
        if (destination[i] == ' ')
            destination[i] = '-';
}

// Checks if the device provides human readable name
static int IdentifyDevice(struct litepcie_device *s)
{
    char fpga_identifier[256];
    for (int i = 0; i < 256; i++)
        fpga_identifier[i] = litepcie_readl(s, CSR_IDENTIFIER_MEM_BASE + i * 4);
    fpga_identifier[255] = '\0';

    if (fpga_identifier[0] != 0)
        dev_info(&s->pdev->dev, "Identifier: %s\n", fpga_identifier);
    if (ValidIdentifier(fpga_identifier))
        SanitizeIdentifier(fpga_identifier, s->info.devName, sizeof(s->info.devName));
    else if (ReadInfo(s) != 0)
    {
        dev_err(&s->pdev->dev, "Failed to read device info from FPGA MCU\n");
        return -EIO;
    }
    return 0;
}

static int litepcie_configure_pci(struct litepcie_device *s)
{
    struct pci_dev *pdev = s->pdev;
    struct device *sysDev = &pdev->dev;
    int ret;

    if ((ret = pcim_enable_device(pdev)))
    {
        dev_err(sysDev, "Cannot enable device\n");
        return ret;
    }

    // Check device version
    uint8_t rev_id;
    pci_read_config_byte(pdev, PCI_REVISION_ID, &rev_id);
    if (rev_id != EXPECTED_PCI_REVISION_ID)
    {
        dev_err(sysDev, "Unexpected device PCI revision %d\n", rev_id);
        return -ENODEV;
    }

    // Check bar0 config
    if (!(pci_resource_flags(pdev, 0) & IORESOURCE_MEM))
    {
        dev_err(sysDev, "Invalid BAR0 configuration\n");
        return -ENODEV;
    }

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
    s->bar0_addr = pcim_iomap_region(pdev, 0, LIMEPCIE_DRIVER_NAME);
    if (IS_ERR(s->bar0_addr))
    {
        ret = PTR_ERR(s->bar0_addr);
        s->bar0_addr = NULL;
        dev_err(sysDev, "Could not map BAR0 (%i)\n", ret);
        return ret;
    }
#else
    if ((ret = pcim_iomap_regions(pdev, BIT(0), LIMEPCIE_DRIVER_NAME)) < 0)
    {
        dev_err(sysDev, "Could not request iomap resources\n");
        return ret;
    }
    if ((s->bar0_addr = pcim_iomap_table(pdev)[0]) == NULL)
    {
        dev_err(sysDev, "Could not map BAR0\n");
        return -ENOMEM;
    }
#endif

    s->bar0_phys = pci_resource_start(pdev, 0);
    s->bar0_size = pci_resource_len(pdev, 0);
    dev_dbg(sysDev, "BAR0 address=0x%p, size 0x%llx\n", s->bar0_addr, (u64)s->bar0_size);
    return 0;
}

static void litepcie_uarts_unregister(struct litepcie_device *s)
{
    for (int i = 0; i < s->uart_count; ++i)
        platform_device_unregister(s->uart[i]);
    s->uart_count = 0;
}

static int litepcie_uarts_register(struct litepcie_device *s)
{
    struct device *sysDev = &s->pdev->dev;
    uint32_t uart_counter = litepcie_readl(s, CSR_CNTRL_NUART_ADDR) & 0xFF;
    dev_info(sysDev, "UART count: %u", uart_counter);

    if (uart_counter == 0xFF) // in case device has no NUART register
        uart_counter = 0;
    if (uart_counter > MAX_UART_COUNT)
        uart_counter = MAX_UART_COUNT;

    const int uart_csr_offset = CSR_PCIE_UART1_BASE - CSR_PCIE_UART0_BASE;
    for (s->uart_count = 0; s->uart_count < uart_counter; ++s->uart_count)
    {
        void __iomem *regs = s->bar0_addr + CSR_PCIE_UART0_BASE + uart_csr_offset * s->uart_count;
        struct platform_device *uart = limepcie_uart_register_device(sysDev, "limeuart", regs);
        if (IS_ERR(uart))
        {
            dev_err(sysDev, "Failed to register UART%i\n", s->uart_count);
            litepcie_uarts_unregister(s);
            return PTR_ERR(uart);
        }
        s->uart[s->uart_count] = uart;
    }
    return 0;
}

static int litepcie_uart_enable(struct limepcie_device *ldev, bool enable)
{
    struct litepcie_device *s = to_litepcie(ldev);

    if (!enable)
    {
        litepcie_uarts_unregister(s);
        return 0;
    }
    return s->uart_count ? 0 : litepcie_uarts_register(s);
}

/* Stops everything that the device does, before its resources are released */
static void litepcie_teardown(struct litepcie_device *s)
{
    for (int i = 0; i < s->trx_count; ++i)
    {
        struct litepcie_dma *dmas[] = {&s->trx[i].to_device, &s->trx[i].from_device};

        for (int d = 0; d < ARRAY_SIZE(dmas); ++d)
        {
            mutex_lock(&dmas[d]->lock);
            if (dmas[d]->claimed_by)
                litepcie_dma_release(dmas[d]);
            else if (s->bar0_addr)
                litepcie_dma_stop(dmas[d]);
            mutex_unlock(&dmas[d]->lock);
        }
    }

    // Disable all interrupts
    if (s->bar0_addr)
        litepcie_writel(s, CSR_PCIE_MSI_ENABLE_ADDR, 0);
    FreeIRQs(s);
    litepcie_events_destroy(s);

    litepcie_uarts_unregister(s);
}

static uint32_t litepcie_entry_size_hint(void)
{
#if defined(CONFIG_X86_64)
    return 65536; // actual buffer on device can be smaller, but they support scatter/gather
#else
    // For Arm platforms use smaller dma buffers, because cpu cache flush flushes the entire buffer, not just the part used for transfer.
    return PAGE_SIZE > 8192 ? PAGE_SIZE : 8192;
#endif
}

/* DMA channels, streaming isn't available if they can't be set up. Their buffers are dma-bufs that user space attaches
 * (limepcie.h). */
static int litepcie_trx_setup(struct litepcie_device *s)
{
    struct limepcie_device *ldev = s->ldev;
    struct device *sysDev = &s->pdev->dev;
    int32_t channels = litepcie_readl(s, CSR_CNTRL_NDMA_ADDR);
    int rc;

    if (channels > MAX_DMA_CHANNEL_COUNT || channels < 0)
    {
        dev_err(sysDev, "Invalid DMA channel count(%i)\n", channels);
        return -EINVAL;
    }
    dev_info(sysDev, "DMA channels: %i\n", channels);
    if (channels == 0)
        return 0;

    s->entry_size_hint = litepcie_entry_size_hint();
    s->trx = kcalloc(channels, sizeof(*s->trx), GFP_KERNEL);
    if (!s->trx)
        return -ENOMEM;

    for (int i = 0; i < channels; ++i)
    {
        struct litepcie_trx *trx = &s->trx[i];

        trx->index = i;
        litepcie_dma_init(&trx->to_device, s, i, DMA_TO_DEVICE);
        litepcie_dma_init(&trx->from_device, s, i, DMA_FROM_DEVICE);
    }
    s->trx_count = channels;
    rc = litepcie_events_init(s, channels);
    if (rc)
        return rc;
    ldev->dma_channels = channels;
    return 0;
}

static int litepcie_probe(struct limepcie_device *ldev, const struct pci_device_id *id)
{
    struct pci_dev *pdev = ldev->pdev;
    struct device *sysDev = &pdev->dev;
    struct litepcie_device *s;
    int ret;

    s = kzalloc(sizeof(*s), GFP_KERNEL);
    if (!s)
        return -ENOMEM;
    s->ldev = ldev;
    s->pdev = pdev;
    raw_spin_lock_init(&s->irq_lock);
    ldev->priv = s;

    ret = litepcie_configure_pci(s);
    if (ret)
        goto fail;

        /* Reset LimePCIe core */
#ifdef CSR_CTRL_RESET_ADDR
    litepcie_writel(s, CSR_CTRL_RESET_ADDR, 1);
    msleep(10);
#endif

    if ((ret = TestCSR(s)))
        goto fail;
    if ((ret = IdentifyDevice(s)))
        goto fail;

    pcie_print_link_status(pdev);
    pci_set_master(pdev);

    // configure DMA bit addressing mask
    // Devices with LIMEMICROSYSTEMS_VENDOR_ID all have 64bit dma support
    // other devices might have only 32bit support, start with 32bit, if host system (i.e. Arm) requires more, attempt 64bit mask
    unsigned int bitCountOrder[] = {64, 32};
    if (id->vendor != LIMEMICROSYSTEMS_VENDOR_ID)
    {
        bitCountOrder[0] = 32;
        bitCountOrder[1] = 64;
    }
    if ((ret = limepcie_set_dma_mask(sysDev, bitCountOrder, ARRAY_SIZE(bitCountOrder), true)))
        goto fail;

    // DMA won't work without IRQs, skip DMA channel creation so that device could still be enumerated and controls accessed.
    if (AllocateIRQs(s) < 0)
        dev_err(sysDev, "Failed to allocate IRQ, data streaming won't be available.\n");
    else if ((ret = litepcie_trx_setup(s)))
    {
        dev_err(sysDev, "Failed to set up DMA (%i), data streaming won't be available.\n", ret);
    }

    ret = limepcie_resource_add(ldev,
        "bar0",
        s->bar0_phys,
        s->bar0_addr,
        s->bar0_size,
        LIMEPCIE_RESOURCE_FLAG_READ | LIMEPCIE_RESOURCE_FLAG_WRITE | LIMEPCIE_RESOURCE_FLAG_IO,
        &litepcie_csr_resource_ops);
    if (ret < 0)
        goto fail;

    ret = limepcie_cdev_create(ldev, &litepcie_ops);
    if (ret)
        goto fail;
    return 0;

fail:
    litepcie_teardown(s);
    return ret;
}

static void litepcie_unplug(struct limepcie_device *ldev)
{
    struct litepcie_device *s = to_litepcie(ldev);

    for (int i = 0; i < s->trx_count; ++i)
    {
        wake_up_interruptible_all(&s->trx[i].to_device.claim_wait);
        wake_up_interruptible_all(&s->trx[i].from_device.claim_wait);
    }
}

static void litepcie_remove(struct limepcie_device *ldev)
{
    litepcie_teardown(to_litepcie(ldev));
}

static void litepcie_release(struct limepcie_device *ldev)
{
    struct litepcie_device *s = to_litepcie(ldev);

    if (!s)
        return;
    for (int i = 0; i < s->trx_count; ++i)
    {
        mutex_destroy(&s->trx[i].to_device.lock);
        mutex_destroy(&s->trx[i].from_device.lock);
    }
    kfree(s->trx);
    kfree(s);
    ldev->priv = NULL;
}

static int litepcie_init(void)
{
    return limeuart_init();
}

static void litepcie_exit(void)
{
    limeuart_exit();
}

const struct limepcie_backend litepcie_backend = {
    .name = "litepcie",
    .type = LIMEPCIE_BACKEND_LITEPCIE,
    .init = litepcie_init,
    .exit = litepcie_exit,
    .probe = litepcie_probe,
    .unplug = litepcie_unplug,
    .remove = litepcie_remove,
    .release = litepcie_release,
    .uart_enable = litepcie_uart_enable,
};
