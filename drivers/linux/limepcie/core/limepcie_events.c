// SPDX-License-Identifier: GPL-2.0
#include "core/limepcie_events.h"

#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/uaccess.h>

#include "core/limepcie_device.h"

static unsigned long limepcie_events_all(const struct limepcie_events *events)
{
    return events->count ? GENMASK(events->count - 1, 0) : 0;
}

void limepcie_events_init(struct limepcie_device *ldev)
{
    struct limepcie_events *events = &ldev->events;

    mutex_init(&events->user_lock);
    for (unsigned int i = 0; i < LIMEPCIE_EVENT_MAX_COUNT; ++i)
    {
        struct limepcie_event *ev = &events->event[i];

        init_waitqueue_head(&ev->wait);
        atomic_set(&ev->seq, 0);
    }
}

void limepcie_events_destroy(struct limepcie_device *ldev)
{
    mutex_destroy(&ldev->events.user_lock);
}

int limepcie_event_attach(struct limepcie_device *ldev, unsigned int event, unsigned int irq)
{
    struct limepcie_events *events = &ldev->events;
    struct limepcie_event *ev;

    if (event >= LIMEPCIE_EVENT_MAX_COUNT || !irq)
        return -EINVAL;

    mutex_lock(&events->user_lock);
    ev = &events->event[event];
    if (ev->irq)
    {
        mutex_unlock(&events->user_lock);
        return -EBUSY;
    }
    ev->irq = irq;
    snprintf(ev->name, sizeof(ev->name), "%s-ev%u", ldev->name, event);
    events->count = max(events->count, event + 1);
    mutex_unlock(&events->user_lock);
    return 0;
}

void limepcie_events_detach(struct limepcie_device *ldev)
{
    struct limepcie_events *events = &ldev->events;

    mutex_lock(&events->user_lock);
    for (unsigned int i = 0; i < events->count; ++i)
    {
        struct limepcie_event *ev = &events->event[i];

        if (ev->user_refs)
            free_irq(ev->irq, ev);
        ev->user_refs = 0;
        ev->irq = 0;
        wake_up_interruptible_all(&ev->wait);
    }
    events->count = 0;
    mutex_unlock(&events->user_lock);
}

void limepcie_events_unplug(struct limepcie_device *ldev)
{
    for (unsigned int i = 0; i < LIMEPCIE_EVENT_MAX_COUNT; ++i)
        wake_up_interruptible_all(&ldev->events.event[i].wait);
}

static irqreturn_t limepcie_event_handler(int irq, void *data)
{
    struct limepcie_event *ev = data;

    atomic_inc(&ev->seq);
    wake_up_interruptible(&ev->wait);
    return IRQ_HANDLED;
}

/* Called with user_lock held */
static int limepcie_event_user_get(struct limepcie_event *ev)
{
    if (!ev->irq)
        return -ENODEV;
    if (ev->user_refs == 0)
    {
        /* shared with kernel users, requesting it unmasks the event */
        const int rc = request_irq(ev->irq, limepcie_event_handler, IRQF_SHARED, ev->name, ev);
        if (rc)
            return rc;
    }
    ++ev->user_refs;
    return 0;
}

/* Called with user_lock held */
static void limepcie_event_user_put(struct limepcie_event *ev)
{
    if (WARN_ON(ev->user_refs == 0))
        return;
    if (--ev->user_refs == 0)
        free_irq(ev->irq, ev); /* masks the event, unless a kernel user has it too */
    /* waiters of the file that disabled it return */
    wake_up_interruptible_all(&ev->wait);
}

static int limepcie_events_enable(struct limepcie_file *file, u32 bits, u32 mask)
{
    struct limepcie_events *events = &file->ldev->events;
    unsigned long enable, disable, enabled_now = 0;
    unsigned int i;
    int rc = 0;

    mutex_lock(&events->user_lock);
    if (mask & ~limepcie_events_all(events))
    {
        mutex_unlock(&events->user_lock);
        return -EINVAL;
    }
    enable = bits & mask & ~file->enabled_events;
    disable = ~bits & mask & file->enabled_events;

    for_each_set_bit(i, &disable, events->count)
    {
        clear_bit(i, &file->enabled_events);
        limepcie_event_user_put(&events->event[i]);
    }

    for_each_set_bit(i, &enable, events->count)
    {
        rc = limepcie_event_user_get(&events->event[i]);
        if (rc)
        {
            dev_err(file->ldev->dev, "event %u: request_irq failed (%i)\n", i, rc);
            break;
        }
        /* events from before the enable don't count */
        WRITE_ONCE(file->event_seen[i], (u32)atomic_read(&events->event[i].seq));
        set_bit(i, &file->enabled_events);
        __set_bit(i, &enabled_now);
    }

    if (rc)
    {
        for_each_set_bit(i, &enabled_now, events->count)
        {
            clear_bit(i, &file->enabled_events);
            limepcie_event_user_put(&events->event[i]);
        }
    }
    mutex_unlock(&events->user_lock);
    return rc;
}

void limepcie_events_file_release(struct limepcie_file *file)
{
    struct limepcie_events *events = &file->ldev->events;

    /* The events of a removed device are detached already, their references are gone */
    if (!limepcie_device_dead(file->ldev))
        limepcie_events_enable(file, 0, file->enabled_events & limepcie_events_all(events));
    file->enabled_events = 0;
}

/* Only this file's view of the events changes */
static void limepcie_events_clear(struct limepcie_file *file, u32 bits)
{
    struct limepcie_events *events = &file->ldev->events;
    unsigned long pending = bits & limepcie_events_all(events);
    unsigned int i;

    for_each_set_bit(i, &pending, events->count)
    {
        WRITE_ONCE(file->event_seen[i], (u32)atomic_read(&events->event[i].seq));
    }
}

static int limepcie_event_wait(struct limepcie_file *file, struct limepcie_event_wait *req)
{
    struct limepcie_device *ldev = file->ldev;
    const u32 event = req->event;
    struct limepcie_event *ev;
    long ret;

    if (event >= ldev->events.count || !test_bit(event, &file->enabled_events))
        return -EINVAL;

    ev = &ldev->events.event[event];
    ret = wait_event_interruptible_timeout(ev->wait,
        (u32)atomic_read(&ev->seq) != READ_ONCE(file->event_seen[event]) || !test_bit(event, &file->enabled_events) ||
            limepcie_device_dying(ldev),
        msecs_to_jiffies(req->timeout_ms));
    req->count = (u32)atomic_read(&ev->seq);
    if (limepcie_device_dying(ldev))
        return -ENODEV;
    if (ret == 0)
        return -ETIMEDOUT;
    if (ret < 0)
        return ret;
    if (!test_bit(event, &file->enabled_events))
        return -ECANCELED;

    /* Everything up to the count is seen. An event that arrives after its read makes the next wait return at once, and
     * one that arrived just before it is covered too: the caller checks the device's state after it returns. */
    WRITE_ONCE(file->event_seen[event], req->count);
    return 0;
}

long limepcie_events_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg)
{
    void __user *uarg = (void __user *)arg;
    long ret;

    switch (cmd)
    {
    case LIMEPCIE_IOCTL_EVENT_ENABLE: {
        struct limepcie_event_mask req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        if (req.reserved)
            return -EINVAL;
        ret = limepcie_events_enable(file, req.bits, req.mask);
        if (ret)
            return ret;
        req.enabled = READ_ONCE(file->enabled_events);
        if (copy_to_user(uarg, &req, sizeof(req)))
            return -EFAULT;
        return 0;
    }
    case LIMEPCIE_IOCTL_EVENT_CLEAR: {
        struct limepcie_event_mask req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        if (req.reserved)
            return -EINVAL;
        limepcie_events_clear(file, req.bits & req.mask);
        return 0;
    }
    case LIMEPCIE_IOCTL_EVENT_WAIT: {
        struct limepcie_event_wait req;

        if (copy_from_user(&req, uarg, sizeof(req)))
            return -EFAULT;
        if (req.reserved)
            return -EINVAL;
        ret = limepcie_event_wait(file, &req);
        if ((ret == 0 || ret == -ETIMEDOUT) && copy_to_user(uarg, &req, sizeof(req)))
            return -EFAULT;
        return ret;
    }
    case LIMEPCIE_IOCTL_EVENT_REINIT:
        return file->ldev->backend->events_reinit ? file->ldev->backend->events_reinit(file->ldev) : 0;
    default:
        return -ENOIOCTLCMD;
    }
}
