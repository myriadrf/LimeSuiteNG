/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Events that a device signals to user space (limepcie.h, LIMEPCIE_IOCTL_EVENT_*).
 *
 * The backend provides every event as a Linux IRQ (e.g. in its own irq_domain) and attaches it with
 * limepcie_event_attach(). The core requests the IRQ, shared, while at least one file has the event enabled, so the
 * backend's irq_chip masks the event on the device while nobody listens; kernel users can request it too. The handler
 * counts the event and wakes up the files waiting for it. The backend detaches its events with limepcie_events_detach()
 * before it disposes of their IRQs.
 */
#ifndef LIMEPCIE_EVENTS_H
#define LIMEPCIE_EVENTS_H

#include <linux/atomic.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/wait.h>

#include "limepcie.h"

struct limepcie_device;
struct limepcie_file;

struct limepcie_event {
    unsigned int irq; /* 0 if the event isn't attached */
    unsigned int user_refs; /* files that have the event enabled, protected by limepcie_events.user_lock */
    wait_queue_head_t wait;
    atomic_t seq; /* number of times the event happened, limepcie_event_wait.count */
    char name[24]; /* name of the IRQ handler */
};

struct limepcie_events {
    unsigned int count; /* attached events are below it */
    struct mutex user_lock; /* enables, count and irq changes */
    struct limepcie_event event[LIMEPCIE_EVENT_MAX_COUNT];
};

void limepcie_events_init(struct limepcie_device *ldev);
void limepcie_events_destroy(struct limepcie_device *ldev);

/* Attaches the IRQ of an event, event < LIMEPCIE_EVENT_MAX_COUNT. The events are counted up to the highest attached one. */
int limepcie_event_attach(struct limepcie_device *ldev, unsigned int event, unsigned int irq);
/* Detaches every event, frees the IRQs that files have requested and wakes up their waiters */
void limepcie_events_detach(struct limepcie_device *ldev);

/* Wakes up every waiter, the device is going away */
void limepcie_events_unplug(struct limepcie_device *ldev);
/* Disables every event that the file has enabled */
void limepcie_events_file_release(struct limepcie_file *file);

/* The common event ioctls (limepcie.h), -ENOIOCTLCMD for others */
long limepcie_events_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg);

#endif /* LIMEPCIE_EVENTS_H */
