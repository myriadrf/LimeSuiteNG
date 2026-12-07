/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Interface claims (limepcie.h, LIMEPCIE_IOCTL_CLAIM): advisory locks, one for each of the interface numbers that user
 * space agrees on, each one held by at most one open file of the device.
 */
#ifndef LIMEPCIE_CLAIM_H
#define LIMEPCIE_CLAIM_H

#include <linux/pid.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#include "limepcie.h"

struct limepcie_device;
struct limepcie_file;

struct limepcie_claim_slot {
    struct limepcie_file *owner; /* the file that holds the claim, NULL if none */
    struct pid *owner_pid; /* the process that claimed it, referenced */
    wait_queue_head_t wait; /* files waiting for the claim */
};

struct limepcie_claims {
    spinlock_t lock; /* protects the slots' owner and owner_pid */
    struct limepcie_claim_slot slot[LIMEPCIE_CLAIM_MAX_INTERFACES];
};

void limepcie_claims_init(struct limepcie_device *ldev);
/* The device is going away: the waiters return ENODEV */
void limepcie_claims_unplug(struct limepcie_device *ldev);
/* Releases every claim of the file, also on a dead device */
void limepcie_claims_file_release(struct limepcie_file *file);
/* LIMEPCIE_IOCTL_CLAIM, -ENOIOCTLCMD for other commands */
long limepcie_claims_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg);

#endif /* LIMEPCIE_CLAIM_H */
