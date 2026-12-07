// SPDX-License-Identifier: GPL-2.0
#include "core/limepcie_claim.h"

#include <linux/jiffies.h>
#include <linux/sched.h>
#include <linux/uaccess.h>

#include "core/limepcie_device.h"

void limepcie_claims_init(struct limepcie_device *ldev)
{
    struct limepcie_claims *claims = &ldev->claims;

    spin_lock_init(&claims->lock);
    for (unsigned int i = 0; i < LIMEPCIE_CLAIM_MAX_INTERFACES; ++i)
    {
        claims->slot[i].owner = NULL;
        claims->slot[i].owner_pid = NULL;
        init_waitqueue_head(&claims->slot[i].wait);
    }
}

void limepcie_claims_unplug(struct limepcie_device *ldev)
{
    for (unsigned int i = 0; i < LIMEPCIE_CLAIM_MAX_INTERFACES; ++i)
        wake_up_interruptible_all(&ldev->claims.slot[i].wait);
}

/* Takes the claim if nobody holds it, or the file does already. Fills owner_pid with the holder. */
static bool limepcie_claim_try(struct limepcie_file *file, struct limepcie_claim_slot *slot, u32 *owner_pid)
{
    struct limepcie_claims *claims = &file->ldev->claims;
    bool claimed;

    spin_lock(&claims->lock);
    if (!slot->owner)
    {
        slot->owner = file;
        slot->owner_pid = get_pid(task_tgid(current));
    }
    claimed = slot->owner == file;
    *owner_pid = pid_vnr(slot->owner_pid);
    spin_unlock(&claims->lock);
    return claimed;
}

/* Returns whether the file held the claim */
static bool limepcie_claim_release(struct limepcie_file *file, struct limepcie_claim_slot *slot)
{
    struct limepcie_claims *claims = &file->ldev->claims;
    struct pid *pid = NULL;

    spin_lock(&claims->lock);
    if (slot->owner == file)
    {
        slot->owner = NULL;
        pid = slot->owner_pid;
        slot->owner_pid = NULL;
    }
    spin_unlock(&claims->lock);
    if (!pid)
        return false;
    put_pid(pid);
    wake_up_interruptible(&slot->wait);
    return true;
}

void limepcie_claims_file_release(struct limepcie_file *file)
{
    for (unsigned int i = 0; i < LIMEPCIE_CLAIM_MAX_INTERFACES; ++i)
        limepcie_claim_release(file, &file->ldev->claims.slot[i]);
}

static long limepcie_claim(struct limepcie_file *file, struct limepcie_claim *req)
{
    struct limepcie_device *ldev = file->ldev;
    struct limepcie_claim_slot *slot = &ldev->claims.slot[req->interface];
    long rc;

    if (!req->claim)
    {
        req->owner_pid = 0;
        return limepcie_claim_release(file, slot) ? 0 : -EPERM;
    }

    if (limepcie_claim_try(file, slot, &req->owner_pid))
        return 0;
    if (req->timeout_ms == 0)
        return -EBUSY;

    rc = wait_event_interruptible_timeout(slot->wait,
        limepcie_claim_try(file, slot, &req->owner_pid) || limepcie_device_dying(ldev),
        msecs_to_jiffies(req->timeout_ms));
    if (limepcie_device_dying(ldev))
    {
        limepcie_claim_release(file, slot);
        return -ENODEV;
    }
    if (rc < 0)
        return -EINTR;
    if (rc == 0)
        return -ETIMEDOUT;
    return 0;
}

long limepcie_claims_ioctl(struct limepcie_file *file, unsigned int cmd, unsigned long arg)
{
    void __user *uarg = (void __user *)arg;
    struct limepcie_claim req;
    long rc;

    if (cmd != LIMEPCIE_IOCTL_CLAIM)
        return -ENOIOCTLCMD;
    if (copy_from_user(&req, uarg, sizeof(req)))
        return -EFAULT;
    if (req.interface >= LIMEPCIE_CLAIM_MAX_INTERFACES || req.claim > 1 || req.reserved)
        return -EINVAL;

    rc = limepcie_claim(file, &req);
    /* The owner is reported on success and when another file holds the claim */
    if ((rc == 0 || rc == -EBUSY || rc == -ETIMEDOUT) && copy_to_user(uarg, &req, sizeof(req)))
    {
        if (rc == 0 && req.claim)
            limepcie_claim_release(file, &file->ldev->claims.slot[req.interface]);
        return -EFAULT;
    }
    return rc;
}
