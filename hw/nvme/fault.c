/*
 * QEMU NVM Express: faults
 *
 * The faults property holds the faults that the controller is to have. Each
 * command is compared with them when it has been fetched.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-type-infos-nvme.h"
#include "qapi/qapi-visit-nvme.h"
#include "qemu/timer.h"
#include "migration/blocker.h"

#include "nvme.h"
#include "trace.h"

static bool nvme_fault_covers_blocks(const NvmeFault *f, const NvmeRequest *req)
{
    const NvmeRwCmd *rw = (const NvmeRwCmd *)&req->cmd;
    uint64_t first, last;

    if (!f->has_first_lba && !f->has_last_lba) {
        return true;
    }

    if (!req->sq->sqid) {
        return false;
    }

    switch (req->cmd.opcode) {
    case NVME_CMD_WRITE:
    case NVME_CMD_READ:
    case NVME_CMD_COMPARE:
    case NVME_CMD_WRITE_ZEROES:
    case NVME_CMD_VERIFY:
        break;
    default:
        return false;
    }

    first = le64_to_cpu(rw->slba);
    last = first + le16_to_cpu(rw->nlb);
    return (!f->has_first_lba || last >= f->first_lba) &&
           (!f->has_last_lba || first <= f->last_lba);
}

static bool nvme_fault_occurs(NvmeFault *f, const NvmeRequest *req)
{
    uint16_t sqid = req->sq->sqid;
    uint64_t skip = f->has_skip ? f->skip : 0;
    uint64_t every = f->has_every ? f->every : 1;

    if ((f->has_queue ? sqid != f->queue : !sqid) ||
        (f->has_opcode && req->cmd.opcode != f->opcode) ||
        (f->has_nsid && le32_to_cpu(req->cmd.nsid) != f->nsid) ||
        !nvme_fault_covers_blocks(f, req)) {
        return false;
    }

    f->seen++;
    if (f->seen <= skip || (f->seen - skip - 1) % every ||
        (f->has_count && f->hits >= f->count)) {
        return false;
    }

    f->hits++;
    return true;
}

static void nvme_fault_return(void *opaque)
{
    NvmeCtrl *n = opaque;

    if (n->fault.gone) {
        n->fault.gone = false;
        pci_device_reset(PCI_DEVICE(n));
        return;
    }

    n->fault.stalled = false;
    nvme_kick(n);
}

static void nvme_fault_return_after(NvmeCtrl *n, uint64_t us)
{
    timer_mod(n->fault.return_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + us * SCALE_US);
}

static void nvme_fault_arm_release(NvmeCtrl *n)
{
    NvmeRequest *first = QTAILQ_FIRST(&n->fault.held);

    if (first) {
        timer_mod(n->fault.release_timer, first->fault.release_at);
    } else {
        timer_del(n->fault.release_timer);
    }
}

/* The command stays on the list of the outstanding commands of its queue */
static void nvme_fault_hold(NvmeRequest *req, uint64_t ns)
{
    NvmeCtrl *n = req->sq->ctrl;
    NvmeRequest *before;

    req->fault.release_at = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns;
    req->fault.held = true;

    QTAILQ_FOREACH_REVERSE(before, &n->fault.held, fault.entry) {
        if (before->fault.release_at <= req->fault.release_at) {
            break;
        }
    }
    if (before) {
        QTAILQ_INSERT_AFTER(&n->fault.held, before, req, fault.entry);
    } else {
        QTAILQ_INSERT_HEAD(&n->fault.held, req, fault.entry);
    }

    nvme_fault_arm_release(n);
}

/*
 * Returns false if the command is not to be executed. It then completes with
 * *status, or never if that is NVME_NO_COMPLETE.
 */
bool nvme_fault_fetch(NvmeRequest *req, uint16_t *status)
{
    NvmeCtrl *n = req->sq->ctrl;
    NvmeFaultList *l;

    for (l = n->fault.rules; l; l = l->next) {
        NvmeFault *f = l->value;

        if (!nvme_fault_occurs(f, req)) {
            continue;
        }

        trace_pci_nvme_fault(NvmeFaultKind_str(f->kind), req->sq->sqid,
                             nvme_cid(req), req->cmd.opcode);

        switch (f->kind) {
        case NVME_FAULT_KIND_DELAY:
            req->fault.hold_ns = f->us * SCALE_US;
            return true;
        case NVME_FAULT_KIND_DEFER:
            req->fault.deferred = true;
            nvme_fault_hold(req, f->us * SCALE_US);
            *status = NVME_NO_COMPLETE;
            return false;
        case NVME_FAULT_KIND_LOSE:
            *status = NVME_NO_COMPLETE;
            return false;
        case NVME_FAULT_KIND_FAIL:
            *status = f->status;
            return false;
        case NVME_FAULT_KIND_NO_IRQ:
            req->fault.no_irq = true;
            return true;
        case NVME_FAULT_KIND_STALL:
            n->fault.stalled = true;
            nvme_fault_return_after(n, f->us);
            return true;
        case NVME_FAULT_KIND_FATAL:
            stl_le_p(&n->bar.csts,
                     ldl_le_p(&n->bar.csts) | NVME_CSTS_FAILED);
            *status = NVME_NO_COMPLETE;
            return false;
        case NVME_FAULT_KIND_GONE:
            n->fault.gone = true;
            if (f->has_us) {
                nvme_fault_return_after(n, f->us);
            }
            *status = NVME_NO_COMPLETE;
            return false;
        default:
            g_assert_not_reached();
        }
    }

    return true;
}

static void nvme_fault_release(void *opaque)
{
    NvmeCtrl *n = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    NvmeRequest *req;

    while ((req = QTAILQ_FIRST(&n->fault.held)) &&
           req->fault.release_at <= now) {
        nvme_fault_forget(req);
        if (req->fault.deferred) {
            req->fault.deferred = false;
            if (nvme_standing_still(n) && !n->fault.stalled) {
                /* The controller has failed in the meantime */
                continue;
            }
            req->status = nvme_execute(n, req);
            if (req->status == NVME_NO_COMPLETE) {
                req->status = NVME_SUCCESS;
                continue;
            }
        }
        nvme_enqueue_req_completion(n->cq[req->sq->cqid], req);
    }

    nvme_fault_arm_release(n);
}

/* The command is done. Returns true if its completion is withheld for now */
bool nvme_fault_withhold(NvmeRequest *req)
{
    uint64_t ns = req->fault.hold_ns;

    if (!ns) {
        return false;
    }

    req->fault.hold_ns = 0;
    req->aiocb = NULL;
    nvme_fault_hold(req, ns);
    return true;
}

void nvme_fault_forget(NvmeRequest *req)
{
    if (req->fault.held) {
        req->fault.held = false;
        QTAILQ_REMOVE(&req->sq->ctrl->fault.held, req, fault.entry);
    }
}

/* Returns true if the command was withheld and is now completed as aborted */
bool nvme_fault_abort(NvmeRequest *req)
{
    NvmeCtrl *n = req->sq->ctrl;

    req->fault.hold_ns = 0;
    if (!req->fault.held) {
        return false;
    }

    nvme_fault_forget(req);
    nvme_fault_arm_release(n);
    req->fault.deferred = false;
    req->status = NVME_CMD_ABORT_REQ;
    nvme_enqueue_req_completion(n->cq[req->sq->cqid], req);
    return true;
}

/* A controller level reset. No commands are outstanding any more. */
void nvme_fault_reset(NvmeCtrl *n)
{
    assert(QTAILQ_EMPTY(&n->fault.held));
    timer_del(n->fault.release_timer);

    if (n->fault.stalled) {
        n->fault.stalled = false;
        timer_del(n->fault.return_timer);
    }
}

static bool nvme_fault_is_sound(const NvmeFault *f, Error **errp)
{
    const char *kind = NvmeFaultKind_str(f->kind);
    bool lasts = f->kind == NVME_FAULT_KIND_DELAY ||
                 f->kind == NVME_FAULT_KIND_DEFER ||
                 f->kind == NVME_FAULT_KIND_STALL;

    if (lasts && !f->has_us) {
        error_setg(errp, "fault '%s' needs 'us'", kind);
        return false;
    }
    if (!lasts && f->kind != NVME_FAULT_KIND_GONE && f->has_us) {
        error_setg(errp, "fault '%s' does not take 'us'", kind);
        return false;
    }
    if (f->has_us && f->us > INT64_MAX / 2 / SCALE_US) {
        error_setg(errp, "'us' is too long");
        return false;
    }
    if ((f->kind == NVME_FAULT_KIND_FAIL) != f->has_status) {
        error_setg(errp, "'status' belongs to fault 'fail'");
        return false;
    }
    if (f->has_status && (!f->status || f->status >= NVME_NO_COMPLETE)) {
        error_setg(errp, "'status' is not a Status Field of a failure");
        return false;
    }
    if (f->has_every && !f->every) {
        error_setg(errp, "'every' cannot be 0");
        return false;
    }

    return true;
}

static void nvme_get_faults(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    NvmeCtrl *n = NVME(obj);

    visit_type_NvmeFaultList(v, name, &n->fault.rules, errp);
}

static void nvme_set_faults(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    NvmeCtrl *n = NVME(obj);
    g_autoptr(NvmeFaultList) rules = NULL;
    NvmeFaultList *l;

    if (!visit_type_NvmeFaultList(v, name, &rules, errp)) {
        return;
    }

    for (l = rules; l; l = l->next) {
        if (!nvme_fault_is_sound(l->value, errp)) {
            return;
        }
        l->value->has_seen = l->value->has_hits = true;
        l->value->seen = l->value->hits = 0;
    }

    /* Neither the faults nor what they hold back can be moved */
    if (rules && !n->fault.migration_blocker) {
        error_setg(&n->fault.migration_blocker,
                   "Migration is not supported for an nvme device with faults");
        if (migrate_add_blocker(&n->fault.migration_blocker, errp) < 0) {
            return;
        }
    }

    qapi_free_NvmeFaultList(n->fault.rules);
    n->fault.rules = g_steal_pointer(&rules);

    if (n->fault.gone || n->fault.stalled) {
        timer_del(n->fault.return_timer);
        nvme_fault_return(n);
    }
}

void nvme_fault_add_property(Object *obj)
{
    object_property_add(obj, "faults", "NvmeFaultsWrapper",
                        &NvmeFaultsWrapper_type_info, nvme_get_faults,
                        nvme_set_faults, NULL, NULL);
    object_property_set_description(obj, "faults",
                                    "What goes wrong in the controller");
}

void nvme_fault_init(NvmeCtrl *n)
{
    QTAILQ_INIT(&n->fault.held);
    n->fault.release_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                          nvme_fault_release, n);
    n->fault.return_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                         nvme_fault_return, n);
}

void nvme_fault_exit(NvmeCtrl *n)
{
    timer_free(n->fault.release_timer);
    timer_free(n->fault.return_timer);
}

void nvme_fault_finalize(NvmeCtrl *n)
{
    qapi_free_NvmeFaultList(n->fault.rules);
    migrate_del_blocker(&n->fault.migration_blocker);
}
