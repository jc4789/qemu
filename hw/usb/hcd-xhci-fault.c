/*
 * USB xHCI controller emulation: faults
 *
 * The faults property holds the faults that the controller is to have. Each
 * transfer is compared with them before it starts.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-type-infos-xhci.h"
#include "qapi/qapi-visit-xhci.h"
#include "qemu/timer.h"
#include "migration/blocker.h"
#include "hcd-xhci.h"
#include "trace.h"

static bool xhci_fault_occurs(XhciFault *f, const USBEndpoint *ep)
{
    uint8_t address = ep->nr | (ep->nr && ep->pid == USB_TOKEN_IN ?
                                USB_DIR_IN : 0);
    uint64_t skip = f->has_skip ? f->skip : 0;
    uint64_t every = f->has_every ? f->every : 1;

    if ((f->device && g_strcmp0(f->device, DEVICE(ep->dev)->id)) ||
        (f->has_endpoint && f->endpoint != address)) {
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

static void xhci_fault_return_after(XHCIState *xhci, const XhciFault *f)
{
    if (f->has_us) {
        timer_mod(xhci->fault.return_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + f->us * SCALE_US);
    }
}

/* What becomes of a transfer of ep that is about to start */
XHCIFate xhci_fault_transfer(XHCIState *xhci, const USBEndpoint *ep)
{
    XHCIFate fate = { .ccode = CC_SUCCESS };
    XhciFaultList *l;

    for (l = xhci->fault.rules; l; l = l->next) {
        XhciFault *f = l->value;

        if (!xhci_fault_occurs(f, ep)) {
            continue;
        }

        trace_usb_xhci_fault(XhciFaultKind_str(f->kind), ep->dev->addr,
                             ep->nr);

        switch (f->kind) {
        case XHCI_FAULT_KIND_DELAY:
            fate.delay_ns = f->us * SCALE_US;
            break;
        case XHCI_FAULT_KIND_LOSE:
            fate.lost = true;
            break;
        case XHCI_FAULT_KIND_TRANSACTION_ERROR:
            fate.ccode = CC_USB_TRANSACTION_ERROR;
            break;
        case XHCI_FAULT_KIND_SPLIT_ERROR:
            fate.ccode = CC_SPLIT_TRANSACTION_ERROR;
            break;
        case XHCI_FAULT_KIND_BABBLE:
            fate.ccode = CC_BABBLE_DETECTED;
            break;
        case XHCI_FAULT_KIND_STALL:
            fate.ccode = CC_STALL_ERROR;
            break;
        case XHCI_FAULT_KIND_NO_IRQ:
            xhci->fault.no_irq = true;
            break;
        case XHCI_FAULT_KIND_DISCONNECT:
            if (!xhci->fault.absent) {
                xhci->fault.absent = USB_DEVICE(object_ref(OBJECT(ep->dev)));
                xhci->fault.absent_us = f->has_us ? f->us : 0;
                qemu_bh_schedule(xhci->fault.disconnect_bh);
            }
            break;
        case XHCI_FAULT_KIND_LOSE_COMMAND:
            xhci->fault.lose_command = true;
            break;
        case XHCI_FAULT_KIND_FATAL:
            xhci_host_system_error(xhci);
            fate.lost = true;
            break;
        case XHCI_FAULT_KIND_GONE:
            xhci->fault.gone = true;
            xhci_fault_return_after(xhci, f);
            fate.lost = true;
            break;
        default:
            g_assert_not_reached();
        }
        break;
    }

    return fate;
}

static void xhci_fault_disconnect(void *opaque)
{
    XHCIState *xhci = opaque;
    USBDevice *dev = xhci->fault.absent;

    if (dev->attached) {
        usb_device_detach(dev);
    }
    if (xhci->fault.absent_us) {
        timer_mod(xhci->fault.connect_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  xhci->fault.absent_us * SCALE_US);
    }
}

static void xhci_fault_connect(void *opaque)
{
    XHCIState *xhci = opaque;
    USBDevice *dev = xhci->fault.absent;

    if (!dev) {
        return;
    }

    if (DEVICE(dev)->realized && !dev->attached) {
        usb_device_attach(dev, NULL);
    }
    xhci->fault.absent = NULL;
    object_unref(OBJECT(dev));
}

static void xhci_fault_return(void *opaque)
{
    XHCIState *xhci = opaque;

    xhci->fault.gone = false;
    if (xhci->hostOpaque) {
        device_cold_reset(xhci->hostOpaque);
    }
}

static bool xhci_fault_is_sound(const XhciFault *f, Error **errp)
{
    const char *kind = XhciFaultKind_str(f->kind);

    if (f->kind == XHCI_FAULT_KIND_DELAY && !f->has_us) {
        error_setg(errp, "fault '%s' needs 'us'", kind);
        return false;
    }
    if (f->has_us && f->kind != XHCI_FAULT_KIND_DELAY &&
        f->kind != XHCI_FAULT_KIND_DISCONNECT &&
        f->kind != XHCI_FAULT_KIND_GONE) {
        error_setg(errp, "fault '%s' does not take 'us'", kind);
        return false;
    }
    if (f->has_us && f->us > INT64_MAX / 2 / SCALE_US) {
        error_setg(errp, "'us' is too long");
        return false;
    }
    if (f->has_every && !f->every) {
        error_setg(errp, "'every' cannot be 0");
        return false;
    }

    return true;
}

static void xhci_get_faults(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    XHCIState *xhci = XHCI(obj);

    visit_type_XhciFaultList(v, name, &xhci->fault.rules, errp);
}

static void xhci_set_faults(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    XHCIState *xhci = XHCI(obj);
    g_autoptr(XhciFaultList) rules = NULL;
    XhciFaultList *l;

    if (!visit_type_XhciFaultList(v, name, &rules, errp)) {
        return;
    }

    for (l = rules; l; l = l->next) {
        if (!xhci_fault_is_sound(l->value, errp)) {
            return;
        }
        l->value->has_seen = l->value->has_hits = true;
        l->value->seen = l->value->hits = 0;
    }

    /* Neither the faults nor the transfers that they hold up can be moved */
    if (rules && !xhci->fault.migration_blocker) {
        error_setg(&xhci->fault.migration_blocker,
                   "Migration is not supported for an xHCI device with faults");
        if (migrate_add_blocker(&xhci->fault.migration_blocker, errp) < 0) {
            return;
        }
    }

    qapi_free_XhciFaultList(xhci->fault.rules);
    xhci->fault.rules = g_steal_pointer(&rules);
    xhci->fault.lose_command = false;

    if (xhci->fault.absent) {
        timer_del(xhci->fault.connect_timer);
        xhci_fault_connect(xhci);
    }

    if (xhci->fault.gone) {
        timer_del(xhci->fault.return_timer);
        xhci_fault_return(xhci);
    }
}

void xhci_fault_add_property(Object *obj)
{
    object_property_add(obj, "faults", "XhciFaultsWrapper",
                        &XhciFaultsWrapper_type_info, xhci_get_faults,
                        xhci_set_faults, NULL, NULL);
    object_property_set_description(obj, "faults",
                                    "What goes wrong in the controller");
}

void xhci_fault_init(XHCIState *xhci)
{
    xhci->fault.return_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                            xhci_fault_return, xhci);
    xhci->fault.connect_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                             xhci_fault_connect, xhci);
    xhci->fault.disconnect_bh = qemu_bh_new(xhci_fault_disconnect, xhci);
}

void xhci_fault_exit(XHCIState *xhci)
{
    timer_free(xhci->fault.return_timer);
    timer_free(xhci->fault.connect_timer);
    qemu_bh_delete(xhci->fault.disconnect_bh);
    if (xhci->fault.absent) {
        object_unref(OBJECT(xhci->fault.absent));
        xhci->fault.absent = NULL;
    }
}

void xhci_fault_finalize(XHCIState *xhci)
{
    qapi_free_XhciFaultList(xhci->fault.rules);
    migrate_del_blocker(&xhci->fault.migration_blocker);
}
