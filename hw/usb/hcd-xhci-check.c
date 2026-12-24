/*
 * USB xHCI controller emulation: finding out errors of the host
 *
 * A real controller sends what the contexts and TRBs say over the wires, so
 * an error in them breaks the transfers. The emulated controller gives each
 * packet to the emulated device directly and would not notice. These checks
 * compare the contexts and TRBs with the rules of the xHCI specification, with
 * the topology and with the descriptors of the device.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hcd-xhci.h"
#include "desc.h"

#define SLOT_ROUTE(ctx)       extract32((ctx)[0], 0, 20)
#define SLOT_SPEED(ctx)       extract32((ctx)[0], 20, 4)
#define SLOT_MTT(ctx)         extract32((ctx)[0], 25, 1)
#define SLOT_HUB(ctx)         extract32((ctx)[0], 26, 1)
#define SLOT_ENTRIES(ctx)     extract32((ctx)[0], 27, 5)
#define SLOT_PORTS(ctx)       extract32((ctx)[1], 24, 8)
#define SLOT_PARENT_SLOT(ctx) extract32((ctx)[2], 0, 8)
#define SLOT_PARENT_PORT(ctx) extract32((ctx)[2], 8, 8)
#define SLOT_INTERRUPTER(ctx) extract32((ctx)[2], 22, 10)

#define EP_MAX_PSTREAMS(ctx)  extract32((ctx)[0], 10, 5)
#define EP_INTERVAL(ctx)      extract32((ctx)[0], 16, 8)
#define EP_CERR(ctx)          extract32((ctx)[1], 1, 2)
#define EP_TYPE(ctx)          extract32((ctx)[1], 3, 3)
#define EP_MAX_BURST(ctx)     extract32((ctx)[1], 8, 8)
#define EP_MAX_PACKET(ctx)    extract32((ctx)[1], 16, 16)

/* The Protocol Speed ID of a device that has one lane */
static unsigned int xhci_speed_id(const USBDevice *dev)
{
    switch (dev->speed) {
    case USB_SPEED_FULL:
        return 1;
    case USB_SPEED_LOW:
        return 2;
    case USB_SPEED_HIGH:
        return 3;
    default:
        return 4;
    }
}

static const char *xhci_name(const USBDevice *dev)
{
    return dev->product_desc[0] ? dev->product_desc : "USB device";
}

/*
 * The nearest high speed hub above a low or full speed device, and its port.
 * The hub splits the transactions of the device.
 */
static USBPort *xhci_translator(XHCIState *xhci, const USBDevice *dev,
                                unsigned int *port)
{
    g_autofree char *path = g_strdup(dev->port->path);
    USBPort *hub;
    char *dot;

    if (dev->speed != USB_SPEED_LOW && dev->speed != USB_SPEED_FULL) {
        return NULL;
    }

    while ((dot = strrchr(path, '.'))) {
        *dot = '\0';
        QTAILQ_FOREACH(hub, &xhci->bus.used, next) {
            if (!strcmp(hub->path, path) && hub->dev &&
                hub->dev->speed == USB_SPEED_HIGH) {
                *port = atoi(dot + 1);
                return hub;
            }
        }
    }
    return NULL;
}

static bool xhci_check_parent(XHCIState *xhci, const USBDevice *dev,
                              const uint32_t *slot)
{
    unsigned int port = 0, slotid = 0, mtt = 0;
    USBPort *hub = xhci_translator(xhci, dev, &port);

    if (hub) {
        uint32_t hub_ctx[4];

        while (slotid < xhci->numslots && xhci->slots[slotid].uport != hub) {
            slotid++;
        }
        if (slotid++ == xhci->numslots) {
            XHCI_GUEST_ERR("%s: its high speed hub has no slot",
                           xhci_name(dev));
            return false;
        }

        if (dma_memory_read(xhci->as, xhci->slots[slotid - 1].ctx, hub_ctx,
                            sizeof(hub_ctx), MEMTXATTRS_UNSPECIFIED) !=
            MEMTX_OK) {
            return false;
        }
        le32_to_cpus(&hub_ctx[0]);
        le32_to_cpus(&hub_ctx[1]);
        mtt = SLOT_MTT(hub_ctx);

        if (!SLOT_HUB(hub_ctx) || SLOT_PORTS(hub_ctx) < port) {
            XHCI_GUEST_ERR("%s: slot %u is a hub, but its context has Hub %u "
                           "and Number of Ports %u", xhci_name(dev), slotid,
                           SLOT_HUB(hub_ctx), SLOT_PORTS(hub_ctx));
            return false;
        }
    }

    if (SLOT_PARENT_SLOT(slot) != slotid || SLOT_PARENT_PORT(slot) != port ||
        SLOT_MTT(slot) != mtt) {
        XHCI_GUEST_ERR("%s: Parent Hub Slot ID %u, Parent Port Number %u and "
                       "MTT %u must be %u, %u and %u", xhci_name(dev),
                       SLOT_PARENT_SLOT(slot), SLOT_PARENT_PORT(slot),
                       SLOT_MTT(slot), slotid, port, mtt);
        return false;
    }

    return true;
}

static bool xhci_control_packet_is_sound(const USBDevice *dev,
                                         unsigned int size)
{
    switch (dev->speed) {
    case USB_SPEED_LOW:
        return size == 8;
    case USB_SPEED_FULL:
        return size == 8 || size == 16 || size == 32 || size == 64;
    case USB_SPEED_HIGH:
        return size == 64;
    default:
        return size == 512;
    }
}

/* The Input Contexts of an Address Device Command (6.2.2.1 and 6.2.3.1) */
bool xhci_check_address(XHCIState *xhci, const USBDevice *dev,
                        const uint32_t *slot, const uint32_t *ep0)
{
    if (SLOT_SPEED(slot) != xhci_speed_id(dev)) {
        XHCI_GUEST_ERR("%s: Speed %u must be %u", xhci_name(dev),
                       SLOT_SPEED(slot), xhci_speed_id(dev));
        return false;
    }

    if (SLOT_ENTRIES(slot) != 1 || SLOT_HUB(slot) || SLOT_PORTS(slot)) {
        XHCI_GUEST_ERR("%s: Context Entries %u, Hub %u and Number of Ports %u "
                       "must be 1, 0 and 0", xhci_name(dev),
                       SLOT_ENTRIES(slot), SLOT_HUB(slot), SLOT_PORTS(slot));
        return false;
    }

    if (SLOT_INTERRUPTER(slot) >= xhci->numintrs) {
        XHCI_GUEST_ERR("%s: Interrupter Target %u does not exist",
                       xhci_name(dev), SLOT_INTERRUPTER(slot));
        return false;
    }

    if (EP_TYPE(ep0) != 4 || EP_MAX_BURST(ep0) || EP_INTERVAL(ep0) ||
        EP_MAX_PSTREAMS(ep0) || !(ep0[2] & 1) ||
        !xhci_control_packet_is_sound(dev, EP_MAX_PACKET(ep0))) {
        XHCI_GUEST_ERR("%s: endpoint 0: EP Type %u, Max Packet Size %u, Max "
                       "Burst Size %u, Interval %u, MaxPStreams %u, DCS %u",
                       xhci_name(dev), EP_TYPE(ep0), EP_MAX_PACKET(ep0),
                       EP_MAX_BURST(ep0), EP_INTERVAL(ep0),
                       EP_MAX_PSTREAMS(ep0), ep0[2] & 1);
        return false;
    }

    return xhci_check_parent(xhci, dev, slot);
}

/* The Endpoint Context for endpoint 0 of an Evaluate Context Command */
bool xhci_check_evaluate(const USBDevice *dev, const uint32_t *ep0)
{
    if (!xhci_control_packet_is_sound(dev, EP_MAX_PACKET(ep0))) {
        XHCI_GUEST_ERR("%s: endpoint 0: Max Packet Size %u", xhci_name(dev),
                       EP_MAX_PACKET(ep0));
        return false;
    }

    return true;
}

/*
 * An Input Endpoint Context of a Configure Endpoint Command (6.2.3.2), with
 * the limits for the type of the endpoint and the speed of the device
 */
bool xhci_check_configure(const USBDevice *dev, unsigned int epid,
                          const uint32_t *slot, const uint32_t *ep)
{
    unsigned int type = EP_TYPE(ep);
    bool super = dev->speed >= USB_SPEED_SUPER;
    bool high = dev->speed == USB_SPEED_HIGH;
    unsigned int packet, burst = 0, interval_min = 0, interval_max = 15;
    bool sound = true;

    if (epid > SLOT_ENTRIES(slot)) {
        XHCI_GUEST_ERR("%s: endpoint context %u is beyond Context Entries %u",
                       xhci_name(dev), epid, SLOT_ENTRIES(slot));
        return false;
    }

    switch (type & 3) {
    case 0:     /* Control, or not valid */
        packet = super ? 512 : 64;
        interval_max = 0;
        sound = type == 4;
        break;
    case 1:     /* Isoch */
        packet = high || super ? 1024 : 1023;
        burst = super ? 15 : high ? 2 : 0;
        if (!high && !super) {
            interval_min = 3;
            interval_max = 18;
        }
        sound = dev->speed != USB_SPEED_LOW && !EP_CERR(ep);
        break;
    case 2:     /* Bulk */
        packet = super ? 1024 : high ? 512 : 64;
        burst = super ? 15 : 0;
        /* A high speed OUT endpoint may give its NAK rate here */
        interval_max = 255;
        sound = dev->speed != USB_SPEED_LOW &&
                EP_MAX_PACKET(ep) == (high || super ? packet :
                                      EP_MAX_PACKET(ep));
        break;
    default:    /* Interrupt */
        packet = high || super ? 1024 :
                 dev->speed == USB_SPEED_FULL ? 64 : 8;
        burst = super ? 15 : high ? 2 : 0;
        if (!high && !super) {
            interval_min = 3;
            interval_max = 10;
        }
        break;
    }

    /* The direction: IN endpoints have the odd contexts and types 5 to 7 */
    if (type != 4 && (type > 4) != (epid & 1)) {
        sound = false;
    }

    if (!sound || !EP_MAX_PACKET(ep) || EP_MAX_PACKET(ep) > packet ||
        EP_MAX_BURST(ep) > burst || EP_INTERVAL(ep) < interval_min ||
        EP_INTERVAL(ep) > interval_max ||
        (EP_MAX_PSTREAMS(ep) && (!super || (type & 3) != 2)) ||
        !((ep[2] & ~0xf) | ep[3])) {
        XHCI_GUEST_ERR("%s: endpoint context %u is not valid: EP Type %u, Max "
                       "Packet Size %u, Max Burst Size %u, Interval %u, CErr "
                       "%u, MaxPStreams %u, TR Dequeue Pointer 0x%x%08x",
                       xhci_name(dev), epid, type, EP_MAX_PACKET(ep),
                       EP_MAX_BURST(ep), EP_INTERVAL(ep), EP_CERR(ep),
                       EP_MAX_PSTREAMS(ep), ep[3], ep[2]);
        return false;
    }

    return true;
}

static const USBDescEndpoint *xhci_descriptor(const USBEndpoint *ep)
{
    const USBDescIface *iface = ep->ifnum < USB_MAX_INTERFACES ?
                                ep->dev->ifaces[ep->ifnum] : NULL;
    uint8_t address = ep->nr | (ep->pid == USB_TOKEN_IN ? USB_DIR_IN : 0);
    int i;

    for (i = 0; iface && i < iface->bNumEndpoints; i++) {
        if (iface->eps[i].bEndpointAddress == address) {
            return &iface->eps[i];
        }
    }
    return NULL;
}

/*
 * Before the first transfer: an Endpoint Context against the descriptors. The
 * host configures the controller before the device, so this cannot be found out
 * at the Configure Endpoint Command.
 */
void xhci_check_endpoint(const USBEndpoint *ep, const uint32_t *ctx)
{
    static const uint8_t types[] = {
        USB_ENDPOINT_XFER_CONTROL, USB_ENDPOINT_XFER_ISOC,
        USB_ENDPOINT_XFER_BULK, USB_ENDPOINT_XFER_INT,
    };
    const USBDescEndpoint *desc = xhci_descriptor(ep);
    const USBDevice *dev = ep->dev;
    unsigned int packet, burst = 0, interval = 0;
    bool periodic;

    if (!ep->nr) {
        return;
    }

    if (ep->type == USB_ENDPOINT_XFER_INVALID) {
        XHCI_GUEST_ERR("%s: endpoint %u does not exist in the configuration "
                       "that is set", xhci_name(dev), ep->nr);
        return;
    }

    if (ep->type != types[EP_TYPE(ctx) & 3]) {
        XHCI_GUEST_ERR("%s: endpoint %u: EP Type %u is not the type %u of the "
                       "descriptor", xhci_name(dev), ep->nr, EP_TYPE(ctx),
                       ep->type);
    }

    if (!desc) {
        return;
    }

    periodic = ep->type == USB_ENDPOINT_XFER_INT ||
               ep->type == USB_ENDPOINT_XFER_ISOC;
    packet = desc->wMaxPacketSize & 0x7ff;
    if (dev->speed >= USB_SPEED_SUPER) {
        burst = desc->bMaxBurst;
    } else if (dev->speed == USB_SPEED_HIGH && periodic) {
        burst = extract32(desc->wMaxPacketSize, 11, 2);
    }
    if (EP_MAX_PACKET(ctx) != packet || EP_MAX_BURST(ctx) != burst) {
        XHCI_GUEST_ERR("%s: endpoint %u: Max Packet Size %u and Max Burst Size "
                       "%u must be %u and %u", xhci_name(dev), ep->nr,
                       EP_MAX_PACKET(ctx), EP_MAX_BURST(ctx), packet, burst);
    }

    if (periodic && desc->bInterval) {
        if (dev->speed >= USB_SPEED_HIGH) {
            interval = MIN(desc->bInterval, 16) - 1;
        } else if (ep->type == USB_ENDPOINT_XFER_ISOC) {
            interval = MIN(desc->bInterval, 16) + 2;
        } else {
            interval = MIN(31 - clz32(desc->bInterval) + 3, 10);
        }
        if (EP_INTERVAL(ctx) != interval) {
            XHCI_GUEST_ERR("%s: endpoint %u: Interval %u must be %u",
                           xhci_name(dev), ep->nr, EP_INTERVAL(ctx), interval);
        }
    }
}

/*
 * A Transfer Descriptor other than one of a control endpoint: the buffers (the
 * note in 6.4.1), the fragments (4.11.7.1) and the TD Size (4.11.2.4)
 */
bool xhci_check_td(const USBDevice *dev, unsigned int epid,
                   const uint32_t *ctx, const XHCITRB *trbs, unsigned int count)
{
    unsigned int packet = EP_MAX_PACKET(ctx);
    unsigned int payload = packet * (EP_MAX_BURST(ctx) + 1);
    bool isoch = (EP_TYPE(ctx) & 3) == 1;
    uint64_t total = 0, sum = 0, packets;
    unsigned int i, last = 0;

    if (!packet) {
        return true;
    }

    for (i = 0; i < count; i++) {
        if (TRB_TYPE(trbs[i]) == TR_NORMAL || TRB_TYPE(trbs[i]) == TR_ISOCH) {
            total += trbs[i].status & 0x1ffff;
            last = i;
        }
    }
    packets = DIV_ROUND_UP(total, packet);

    for (i = 0; i < count; i++) {
        const XHCITRB *trb = &trbs[i];
        uint32_t length = trb->status & 0x1ffff;
        uint64_t remaining;

        if (TRB_TYPE(*trb) != TR_NORMAL && TRB_TYPE(*trb) != TR_ISOCH) {
            continue;
        }

        if (i && trb->addr != trbs[i - 1].addr + TRB_SIZE && sum % payload) {
            XHCI_GUEST_ERR("%s: endpoint context %u: a TD goes to the next "
                           "segment after %" PRIu64 " bytes, which is not a "
                           "multiple of the Max Burst Payload %u",
                           xhci_name(dev), epid, sum, payload);
            return false;
        }

        if (!(trb->control & TRB_TR_IDT) &&
            (trb->parameter & 0xffff) + length > 0x10000) {
            XHCI_GUEST_ERR("%s: endpoint context %u: the buffer 0x%" PRIx64
                           " with %u bytes spans a 64 KiB boundary",
                           xhci_name(dev), epid, trb->parameter, length);
            return false;
        }

        sum += length;
        remaining = i == last ? 0 : MIN(packets - sum / packet, 31);
        if (!isoch && extract32(trb->status, 17, 5) != remaining) {
            XHCI_GUEST_ERR("%s: endpoint context %u: the TD Size of TRB %u of "
                           "%u is %u and must be %" PRIu64, xhci_name(dev),
                           epid, i + 1, count, extract32(trb->status, 17, 5),
                           remaining);
            return false;
        }
    }

    return true;
}
