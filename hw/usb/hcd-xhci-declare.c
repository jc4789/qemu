/*
 * USB xHCI controller emulation: what the controller declares
 *
 * The extended capabilities (the Supported Protocols and USB Legacy Support),
 * and the scratchpad buffers. The controller keeps nothing of value in the
 * scratchpad buffers. It keeps a stamp at the start of each, and for each
 * command it checks the stamp of one buffer and writes a new one. This finds
 * out a host that does not provide the buffers, or writes to them.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hcd-xhci.h"

#define XHCI_CAP_LEGACY   1
#define XHCI_CAP_PROTOCOL 2

#define USBLEGSUP_BIOS_OWNED (1u << 16)
#define USBLEGSUP_OS_OWNED   (1u << 24)
/* SMI enables that the host may write */
#define USBLEGCTLSTS_ENABLES 0x0000e011
#define USBLEGCTLSTS_OS_CHANGE (1u << 29)
/* Events that the host clears by writing 1 */
#define USBLEGCTLSTS_EVENTS  0xe0000000

/* How long the firmware takes to give the controller to the OS */
#define XHCI_HANDOFF_NS (2 * SCALE_MS)

/* Protocol Speed IDs: the speed, the link protocol and the ID */
static const uint32_t xhci_speeds_3_1[] = {
    0x00050134, 0x000a4135,
};
static const uint32_t xhci_speeds_3_2[] = {
    0x00050134, 0x000a4135, 0x000a4136, 0x00144137,
};

static bool xhci_parse_protocol(XHCIProtocol *p, const char *text, Error **errp)
{
    unsigned int major, minor, first, count;
    int end = 0;

    if (sscanf(text, "%1u.%2x:%2u:%2u%n", &major, &minor, &first, &count,
               &end) != 4 || text[end] || (major != 2 && major != 3) ||
        !first || !count || first + count - 1 > XHCI_MAXPORTS) {
        error_setg(errp, "protocols: '%s' is not <version>:<first port>:"
                   "<number of ports>", text);
        return false;
    }

    p->major = major;
    p->minor = minor;
    p->first = first;
    p->count = count;
    return true;
}

static bool xhci_parse_protocols(XHCIState *xhci, Error **errp)
{
    g_auto(GStrv) parts = g_strsplit(xhci->protocols, "+", -1);
    int i;

    if (!g_strv_length(parts) ||
        g_strv_length(parts) > ARRAY_SIZE(xhci->protocol)) {
        error_setg(errp, "protocols: from 1 to %zu are possible",
                   ARRAY_SIZE(xhci->protocol));
        return false;
    }

    xhci->numports_2 = xhci->numports_3 = 0;
    for (i = 0; parts[i]; i++) {
        XHCIProtocol *p = &xhci->protocol[i];

        if (!xhci_parse_protocol(p, parts[i], errp)) {
            return false;
        }
        if (p->major == 2) {
            xhci->numports_2 += p->count;
        } else {
            xhci->numports_3 += p->count;
        }
    }
    xhci->numprotocols = i;
    return true;
}

static void xhci_default_protocols(XHCIState *xhci)
{
    xhci->numprotocols = 0;
    if (xhci->numports_2) {
        xhci->protocol[xhci->numprotocols++] = (XHCIProtocol) {
            .major = 2, .first = xhci->numports_3 + 1,
            .count = xhci->numports_2,
        };
    }
    if (xhci->numports_3) {
        xhci->protocol[xhci->numprotocols++] = (XHCIProtocol) {
            .major = 3, .first = 1, .count = xhci->numports_3,
        };
    }
}

/*
 * Decide which port has which protocol. The first port of USB 2 and the first
 * port of USB 3 share a connector, and so on.
 */
bool xhci_declare_ports(XHCIState *xhci, Error **errp)
{
    unsigned int connectors[2] = {};
    int i, j;

    if (xhci->protocols) {
        if (!xhci_parse_protocols(xhci, errp)) {
            return false;
        }
        if (xhci->numports_2 > XHCI_MAXPORTS_2 ||
            xhci->numports_3 > XHCI_MAXPORTS_3) {
            error_setg(errp, "protocols: at most %d ports of USB 2 and %d "
                       "ports of USB 3 are possible", XHCI_MAXPORTS_2,
                       XHCI_MAXPORTS_3);
            return false;
        }
    } else {
        xhci->numports_2 = MIN(xhci->numports_2, XHCI_MAXPORTS_2);
        xhci->numports_3 = MIN(xhci->numports_3, XHCI_MAXPORTS_3);
        xhci_default_protocols(xhci);
    }
    xhci->numports = xhci->numports_2 + xhci->numports_3;

    for (i = 0; i < xhci->numprotocols; i++) {
        const XHCIProtocol *p = &xhci->protocol[i];
        bool usb3 = p->major == 3;

        for (j = 0; j < p->count; j++) {
            unsigned int index = p->first - 1 + j;
            unsigned int connector = connectors[usb3]++;
            XHCIPort *port = &xhci->ports[index];

            if (index >= xhci->numports || port->uport) {
                error_setg(errp, "protocols: the ports must be 1 to %d, each "
                           "once", xhci->numports);
                return false;
            }

            port->portnr = index + 1;
            port->uport = &xhci->uports[connector];
            port->speedmask = usb3 ? USB_SPEED_MASK_SUPER :
                              USB_SPEED_MASK_LOW | USB_SPEED_MASK_FULL |
                              USB_SPEED_MASK_HIGH;
            snprintf(port->name, sizeof(port->name), "usb%d port #%d",
                     usb3 ? 3 : 2, connector + 1);
            xhci->port_of[usb3][connector] = index;
        }
    }

    return true;
}

static void xhci_ext_reset_legacy(XHCIState *xhci)
{
    /* The firmware owns the controller and wants to hear of a request */
    xhci->ext_caps[0] |= USBLEGSUP_BIOS_OWNED;
    xhci->ext_caps[0] &= ~USBLEGSUP_OS_OWNED;
    xhci->ext_caps[1] = USBLEGCTLSTS_ENABLES;
}

static void xhci_handoff(void *opaque)
{
    XHCIState *xhci = opaque;

    if (xhci->ext_caps[0] & USBLEGSUP_OS_OWNED) {
        xhci->ext_caps[0] &= ~USBLEGSUP_BIOS_OWNED;
        xhci->ext_caps[1] &= ~USBLEGCTLSTS_ENABLES;
    }
}

/* Fill in the extended capabilities. The legacy support comes first. */
void xhci_declare_capabilities(XHCIState *xhci)
{
    uint32_t *cap = xhci->ext_caps;
    uint32_t *last = cap;
    int i;

    if (xhci->legacy_support) {
        /* USBLEGSUP, USBLEGCTLSTS and two reserved registers */
        cap[0] = XHCI_CAP_LEGACY | 4 << 8;
        cap += 4;
        xhci->handoff_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, xhci_handoff,
                                           xhci);
        xhci_ext_reset_legacy(xhci);
    }

    for (i = 0; i < xhci->numprotocols; i++) {
        const XHCIProtocol *p = &xhci->protocol[i];
        const uint32_t *speeds = NULL;
        unsigned int count = 0;

        if (p->major == 3 && p->minor >= 0x20) {
            speeds = xhci_speeds_3_2;
            count = ARRAY_SIZE(xhci_speeds_3_2);
        } else if (p->major == 3 && p->minor >= 0x10) {
            speeds = xhci_speeds_3_1;
            count = ARRAY_SIZE(xhci_speeds_3_1);
        }

        last = cap;
        cap[0] = XHCI_CAP_PROTOCOL | (4 + count) << 8 | p->minor << 16 |
                 (uint32_t)p->major << 24;
        cap[1] = 0x20425355; /* "USB " */
        cap[2] = p->first | p->count << 8 | count << 28;
        cap[3] = 0;
        if (count) {
            memcpy(cap + 4, speeds, count * sizeof(*speeds));
        }
        cap += 4 + count;
    }
    last[0] &= ~0xff00;

    assert(cap <= xhci->ext_caps + ARRAY_SIZE(xhci->ext_caps));
}

static uint64_t xhci_ext_read(void *opaque, hwaddr addr, unsigned size)
{
    XHCIState *xhci = opaque;

    if (xhci->fault.gone) {
        return MAKE_64BIT_MASK(0, size * 8);
    }

    return extract32(xhci->ext_caps[addr / 4], (addr & 3) * 8, size * 8);
}

static void xhci_ext_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    XHCIState *xhci = opaque;
    uint32_t shift = (addr & 3) * 8;
    uint32_t written = MAKE_64BIT_MASK(shift, size * 8);
    uint32_t value = val << shift;
    uint32_t *cap = xhci->ext_caps;

    if (xhci->fault.gone || !xhci->legacy_support || addr >= 8) {
        return;
    }

    if (addr >= 4) {
        uint32_t enables = USBLEGCTLSTS_ENABLES & written;

        cap[1] = (cap[1] & ~enables) | (value & enables);
        cap[1] &= ~(value & USBLEGCTLSTS_EVENTS);
        return;
    }

    written &= USBLEGSUP_BIOS_OWNED | USBLEGSUP_OS_OWNED;
    value = (cap[0] & ~written) | (value & written);
    if ((cap[0] ^ value) & USBLEGSUP_OS_OWNED) {
        cap[1] |= USBLEGCTLSTS_OS_CHANGE;
    }
    cap[0] = value;

    if ((value & USBLEGSUP_OS_OWNED) && (value & USBLEGSUP_BIOS_OWNED)) {
        timer_mod(xhci->handoff_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + XHCI_HANDOFF_NS);
    }
}

const MemoryRegionOps xhci_ext_ops = {
    .read = xhci_ext_read,
    .write = xhci_ext_write,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

void xhci_declare_reset(XHCIState *xhci)
{
    if (xhci->legacy_support) {
        timer_del(xhci->handoff_timer);
        xhci_ext_reset_legacy(xhci);
    }
}

void xhci_declare_exit(XHCIState *xhci)
{
    timer_free(xhci->handoff_timer);
    xhci->handoff_timer = NULL;
    xhci_scratchpads_drop(xhci);
}

typedef struct QEMU_PACKED XHCIStamp {
    uint64_t index;
    uint64_t stamp;
} XHCIStamp;

static bool xhci_scratchpad_write(XHCIState *xhci, uint32_t i)
{
    XHCIScratchpad *pad = &xhci->scratchpad[i];
    XHCIStamp stamp;

    pad->stamp = ++xhci->scratchpad_writes;
    stamp.index = cpu_to_le64(i);
    stamp.stamp = cpu_to_le64(pad->stamp);

    if (dma_memory_write(xhci->as, pad->addr, &stamp, sizeof(stamp),
                         MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        XHCI_GUEST_ERR("cannot write scratchpad buffer %" PRIu32 " at 0x%"
                       PRIx64, i, (uint64_t)pad->addr);
        return false;
    }
    return true;
}

/* The controller starts to run: take the buffers that the host provides */
bool xhci_scratchpads_take(XHCIState *xhci)
{
    dma_addr_t dcbaap = xhci->dcbaap_low |
                        (dma_addr_t)xhci->dcbaap_high << 32;
    uint64_t array;
    uint32_t i;

    if (!xhci->numscratchpads || xhci->scratchpad) {
        return true;
    }

    if (ldq_le_dma(xhci->as, dcbaap, &array, MEMTXATTRS_UNSPECIFIED) !=
        MEMTX_OK || !array || (array & 0x3f)) {
        XHCI_GUEST_ERR("no scratchpad buffer array in the Device Context Base "
                       "Address Array");
        return false;
    }

    xhci->scratchpad = g_new0(XHCIScratchpad, xhci->numscratchpads);
    xhci->next_scratchpad = 0;
    for (i = 0; i < xhci->numscratchpads; i++) {
        uint64_t addr;

        if (ldq_le_dma(xhci->as, array + i * sizeof(addr), &addr,
                       MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
            !addr || (addr & 0xfff)) {
            XHCI_GUEST_ERR("scratchpad buffer %" PRIu32 " is not a page", i);
            return false;
        }
        xhci->scratchpad[i].addr = addr;
        if (!xhci_scratchpad_write(xhci, i)) {
            return false;
        }
    }
    return true;
}

/* Use one buffer. Returns false if it is not as the controller left it */
bool xhci_scratchpads_use(XHCIState *xhci)
{
    uint32_t i = xhci->next_scratchpad;
    XHCIScratchpad *pad;
    XHCIStamp found;

    if (!xhci->scratchpad) {
        return true;
    }

    pad = &xhci->scratchpad[i];
    xhci->next_scratchpad = (i + 1) % xhci->numscratchpads;

    if (dma_memory_read(xhci->as, pad->addr, &found, sizeof(found),
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
        le64_to_cpu(found.index) != i ||
        le64_to_cpu(found.stamp) != pad->stamp) {
        XHCI_GUEST_ERR("the host has written to scratchpad buffer %" PRIu32
                       " at 0x%" PRIx64, i, (uint64_t)pad->addr);
        return false;
    }

    return xhci_scratchpad_write(xhci, i);
}

void xhci_scratchpads_drop(XHCIState *xhci)
{
    g_clear_pointer(&xhci->scratchpad, g_free);
}
