/*
 * QTest testcase for how an emulated xHCI controller resembles a real one:
 * what it declares, what it refuses, how long it takes, and how it fails.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "libqtest.h"
#include "libqos/pci-pc.h"
#include "libqos/malloc-pc.h"

#define SLOT 4
#define PAGE (4 * KiB)
#define TRBS 64

/* registers */
#define HCSPARAMS1 0x04
#define HCSPARAMS2 0x08
#define HCCPARAMS1 0x10
#define DBOFF      0x14
#define RTSOFF     0x18
#define HCCPARAMS2 0x1c
#define USBCMD     0x00
#define USBSTS     0x04
#define CRCR       0x18
#define DCBAAP     0x30
#define CONFIG     0x38
#define PORTSC(p)  (0x400 + 0x10 * ((p) - 1))

#define CMD_RS     (1 << 0)
#define CMD_HCRST  (1 << 1)
#define STS_HCH    (1 << 0)
#define STS_HSE    (1 << 2)
#define STS_CNR    (1 << 11)
#define PORT_CCS   (1 << 0)
#define PORT_PED   (1 << 1)
#define PORT_PR    (1 << 4)
#define PORT_PP    (1 << 9)
#define PORT_CSC   (1 << 17)
#define PORT_PRC   (1 << 21)

#define TRB(type)  ((type) << 10)
#define TRB_IOC    (1 << 5)
#define TRB_IDT    (1 << 6)

enum { SETUP = 2, DATA = 3, STATUS = 4, NOOP = 8, ENABLE_SLOT = 9,
       ADDRESS_DEVICE = 11,
       CONFIGURE_ENDPOINT = 12, RESET_ENDPOINT = 14, STOP_ENDPOINT = 15,
       SET_TR_DEQUEUE = 16, NOOP_COMMAND = 23,
       TRANSFER_EVENT = 32, COMMAND_EVENT = 33 };

enum { SUCCESS = 1, TRANSACTION_ERROR = 4, STALL_ERROR = 6,
       PARAMETER_ERROR = 17,
       RING_STOPPED = 24, COMMAND_ABORTED = 25, STOPPED = 26 };

typedef struct Event {
    uint64_t pointer;
    unsigned int code, type, slot;
} Event;

typedef struct Xhci {
    QTestState *qts;
    QGuestAllocator alloc;
    QPCIBus *bus;
    QPCIDevice *dev;
    QPCIBar bar;
    uint32_t oper, runtime, doorbell, context;
    uint64_t dcbaa, commands, events, input, control, buffer;
    unsigned int command, event, transfer, slot, port;
} Xhci;

static uint32_t reg(Xhci *x, uint32_t offset)
{
    return qpci_io_readl(x->dev, x->bar, offset);
}

static void set_reg(Xhci *x, uint32_t offset, uint32_t value)
{
    qpci_io_writel(x->dev, x->bar, offset, value);
}

static void set_reg64(Xhci *x, uint32_t offset, uint64_t value)
{
    set_reg(x, offset, value);
    set_reg(x, offset + 4, value >> 32);
}

static uint64_t page(Xhci *x)
{
    uint64_t addr = guest_alloc(&x->alloc, PAGE);

    qtest_memset(x->qts, addr, 0, PAGE);
    return addr;
}

static Xhci *xhci_start(const char *options, const char *devices)
{
    Xhci *x = g_new0(Xhci, 1);

    x->qts = qtest_initf("-machine q35 -nodefaults -device qemu-xhci,id=xhci,"
                         "addr=%d%s%s %s", SLOT, *options ? "," : "", options,
                         devices);
    pc_alloc_init(&x->alloc, x->qts, 0);
    x->bus = qpci_new_pc(x->qts, &x->alloc);
    x->dev = qpci_device_find(x->bus, QPCI_DEVFN(SLOT, 0));
    g_assert(x->dev);
    qpci_device_enable(x->dev);
    x->bar = qpci_iomap(x->dev, 0, NULL);
    x->oper = reg(x, 0) & 0xff;
    x->runtime = reg(x, RTSOFF);
    x->doorbell = reg(x, DBOFF);
    x->context = reg(x, HCCPARAMS1) & (1 << 2) ? 64 : 32;
    return x;
}

static void xhci_stop(Xhci *x)
{
    qpci_iounmap(x->dev, x->bar);
    g_free(x->dev);
    qpci_free_pc(x->bus);
    alloc_destroy(&x->alloc);
    qtest_quit(x->qts);
    g_free(x);
}

/* Set up the rings and set Run/Stop */
static void run(Xhci *x)
{
    uint64_t table = page(x);
    uint32_t interrupter = x->runtime + 0x20;

    x->dcbaa = x->dcbaa ?: page(x);
    x->commands = page(x);
    x->events = page(x);
    x->command = x->event = 0;

    set_reg(x, x->oper + CONFIG, 8);
    set_reg64(x, x->oper + DCBAAP, x->dcbaa);
    qtest_writeq(x->qts, table, x->events);
    qtest_writel(x->qts, table + 8, TRBS);
    set_reg(x, interrupter + 0x08, 1);
    set_reg64(x, interrupter + 0x10, table);
    set_reg64(x, interrupter + 0x18, x->events);
    set_reg64(x, x->oper + CRCR, x->commands | 1);
    set_reg(x, x->oper + USBCMD, CMD_RS);
}

static bool next_event(Xhci *x, Event *e)
{
    uint64_t addr = x->events + 16 * x->event;
    uint32_t control = qtest_readl(x->qts, addr + 12);

    if (!(control & 1)) {
        return false;
    }

    e->pointer = qtest_readq(x->qts, addr);
    e->code = qtest_readl(x->qts, addr + 8) >> 24;
    e->type = (control >> 10) & 0x3f;
    e->slot = control >> 24;
    x->event++;
    g_assert_cmpuint(x->event, <, TRBS);
    set_reg64(x, x->runtime + 0x38, (addr + 16) | (1 << 3));
    return true;
}

/* The next event of this type; other events are dropped */
static Event wait_event(Xhci *x, unsigned int type)
{
    Event e;

    for (int i = 0; i < 1000; i++) {
        while (next_event(x, &e)) {
            if (e.type == type) {
                return e;
            }
        }
        g_usleep(1000);
    }
    g_assert_not_reached();
}

static bool has_event(Xhci *x, unsigned int type)
{
    Event e;

    while (next_event(x, &e)) {
        if (e.type == type) {
            return true;
        }
    }
    return false;
}

static uint64_t put_command(Xhci *x, uint64_t parameter, uint32_t control)
{
    uint64_t addr = x->commands + 16 * x->command++;

    qtest_writeq(x->qts, addr, parameter);
    qtest_writel(x->qts, addr + 8, 0);
    qtest_writel(x->qts, addr + 12, control | x->slot << 24 | 1);
    set_reg(x, x->doorbell, 0);
    return addr;
}

static unsigned int command(Xhci *x, uint64_t parameter, uint32_t control)
{
    uint64_t addr = put_command(x, parameter, control);
    Event e = wait_event(x, COMMAND_EVENT);

    g_assert_cmphex(e.pointer, ==, addr);
    if (control == TRB(ENABLE_SLOT) && e.code == SUCCESS) {
        x->slot = e.slot;
    }
    return e.code;
}

static uint64_t input(Xhci *x, unsigned int index)
{
    return x->input + index * x->context;
}

/* Reset the port with the device and prepare to address it */
static void find_device(Xhci *x, unsigned int speed)
{
    unsigned int ports = reg(x, HCSPARAMS1) >> 24;

    for (x->port = 1; x->port <= ports; x->port++) {
        if (reg(x, x->oper + PORTSC(x->port)) & PORT_CCS) {
            break;
        }
    }
    g_assert_cmpuint(x->port, <=, ports);
    set_reg(x, x->oper + PORTSC(x->port), PORT_PP | PORT_PR);
    g_assert_cmphex(reg(x, x->oper + PORTSC(x->port)) & (PORT_PED | PORT_PR),
                    ==, PORT_PED);

    g_assert_cmpuint(command(x, 0, TRB(ENABLE_SLOT)), ==, SUCCESS);
    qtest_writeq(x->qts, x->dcbaa + 8 * x->slot, page(x));

    x->input = page(x);
    x->control = page(x);
    x->buffer = page(x);
    x->transfer = 0;
    qtest_writel(x->qts, x->input + 4, 3);
    qtest_writel(x->qts, input(x, 1), 1 << 27 | speed << 20);
    qtest_writel(x->qts, input(x, 1) + 4, x->port << 16);
    qtest_writel(x->qts, input(x, 2) + 4, 8 << 16 | 4 << 3 | 3 << 1);
    qtest_writeq(x->qts, input(x, 2) + 8, x->control | 1);
}

/* A keyboard at full speed, with an address */
static Xhci *start_keyboard(const char *options)
{
    Xhci *x = xhci_start(options, "-device usb-kbd,id=kbd,bus=xhci.0,"
                                  "usb_version=1");

    run(x);
    find_device(x, 1);
    g_assert_cmpuint(command(x, x->input, TRB(ADDRESS_DEVICE)), ==, SUCCESS);
    return x;
}

static void put_transfer(Xhci *x, uint64_t parameter, uint32_t status,
                         uint32_t control)
{
    uint64_t addr = x->control + 16 * x->transfer++;

    qtest_writeq(x->qts, addr, parameter);
    qtest_writel(x->qts, addr + 8, status);
    qtest_writel(x->qts, addr + 12, control | 1);
}

/* Read 8 bytes of the device descriptor */
static void read_descriptor(Xhci *x)
{
    put_transfer(x, 0x0008000001000680, 8, TRB(SETUP) | TRB_IDT | 3 << 16);
    put_transfer(x, x->buffer, 8, TRB(DATA) | 1 << 16);
    put_transfer(x, 0, 0, TRB(STATUS) | TRB_IOC);
    set_reg(x, x->doorbell + 4 * x->slot, 1);
}

/* A control transfer to the current slot, with data to the host */
static unsigned int control_in(Xhci *x, uint8_t type, uint8_t request,
                               uint16_t value, uint16_t index, uint16_t length)
{
    uint64_t setup = type | request << 8 | (uint32_t)value << 16 |
                     (uint64_t)index << 32 | (uint64_t)length << 48;

    put_transfer(x, setup, 8, TRB(SETUP) | TRB_IDT | 3 << 16);
    put_transfer(x, x->buffer, length, TRB(DATA) | 1 << 16);
    put_transfer(x, 0, 0, TRB(STATUS) | TRB_IOC);
    set_reg(x, x->doorbell + 4 * x->slot, 1);
    return wait_event(x, TRANSFER_EVENT).code;
}

/* A control transfer without data */
static unsigned int control(Xhci *x, uint8_t type, uint8_t request,
                            uint16_t value, uint16_t index)
{
    uint64_t setup = type | request << 8 | (uint32_t)value << 16 |
                     (uint64_t)index << 32;

    put_transfer(x, setup, 8, TRB(SETUP) | TRB_IDT);
    put_transfer(x, 0, 0, TRB(STATUS) | 1 << 16 | TRB_IOC);
    set_reg(x, x->doorbell + 4 * x->slot, 1);
    return wait_event(x, TRANSFER_EVENT).code;
}

/* Go on behind the control transfer that the device has stalled */
static void skip_transfers(Xhci *x)
{
    uint64_t next = x->control + 16 * x->transfer;

    g_assert_cmpuint(command(x, 0, TRB(RESET_ENDPOINT) | 1 << 16), ==,
                     SUCCESS);
    g_assert_cmpuint(command(x, next | 1, TRB(SET_TR_DEQUEUE) | 1 << 16), ==,
                     SUCCESS);
}

static void set_faults(Xhci *x, const char *faults)
{
    QDict *rsp = qtest_qmp(x->qts,
        "{ 'execute': 'qom-set', 'arguments': {"
        " 'path': '/machine/peripheral/xhci', 'property': 'faults',"
        " 'value': %p } }", qobject_from_json(faults, &error_abort));

    g_assert_true(qdict_haskey(rsp, "return"));
    qobject_unref(rsp);
}

static void test_declare(void)
{
    static const uint32_t protocols[][3] = {
        { 0x02000002, 0x00000201, 0 },
        { 0x03100002, 0x20000103, 2 },
        { 0x03200002, 0x40000104, 4 },
    };
    Xhci *x = xhci_start("hci-version=0x120,context64=on,scratchpads=33,ist=1,"
                         "legacy-support=on,intrs=8,"
                         "protocols=2.0:1:2+3.10:3:1+3.20:4:1", "");
    uint32_t at = (reg(x, HCCPARAMS1) >> 16) * 4;
    uint32_t cap;

    g_assert_cmphex(reg(x, 0) >> 16, ==, 0x120);
    g_assert_cmphex(reg(x, HCSPARAMS1), ==, 4 << 24 | 8 << 8 | 64);
    g_assert_cmphex(reg(x, HCSPARAMS2), ==, 1U << 27 | 1 << 21 | 1);
    g_assert_cmphex(reg(x, HCCPARAMS1) & 0xffff, ==, 0x7085);
    g_assert_cmphex(reg(x, HCCPARAMS2), ==, 0x11);

    /* The firmware gives the controller away when it is asked for it */
    cap = reg(x, at);
    g_assert_cmphex(cap & 0xff, ==, 1);
    g_assert_cmphex(cap & 0xffff0000, ==, 1 << 16);
    g_assert_cmphex(reg(x, at + 4) & 0x2000, ==, 0x2000);
    qpci_io_writeb(x->dev, x->bar, at + 3, 1);
    g_assert_cmphex(reg(x, at) & 0xffff0000, ==, 1 << 24 | 1 << 16);
    qtest_clock_step(x->qts, 3 * SCALE_MS);
    g_assert_cmphex(reg(x, at) & 0xffff0000, ==, 1 << 24);
    g_assert_cmphex(reg(x, at + 4), ==, 1 << 29);
    set_reg(x, at + 4, 1 << 29);
    g_assert_cmphex(reg(x, at + 4), ==, 0);

    for (int i = 0; i < ARRAY_SIZE(protocols); i++) {
        at += extract32(cap, 8, 8) * 4;
        cap = reg(x, at);
        g_assert_cmphex(cap & 0xffff00ff, ==, protocols[i][0]);
        g_assert_cmphex(reg(x, at + 4), ==, 0x20425355);
        g_assert_cmphex(reg(x, at + 8), ==, protocols[i][1]);
        for (int j = 0; j < protocols[i][2]; j++) {
            g_assert_cmpuint(reg(x, at + 16 + 4 * j) & 0xf, ==, 4 + j);
        }
    }
    g_assert_cmpuint(extract32(cap, 8, 8), ==, 0);
    xhci_stop(x);
}

static void test_delays(void)
{
    Xhci *x = xhci_start("reset-delay-us=1000,port-reset-delay-us=50000,"
                         "command-delay-us=20",
                         "-device usb-kbd,bus=xhci.0,usb_version=1");
    Event e;

    set_reg(x, x->oper + USBCMD, CMD_HCRST);
    g_assert_cmphex(reg(x, x->oper + USBCMD), ==, CMD_HCRST);
    g_assert_cmphex(reg(x, x->oper + USBSTS), ==, STS_HCH | STS_CNR);
    set_reg(x, x->oper + CONFIG, 5);
    qtest_clock_step(x->qts, 1001 * SCALE_US);
    g_assert_cmphex(reg(x, x->oper + USBCMD), ==, 0);
    g_assert_cmphex(reg(x, x->oper + USBSTS), ==, STS_HCH);
    g_assert_cmphex(reg(x, x->oper + CONFIG), ==, 0);

    run(x);
    for (x->port = 1; !(reg(x, x->oper + PORTSC(x->port)) & PORT_CCS);) {
        x->port++;
    }
    set_reg(x, x->oper + PORTSC(x->port), PORT_PP | PORT_PR);
    qtest_clock_step(x->qts, 49 * SCALE_MS);
    g_assert_cmphex(reg(x, x->oper + PORTSC(x->port)) & (PORT_PED | PORT_PR),
                    ==, PORT_PR);
    qtest_clock_step(x->qts, 2 * SCALE_MS);
    g_assert_cmphex(reg(x, x->oper + PORTSC(x->port)) &
                    (PORT_PED | PORT_PR | PORT_PRC), ==, PORT_PED | PORT_PRC);

    put_command(x, 0, TRB(NOOP_COMMAND));
    g_assert_false(has_event(x, COMMAND_EVENT));
    qtest_clock_step(x->qts, 21 * SCALE_US);
    e = wait_event(x, COMMAND_EVENT);
    g_assert_cmpuint(e.code, ==, SUCCESS);
    xhci_stop(x);
}

static void test_scratchpads(void)
{
    Xhci *x = xhci_start("scratchpads=2", "");
    uint64_t array, pads[2];

    /* Without the buffers, the controller does not run */
    run(x);
    g_assert_cmphex(reg(x, x->oper + USBSTS) & (STS_HSE | STS_HCH), ==,
                    STS_HSE | STS_HCH);

    set_reg(x, x->oper + USBCMD, CMD_HCRST);
    array = page(x);
    for (int i = 0; i < ARRAY_SIZE(pads); i++) {
        pads[i] = page(x);
        qtest_writeq(x->qts, array + 8 * i, pads[i]);
    }
    qtest_writeq(x->qts, x->dcbaa, array);
    run(x);
    g_assert_cmphex(reg(x, x->oper + USBSTS) & (STS_HSE | STS_HCH), ==, 0);
    for (int i = 0; i < 5; i++) {
        g_assert_cmpuint(command(x, 0, TRB(NOOP_COMMAND)), ==, SUCCESS);
    }

    /* The buffers belong to the controller */
    qtest_writeq(x->qts, pads[0], 1234);
    qtest_writeq(x->qts, pads[1], 1234);
    put_command(x, 0, TRB(NOOP_COMMAND));
    g_assert_cmphex(reg(x, x->oper + USBSTS) & STS_HSE, ==, STS_HSE);
    xhci_stop(x);
}

/* The Input Context for the interrupt endpoint of a keyboard */
static unsigned int configure(Xhci *x, unsigned int packet,
                              unsigned int interval)
{
    qtest_memset(x->qts, x->input, 0, PAGE);
    qtest_writel(x->qts, x->input + 4, 1 << 3 | 1);
    qtest_writel(x->qts, input(x, 1), 3 << 27 | 1 << 20);
    qtest_writel(x->qts, input(x, 1) + 4, x->port << 16);
    qtest_writel(x->qts, input(x, 4), interval << 16);
    qtest_writel(x->qts, input(x, 4) + 4, packet << 16 | 7 << 3 | 3 << 1);
    qtest_writeq(x->qts, input(x, 4) + 8, page(x) | 1);
    return command(x, x->input, TRB(CONFIGURE_ENDPOINT));
}

static void test_contexts(const void *options)
{
    Xhci *x = xhci_start(options, "-device usb-kbd,bus=xhci.0,usb_version=1");

    run(x);
    /* The keyboard is a full speed device, not a high speed device */
    find_device(x, 3);
    g_assert_cmpuint(command(x, x->input, TRB(ADDRESS_DEVICE)), ==,
                     PARAMETER_ERROR);
    qtest_writel(x->qts, input(x, 1), 1 << 27 | 1 << 20);
    g_assert_cmpuint(command(x, x->input, TRB(ADDRESS_DEVICE)), ==, SUCCESS);

    read_descriptor(x);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==, SUCCESS);
    g_assert_cmphex(qtest_readw(x->qts, x->buffer), ==, 0x0112);

    /* A full speed interrupt endpoint has at most 64 bytes, and 3 to 10 */
    g_assert_cmpuint(configure(x, 512, 6), ==, PARAMETER_ERROR);
    g_assert_cmpuint(configure(x, 8, 2), ==, PARAMETER_ERROR);
    g_assert_cmpuint(configure(x, 8, 6), ==, SUCCESS);
    xhci_stop(x);
}

/* Address the hub on the root port and set its configuration */
static void start_hub(Xhci *x, unsigned int speed, unsigned int packet)
{
    run(x);
    find_device(x, speed);
    qtest_writel(x->qts, input(x, 2) + 4, packet << 16 | 4 << 3 | 3 << 1);
    g_assert_cmpuint(command(x, x->input, TRB(ADDRESS_DEVICE)), ==, SUCCESS);
    g_assert_cmpuint(control(x, 0x00, 9, 1, 0), ==, SUCCESS);
}

static uint32_t port_status(Xhci *x, unsigned int port)
{
    g_assert_cmpuint(control_in(x, 0xa3, 0, 0, port, 4), ==, SUCCESS);
    return qtest_readl(x->qts, x->buffer);
}

/* A hub of USB 2, and a full speed keyboard behind its translator */
static void test_hub_usb2(void)
{
    Xhci *x = xhci_start("strict=on",
                         "-device usb-hub,bus=xhci.0,port=1,usb_version=2,"
                         "multi-tt=on "
                         "-device usb-kbd,bus=xhci.0,port=1.3,usb_version=1");
    unsigned int hub, keyboard;

    start_hub(x, 3, 64);
    hub = x->slot;

    g_assert_cmpuint(control_in(x, 0x80, 6, 0x100, 0, 18), ==, SUCCESS);
    g_assert_cmphex(qtest_readw(x->qts, x->buffer + 2), ==, 0x0200);
    g_assert_cmphex(qtest_readb(x->qts, x->buffer + 4), ==, 9);
    g_assert_cmphex(qtest_readb(x->qts, x->buffer + 6), ==, 2);
    g_assert_cmpuint(control_in(x, 0xa0, 6, 0x2900, 0, 9), ==, SUCCESS);
    g_assert_cmphex(qtest_readb(x->qts, x->buffer + 1), ==, 0x29);

    /* Connected, powered; after a reset also enabled, but not high speed */
    g_assert_cmphex(port_status(x, 3), ==, 0x00010101);
    g_assert_cmpuint(control(x, 0x23, 1, 16, 3), ==, SUCCESS);
    g_assert_cmpuint(control(x, 0x23, 3, 4, 3), ==, SUCCESS);
    g_assert_cmphex(port_status(x, 3), ==, 0x00100103);

    /* The keyboard needs the translator, which needs the hub's context */
    g_assert_cmpuint(command(x, 0, TRB(ENABLE_SLOT)), ==, SUCCESS);
    qtest_writeq(x->qts, x->dcbaa + 8 * x->slot, page(x));
    qtest_writel(x->qts, input(x, 1), 1 << 27 | 1 << 20 | 3);
    qtest_writel(x->qts, input(x, 2) + 4, 8 << 16 | 4 << 3 | 3 << 1);
    g_assert_cmpuint(command(x, x->input, TRB(ADDRESS_DEVICE)), ==,
                     PARAMETER_ERROR);
    qtest_writel(x->qts, input(x, 1) + 8, 3 << 8 | hub);
    g_assert_cmpuint(command(x, x->input, TRB(ADDRESS_DEVICE)), ==,
                     PARAMETER_ERROR);

    /* Hub, eight ports, one translator */
    keyboard = x->slot;
    x->slot = hub;
    qtest_writel(x->qts, x->input + 4, 1);
    qtest_writel(x->qts, input(x, 1), 1 << 27 | 1 << 26 | 3 << 20);
    qtest_writel(x->qts, input(x, 1) + 4, 8 << 24 | x->port << 16);
    qtest_writel(x->qts, input(x, 1) + 8, 0);
    g_assert_cmpuint(command(x, x->input, TRB(CONFIGURE_ENDPOINT)), ==,
                     SUCCESS);

    x->slot = keyboard;
    qtest_writel(x->qts, x->input + 4, 3);
    qtest_writel(x->qts, input(x, 1), 1 << 27 | 1 << 20 | 3);
    qtest_writel(x->qts, input(x, 1) + 4, x->port << 16);
    qtest_writel(x->qts, input(x, 1) + 8, 3 << 8 | hub);
    g_assert_cmpuint(command(x, x->input, TRB(ADDRESS_DEVICE)), ==, SUCCESS);
    xhci_stop(x);
}

static void test_hub_usb3(void)
{
    Xhci *x = xhci_start("strict=on",
                         "-device usb-hub,bus=xhci.0,port=1,usb_version=3 "
                         "-device usb-hub,bus=xhci.0,port=1.2,usb_version=3");

    start_hub(x, 4, 512);
    g_assert_cmpuint(control(x, 0x20, 12, 0, 0), ==, SUCCESS);
    g_assert_cmpuint(control_in(x, 0xa0, 6, 0x2a00, 0, 12), ==, SUCCESS);
    g_assert_cmphex(qtest_readl(x->qts, x->buffer) & 0xffffff, ==, 0x082a0c);

    /* The hub lets its link use U1, and says so */
    g_assert_cmpuint(control(x, 0x00, 3, 48, 0), ==, SUCCESS);
    g_assert_cmpuint(control_in(x, 0x80, 0, 0, 0, 2), ==, SUCCESS);
    g_assert_cmphex(qtest_readw(x->qts, x->buffer), ==, 0x0005);

    /* Connected, enabled and powered without a reset; the link is in U0 */
    g_assert_cmphex(port_status(x, 2), ==, 0x00010203);
    /* This hub has no extended status */
    g_assert_cmpuint(control_in(x, 0xa3, 0, 2, 2, 8), ==, STALL_ERROR);
    skip_transfers(x);
    /* Nothing is connected: the link looks for a receiver */
    g_assert_cmphex(port_status(x, 1), ==, 5 << 5 | 0x0200);

    /* U3 and back: only the way back is a change of the link */
    g_assert_cmpuint(control(x, 0x23, 1, 16, 2), ==, SUCCESS);
    g_assert_cmpuint(control(x, 0x23, 3, 5, 3 << 8 | 2), ==, SUCCESS);
    g_assert_cmphex(port_status(x, 2), ==, 3 << 5 | 0x0203);
    g_assert_cmpuint(control(x, 0x23, 3, 5, 2), ==, SUCCESS);
    g_assert_cmphex(port_status(x, 2), ==, 0x00400203);
    g_assert_cmpuint(control(x, 0x23, 1, 25, 2), ==, SUCCESS);

    /* A warm reset */
    g_assert_cmpuint(control(x, 0x23, 3, 28, 2), ==, SUCCESS);
    g_assert_cmphex(port_status(x, 2), ==, 0x00300203);
    xhci_stop(x);
}

/* A No Op TRB ends without a packet to the device, which would stall */
static void test_noop(void)
{
    Xhci *x = start_keyboard("");
    Event e;

    put_transfer(x, 0, 0, TRB(NOOP));
    put_transfer(x, 0, 0, TRB(NOOP) | TRB_IOC);
    set_reg(x, x->doorbell + 4 * x->slot, 1);
    e = wait_event(x, TRANSFER_EVENT);
    g_assert_cmpuint(e.code, ==, SUCCESS);
    g_assert_cmphex(e.pointer, ==, x->control + 16);
    read_descriptor(x);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==, SUCCESS);
    xhci_stop(x);
}

static void test_fault_transfers(void)
{
    Xhci *x = start_keyboard("");

    set_faults(x, "[ { 'kind': 'transaction-error', 'device': 'kbd',"
                  " 'endpoint': 0, 'skip': 1, 'count': 1 } ]");
    read_descriptor(x);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==, SUCCESS);
    read_descriptor(x);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==,
                     TRANSACTION_ERROR);
    g_assert_cmpuint(command(x, 0, TRB(RESET_ENDPOINT) | 1 << 16), ==,
                     SUCCESS);
    set_reg(x, x->doorbell + 4 * x->slot, 1);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==, SUCCESS);

    set_faults(x, "[ { 'kind': 'delay', 'count': 1, 'us': 5000 } ]");
    read_descriptor(x);
    g_usleep(20000);
    g_assert_false(has_event(x, TRANSFER_EVENT));
    qtest_clock_step(x->qts, 5001 * SCALE_US);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==, SUCCESS);

    /* A lost transfer holds up its endpoint until that is stopped */
    set_faults(x, "[ { 'kind': 'lose', 'count': 1 } ]");
    read_descriptor(x);
    set_reg(x, x->doorbell + 4 * x->slot, 1);
    qtest_clock_step(x->qts, 1000 * SCALE_MS);
    g_assert_false(has_event(x, TRANSFER_EVENT));
    put_command(x, 0, TRB(STOP_ENDPOINT) | 1 << 16);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==, STOPPED);
    g_assert_cmpuint(wait_event(x, COMMAND_EVENT).code, ==, SUCCESS);
    xhci_stop(x);
}

static void test_fault_controller(void)
{
    Xhci *x = start_keyboard("");
    uint32_t id = qpci_config_readl(x->dev, 0);
    uint64_t lost, next;
    uint32_t portsc;
    Event e;

    /* A command that never ends can only be aborted */
    set_faults(x, "[ { 'kind': 'lose-command', 'count': 1 } ]");
    read_descriptor(x);
    g_assert_cmpuint(wait_event(x, TRANSFER_EVENT).code, ==, SUCCESS);
    lost = put_command(x, 0, TRB(NOOP_COMMAND));
    next = put_command(x, 0, TRB(NOOP_COMMAND));
    g_assert_false(has_event(x, COMMAND_EVENT));
    set_reg64(x, x->oper + CRCR, 1 << 2);
    e = wait_event(x, COMMAND_EVENT);
    g_assert_cmpuint(e.code, ==, COMMAND_ABORTED);
    g_assert_cmphex(e.pointer, ==, lost);
    e = wait_event(x, COMMAND_EVENT);
    g_assert_cmpuint(e.code, ==, RING_STOPPED);
    g_assert_cmphex(e.pointer, ==, next);
    set_reg(x, x->doorbell, 0);
    e = wait_event(x, COMMAND_EVENT);
    g_assert_cmpuint(e.code, ==, SUCCESS);
    g_assert_cmphex(e.pointer, ==, next);

    set_faults(x, "[ { 'kind': 'disconnect', 'count': 1, 'us': 7000 } ]");
    read_descriptor(x);
    for (int i = 0; i < 1000; i++) {
        portsc = reg(x, x->oper + PORTSC(x->port));
        if (!(portsc & PORT_CCS)) {
            break;
        }
        g_usleep(1000);
    }
    g_assert_cmphex(portsc & (PORT_CCS | PORT_CSC), ==, PORT_CSC);
    qtest_clock_step(x->qts, 7001 * SCALE_US);
    g_assert_cmphex(reg(x, x->oper + PORTSC(x->port)) & PORT_CCS, ==,
                    PORT_CCS);
    xhci_stop(x);

    x = start_keyboard("");
    set_faults(x, "[ { 'kind': 'gone', 'count': 1, 'us': 7000 } ]");
    read_descriptor(x);
    g_assert_cmphex(reg(x, x->oper + USBSTS), ==, 0xffffffff);
    g_assert_cmphex(qpci_config_readl(x->dev, 0), ==, 0xffffffff);
    qtest_clock_step(x->qts, 7001 * SCALE_US);
    g_assert_cmphex(qpci_config_readl(x->dev, 0), ==, id);
    xhci_stop(x);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    if (!qtest_has_device("qemu-xhci") || !qtest_has_device("usb-kbd") ||
        !qtest_has_machine("q35")) {
        g_test_skip("needs qemu-xhci, usb-kbd and q35");
        return g_test_run();
    }

    qtest_add_func("/xhci-hardware/declare", test_declare);
    qtest_add_func("/xhci-hardware/delays", test_delays);
    qtest_add_func("/xhci-hardware/scratchpads", test_scratchpads);
    qtest_add_data_func("/xhci-hardware/contexts", "strict=on", test_contexts);
    qtest_add_data_func("/xhci-hardware/contexts64", "strict=on,context64=on",
                        test_contexts);
    qtest_add_func("/xhci-hardware/no-op", test_noop);
    qtest_add_func("/xhci-hardware/hub-usb2", test_hub_usb2);
    qtest_add_func("/xhci-hardware/hub-usb3", test_hub_usb3);
    qtest_add_func("/xhci-hardware/fault-transfers", test_fault_transfers);
    qtest_add_func("/xhci-hardware/fault-controller", test_fault_controller);

    return g_test_run();
}
