/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "hw/i386/amd_iommu.h"

#define CMDBUF_ADDR       0x200000
#define CMDBUF_LEN_FIELD  8
#define CMDBUF_ENTRIES    (1U << CMDBUF_LEN_FIELD)

static inline uint64_t amdvi_reg_readq(QTestState *s, uint64_t offset)
{
    return qtest_readq(s, AMDVI_BASE_ADDR + offset);
}

static inline void amdvi_reg_writeq(QTestState *s, uint64_t offset,
                                    uint64_t val)
{
    qtest_writeq(s, AMDVI_BASE_ADDR + offset, val);
}

static void test_cmdbuf_head_wrap(void)
{
    QTestState *s;
    uint64_t head;
    int i;
    /* 16 bytes per command */
    struct {
        uint64_t qw0;
        uint64_t qw1;
    } cmdbuf[CMDBUF_ENTRIES];

    if (!qtest_has_machine("q35")) {
        g_test_skip("q35 machine not available");
        return;
    }

    s = qtest_init("-M q35 -device amd-iommu");

    /* fill the command buffer with COMPLETION_WAIT (no-op) commands */
    for (i = 0; i < CMDBUF_ENTRIES; i++) {
        cmdbuf[i].qw0 = (uint64_t)AMDVI_CMD_COMPLETION_WAIT << 60;
        cmdbuf[i].qw1 = 0;
    }
    qtest_memwrite(s, CMDBUF_ADDR, cmdbuf, sizeof(cmdbuf));

    /* point the IOMMU at the command buffer and set its length */
    amdvi_reg_writeq(s, AMDVI_MMIO_COMMAND_BASE,
                     CMDBUF_ADDR | ((uint64_t)CMDBUF_LEN_FIELD << 56));

    /* enable the IOMMU and its command buffer processor */
    amdvi_reg_writeq(s, AMDVI_MMIO_CONTROL,
                     AMDVI_MMIO_CONTROL_AMDVIEN | AMDVI_MMIO_CONTROL_CMDBUFLEN);

    /* advance tail to the last entry, consuming all but the final entry */
    amdvi_reg_writeq(s, AMDVI_MMIO_COMMAND_TAIL,
                     (CMDBUF_ENTRIES - 1) * AMDVI_COMMAND_SIZE);

    /* wrap tail to 0, consuming the final entry and completing the buffer */
    amdvi_reg_writeq(s, AMDVI_MMIO_COMMAND_TAIL, 0);

    /* after consuming all entries the IOMMU must wrap CmdHeadPtr to 0 */
    head = amdvi_reg_readq(s, AMDVI_MMIO_COMMAND_HEAD);
    g_assert((head & AMDVI_MMIO_CMDBUF_HEAD_MASK) == 0);

    qtest_quit(s);
}

/*
 * Device Table permissions, seen by an emulated device: edu copies a word
 * between guest memory and its own buffer.
 */
#define DEVTAB_ADDR       0x300000
#define EVTLOG_ADDR       0x310000
#define PT_ADDR           0x320000
#define TARGET_ADDR       0x105000      /* reached untranslated */
#define PAGED_ADDR        0x406000      /* reached through the page table */
#define SCRATCH_ADDR      0x407000
#define EDU_SLOT          4
#define EDU_DEVFN         (EDU_SLOT << 3)
#define EDU_BAR           0xfe000000u
#define EDU_BUFFER        0x40000
#define DOMAIN_PASS       1
#define DOMAIN_BLOCK      2
#define DOMAIN_PAGED      3

#define DTE_ON            (AMDVI_DEV_VALID | AMDVI_DEV_TRANSLATION_VALID)
#define DTE_PASS          (DTE_ON | AMDVI_DEV_PERM_READ | AMDVI_DEV_PERM_WRITE)
#define DTE_PAGED         (DTE_ON | 1ULL << AMDVI_DEV_MODE_RSHIFT | PT_ADDR)
#define PERM_RW           (AMDVI_DEV_PERM_READ | AMDVI_DEV_PERM_WRITE)

typedef struct Rig {
    QTestState *s;
    uint64_t cmd_tail;
} Rig;

static void rig_command(Rig *r, uint64_t qw0, uint64_t qw1)
{
    qtest_writeq(r->s, CMDBUF_ADDR + r->cmd_tail, qw0);
    qtest_writeq(r->s, CMDBUF_ADDR + r->cmd_tail + 8, qw1);
    r->cmd_tail += AMDVI_COMMAND_SIZE;
    g_assert(r->cmd_tail < CMDBUF_ENTRIES * AMDVI_COMMAND_SIZE);
    amdvi_reg_writeq(r->s, AMDVI_MMIO_COMMAND_TAIL, r->cmd_tail);
}

static void rig_write_dte(Rig *r, uint64_t qw0, uint16_t domain)
{
    qtest_writeq(r->s, DEVTAB_ADDR + EDU_DEVFN * 32 + 8, domain);
    qtest_writeq(r->s, DEVTAB_ADDR + EDU_DEVFN * 32, qw0);
}

static void rig_dte(Rig *r, uint64_t qw0, uint16_t domain)
{
    rig_write_dte(r, qw0, domain);
    rig_command(r, (uint64_t)AMDVI_CMD_INVAL_DEVTAB_ENTRY << 60 | EDU_DEVFN, 0);
}

static void rig_config(Rig *r, uint8_t offset, uint32_t value)
{
    qtest_outl(r->s, 0xcf8, 0x80000000u | EDU_DEVFN << 8 | offset);
    qtest_outl(r->s, 0xcfc, value);
}

static void rig_enable(Rig *r)
{
    amdvi_reg_writeq(r->s, AMDVI_MMIO_CONTROL,
                     AMDVI_MMIO_CONTROL_AMDVIEN |
                     AMDVI_MMIO_CONTROL_EVENTLOGEN |
                     AMDVI_MMIO_CONTROL_CMDBUFLEN);
}

static void rig_start(Rig *r)
{
    r->cmd_tail = 0;
    r->s = qtest_init("-M q35 -device amd-iommu,dma-remap=on "
                      "-device edu,addr=0x4");

    rig_config(r, 0x10, EDU_BAR);
    rig_config(r, 0x04, 0x6);           /* memory space, bus master */

    /* one level, one page: PAGED_ADDR at the device address TARGET_ADDR */
    qtest_writeq(r->s, PT_ADDR + ((TARGET_ADDR >> 12) & 0x1ff) * 8,
                 PAGED_ADDR | PERM_RW | 1);

    amdvi_reg_writeq(r->s, AMDVI_MMIO_DEVICE_TABLE, DEVTAB_ADDR);
    amdvi_reg_writeq(r->s, AMDVI_MMIO_COMMAND_BASE,
                     CMDBUF_ADDR | ((uint64_t)CMDBUF_LEN_FIELD << 56));
    amdvi_reg_writeq(r->s, AMDVI_MMIO_EVENT_BASE,
                     EVTLOG_ADDR | (8ULL << 56));
}

static void rig_copy(Rig *r, uint64_t from, uint64_t to, bool to_memory)
{
    qtest_writeq(r->s, EDU_BAR + 0x80, from);
    qtest_writeq(r->s, EDU_BAR + 0x88, to);
    qtest_writeq(r->s, EDU_BAR + 0x90, 8);
    qtest_writeq(r->s, EDU_BAR + 0x98, to_memory ? 3 : 1);
    qtest_clock_step(r->s, 200 * 1000 * 1000);
    g_assert_cmphex(qtest_readq(r->s, EDU_BAR + 0x98) & 1, ==, 0);
}

/* Whether a device write under the current DTE reaches the word at @seen. */
static bool rig_writes(Rig *r, uint64_t addr, uint64_t seen)
{
    uint64_t old = qtest_readq(r->s, seen);

    qtest_writeq(r->s, seen, ~0x1122334455667788ULL);
    rig_copy(r, EDU_BUFFER, addr, true);
    if (qtest_readq(r->s, seen) != ~0x1122334455667788ULL) {
        return true;
    }
    qtest_writeq(r->s, seen, old);
    return false;
}

/* The word a device read under the current DTE brings, through the buffer. */
static uint64_t rig_reads(Rig *r, uint64_t addr, uint64_t qw0, uint16_t domain)
{
    qtest_writeq(r->s, SCRATCH_ADDR, 0);
    rig_dte(r, DTE_PASS, DOMAIN_PASS);
    rig_copy(r, SCRATCH_ADDR, EDU_BUFFER, false);
    rig_dte(r, qw0, domain);
    rig_copy(r, addr, EDU_BUFFER, false);
    rig_dte(r, DTE_PASS, DOMAIN_PASS);
    rig_copy(r, EDU_BUFFER, SCRATCH_ADDR, true);
    rig_dte(r, qw0, domain);
    return qtest_readq(r->s, SCRATCH_ADDR);
}

/* The last event is a refused memory request of edu at TARGET_ADDR. */
static void rig_refused(Rig *r, uint64_t *events, uint16_t domain, bool write)
{
    uint64_t tail = amdvi_reg_readq(r->s, AMDVI_MMIO_EVENT_TAIL);
    uint64_t event;

    g_assert_cmpuint(tail, >, *events);
    *events = tail;
    event = qtest_readq(r->s, EVTLOG_ADDR + tail - AMDVI_EVENT_LEN);
    g_assert_cmphex(event & 0xffff, ==, EDU_DEVFN);
    g_assert_cmphex(event >> 32 & 0xffff, ==, domain);
    g_assert_cmphex(event >> 48, ==,
                    AMDVI_EVENT_IOPF | AMDVI_EVENT_IOPF_PR |
                    AMDVI_EVENT_IOPF_PE | (write ? AMDVI_EVENT_IOPF_RW : 0));
    g_assert_cmphex(qtest_readq(r->s, EVTLOG_ADDR + tail - 8) & ~7ULL, ==,
                    TARGET_ADDR);
}

static bool rig_skip(void)
{
    if (!qtest_has_machine("q35") || !qtest_has_device("edu")) {
        g_test_skip("q35 machine or edu device not available");
        return true;
    }
    return false;
}

/* DTE[Mode]=0: IR and IW alone allow or refuse. */
static void test_dte_permissions(void)
{
    const uint64_t word = 0x0123456789abcdefULL;
    uint64_t events = 0;
    Rig r;

    if (rig_skip()) {
        return;
    }
    rig_start(&r);
    rig_enable(&r);
    qtest_writeq(r.s, TARGET_ADDR, word);

    g_assert_cmphex(rig_reads(&r, TARGET_ADDR, DTE_PASS, DOMAIN_PASS), ==, word);
    g_assert(rig_writes(&r, TARGET_ADDR, TARGET_ADDR));
    qtest_writeq(r.s, TARGET_ADDR, word);
    g_assert_cmphex(amdvi_reg_readq(r.s, AMDVI_MMIO_EVENT_TAIL), ==, 0);

    /* neither */
    g_assert_cmphex(rig_reads(&r, TARGET_ADDR, DTE_ON, DOMAIN_BLOCK), !=, word);
    rig_refused(&r, &events, DOMAIN_BLOCK, false);
    g_assert(!rig_writes(&r, TARGET_ADDR, TARGET_ADDR));
    rig_refused(&r, &events, DOMAIN_BLOCK, true);

    /* read only */
    g_assert_cmphex(rig_reads(&r, TARGET_ADDR, DTE_ON | AMDVI_DEV_PERM_READ,
                              DOMAIN_BLOCK), ==, word);
    g_assert(!rig_writes(&r, TARGET_ADDR, TARGET_ADDR));
    rig_refused(&r, &events, DOMAIN_BLOCK, true);

    /* write only */
    g_assert_cmphex(rig_reads(&r, TARGET_ADDR, DTE_ON | AMDVI_DEV_PERM_WRITE,
                              DOMAIN_BLOCK), !=, word);
    rig_refused(&r, &events, DOMAIN_BLOCK, false);
    g_assert(rig_writes(&r, TARGET_ADDR, TARGET_ADDR));

    qtest_quit(r.s);
}

/* The permissions of the DTE and of the page table are taken together. */
static void test_dte_permissions_paged(void)
{
    const uint64_t word = 0x0123456789abcdefULL;
    uint64_t events = 0;
    Rig r;

    if (rig_skip()) {
        return;
    }
    rig_start(&r);
    rig_enable(&r);
    qtest_writeq(r.s, PAGED_ADDR, word);

    g_assert_cmphex(rig_reads(&r, TARGET_ADDR, DTE_PAGED | PERM_RW,
                              DOMAIN_PAGED), ==, word);
    g_assert(rig_writes(&r, TARGET_ADDR, PAGED_ADDR));
    qtest_writeq(r.s, PAGED_ADDR, word);

    /* what the IOTLB holds for the old domain does not open the block */
    rig_dte(&r, DTE_ON, DOMAIN_BLOCK);
    g_assert(!rig_writes(&r, TARGET_ADDR, PAGED_ADDR));
    rig_refused(&r, &events, DOMAIN_BLOCK, true);

    /* and the block does not outlive its DTE */
    rig_dte(&r, DTE_PAGED | PERM_RW, DOMAIN_PAGED);
    g_assert(rig_writes(&r, TARGET_ADDR, PAGED_ADDR));
    qtest_writeq(r.s, PAGED_ADDR, word);

    /* the page is writable, the DTE is not */
    rig_dte(&r, DTE_ON, DOMAIN_BLOCK);
    g_assert_cmphex(rig_reads(&r, TARGET_ADDR,
                              DTE_PAGED | AMDVI_DEV_PERM_READ, DOMAIN_PAGED),
                    ==, word);
    g_assert(!rig_writes(&r, TARGET_ADDR, PAGED_ADDR));
    rig_refused(&r, &events, DOMAIN_PAGED, true);

    qtest_quit(r.s);
}

/* A DTE written before the enable, or before INVALIDATE_IOMMU_ALL, counts. */
static void test_dte_without_device_command(void)
{
    Rig r;

    if (rig_skip()) {
        return;
    }
    rig_start(&r);
    rig_write_dte(&r, DTE_ON, DOMAIN_BLOCK);
    g_assert(rig_writes(&r, TARGET_ADDR, TARGET_ADDR));
    rig_enable(&r);
    g_assert(!rig_writes(&r, TARGET_ADDR, TARGET_ADDR));

    rig_write_dte(&r, DTE_PASS, DOMAIN_PASS);
    rig_command(&r, (uint64_t)AMDVI_CMD_INVAL_AMDVI_ALL << 60, 0);
    g_assert(rig_writes(&r, TARGET_ADDR, TARGET_ADDR));

    rig_write_dte(&r, DTE_ON, DOMAIN_BLOCK);
    rig_command(&r, (uint64_t)AMDVI_CMD_INVAL_AMDVI_ALL << 60, 0);
    g_assert(!rig_writes(&r, TARGET_ADDR, TARGET_ADDR));

    /* off: everything passes */
    amdvi_reg_writeq(r.s, AMDVI_MMIO_CONTROL, 0);
    g_assert(rig_writes(&r, TARGET_ADDR, TARGET_ADDR));

    qtest_quit(r.s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/q35/amd-iommu/cmdbuf-head-wrap", test_cmdbuf_head_wrap);
    qtest_add_func("/q35/amd-iommu/dte-permissions", test_dte_permissions);
    qtest_add_func("/q35/amd-iommu/dte-permissions-paged",
                   test_dte_permissions_paged);
    qtest_add_func("/q35/amd-iommu/dte-without-device-command",
                   test_dte_without_device_command);
    return g_test_run();
}
