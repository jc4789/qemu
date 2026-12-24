/*
 * QTest testcase for how an emulated NVMe controller resembles a real one:
 * what it declares, what it refuses, how long it takes, and how it fails.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qlist.h"
#include "libqtest.h"
#include "libqos/pci-pc.h"
#include "libqos/malloc-pc.h"
#include "hw/pci/pci_ids.h"
#include "hw/pci/pci_regs.h"
#include "block/nvme.h"

#define SLOT 4
#define ENTRIES 16
#define PAGE (4 * KiB)
#define NVME_PATH "/machine/peripheral/nvme0"

typedef struct Queue {
    uint16_t qid;
    uint64_t sq, cq;
    uint16_t tail, head;
    bool phase;
} Queue;

typedef struct Nvme {
    QTestState *qts;
    QGuestAllocator alloc;
    QPCIBus *bus;
    QPCIDevice *dev;
    QPCIBar bar;
    uint32_t stride;
    uint16_t cid;
    uint64_t page;
    Queue admin, io;
} Nvme;

static uint32_t reg(Nvme *n, uint32_t offset)
{
    return qpci_io_readl(n->dev, n->bar, offset);
}

static void set_reg(Nvme *n, uint32_t offset, uint32_t value)
{
    qpci_io_writel(n->dev, n->bar, offset, value);
}

static void queue_init(Nvme *n, Queue *q, uint16_t qid)
{
    q->qid = qid;
    q->tail = q->head = 0;
    q->phase = true;
    if (!q->sq) {
        q->sq = guest_alloc(&n->alloc, PAGE);
        q->cq = guest_alloc(&n->alloc, PAGE);
    }
    qtest_memset(n->qts, q->cq, 0, PAGE);
}

static void ring_sq(Nvme *n, Queue *q, uint16_t tail)
{
    set_reg(n, 0x1000 + q->qid * 2 * n->stride, tail);
}

static void enable(Nvme *n)
{
    queue_init(n, &n->admin, 0);
    set_reg(n, NVME_REG_AQA, (ENTRIES - 1) << 16 | (ENTRIES - 1));
    qpci_io_writeq(n->dev, n->bar, NVME_REG_ASQ, n->admin.sq);
    qpci_io_writeq(n->dev, n->bar, NVME_REG_ACQ, n->admin.cq);
    set_reg(n, NVME_REG_CC, 1 | 6 << 16 | 4 << 20);
}

#define ZEROES "null-co://,file.read-zeroes=on,file.size=64M"

static Nvme *nvme_start_drive(const char *file, const char *options)
{
    Nvme *n = g_new0(Nvme, 1);

    n->qts = qtest_initf("-M q35 -drive id=d,if=none,file=%s,format=raw "
                         "-device nvme,id=nvme0,serial=foo,drive=d,addr=%d%s%s",
                         file, SLOT, *options ? "," : "", options);
    pc_alloc_init(&n->alloc, n->qts, 0);
    n->bus = qpci_new_pc(n->qts, &n->alloc);
    n->dev = qpci_device_find(n->bus, QPCI_DEVFN(SLOT, 0));
    g_assert(n->dev);
    qpci_device_enable(n->dev);
    n->bar = qpci_iomap(n->dev, 0, NULL);
    n->stride = 4 << NVME_CAP_DSTRD(qpci_io_readq(n->dev, n->bar,
                                                  NVME_REG_CAP));
    n->page = guest_alloc(&n->alloc, PAGE);
    return n;
}

static void nvme_stop(Nvme *n)
{
    qpci_iounmap(n->dev, n->bar);
    g_free(n->dev);
    qpci_free_pc(n->bus);
    alloc_destroy(&n->alloc);
    qtest_quit(n->qts);
    g_free(n);
}

/* Returns the command identifier */
static Nvme *nvme_start(const char *options)
{
    return nvme_start_drive(ZEROES, options);
}

static uint16_t submit(Nvme *n, Queue *q, NvmeCmd *cmd)
{
    if (!cmd->cid) {
        cmd->cid = cpu_to_le16(++n->cid);
    }
    qtest_memwrite(n->qts, q->sq + q->tail * sizeof(*cmd), cmd, sizeof(*cmd));
    q->tail = (q->tail + 1) % ENTRIES;
    ring_sq(n, q, q->tail);
    return le16_to_cpu(cmd->cid);
}

static bool posted(Nvme *n, Queue *q)
{
    uint16_t status = qtest_readw(n->qts, q->cq + q->head * sizeof(NvmeCqe) +
                                          offsetof(NvmeCqe, status));

    return (status & 1) == q->phase;
}

/*
 * The status of the next completion. The model works in bottom halves and AIO
 * callbacks, so it takes a moment even when the clock stands still.
 */
static uint16_t complete(Nvme *n, Queue *q, NvmeCqe *cqe)
{
    for (int i = 0; i < 1000 && !posted(n, q); i++) {
        g_usleep(1000);
    }
    g_assert_true(posted(n, q));
    qtest_memread(n->qts, q->cq + q->head * sizeof(*cqe), cqe, sizeof(*cqe));
    q->head = (q->head + 1) % ENTRIES;
    q->phase ^= !q->head;
    set_reg(n, 0x1000 + (q->qid * 2 + 1) * n->stride, q->head);
    return le16_to_cpu(cqe->status) >> 1;
}

static uint16_t run(Nvme *n, Queue *q, NvmeCmd *cmd)
{
    uint16_t cid = submit(n, q, cmd), status;
    NvmeCqe cqe;

    status = complete(n, q, &cqe);
    g_assert_cmpuint(le16_to_cpu(cqe.cid), ==, cid);
    return status;
}

static uint16_t admin(Nvme *n, uint8_t opcode, uint32_t dw10, uint32_t dw11)
{
    NvmeCmd cmd = {
        .opcode = opcode,
        .dptr.prp1 = cpu_to_le64(n->page),
        .cdw10 = cpu_to_le32(dw10),
        .cdw11 = cpu_to_le32(dw11),
    };

    return run(n, &n->admin, &cmd);
}

static uint16_t identify(Nvme *n, uint8_t cns)
{
    return admin(n, NVME_ADM_CMD_IDENTIFY, cns, 0);
}

static void create_io_queue(Nvme *n)
{
    NvmeCmd cq = {
        .opcode = NVME_ADM_CMD_CREATE_CQ,
        .cdw10 = cpu_to_le32((ENTRIES - 1) << 16 | 1),
        .cdw11 = cpu_to_le32(1),
    };
    NvmeCmd sq = {
        .opcode = NVME_ADM_CMD_CREATE_SQ,
        .cdw10 = cpu_to_le32((ENTRIES - 1) << 16 | 1),
        .cdw11 = cpu_to_le32(1 << 16 | 1),
    };

    queue_init(n, &n->io, 1);
    cq.dptr.prp1 = cpu_to_le64(n->io.cq);
    sq.dptr.prp1 = cpu_to_le64(n->io.sq);
    g_assert_cmphex(run(n, &n->admin, &cq), ==, NVME_SUCCESS);
    g_assert_cmphex(run(n, &n->admin, &sq), ==, NVME_SUCCESS);
}

static NvmeCmd read_block(Nvme *n, uint64_t lba)
{
    return (NvmeCmd) {
        .opcode = NVME_CMD_READ,
        .nsid = cpu_to_le32(1),
        .dptr.prp1 = cpu_to_le64(n->page),
        .cdw10 = cpu_to_le32(lba),
    };
}

static void set_faults(Nvme *n, const char *faults)
{
    QDict *rsp = qtest_qmp(n->qts,
        "{ 'execute': 'qom-set', 'arguments': { 'path': '" NVME_PATH "',"
        " 'property': 'faults', 'value': %p } }",
        qobject_from_json(faults, &error_abort));

    g_assert_true(qdict_haskey(rsp, "return"));
    qobject_unref(rsp);
}

static uint64_t fault_hits(Nvme *n)
{
    QDict *rsp = qtest_qmp(n->qts,
        "{ 'execute': 'qom-get', 'arguments': { 'path': '" NVME_PATH "',"
        " 'property': 'faults' } }");
    QDict *first = qobject_to(QDict,
                              qlist_peek(qdict_get_qlist(rsp, "return")));
    uint64_t hits = qdict_get_int(first, "hits");

    qobject_unref(rsp);
    return hits;
}

static void reset(Nvme *n)
{
    set_reg(n, NVME_REG_CC, 0);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, 0);
    enable(n);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, NVME_CSTS_READY);
    create_io_queue(n);
}

static void start_io(Nvme *n)
{
    enable(n);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, NVME_CSTS_READY);
    create_io_queue(n);
}

static Nvme *nvme_start_io(const char *options)
{
    Nvme *n = nvme_start(options);

    start_io(n);
    return n;
}

/* A controller of version 1.3 with few optional parts */
static void test_resemble(void)
{
    g_autofree NvmeIdCtrl *real = g_new0(NvmeIdCtrl, 1);
    g_autofree char *options = NULL;
    g_autofree char *path = NULL;
    NvmeIdCtrl found;
    uint64_t cap;
    Nvme *n;
    int fd;

    memset(real->mn, 'm', sizeof(real->mn));
    real->mdts = 9;
    real->ver = cpu_to_le32(0x00010300);
    real->oacs = cpu_to_le16(NVME_OACS_FORMAT | NVME_OACS_FW);
    real->aerl = 1;
    real->elpe = 62;
    real->npss = 1;
    real->apsta = 1;
    real->psd[1].reserved = cpu_to_le16(NVME_PSD_NOPS);
    real->sqes = 0x66;
    real->cqes = 0x44;
    real->maxcmd = cpu_to_le16(256);
    real->nn = cpu_to_le32(1);
    real->oncs = cpu_to_le16(NVME_ONCS_DSM);

    fd = g_file_open_tmp("nvme-identify-XXXXXX", &path, NULL);
    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(write(fd, real, sizeof(*real)), ==, sizeof(*real));
    close(fd);

    /* 16384 entries, 30 s, the NVM command set, only pages of 4 KiB */
    options = g_strdup_printf("identify-ctrl=%s,cap=0x203c013fff", path);
    n = nvme_start_io(options);

    cap = qpci_io_readq(n->dev, n->bar, NVME_REG_CAP);
    g_assert_cmphex(cap, ==, 0x203c013fff);
    g_assert_cmphex(reg(n, NVME_REG_VS), ==, 0x00010300);

    g_assert_cmphex(identify(n, NVME_ID_CNS_CTRL), ==, NVME_SUCCESS);
    qtest_memread(n->qts, n->page, &found, sizeof(found));
    g_assert_cmpmem(found.mn, sizeof(found.mn), real->mn, sizeof(real->mn));
    g_assert_cmpuint(found.mdts, ==, 9);
    g_assert_cmphex(le16_to_cpu(found.oacs), ==, NVME_OACS_FORMAT);
    g_assert_cmphex(le16_to_cpu(found.oncs), ==, NVME_ONCS_DSM);
    g_assert_cmpuint(le16_to_cpu(found.maxcmd), ==, 256);
    g_assert_cmpuint(le32_to_cpu(found.nn), ==, 1);
    g_assert_cmphex(found.vwc, ==, 0);

    /* Identify: only what version 1.3 has without namespace management */
    g_assert_cmphex(identify(n, NVME_ID_CNS_NS_ACTIVE_LIST), ==, NVME_SUCCESS);
    g_assert_cmphex(identify(n, NVME_ID_CNS_IO_COMMAND_SET), ==,
                    NVME_INVALID_FIELD | NVME_DNR);
    g_assert_cmphex(identify(n, NVME_ID_CNS_NS_PRESENT_LIST), ==,
                    NVME_INVALID_FIELD | NVME_DNR);

    /* Commands, features and log pages that it does not declare */
    g_assert_cmphex(admin(n, NVME_ADM_CMD_DIRECTIVE_RECV, 0, 0), ==,
                    NVME_INVALID_OPCODE | NVME_DNR);
    g_assert_cmphex(admin(n, NVME_ADM_CMD_GET_FEATURES,
                          NVME_VOLATILE_WRITE_CACHE, 0), ==,
                    NVME_INVALID_FIELD | NVME_DNR);
    g_assert_cmphex(admin(n, NVME_ADM_CMD_GET_FEATURES, NVME_TIMESTAMP, 0), ==,
                    NVME_INVALID_FIELD | NVME_DNR);
    g_assert_cmphex(admin(n, NVME_ADM_CMD_GET_LOG_PAGE,
                          1023 << 16 | NVME_LOG_CMD_EFFECTS, 0), ==,
                    NVME_INVALID_FIELD | NVME_DNR);

    /* 63 entries in the error log, but only 12 bits for its size */
    g_assert_cmphex(admin(n, NVME_ADM_CMD_GET_LOG_PAGE,
                          1007 << 16 | NVME_LOG_ERROR_INFO, 0), ==,
                    NVME_SUCCESS);
    g_assert_cmphex(admin(n, NVME_ADM_CMD_GET_LOG_PAGE,
                          4096 << 16 | NVME_LOG_ERROR_INFO, 0), ==,
                    NVME_INVALID_FIELD | NVME_DNR);

    /* Power states: 1 is the last, and idle controllers may move only there */
    g_assert_cmphex(admin(n, NVME_ADM_CMD_SET_FEATURES, NVME_POWER_MANAGEMENT,
                          1), ==, NVME_SUCCESS);
    g_assert_cmphex(admin(n, NVME_ADM_CMD_SET_FEATURES, NVME_POWER_MANAGEMENT,
                          2), ==, NVME_INVALID_FIELD | NVME_DNR);
    qtest_memset(n->qts, n->page, 0, PAGE);
    qtest_writeq(n->qts, n->page, 100 << 8 | 1 << 3);
    g_assert_cmphex(admin(n, NVME_ADM_CMD_SET_FEATURES,
                          NVME_AUTONOMOUS_POWER_STATE, 1), ==, NVME_SUCCESS);
    qtest_writeq(n->qts, n->page, 100 << 8 | 0 << 3);
    g_assert_cmphex(admin(n, NVME_ADM_CMD_SET_FEATURES,
                          NVME_AUTONOMOUS_POWER_STATE, 1), ==,
                    NVME_INVALID_FIELD | NVME_DNR);

    nvme_stop(n);
    unlink(path);
}

static void test_stride(void)
{
    Nvme *n = nvme_start_io("dstrd=3");
    NvmeCmd cmd = read_block(n, 0);

    g_assert_cmpuint(n->stride, ==, 32);
    g_assert_cmphex(run(n, &n->io, &cmd), ==, NVME_SUCCESS);
    nvme_stop(n);
}

static void test_ready_delay(void)
{
    Nvme *n = nvme_start("ready-delay-ms=700,shutdown-delay-ms=300");

    enable(n);
    qtest_clock_step(n->qts, 699 * SCALE_MS);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, 0);
    qtest_clock_step(n->qts, 2 * SCALE_MS);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, NVME_CSTS_READY);
    g_assert_cmphex(identify(n, NVME_ID_CNS_CTRL), ==, NVME_SUCCESS);

    set_reg(n, NVME_REG_CC, reg(n, NVME_REG_CC) | 1 << 14);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==,
                    NVME_CSTS_READY | NVME_CSTS_SHST_PROGRESS);
    qtest_clock_step(n->qts, 301 * SCALE_MS);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==,
                    NVME_CSTS_READY | NVME_CSTS_SHST_COMPLETE);

    /* A host that does not wait for the reset does not get a controller */
    set_reg(n, NVME_REG_CC, 0);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, NVME_CSTS_READY);
    enable(n);
    qtest_clock_step(n->qts, 2000 * SCALE_MS);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, 0);

    set_reg(n, NVME_REG_CC, 0);
    qtest_clock_step(n->qts, 701 * SCALE_MS);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, 0);
    enable(n);
    qtest_clock_step(n->qts, 701 * SCALE_MS);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, NVME_CSTS_READY);
    nvme_stop(n);
}

static void test_doorbells(void)
{
    Nvme *n = nvme_start_io("");
    NvmeCmd event = { .opcode = NVME_ADM_CMD_ASYNC_EV_REQ };
    NvmeCmd cmd = read_block(n, 0);
    uint16_t cid = submit(n, &n->admin, &event);
    NvmeCqe cqe;

    /* The value of before */
    ring_sq(n, &n->io, n->io.tail);
    g_assert_cmphex(complete(n, &n->admin, &cqe), ==, NVME_SUCCESS);
    g_assert_cmpuint(le16_to_cpu(cqe.cid), ==, cid);
    g_assert_cmphex(le32_to_cpu(cqe.result), ==,
                    NVME_LOG_ERROR_INFO << 16 |
                    NVME_AER_INFO_ERR_INVALID_DB_VALUE << 8 |
                    NVME_AER_TYPE_ERROR);

    /* An entry of an empty completion queue: the head stays where it is */
    set_reg(n, 0x1000 + 3 * n->stride, (n->io.head + 1) % ENTRIES);
    for (int i = 0; i < 2 * ENTRIES; i++) {
        cmd.cid = 0;
        g_assert_cmphex(run(n, &n->io, &cmd), ==, NVME_SUCCESS);
    }
    nvme_stop(n);
}

static void test_cid_conflict(void)
{
    Nvme *n = nvme_start_io("");
    NvmeCmd slow = read_block(n, 0), other = read_block(n, 0);
    NvmeCqe cqe;

    set_faults(n, "[ { 'kind': 'delay', 'count': 1, 'us': 1000 } ]");
    slow.cid = other.cid = cpu_to_le16(77);
    submit(n, &n->io, &slow);
    g_assert_cmphex(run(n, &n->io, &other), ==, NVME_CID_CONFLICT | NVME_DNR);
    g_usleep(20000);
    qtest_clock_step(n->qts, 1001 * SCALE_US);
    g_assert_cmphex(complete(n, &n->io, &cqe), ==, NVME_SUCCESS);
    g_assert_cmphex(run(n, &n->io, &other), ==, NVME_SUCCESS);
    nvme_stop(n);
}

static uint16_t abort_command(Nvme *n, uint16_t cid, uint32_t *result)
{
    NvmeCmd cmd = {
        .opcode = NVME_ADM_CMD_ABORT,
        .cdw10 = cpu_to_le32(cid << 16 | n->io.qid),
    };
    NvmeCqe cqe;
    uint16_t status;

    submit(n, &n->admin, &cmd);
    status = complete(n, &n->admin, &cqe);
    *result = le32_to_cpu(cqe.result);
    return status;
}

static void test_fault_commands(void)
{
    Nvme *n = nvme_start_io("");
    NvmeCmd cmd = read_block(n, 0), far = read_block(n, 100);
    uint32_t result;
    uint16_t cid;
    NvmeCqe cqe;

    /* Every second command from the second on, and only those that reach 100 */
    set_faults(n, "[ { 'kind': 'fail', 'status': 641, 'first-lba': 100,"
                  " 'last-lba': 100, 'skip': 1, 'every': 2 } ]");
    for (int i = 0; i < 6; i++) {
        cmd.cid = far.cid = 0;
        g_assert_cmphex(run(n, &n->io, &cmd), ==, NVME_SUCCESS);
        g_assert_cmphex(run(n, &n->io, &far), ==,
                        i % 2 ? NVME_UNRECOVERED_READ : NVME_SUCCESS);
    }
    g_assert_cmpuint(fault_hits(n), ==, 3);

    /* A withheld completion can be aborted */
    set_faults(n, "[ { 'kind': 'delay', 'count': 1, 'us': 1000000 } ]");
    cmd.cid = 0;
    cid = submit(n, &n->io, &cmd);
    g_usleep(20000);
    qtest_clock_step(n->qts, 999 * SCALE_MS);
    g_assert_false(posted(n, &n->io));
    g_assert_cmphex(abort_command(n, cid, &result), ==, NVME_SUCCESS);
    g_assert_cmpuint(result, ==, 0);
    g_assert_cmphex(complete(n, &n->io, &cqe), ==, NVME_CMD_ABORT_REQ);

    /* A lost command cannot; only a reset helps */
    set_faults(n, "[ { 'kind': 'lose', 'count': 1 } ]");
    cmd.cid = 0;
    cid = submit(n, &n->io, &cmd);
    g_assert_cmphex(abort_command(n, cid, &result), ==, NVME_SUCCESS);
    g_assert_cmpuint(result, ==, 1);
    g_assert_false(posted(n, &n->io));
    cmd.cid = 0;
    g_assert_cmphex(run(n, &n->io, &cmd), ==, NVME_SUCCESS);
    reset(n);
    cmd.cid = 0;
    g_assert_cmphex(run(n, &n->io, &cmd), ==, NVME_SUCCESS);
    nvme_stop(n);
}

/* A deferred write reaches the medium after the write that overtakes it */
static void test_fault_order(void)
{
    g_autofree char *path = NULL;
    int fd = g_file_open_tmp("nvme-order-XXXXXX", &path, NULL);
    NvmeCmd first, second, read;
    uint32_t result;
    uint64_t other;
    uint16_t cid;
    NvmeCqe cqe;
    Nvme *n;

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(ftruncate(fd, 1 * MiB), ==, 0);
    close(fd);
    n = nvme_start_drive(path, "");
    start_io(n);
    other = guest_alloc(&n->alloc, PAGE);

    set_faults(n, "[ { 'kind': 'defer', 'count': 1, 'us': 1000 } ]");
    first = read_block(n, 0);
    first.opcode = NVME_CMD_WRITE;
    qtest_memset(n->qts, n->page, 0x11, 512);
    cid = submit(n, &n->io, &first);

    second = read_block(n, 0);
    second.opcode = NVME_CMD_WRITE;
    second.dptr.prp1 = cpu_to_le64(other);
    qtest_memset(n->qts, other, 0x22, 512);
    g_assert_cmphex(run(n, &n->io, &second), ==, NVME_SUCCESS);

    read = read_block(n, 0);
    read.dptr.prp1 = cpu_to_le64(other);
    qtest_memset(n->qts, other, 0, 512);
    g_assert_cmphex(run(n, &n->io, &read), ==, NVME_SUCCESS);
    g_assert_cmphex(qtest_readb(n->qts, other), ==, 0x22);

    qtest_clock_step(n->qts, 1001 * SCALE_US);
    g_assert_cmphex(complete(n, &n->io, &cqe), ==, NVME_SUCCESS);
    g_assert_cmpuint(le16_to_cpu(cqe.cid), ==, cid);
    read.cid = 0;
    g_assert_cmphex(run(n, &n->io, &read), ==, NVME_SUCCESS);
    g_assert_cmphex(qtest_readb(n->qts, other), ==, 0x11);

    /* Aborted before it is executed, it leaves no trace */
    set_faults(n, "[ { 'kind': 'defer', 'count': 1, 'us': 1000 } ]");
    qtest_memset(n->qts, n->page, 0x33, 512);
    first.cid = 0;
    cid = submit(n, &n->io, &first);
    g_usleep(20000);
    g_assert_cmphex(abort_command(n, cid, &result), ==, NVME_SUCCESS);
    g_assert_cmphex(complete(n, &n->io, &cqe), ==, NVME_CMD_ABORT_REQ);
    qtest_clock_step(n->qts, 1001 * SCALE_US);
    read.cid = 0;
    g_assert_cmphex(run(n, &n->io, &read), ==, NVME_SUCCESS);
    g_assert_cmphex(qtest_readb(n->qts, other), ==, 0x11);

    nvme_stop(n);
    unlink(path);
}

static void test_fault_controller(void)
{
    Nvme *n = nvme_start_io("");
    uint32_t id = qpci_config_readl(n->dev, PCI_VENDOR_ID);
    NvmeCmd cmd = read_block(n, 0);
    NvmeCqe cqe;

    set_faults(n, "[ { 'kind': 'stall', 'count': 1, 'us': 5000 } ]");
    submit(n, &n->io, &cmd);
    g_usleep(20000);
    g_assert_false(posted(n, &n->io));
    qtest_clock_step(n->qts, 5001 * SCALE_US);
    g_assert_cmphex(complete(n, &n->io, &cqe), ==, NVME_SUCCESS);

    set_faults(n, "[ { 'kind': 'fatal', 'count': 1 } ]");
    cmd.cid = 0;
    submit(n, &n->io, &cmd);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==,
                    NVME_CSTS_READY | NVME_CSTS_FAILED);
    cmd.cid = 0;
    submit(n, &n->io, &cmd);
    g_usleep(20000);
    g_assert_false(posted(n, &n->io));
    reset(n);

    set_faults(n, "[ { 'kind': 'gone', 'count': 1, 'us': 5000 } ]");
    cmd.cid = 0;
    submit(n, &n->io, &cmd);
    g_assert_cmphex(reg(n, NVME_REG_CSTS), ==, 0xffffffff);
    g_assert_cmphex(qpci_config_readl(n->dev, PCI_VENDOR_ID), ==, 0xffffffff);
    qtest_clock_step(n->qts, 5001 * SCALE_US);
    g_assert_cmphex(qpci_config_readl(n->dev, PCI_VENDOR_ID), ==, id);
    g_assert_cmphex(qpci_config_readw(n->dev, PCI_COMMAND) &
                    PCI_COMMAND_MASTER, ==, 0);
    nvme_stop(n);
}

static uint16_t lend_memory(Nvme *n, uint32_t flags, uint64_t list,
                            uint32_t pages, uint32_t entries)
{
    NvmeCmd cmd = {
        .opcode = NVME_ADM_CMD_SET_FEATURES,
        .cdw10 = cpu_to_le32(NVME_HOST_MEMORY_BUFFER),
        .cdw11 = cpu_to_le32(flags),
        .cdw12 = cpu_to_le32(pages),
        .cdw13 = cpu_to_le32(list),
        .cdw14 = cpu_to_le32(list >> 32),
        .cdw15 = cpu_to_le32(entries),
    };

    return run(n, &n->admin, &cmd);
}

static void test_host_memory_buffer(void)
{
    Nvme *n = nvme_start_io("hmb.pre=8,hmb.min=4");
    NvmeCmd cmd = read_block(n, 0);
    uint64_t a = guest_alloc(&n->alloc, 3 * PAGE);
    uint64_t b = guest_alloc(&n->alloc, 5 * PAGE);
    uint64_t list = guest_alloc(&n->alloc, PAGE);

    qtest_memset(n->qts, list, 0, PAGE);
    qtest_writeq(n->qts, list, a);
    qtest_writel(n->qts, list + 8, 3);
    qtest_writeq(n->qts, list + 16, b);
    qtest_writel(n->qts, list + 24, 5);

    /* Too few pages, and a size that differs from the descriptors */
    g_assert_cmphex(lend_memory(n, 1, list, 3, 1), ==,
                    NVME_INVALID_FIELD | NVME_DNR);
    g_assert_cmphex(lend_memory(n, 1, list, 7, 2), ==,
                    NVME_INVALID_FIELD | NVME_DNR);

    g_assert_cmphex(lend_memory(n, 1, list, 8, 2), ==, NVME_SUCCESS);
    g_assert_cmphex(lend_memory(n, 1, list, 8, 2), ==,
                    NVME_CMD_SEQ_ERROR | NVME_DNR);
    for (int i = 0; i < 20; i++) {
        cmd.cid = 0;
        g_assert_cmphex(run(n, &n->io, &cmd), ==, NVME_SUCCESS);
    }

    /* After a reset the same memory comes back with the same contents */
    reset(n);
    g_assert_cmphex(lend_memory(n, 3, list, 8, 2), ==, NVME_SUCCESS);
    g_assert_cmphex(lend_memory(n, 0, 0, 0, 0), ==, NVME_SUCCESS);
    qtest_writeq(n->qts, b, 0);
    g_assert_cmphex(lend_memory(n, 3, list, 8, 2), ==,
                    NVME_INVALID_FIELD | NVME_DNR);

    /* The host writes to lent memory */
    g_assert_cmphex(lend_memory(n, 1, list, 8, 2), ==, NVME_SUCCESS);
    qtest_writeq(n->qts, b, 0);
    for (int i = 0; i < 8 && !(reg(n, NVME_REG_CSTS) & NVME_CSTS_FAILED); i++) {
        cmd.cid = 0;
        submit(n, &n->io, &cmd);
        g_usleep(1000);
    }
    g_assert_cmphex(reg(n, NVME_REG_CSTS) & NVME_CSTS_FAILED, ==,
                    NVME_CSTS_FAILED);
    nvme_stop(n);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    if (!qtest_has_device("nvme") || !qtest_has_machine("q35")) {
        g_test_skip("needs nvme and q35");
        return g_test_run();
    }

    qtest_add_func("/nvme-hardware/resemble", test_resemble);
    qtest_add_func("/nvme-hardware/stride", test_stride);
    qtest_add_func("/nvme-hardware/ready-delay", test_ready_delay);
    qtest_add_func("/nvme-hardware/doorbells", test_doorbells);
    qtest_add_func("/nvme-hardware/cid-conflict", test_cid_conflict);
    qtest_add_func("/nvme-hardware/fault-commands", test_fault_commands);
    qtest_add_func("/nvme-hardware/fault-order", test_fault_order);
    qtest_add_func("/nvme-hardware/fault-controller", test_fault_controller);
    qtest_add_func("/nvme-hardware/host-memory-buffer",
                   test_host_memory_buffer);

    return g_test_run();
}
