/*
 * QEMU NVM Express: the Host Memory Buffer
 *
 * The controller keeps nothing of value in the memory that the host lends it.
 * It keeps a stamp at the start of every page, and for each command that it
 * fetches it checks the stamp of one page and writes a new one. This finds out
 * a host that writes to the memory, or takes it back, while it is lent.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"

#include "nvme.h"
#include "trace.h"

#define NVME_HMB_EHM (1 << 0)
#define NVME_HMB_MR  (1 << 1)

/* The model remembers an address and a stamp for each page */
#define NVME_HMB_MAX_PAGES (1 * MiB)

typedef struct QEMU_PACKED NvmeHmbDescriptor {
    uint64_t badd;
    uint32_t bsize;
    uint32_t rsvd12;
} NvmeHmbDescriptor;

typedef struct QEMU_PACKED NvmeHmbAttributes {
    uint32_t hsize;
    uint32_t hmdlal;
    uint32_t hmdlau;
    uint32_t hmdlec;
} NvmeHmbAttributes;

typedef struct QEMU_PACKED NvmeHmbStamp {
    uint64_t page;
    uint64_t stamp;
} NvmeHmbStamp;

#define NVME_HMB_ERR(fmt, ...) \
    qemu_log_mask(LOG_GUEST_ERROR, "nvme: Host Memory Buffer: " fmt "\n", \
                  ## __VA_ARGS__)

static bool nvme_hmb_check(NvmeCtrl *n, uint32_t page)
{
    NvmeHmb *hmb = &n->hmb;
    NvmeHmbStamp found;

    if (pci_dma_read(PCI_DEVICE(n), hmb->page[page], &found, sizeof(found))) {
        NVME_HMB_ERR("cannot read page %" PRIu32 " at 0x%" HWADDR_PRIx,
                     page, hmb->page[page]);
        return false;
    }

    if (le64_to_cpu(found.page) != page ||
        le64_to_cpu(found.stamp) != hmb->stamp[page]) {
        NVME_HMB_ERR("the host has written to page %" PRIu32
                     " at 0x%" HWADDR_PRIx, page, hmb->page[page]);
        return false;
    }

    return true;
}

static bool nvme_hmb_write(NvmeCtrl *n, uint32_t page)
{
    NvmeHmb *hmb = &n->hmb;
    NvmeHmbStamp stamp;

    hmb->stamp[page] = ++hmb->writes;
    stamp.page = cpu_to_le64(page);
    stamp.stamp = cpu_to_le64(hmb->stamp[page]);

    if (pci_dma_write(PCI_DEVICE(n), hmb->page[page], &stamp, sizeof(stamp))) {
        NVME_HMB_ERR("cannot write page %" PRIu32 " at 0x%" HWADDR_PRIx,
                     page, hmb->page[page]);
        return false;
    }

    return true;
}

/* The address of each page in the list, or NULL if the list is not sound */
static hwaddr *nvme_hmb_read_list(NvmeCtrl *n, uint64_t list, uint32_t entries,
                                  uint32_t pages)
{
    g_autofree hwaddr *page = g_new(hwaddr, pages);
    uint32_t least = DIV_ROUND_UP((uint64_t)n->params.hmminds * 4 * KiB,
                                  n->page_size);
    uint32_t i, j, count = 0;

    if (n->params.hmmaxd && entries > n->params.hmmaxd) {
        NVME_HMB_ERR("%" PRIu32 " descriptors, but the controller uses only %"
                     PRIu16, entries, n->params.hmmaxd);
    }

    for (i = 0; i < entries; i++) {
        NvmeHmbDescriptor d;
        uint64_t badd;
        uint32_t bsize;

        if (pci_dma_read(PCI_DEVICE(n), list + (uint64_t)i * sizeof(d), &d,
                         sizeof(d))) {
            NVME_HMB_ERR("cannot read descriptor %" PRIu32, i);
            return NULL;
        }

        badd = le64_to_cpu(d.badd);
        bsize = le32_to_cpu(d.bsize);

        if (badd & (n->page_size - 1)) {
            NVME_HMB_ERR("descriptor %" PRIu32 " is not aligned to a page: 0x%"
                         PRIx64, i, badd);
            return NULL;
        }

        if (bsize < least) {
            NVME_HMB_ERR("descriptor %" PRIu32 " has %" PRIu32 " pages, but "
                         "the controller uses only descriptors of %" PRIu32
                         " or more", i, bsize, least);
        }

        if (bsize > pages - count) {
            NVME_HMB_ERR("the descriptors have more than the %" PRIu32
                         " pages of HSIZE", pages);
            return NULL;
        }

        for (j = 0; j < bsize; j++) {
            page[count++] = badd + (uint64_t)j * n->page_size;
        }
    }

    if (count != pages) {
        NVME_HMB_ERR("the descriptors have %" PRIu32 " pages, but HSIZE is %"
                     PRIu32, count, pages);
        return NULL;
    }

    return g_steal_pointer(&page);
}

static bool nvme_hmb_is_returned(NvmeCtrl *n, uint32_t pages, uint64_t list,
                                 uint32_t entries, const hwaddr *page)
{
    NvmeHmb *hmb = &n->hmb;
    uint32_t i;

    if (!hmb->page || pages != hmb->pages || list != hmb->list ||
        entries != hmb->entries ||
        memcmp(page, hmb->page, pages * sizeof(*page))) {
        NVME_HMB_ERR("the returned memory is not the memory of before");
        return false;
    }

    for (i = 0; i < pages; i++) {
        if (!nvme_hmb_check(n, i)) {
            return false;
        }
    }

    return true;
}

uint16_t nvme_hmb_set(NvmeCtrl *n, NvmeRequest *req)
{
    NvmeHmb *hmb = &n->hmb;
    uint32_t dw11 = le32_to_cpu(req->cmd.cdw11);
    uint32_t pages = le32_to_cpu(req->cmd.cdw12);
    uint64_t list = (uint64_t)le32_to_cpu(req->cmd.cdw14) << 32 |
                    (le32_to_cpu(req->cmd.cdw13) & ~0xf);
    uint32_t entries = le32_to_cpu(req->cmd.cdw15);
    g_autofree hwaddr *page = NULL;
    uint32_t i;

    trace_pci_nvme_hmb_set(dw11, pages, list, entries);

    if (!(dw11 & NVME_HMB_EHM)) {
        hmb->enabled = false;
        return NVME_SUCCESS;
    }

    if (hmb->enabled) {
        return NVME_CMD_SEQ_ERROR | NVME_DNR;
    }

    if (!pages || pages > NVME_HMB_MAX_PAGES ||
        (uint64_t)pages * n->page_size < (uint64_t)n->params.hmmin * 4 * KiB) {
        NVME_HMB_ERR("%" PRIu32 " pages are too few or too many", pages);
        return NVME_INVALID_FIELD | NVME_DNR;
    }

    page = nvme_hmb_read_list(n, list, entries, pages);
    if (!page) {
        return NVME_INVALID_FIELD | NVME_DNR;
    }

    if ((dw11 & NVME_HMB_MR) &&
        !nvme_hmb_is_returned(n, pages, list, entries, page)) {
        return NVME_INVALID_FIELD | NVME_DNR;
    }

    g_free(hmb->page);
    g_free(hmb->stamp);
    hmb->page = g_steal_pointer(&page);
    hmb->stamp = g_new0(uint64_t, pages);
    hmb->pages = pages;
    hmb->list = list;
    hmb->entries = entries;
    hmb->next = 0;

    for (i = 0; i < pages; i++) {
        if (!nvme_hmb_write(n, i)) {
            return NVME_DATA_TRAS_ERROR;
        }
    }

    hmb->enabled = true;
    return NVME_SUCCESS;
}

uint16_t nvme_hmb_get(NvmeCtrl *n, uint8_t data[NVME_IDENTIFY_DATA_SIZE],
                      uint32_t *result)
{
    NvmeHmb *hmb = &n->hmb;
    NvmeHmbAttributes *attributes = (NvmeHmbAttributes *)data;

    *result = hmb->enabled ? NVME_HMB_EHM : 0;
    attributes->hsize = cpu_to_le32(hmb->pages);
    attributes->hmdlal = cpu_to_le32(hmb->list);
    attributes->hmdlau = cpu_to_le32(hmb->list >> 32);
    attributes->hmdlec = cpu_to_le32(hmb->entries);

    return NVME_SUCCESS;
}

/* Use one page. Returns false if the memory is not as the controller left it */
bool nvme_hmb_use(NvmeCtrl *n)
{
    NvmeHmb *hmb = &n->hmb;
    uint32_t page = hmb->next;

    if (!hmb->enabled) {
        return true;
    }

    hmb->next = (page + 1) % hmb->pages;
    return nvme_hmb_check(n, page) && nvme_hmb_write(n, page);
}

void nvme_hmb_free(NvmeCtrl *n)
{
    g_free(n->hmb.page);
    g_free(n->hmb.stamp);
}
