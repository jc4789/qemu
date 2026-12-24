/*
 * QEMU NVM Express: resembling a real controller
 *
 * The identify-ctrl property names a file that holds the Identify Controller
 * data structure (CNS 01h) of a real controller, and the cap property is the
 * value of its CAP register. The emulated controller then declares the
 * version, the limits and the optional parts that the real one declares, as
 * far as it implements them, and refuses the commands, features and log pages
 * that the real one does not declare.
 *
 * The serial number and the NVM Subsystem NQN name one specimen, so they are
 * not taken from the file; only whether there is an NQN at all.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qapi/error.h"

#include "nvme.h"

/* A PRP list of this many pages and one more fills an I/O vector */
#define NVME_MDTS_MOST ctz32(pow2floor(IOV_MAX - 1))

#define NVME_VER_1_1 0x00010100
#define NVME_VER_1_3 0x00010300
#define NVME_VER_1_4 0x00010400
#define NVME_VER_2_0 0x00020000

static const struct {
    uint16_t oacs;
    uint8_t opcode;
} nvme_optional_admin[] = {
    { NVME_OACS_SECURITY,   NVME_ADM_CMD_SECURITY_SEND },
    { NVME_OACS_SECURITY,   NVME_ADM_CMD_SECURITY_RECV },
    { NVME_OACS_FORMAT,     NVME_ADM_CMD_FORMAT_NVM },
    { NVME_OACS_NMS,        NVME_ADM_CMD_NS_ATTACHMENT },
    { NVME_OACS_DIRECTIVES, NVME_ADM_CMD_DIRECTIVE_SEND },
    { NVME_OACS_DIRECTIVES, NVME_ADM_CMD_DIRECTIVE_RECV },
    { NVME_OACS_VMS,        NVME_ADM_CMD_VIRT_MNGMT },
    { NVME_OACS_DBCS,       NVME_ADM_CMD_DBBUF_CONFIG },
};

static const struct {
    uint16_t oncs;
    uint8_t opcode;
} nvme_optional_io[] = {
    { NVME_ONCS_COMPARE,      NVME_CMD_COMPARE },
    { NVME_ONCS_DSM,          NVME_CMD_DSM },
    { NVME_ONCS_WRITE_ZEROES, NVME_CMD_WRITE_ZEROES },
    { NVME_ONCS_VERIFY,       NVME_CMD_VERIFY },
    { NVME_ONCS_COPY,         NVME_CMD_COPY },
};

bool nvme_resemble_load(NvmeCtrl *n, Error **errp)
{
    NvmeParams *params = &n->params;
    g_autofree char *data = NULL;
    g_autoptr(GError) err = NULL;
    NvmeIdCtrl *real;
    gsize size;

    if ((params->cap || params->identify_ctrl) && params->sriov_max_vfs) {
        error_setg(errp, "a controller with SR-IOV cannot resemble another");
        return false;
    }

    if (params->cap) {
        if (NVME_CAP_MPSMIN(params->cap) ||
            !(NVME_CAP_CSS(params->cap) & NVME_CAP_CSS_NCSS)) {
            error_setg(errp, "cap: a controller without 4 KiB pages or the "
                       "NVM command set cannot be resembled");
            return false;
        }

        params->mqes = NVME_CAP_MQES(params->cap);
        params->dstrd = NVME_CAP_DSTRD(params->cap);
    }

    if (!params->identify_ctrl) {
        return true;
    }

    if (!g_file_get_contents(params->identify_ctrl, &data, &size, &err)) {
        error_setg(errp, "identify-ctrl: %s", err->message);
        return false;
    }

    real = (NvmeIdCtrl *)data;
    if (size != sizeof(*real) ||
        NVME_CTRL_SQES_MIN(real->sqes) != NVME_SQES ||
        NVME_CTRL_CQES_MIN(real->cqes) != NVME_CQES) {
        error_setg(errp, "identify-ctrl: '%s' is not an Identify Controller "
                   "data structure", params->identify_ctrl);
        return false;
    }

    params->mdts = MIN(real->mdts ? real->mdts : NVME_MDTS_MOST,
                       NVME_MDTS_MOST);
    params->aerl = real->aerl;
    if (!params->hmpre) {
        params->hmpre = le32_to_cpu(real->hmpre);
        params->hmmin = le32_to_cpu(real->hmmin);
        params->hmminds = le32_to_cpu(real->hmminds);
        params->hmmaxd = le16_to_cpu(real->hmmaxd);
    }

    n->resembled = (NvmeIdCtrl *)g_steal_pointer(&data);
    return true;
}

static void nvme_resemble_commands(NvmeCtrl *n)
{
    uint16_t oacs = le16_to_cpu(n->id_ctrl.oacs);
    uint16_t oncs = le16_to_cpu(n->id_ctrl.oncs);
    int i;

    for (i = 0; i < ARRAY_SIZE(nvme_optional_admin); i++) {
        if (!(oacs & nvme_optional_admin[i].oacs)) {
            n->cse.acs[nvme_optional_admin[i].opcode] = 0;
        }
    }

    for (i = 0; i < ARRAY_SIZE(nvme_optional_io); i++) {
        if (!(oncs & nvme_optional_io[i].oncs)) {
            n->cse.iocs.nvm[nvme_optional_io[i].opcode] = 0;
            n->cse.iocs.zoned[nvme_optional_io[i].opcode] = 0;
        }
    }

    if (!(le32_to_cpu(n->id_ctrl.ctratt) & NVME_CTRATT_FDPS)) {
        n->cse.iocs.nvm[NVME_CMD_IO_MGMT_RECV] = 0;
        n->cse.iocs.nvm[NVME_CMD_IO_MGMT_SEND] = 0;
        n->cse.iocs.zoned[NVME_CMD_IO_MGMT_RECV] = 0;
        n->cse.iocs.zoned[NVME_CMD_IO_MGMT_SEND] = 0;
    }
}

/* Called when id_ctrl and cse say what the model implements */
void nvme_resemble(NvmeCtrl *n)
{
    const NvmeIdCtrl *real = n->resembled;
    NvmeIdCtrl *id = &n->id_ctrl;
    uint32_t sgls;

    if (!real) {
        return;
    }

    if (!n->params.model) {
        memcpy(id->mn, real->mn, sizeof(id->mn));
    }
    if (!n->params.firmware_version) {
        memcpy(id->fr, real->fr, sizeof(id->fr));
    }

    /* Controllers older than 1.2 do not say their version here */
    id->ver = real->ver ? real->ver : cpu_to_le32(NVME_VER_1_1);
    id->cntrltype = real->cntrltype;
    id->rab = real->rab;
    memcpy(id->ieee, real->ieee, sizeof(id->ieee));
    id->rtd3r = real->rtd3r;
    id->rtd3e = real->rtd3e;
    id->acl = real->acl;
    id->elpe = real->elpe;
    id->avscc = real->avscc;
    id->nvscc = real->nvscc;
    id->mtfa = real->mtfa;
    id->maxcmd = real->maxcmd;
    id->nn = real->nn;

    /* Some controllers leave this blank, although they must not */
    if (!strstart((const char *)real->subnqn, "nqn.", NULL)) {
        memset(id->subnqn, 0, sizeof(id->subnqn));
    }

    if (real->wctemp) {
        id->wctemp = real->wctemp;
    }
    if (real->cctemp) {
        id->cctemp = real->cctemp;
    }

    id->npss = real->npss;
    id->apsta = real->apsta;
    memcpy(id->psd, real->psd, sizeof(id->psd));
    id->hctma = real->hctma;
    id->mntmt = real->mntmt;
    id->mxtmt = real->mxtmt;

    id->oaes &= real->oaes;
    id->ctratt = (id->ctratt | cpu_to_le32(NVME_CTRATT_NOPSPM)) & real->ctratt;
    if (!(le32_to_cpu(id->ctratt) & NVME_CTRATT_ENDGRPS)) {
        id->endgidmax = 0;
    }
    id->oacs &= real->oacs;
    id->lpa &= real->lpa;
    id->oncs &= real->oncs;
    id->ocfs &= real->ocfs;
    id->vwc = real->vwc & (NVME_VWC_PRESENT | NVME_VWC_NSID_BROADCAST_MASK);

    /* The model takes descriptors of any alignment */
    sgls = le32_to_cpu(real->sgls) & NVME_CTRL_SGLS_SUPPORT_MASK;
    if (sgls) {
        sgls |= le32_to_cpu(id->sgls & real->sgls) &
                ~NVME_CTRL_SGLS_SUPPORT_MASK;
    }
    id->sgls = cpu_to_le32(sgls);

    n->features.temp_thresh_hi = le16_to_cpu(id->wctemp);

    nvme_resemble_commands(n);
}

/* What cap, the capabilities of the model, becomes */
uint64_t nvme_resemble_cap(const NvmeCtrl *n, uint64_t cap)
{
    uint64_t real = n->params.cap;
    uint64_t timeout = MAX(NVME_CAP_TO(cap), NVME_CAP_TO(real));
    uint64_t mpsmax = MIN(NVME_CAP_MPSMAX(cap), NVME_CAP_MPSMAX(real));

    if (real) {
        cap &= ~((uint64_t)CAP_CSS_MASK << CAP_CSS_SHIFT) |
               (real & ((uint64_t)CAP_CSS_MASK << CAP_CSS_SHIFT));
        cap = deposit64(cap, CAP_TO_SHIFT, 8, timeout);
        cap = deposit64(cap, CAP_MPSMAX_SHIFT, 4, mpsmax);
    } else if (le32_to_cpu(n->id_ctrl.ver) < NVME_VER_2_0 && n->resembled) {
        cap &= ~((uint64_t)NVME_CAP_CSS_IOCSS << CAP_CSS_SHIFT);
    }

    return cap;
}

static bool nvme_has_command_sets(const NvmeCtrl *n)
{
    return NVME_CAP_CSS(ldq_le_p(&n->bar.cap)) & NVME_CAP_CSS_IOCSS;
}

bool nvme_cns_declared(const NvmeCtrl *n, uint8_t cns)
{
    const NvmeIdCtrl *id = &n->id_ctrl;

    switch (cns) {
    case NVME_ID_CNS_NS_ACTIVE_LIST:
        return le32_to_cpu(id->ver) >= NVME_VER_1_1;
    case NVME_ID_CNS_NS_DESCR_LIST:
        return le32_to_cpu(id->ver) >= NVME_VER_1_3;
    case NVME_ID_CNS_CS_NS:
    case NVME_ID_CNS_CS_CTRL:
    case NVME_ID_CNS_CS_NS_ACTIVE_LIST:
    case NVME_ID_CNS_CS_IND_NS:
    case NVME_ID_CNS_CS_NS_PRESENT_LIST:
    case NVME_ID_CNS_CS_NS_PRESENT:
    case NVME_ID_CNS_CS_IND_NS_ALLOCATED:
    case NVME_ID_CNS_IO_COMMAND_SET:
        return nvme_has_command_sets(n);
    case NVME_ID_CNS_NS_PRESENT_LIST:
    case NVME_ID_CNS_NS_PRESENT:
    case NVME_ID_CNS_NS_ATTACHED_CTRL_LIST:
    case NVME_ID_CNS_CTRL_LIST:
        return le16_to_cpu(id->oacs) & NVME_OACS_NMS;
    case NVME_ID_CNS_PRIMARY_CTRL_CAP:
    case NVME_ID_CNS_SECONDARY_CTRL_LIST:
        return le16_to_cpu(id->oacs) & NVME_OACS_VMS;
    case NVME_ID_CNS_ENDURANCE_GROUP_LIST:
        return le32_to_cpu(id->ctratt) & NVME_CTRATT_ENDGRPS;
    default:
        return true;
    }
}

bool nvme_feature_declared(const NvmeCtrl *n, uint8_t fid)
{
    const NvmeIdCtrl *id = &n->id_ctrl;

    switch (fid) {
    case NVME_VOLATILE_WRITE_CACHE:
        return id->vwc & NVME_VWC_PRESENT;
    case NVME_AUTONOMOUS_POWER_STATE:
        return id->apsta & 1;
    case NVME_HOST_MEMORY_BUFFER:
        return id->hmpre;
    case NVME_TIMESTAMP:
        return le16_to_cpu(id->oncs) & NVME_ONCS_TIMESTAMP;
    case NVME_HOST_CONTROLLED_THERMAL:
        return le16_to_cpu(id->hctma) & 1;
    case NVME_NON_OPERATIONAL_POWER:
        return le32_to_cpu(id->ctratt) & NVME_CTRATT_NOPSPM;
    case NVME_HOST_BEHAVIOR_SUPPORT:
        return le32_to_cpu(id->ver) >= NVME_VER_1_4;
    case NVME_COMMAND_SET_PROFILE:
        return nvme_has_command_sets(n);
    default:
        return true;
    }
}

bool nvme_log_declared(const NvmeCtrl *n, uint8_t lid)
{
    const NvmeIdCtrl *id = &n->id_ctrl;

    switch (lid) {
    case NVME_LOG_CHANGED_NSLIST:
        return le32_to_cpu(id->oaes) & NVME_OAES_NS_ATTR;
    case NVME_LOG_CMD_EFFECTS:
        return id->lpa & NVME_LPA_CSE;
    case NVME_LOG_ENDGRP:
        return le32_to_cpu(id->ctratt) & NVME_CTRATT_ENDGRPS;
    default:
        return true;
    }
}
