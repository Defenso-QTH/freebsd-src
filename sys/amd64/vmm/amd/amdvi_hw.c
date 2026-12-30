/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2016, Anish Gupta (anish@freebsd.org)
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice unmodified, this list of conditions, and the following
 *    disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/malloc.h>
#include <sys/pcpu.h>
#include <sys/queue.h>
#include <sys/rman.h>
#include <sys/smp.h>
#include <sys/sx.h>
#include <sys/sysctl.h>

#include <vm/vm.h>
#include <vm/pmap.h>

#include <dev/pci/pcivar.h>
#include <dev/pci/pcireg.h>

#include <x86/apicvar.h>

#include <machine/atomic.h>
#include <machine/resource.h>
#include <machine/vmm.h>
#include <machine/pmap.h>
#include <machine/vmparam.h>
#include <machine/pci_cfgreg.h>

#include "ivhd_if.h"
#include "pcib_if.h"

#include "io/iommu.h"
#include "amdvi_priv.h"

SYSCTL_DECL(_hw_vmm);
SYSCTL_NODE(_hw_vmm, OID_AUTO, amdvi, CTLFLAG_RW | CTLFLAG_MPSAFE, NULL,
    NULL);

#define MOD_INC(a, s, m) (((a) + (s)) % ((m) * (s)))
#define MOD_DEC(a, s, m) (((a) - (s)) % ((m) * (s)))

/* Print RID or device ID in PCI string format. */
#define RID2PCI_STR(d) PCI_RID2BUS(d), PCI_RID2SLOT(d), PCI_RID2FUNC(d)

static void amdvi_dump_cmds(struct amdvi_softc *softc, int count);
static void amdvi_print_dev_cap(struct amdvi_softc *softc);

MALLOC_DEFINE(M_AMDVI, "amdvi", "amdvi");

extern device_t *ivhd_devs;
extern int ivhd_count;
extern struct ivmd_dev_cfg *ivmd_list;
extern int ivmd_count;
SYSCTL_INT(_hw_vmm_amdvi, OID_AUTO, count, CTLFLAG_RDTUN, &ivhd_count,
    0, NULL);

static int amdvi_enable_user = 0;
SYSCTL_INT(_hw_vmm_amdvi, OID_AUTO, enable, CTLFLAG_RDTUN,
    &amdvi_enable_user, 0, NULL);
TUNABLE_INT("hw.vmm.amdvi_enable", &amdvi_enable_user);

static int amdvi_enable_iotlb = 1;
SYSCTL_INT(_hw_vmm_amdvi, OID_AUTO, iotlb_enabled, CTLFLAG_RDTUN,
    &amdvi_enable_iotlb, 0, NULL);
TUNABLE_INT("hw.vmm.enable_iotlb", &amdvi_enable_iotlb);

static int amdvi_host_ptp = 0;	/* Use 1:1 identity pass-through for host. */
SYSCTL_INT(_hw_vmm_amdvi, OID_AUTO, host_ptp, CTLFLAG_RDTUN,
    &amdvi_host_ptp, 0, NULL);
TUNABLE_INT("hw.vmm.amdvi.host_ptp", &amdvi_host_ptp);

/* Page table level used <= supported by h/w[v1=7]. */
int amdvi_ptp_level = 4;
SYSCTL_INT(_hw_vmm_amdvi, OID_AUTO, ptp_level, CTLFLAG_RDTUN,
    &amdvi_ptp_level, 0, NULL);
TUNABLE_INT("hw.vmm.amdvi.ptp_level", &amdvi_ptp_level);

/* Disable fault event reporting. */
static int amdvi_disable_io_fault = 0;
SYSCTL_INT(_hw_vmm_amdvi, OID_AUTO, disable_io_fault, CTLFLAG_RDTUN,
    &amdvi_disable_io_fault, 0, NULL);
TUNABLE_INT("hw.vmm.amdvi.disable_io_fault", &amdvi_disable_io_fault);

/* Enable per-device interrupt remapping for passthrough MSI. */
static int amdvi_enable_intrmap = 1;
SYSCTL_INT(_hw_vmm_amdvi, OID_AUTO, intrmap, CTLFLAG_RDTUN,
    &amdvi_enable_intrmap, 0,
    "Enable per-device AMD-Vi interrupt remapping for passthrough MSI");
TUNABLE_INT("hw.vmm.amdvi.intrmap", &amdvi_enable_intrmap);

static uint32_t amdvi_dom_id = 0;	/* 0 is reserved for host. */
SYSCTL_UINT(_hw_vmm_amdvi, OID_AUTO, domain_id, CTLFLAG_RD,
    &amdvi_dom_id, 0, NULL);
/*
 * Device table entry.
 * Bus(256) x Dev(32) x Fun(8) x DTE(256 bits or 32 bytes)
 *	= 256 * 2 * PAGE_SIZE (2 MiB physically contiguous).
 * Allocated via contigmalloc(9) so runtime kldload of vmm.ko never
 * backs the 2 MiB table with non-contiguous module .bss pages.
 */
CTASSERT(PCI_NUM_DEV_MAX == 0x10000);
#define	AMDVI_DTE_TABLE_SIZE	(sizeof(struct amdvi_dte) * PCI_NUM_DEV_MAX)
CTASSERT(AMDVI_DTE_TABLE_SIZE == 0x200000);
static struct amdvi_dte *amdvi_dte;
static int amdvi_dte_refs;

struct amdvi_intmap {
	uint16_t		devid;
	bool			x2apic;
	void			*table;
	vm_paddr_t		table_pa;
	LIST_ENTRY(amdvi_intmap) next;
};
static LIST_HEAD(, amdvi_intmap) amdvi_intmap_head =
    LIST_HEAD_INITIALIZER(amdvi_intmap_head);
static struct sx amdvi_ir_lock;
SX_SYSINIT(amdvi_ir_lock, &amdvi_ir_lock, "amdvi_ir");

static SLIST_HEAD (, amdvi_domain) dom_head;

static inline uint32_t
amdvi_pci_read(struct amdvi_softc *softc, int off)
{

	return (pci_cfgregread(softc->pci_seg, PCI_RID2BUS(softc->pci_rid),
	    PCI_RID2SLOT(softc->pci_rid), PCI_RID2FUNC(softc->pci_rid),
	    off, 4));
}

/*
 * Check if device has ATS capability and it is enabled.
 * If ATS is absent or disabled, return (-1), otherwise ATS
 * queue length.
 */
#define	PCIM_ATS_EN	BIT(31)
static int
amdvi_find_ats_qlen(struct amdvi_softc *softc, uint16_t devid)
{
	device_t dev;
	uint32_t off, cap;
	int qlen = -1;

	dev = pci_find_dbsf(softc->pci_seg, PCI_RID2BUS(devid),
	    PCI_RID2SLOT(devid), PCI_RID2FUNC(devid));
	if (dev == NULL)
		return (-1);

	if (pci_find_extcap(dev, PCIZ_ATS, &off) == 0) {
		cap = pci_read_config(dev, off + 4, 4);
		qlen = (cap & 0x1F);
		qlen = qlen ? qlen : 32;
		if (bootverbose) {
			printf("AMD-Vi: PCI device %d.%d.%d ATS %s qlen=%d\n",
			    RID2PCI_STR(devid),
			    (cap & PCIM_ATS_EN) ? "enabled" : "disabled",
			    qlen);
		}
		qlen = (cap & PCIM_ATS_EN) ? qlen : -1;
	}

	return (qlen);
}

/*
 * Check if an endpoint device supports device IOTLB or ATS.
 */
static inline bool
amdvi_dev_support_iotlb(struct amdvi_softc *softc, uint16_t devid)
{
	struct ivhd_dev_cfg *cfg;
	int qlen, i;

	KASSERT(softc != NULL, ("softc is NULL"));
	if (!softc->iotlb)
		return (false);

	qlen = amdvi_find_ats_qlen(softc, devid);
	if (qlen < 0)
		return (false);

	cfg = softc->dev_cfg;
	for (i = 0; i < softc->dev_cfg_cnt; i++, cfg++) {
		if (cfg->start_id <= devid && devid <= cfg->end_id &&
		    cfg->ats_disabled)
			return (false);
	}

	return (true);
}

/* Enable IOTLB support for IOMMU if its supported. */
static inline void
amdvi_hw_enable_iotlb(struct amdvi_softc *softc)
{
	bool supported;

	supported = (softc->ivhd_flag & IVHD_FLAG_IOTLB) != 0;

	if ((softc->pci_cap & AMDVI_PCI_CAP_IOTLB) != 0) {
		if (!supported && bootverbose)
			device_printf(softc->dev, "IOTLB disabled by BIOS.\n");

		if (supported && !amdvi_enable_iotlb) {
			device_printf(softc->dev, "IOTLB disabled by user.\n");
			supported = false;
		}
	} else
		supported = false;

	softc->iotlb = supported;
}

static int
amdvi_init_cmd(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl = softc->ctrl;

	ctrl->cmd.len = 9;	/* Use 512 command buffer entries (8 KiB). */
	softc->cmd_max = 1 << ctrl->cmd.len;

	softc->cmd = contigmalloc(sizeof(struct amdvi_cmd) * softc->cmd_max,
	    M_AMDVI, M_WAITOK | M_ZERO, 0, ~0UL, PAGE_SIZE, 0);
	if (softc->cmd == NULL)
		return (ENOMEM);

	ctrl->cmd.base = vtophys(softc->cmd) / PAGE_SIZE;
	/*
	 * XXX: Reset the h/w pointers in case IOMMU is restarting,
	 * h/w doesn't clear these pointers based on empirical data.
	 */
	ctrl->cmd_tail = 0;
	ctrl->cmd_head = 0;

	return (0);
}

/*
 * Note: Update tail pointer after we have written the command since tail
 * pointer update cause h/w to execute new commands, see section 3.3
 * of AMD IOMMU spec ver 2.0.
 */
/* Get the command tail pointer w/o updating it. */
static struct amdvi_cmd *
amdvi_get_cmd_tail(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl;
	struct amdvi_cmd *tail;

	KASSERT(softc, ("softc is NULL"));
	KASSERT(softc->cmd != NULL, ("cmd is NULL"));

	ctrl = softc->ctrl;
	KASSERT(ctrl != NULL, ("ctrl is NULL"));

	tail = (struct amdvi_cmd *)((uint8_t *)softc->cmd +
	    ctrl->cmd_tail);
	memset(tail, 0, sizeof(*tail));

	return (tail);
}

/*
 * Update the command tail pointer which will start command execution.
 */
static void
amdvi_update_cmd_tail(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl;
	int size;

	size = sizeof(struct amdvi_cmd);
	KASSERT(softc->cmd != NULL, ("cmd is NULL"));

	ctrl = softc->ctrl;
	KASSERT(ctrl != NULL, ("ctrl is NULL"));

	ctrl->cmd_tail = MOD_INC(ctrl->cmd_tail, size, softc->cmd_max);
	softc->total_cmd++;

#ifdef AMDVI_DEBUG_CMD
	device_printf(softc->dev, "cmd_tail: %s Tail:0x%x, Head:0x%x.\n",
	    ctrl->cmd_tail,
	    ctrl->cmd_head);
#endif

}

/*
 * Various commands supported by IOMMU.
 */

/* Completion wait command. */
static void
amdvi_cmd_cmp(struct amdvi_softc *softc, const uint64_t data)
{
	struct amdvi_cmd *cmd;
	uint64_t pa;

	cmd = amdvi_get_cmd_tail(softc);

	pa = vtophys(&softc->cmp_data);
	cmd->opcode = AMDVI_CMP_WAIT_OPCODE;
	cmd->word0 = (pa & 0xFFFFFFF8) | AMDVI_CMP_WAIT_STORE;
	cmd->word1 = (pa >> 32) & 0xFFFFF;
	cmd->addr = data;

	amdvi_update_cmd_tail(softc);
}

/* Invalidate device table entry. */
static void
amdvi_cmd_inv_dte(struct amdvi_softc *softc, uint16_t devid)
{
	struct amdvi_cmd *cmd;

	cmd = amdvi_get_cmd_tail(softc);
	cmd->opcode = AMDVI_INVD_DTE_OPCODE;
	cmd->word0 = devid;
	amdvi_update_cmd_tail(softc);
#ifdef AMDVI_DEBUG_CMD
	device_printf(softc->dev, "Invalidated DTE:0x%x\n", devid);
#endif
}

/* Invalidate IOMMU page, use for invalidation of domain. */
static void
amdvi_cmd_inv_iommu_pages(struct amdvi_softc *softc, uint16_t domain_id,
			  uint64_t addr, bool guest_nested,
			  bool pde, bool page)
{
	struct amdvi_cmd *cmd;

	cmd = amdvi_get_cmd_tail(softc);

	cmd->opcode = AMDVI_INVD_PAGE_OPCODE;
	cmd->word1 = domain_id;
	/*
	 * Invalidate all addresses for this domain.
	 */
	cmd->addr = addr;
	cmd->addr |= pde ? AMDVI_INVD_PAGE_PDE : 0;
	cmd->addr |= page ? AMDVI_INVD_PAGE_S : 0;

	amdvi_update_cmd_tail(softc);
}

/* Invalidate device IOTLB (AMD IOMMU spec section 3.3.4). */
static void
amdvi_cmd_inv_iotlb(struct amdvi_softc *softc, uint16_t devid)
{
	struct amdvi_cmd *cmd;
	int qlen;

	if (!softc->iotlb)
		return;

	qlen = amdvi_find_ats_qlen(softc, devid);
	if (qlen < 0)
		return;

	cmd = amdvi_get_cmd_tail(softc);

#ifdef AMDVI_DEBUG_CMD
	device_printf(softc->dev, "Invalidate IOTLB devID 0x%x Qlen:%d\n",
	    devid, qlen);
#endif
	cmd->opcode = AMDVI_INVD_IOTLB_OPCODE;
	cmd->word0 = devid | ((uint32_t)(qlen & 0xff) << 24);
	cmd->word1 = devid;
	cmd->addr = AMDVI_INVD_IOTLB_ALL_ADDR | AMDVI_INVD_IOTLB_S;
	amdvi_update_cmd_tail(softc);
}

/* Invalidate all IOMMU caches (requires IASup). */
static void
amdvi_cmd_inv_all(struct amdvi_softc *softc)
{
	struct amdvi_cmd *cmd;

	cmd = amdvi_get_cmd_tail(softc);
	cmd->opcode = AMDVI_INV_ALL_OPCODE;
	amdvi_update_cmd_tail(softc);
}

static void
amdvi_cmd_inv_intr_map(struct amdvi_softc *softc,
		       uint16_t devid)
{
	struct amdvi_cmd *cmd;

	cmd = amdvi_get_cmd_tail(softc);
	cmd->opcode = AMDVI_INVD_INTR_OPCODE;
	cmd->word0 = devid;
	amdvi_update_cmd_tail(softc);
#ifdef AMDVI_DEBUG_CMD
	device_printf(softc->dev, "Invalidate INTR map of devID 0x%x\n", devid);
#endif
}

/* Invalidate domain using INVALIDATE_IOMMU_PAGES command. */
static void
amdvi_inv_domain(struct amdvi_softc *softc, uint16_t domain_id)
{

	/*
	 * See section 3.3.3 of IOMMU spec rev 2.0, software note
	 * for invalidating domain.
	 */
	amdvi_cmd_inv_iommu_pages(softc, domain_id, AMDVI_INVD_PAGE_ALL_ADDR,
				false, true, true);

#ifdef AMDVI_DEBUG_CMD
	device_printf(softc->dev, "Invalidate domain:0x%x\n", domain_id);

#endif
}

static	bool
amdvi_cmp_wait(struct amdvi_softc *softc)
{
#ifdef AMDVI_DEBUG_CMD
	struct amdvi_ctrl *ctrl = softc->ctrl;
#endif
	const uint64_t VERIFY = 0xA5A5;
	volatile uint64_t *read;
	int i;
	bool status;

	read = &softc->cmp_data;
	*read = 0;
	amdvi_cmd_cmp(softc, VERIFY);
	/* Wait for h/w to update completion data. */
	for (i = 0; i < 100 && (*read != VERIFY); i++) {
		DELAY(1000);		/* 1 ms */
	}
	status = (VERIFY == softc->cmp_data) ? true : false;

#ifdef AMDVI_DEBUG_CMD
	if (status)
		device_printf(softc->dev, "CMD completion DONE Tail:0x%x, "
			      "Head:0x%x, loop:%d.\n", ctrl->cmd_tail,
			      ctrl->cmd_head, loop);
#endif
	return (status);
}

static void
amdvi_wait(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl;
	int i;

	KASSERT(softc, ("softc is NULL"));

	ctrl = softc->ctrl;
	KASSERT(ctrl != NULL, ("ctrl is NULL"));
	/* Don't wait if h/w is not enabled. */
	if ((ctrl->control & AMDVI_CTRL_EN) == 0)
		return;

	for (i = 0; i < 10; i++) {
		if (amdvi_cmp_wait(softc))
			return;
	}

	device_printf(softc->dev, "Error: completion failed"
		      " tail:0x%x, head:0x%x.\n",
		      ctrl->cmd_tail, ctrl->cmd_head);
	/* Dump the last command. */
	amdvi_dump_cmds(softc, 1);
}

static void
amdvi_dump_cmds(struct amdvi_softc *softc, int count)
{
	struct amdvi_ctrl *ctrl;
	struct amdvi_cmd *cmd;
	int off, i;

	ctrl = softc->ctrl;
	device_printf(softc->dev, "Dump last %d command(s):\n", count);
	/*
	 * If h/w is stuck in completion, it is the previous command,
	 * start dumping from previous command onward.
	 */
	off = MOD_DEC(ctrl->cmd_head, sizeof(struct amdvi_cmd),
	    softc->cmd_max);
	for (i = 0; off != ctrl->cmd_tail && i < count; i++) {
		cmd = (struct amdvi_cmd *)((uint8_t *)softc->cmd + off);
		printf("  [CMD%d, off:0x%x] opcode= 0x%x 0x%x"
		    " 0x%x 0x%lx\n", i, off, cmd->opcode,
		    cmd->word0, cmd->word1, cmd->addr);
		off = MOD_INC(off, sizeof(struct amdvi_cmd), softc->cmd_max);
	}
}

static int
amdvi_init_event(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl;

	ctrl = softc->ctrl;
	ctrl->event.len = 8;
	softc->event_max = 1 << ctrl->event.len;
	softc->event = contigmalloc(sizeof(struct amdvi_event) *
	    softc->event_max, M_AMDVI, M_WAITOK | M_ZERO, 0, ~0UL,
	    PAGE_SIZE, 0);
	if (softc->event == NULL)
		return (ENOMEM);
	ctrl->event.base = vtophys(softc->event) / PAGE_SIZE;

	/* Reset the pointers. */
	ctrl->evt_head = 0;
	ctrl->evt_tail = 0;

	return (0);
}

static inline void
amdvi_decode_evt_flag(uint16_t flag)
{

	flag &= AMDVI_EVENT_FLAG_MASK;
	printf(" 0x%b]\n", flag,
		"\020"
		"\001GN"
		"\002NX"
		"\003US"
		"\004I"
		"\005PR"
		"\006RW"
		"\007PE"
		"\010RZ"
		"\011TR"
		);
}

/* See section 2.5.4 of AMD IOMMU spec ver 2.62.*/
static inline void
amdvi_decode_evt_flag_type(uint8_t type)
{

	switch (AMDVI_EVENT_FLAG_TYPE(type)) {
	case 0:
		printf("RSVD\n");
		break;
	case 1:
		printf("Master Abort\n");
		break;
	case 2:
		printf("Target Abort\n");
		break;
	case 3:
		printf("Data Err\n");
		break;
	default:
		break;
	}
}

static void
amdvi_decode_inv_dte_evt(uint16_t devid, uint16_t domid, uint64_t addr,
    uint16_t flag)
{

	printf("\t[IO_PAGE_FAULT EVT: devId:0x%x DomId:0x%x"
	    " Addr:0x%lx",
	    devid, domid, addr);
	amdvi_decode_evt_flag(flag);
}

static void
amdvi_decode_pf_evt(uint16_t devid, uint16_t domid, uint64_t addr,
    uint16_t flag)
{

	printf("\t[IO_PAGE_FAULT EVT: devId:0x%x DomId:0x%x"
	    " Addr:0x%lx",
	    devid, domid, addr);
	amdvi_decode_evt_flag(flag);
}

static void
amdvi_decode_dte_hwerr_evt(uint16_t devid, uint16_t domid,
    uint64_t addr, uint16_t flag)
{

	printf("\t[DEV_TAB_HW_ERR EVT: devId:0x%x DomId:0x%x"
	    " Addr:0x%lx", devid, domid, addr);
	amdvi_decode_evt_flag(flag);
	amdvi_decode_evt_flag_type(flag);
}

static void
amdvi_decode_page_hwerr_evt(uint16_t devid, uint16_t domid, uint64_t addr,
    uint16_t flag)
{

	printf("\t[PAGE_TAB_HW_ERR EVT: devId:0x%x DomId:0x%x"
	    " Addr:0x%lx", devid, domid, addr);
	amdvi_decode_evt_flag(flag);
	amdvi_decode_evt_flag_type(AMDVI_EVENT_FLAG_TYPE(flag));
}

static void
amdvi_decode_evt(struct amdvi_event *evt)
{
	struct amdvi_cmd *cmd;

	switch (evt->opcode) {
	case AMDVI_EVENT_INVALID_DTE:
		amdvi_decode_inv_dte_evt(evt->devid, evt->pasid_domid,
		    evt->addr, evt->flag);
		break;

	case AMDVI_EVENT_PFAULT:
		amdvi_decode_pf_evt(evt->devid, evt->pasid_domid,
		    evt->addr, evt->flag);
		break;

	case AMDVI_EVENT_DTE_HW_ERROR:
		amdvi_decode_dte_hwerr_evt(evt->devid, evt->pasid_domid,
		    evt->addr, evt->flag);
		break;

	case AMDVI_EVENT_PAGE_HW_ERROR:
		amdvi_decode_page_hwerr_evt(evt->devid, evt->pasid_domid,
		    evt->addr, evt->flag);
		break;

	case AMDVI_EVENT_ILLEGAL_CMD:
		/* FALL THROUGH */
	case AMDVI_EVENT_CMD_HW_ERROR:
		printf("\t[%s EVT]\n", (evt->opcode == AMDVI_EVENT_ILLEGAL_CMD) ?
		    "ILLEGAL CMD" : "CMD HW ERR");
		cmd = (struct amdvi_cmd *)PHYS_TO_DMAP(evt->addr);
		printf("\tCMD opcode= 0x%x 0x%x 0x%x 0x%lx\n",
		    cmd->opcode, cmd->word0, cmd->word1, cmd->addr);
		break;

	case AMDVI_EVENT_IOTLB_TIMEOUT:
		printf("\t[IOTLB_INV_TIMEOUT devid:0x%x addr:0x%lx]\n",
		    evt->devid, evt->addr);
		break;

	case AMDVI_EVENT_INVALID_DTE_REQ:
		printf("\t[INV_DTE devid:0x%x addr:0x%lx type:0x%x tr:%d]\n",
		    evt->devid, evt->addr, evt->flag >> 9,
		    (evt->flag >> 8) & 1);
		break;

	case AMDVI_EVENT_INVALID_PPR_REQ:
	case AMDVI_EVENT_COUNTER_ZERO:
		printf("AMD-Vi: v2 events.\n");
		break;

	default:
		printf("Unsupported AMD-Vi event:%d\n", evt->opcode);
	}
}

static void
amdvi_print_events(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl;
	struct amdvi_event *event;
	int i, size;

	ctrl = softc->ctrl;
	size = sizeof(struct amdvi_event);
	for (i = 0; i < softc->event_max; i++) {
		event = &softc->event[ctrl->evt_head / size];
		if (!event->opcode)
			break;
		device_printf(softc->dev, "\t[Event%d: Head:0x%x Tail:0x%x]\n",
		    i, ctrl->evt_head, ctrl->evt_tail);
		amdvi_decode_evt(event);
		ctrl->evt_head = MOD_INC(ctrl->evt_head, size,
		    softc->event_max);
	}
}

static int
amdvi_init_dte(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl;
	int i;

	if (amdvi_dte == NULL) {
		amdvi_dte = contigmalloc(AMDVI_DTE_TABLE_SIZE, M_AMDVI,
		    M_WAITOK | M_ZERO, 0, ~0UL, PAGE_SIZE, 0);
		if (amdvi_dte == NULL)
			return (ENOMEM);
	}
	amdvi_dte_refs++;

	ctrl = softc->ctrl;
	ctrl->dte.base = vtophys(amdvi_dte) / PAGE_SIZE;
	ctrl->dte.size = 0x1FF;		/* 2MB device table. */

	/* Configure IOMMU exclusion range if requested by ACPI IVMD. */
	for (i = 0; i < ivmd_count; i++) {
		if (ivmd_list[i].pci_seg == softc->pci_seg &&
		    (ivmd_list[i].flags & ACPI_IVMD_EXCLUSION_RANGE) != 0 &&
		    ivmd_list[i].len > 0) {
			uint64_t start = trunc_page(ivmd_list[i].addr);
			uint64_t end = round_page(ivmd_list[i].addr +
			    ivmd_list[i].len);

			ctrl->excl.base = start >> PAGE_SHIFT;
			ctrl->excl.limit = (end - PAGE_SIZE) >> PAGE_SHIFT;
			ctrl->excl.allow = 1;
			ctrl->excl.enable = 1;
			break;
		}
	}

	return (0);
}

/*
 * Not all capabilities of IOMMU are available in ACPI IVHD flag
 * or EFR entry, read directly from device.
 */
static int
amdvi_print_pci_cap(device_t dev)
{
	struct amdvi_softc *softc;
	uint32_t off, cap;

	softc = device_get_softc(dev);
	off = softc->cap_off;

	/*
	 * Section 3.7.1 of IOMMU sepc rev 2.0.
	 * Read capability from device.
	 */
	cap = amdvi_pci_read(softc, off);

	/* Make sure capability type[18:16] is 3. */
	KASSERT((((cap >> 16) & 0x7) == 0x3),
	    ("Not a IOMMU capability 0x%x@0x%x", cap, off));

	softc->pci_cap = cap >> 24;
	device_printf(softc->dev, "PCI cap 0x%x@0x%x feature:%b\n",
	    cap, off, softc->pci_cap,
	    "\20\1IOTLB\2HT\3NPCache\4EFR\5CapExt");

	return (0);
}

static void
amdvi_event_intr(void *arg)
{
	struct amdvi_softc *softc;
	struct amdvi_ctrl *ctrl;

	softc = (struct amdvi_softc *)arg;
	ctrl = softc->ctrl;
	device_printf(softc->dev, "EVT INTR %ld Status:0x%x"
	    " EVT Head:0x%x Tail:0x%x]\n", softc->event_intr_cnt++,
	    ctrl->status, ctrl->evt_head, ctrl->evt_tail);
	printf("  [CMD Total 0x%lx] Tail:0x%x, Head:0x%x.\n",
	    softc->total_cmd, ctrl->cmd_tail, ctrl->cmd_head);

	amdvi_print_events(softc);
	ctrl->status &= AMDVI_STATUS_EV_OF | AMDVI_STATUS_EV_INTR;
}

static void
amdvi_free_evt_intr_res(device_t dev)
{

	struct amdvi_softc *softc;
	device_t mmio_dev;

	softc = device_get_softc(dev);
	mmio_dev = softc->pci_dev;

	IVHD_TEARDOWN_INTR(mmio_dev);
}

static bool
amdvi_alloc_intr_resources(struct amdvi_softc *softc)
{
	struct amdvi_ctrl *ctrl;
	device_t dev, mmio_dev;
	int err;

	dev = softc->dev;
	mmio_dev = softc->pci_dev;

	/* Clear interrupt status bits. */
	ctrl = softc->ctrl;
	ctrl->status &= AMDVI_STATUS_EV_OF | AMDVI_STATUS_EV_INTR;

	err = IVHD_SETUP_INTR(mmio_dev, amdvi_event_intr, softc, "fault");
	if (err)
		device_printf(dev, "Interrupt setup failed on %s\n",
		    device_get_nameunit(mmio_dev));
	return (err);
}

static void
amdvi_print_dev_cap(struct amdvi_softc *softc)
{
	struct ivhd_dev_cfg *cfg;
	int i;

	cfg = softc->dev_cfg;
	for (i = 0; i < softc->dev_cfg_cnt; i++) {
		device_printf(softc->dev, "device [0x%x - 0x%x] "
		    "config:%b%s\n", cfg->start_id, cfg->end_id,
		    cfg->data,
		    "\020\001INIT\002ExtInt\003NMI"
		    "\007LINT0\010LINT1",
		    cfg->enable_ats ? "ATS enabled" : "");
		cfg++;
	}
}

static int
amdvi_handle_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct amdvi_softc *softc;
	int result, type, error = 0;

	softc = (struct amdvi_softc *)arg1;
	type = arg2;

	switch (type) {
	case 0:
		result = softc->ctrl->cmd_head;
		error = sysctl_handle_int(oidp, &result, 0,
		    req);
		break;
	case 1:
		result = softc->ctrl->cmd_tail;
		error = sysctl_handle_int(oidp, &result, 0,
		    req);
		break;
	case 2:
		result = softc->ctrl->evt_head;
		error = sysctl_handle_int(oidp, &result, 0,
		    req);
		break;
	case 3:
		result = softc->ctrl->evt_tail;
		error = sysctl_handle_int(oidp, &result, 0,
		    req);
		break;

	default:
		device_printf(softc->dev, "Unknown sysctl:%d\n", type);
	}

	return (error);
}

static void
amdvi_add_sysctl(struct amdvi_softc *softc)
{
	struct sysctl_oid_list *child;
	struct sysctl_ctx_list *ctx;
	device_t dev;

	dev = softc->dev;
	ctx = device_get_sysctl_ctx(dev);
	child = SYSCTL_CHILDREN(device_get_sysctl_tree(dev));

	SYSCTL_ADD_ULONG(ctx, child, OID_AUTO, "event_intr_count", CTLFLAG_RD,
	    &softc->event_intr_cnt, "Event interrupt count");
	SYSCTL_ADD_ULONG(ctx, child, OID_AUTO, "command_count", CTLFLAG_RD,
	    &softc->total_cmd, "Command submitted count");
	SYSCTL_ADD_U16(ctx, child, OID_AUTO, "pci_rid", CTLFLAG_RD,
	    &softc->pci_rid, 0, "IOMMU RID");
	SYSCTL_ADD_PROC(ctx, child, OID_AUTO, "command_head",
	    CTLTYPE_UINT | CTLFLAG_RD | CTLFLAG_MPSAFE, softc, 0,
	    amdvi_handle_sysctl, "IU", "Command head");
	SYSCTL_ADD_PROC(ctx, child, OID_AUTO, "command_tail",
	    CTLTYPE_UINT | CTLFLAG_RD | CTLFLAG_MPSAFE, softc, 1,
	    amdvi_handle_sysctl, "IU", "Command tail");
	SYSCTL_ADD_PROC(ctx, child, OID_AUTO, "event_head",
	    CTLTYPE_UINT | CTLFLAG_RD | CTLFLAG_MPSAFE, softc, 2,
	    amdvi_handle_sysctl, "IU", "Command head");
	SYSCTL_ADD_PROC(ctx, child, OID_AUTO, "event_tail",
	    CTLTYPE_UINT | CTLFLAG_RD | CTLFLAG_MPSAFE, softc, 3,
	    amdvi_handle_sysctl, "IU", "Command tail");
}

int
amdvi_setup_hw(struct amdvi_softc *softc)
{
	device_t dev;
	int status;

	dev = softc->dev;

	amdvi_print_dev_cap(softc);

	if ((status = amdvi_print_pci_cap(dev)) != 0) {
		device_printf(dev, "PCI capability.\n");
		return (status);
	}
	softc->irte_x2apic = amdvi_enable_intrmap && x2apic_mode &&
	    (softc->ext_feature & AMDVI_EX_FEA_XTSUP) != 0 &&
	    (softc->ext_feature & AMDVI_EX_FEA_GASUP) != 0;
	amdvi_hw_enable_iotlb(softc);
	if ((status = amdvi_init_cmd(softc)) != 0) {
		device_printf(dev, "Couldn't configure command buffer.\n");
		return (status);
	}
	if ((status = amdvi_init_event(softc)) != 0) {
		device_printf(dev, "Couldn't configure event buffer.\n");
		free(softc->cmd, M_AMDVI);
		softc->cmd = NULL;
		return (status);
	}
	if ((status = amdvi_init_dte(softc)) != 0) {
		device_printf(dev, "Couldn't configure device table.\n");
		free(softc->event, M_AMDVI);
		softc->event = NULL;
		free(softc->cmd, M_AMDVI);
		softc->cmd = NULL;
		return (status);
	}
	if ((status = amdvi_alloc_intr_resources(softc)) != 0) {
		if (--amdvi_dte_refs == 0) {
			free(amdvi_dte, M_AMDVI);
			amdvi_dte = NULL;
		}
		free(softc->event, M_AMDVI);
		softc->event = NULL;
		free(softc->cmd, M_AMDVI);
		softc->cmd = NULL;
		return (status);
	}
	amdvi_add_sysctl(softc);
	return (0);
}

int
amdvi_teardown_hw(struct amdvi_softc *softc)
{
	device_t dev;

	dev = softc->dev;

	/*
	 * Called after disable, h/w is stopped by now, free all the resources.
	 */
	amdvi_free_evt_intr_res(dev);

	if (softc->cmd) {
		free(softc->cmd, M_AMDVI);
		softc->cmd = NULL;
	}

	if (softc->event) {
		free(softc->event, M_AMDVI);
		softc->event = NULL;
	}

	if (amdvi_dte_refs > 0 && --amdvi_dte_refs == 0) {
		struct amdvi_intmap *im, *tmp;
		struct amdvi_dte *dte;

		sx_xlock(&amdvi_ir_lock);
		LIST_FOREACH_SAFE(im, &amdvi_intmap_head, next, tmp) {
			LIST_REMOVE(im, next);
			free(im->table, M_AMDVI);
			free(im, M_AMDVI);
		}
		dte = amdvi_dte;
		amdvi_dte = NULL;
		sx_xunlock(&amdvi_ir_lock);

		free(dte, M_AMDVI);
	}

	return (0);
}

/*********** bhyve interfaces *********************/
static int
amdvi_init(void)
{
	if (!ivhd_count) {
		return (EIO);
	}
	if (!amdvi_enable_user && ivhd_count) {
		printf("bhyve: Found %d AMD-Vi/IOMMU device(s), "
		    	"use hw.vmm.amdvi.enable=1 to enable pass-through.\n",
		    ivhd_count);
		return (EINVAL);
	}
	return (0);
}

static void
amdvi_cleanup(void)
{
	/* Nothing. */
}

static uint16_t
amdvi_domainId(void)
{

	/*
	 * If we hit maximum domain limit, rollover leaving host
	 * domain(0).
	 * XXX: make sure that this domain is not used.
	 */
	if (amdvi_dom_id == AMDVI_MAX_DOMAIN)
		amdvi_dom_id = 1;

	return ((uint16_t)amdvi_dom_id++);
}

static void
amdvi_do_inv_domain(uint16_t domain_id, bool create)
{
	struct amdvi_softc *softc;
	int i;

	for (i = 0; i < ivhd_count; i++) {
		softc = device_get_softc(ivhd_devs[i]);
		KASSERT(softc, ("softc is NULL"));
		if ((softc->ctrl->control & AMDVI_CTRL_EN) == 0)
			continue;
		amdvi_inv_domain(softc, domain_id);
		amdvi_wait(softc);
	}
}

static uint64_t amdvi_update_mapping(struct amdvi_domain *domain,
    vm_paddr_t gpa, vm_paddr_t hpa, uint64_t size, bool create);

static void *
amdvi_create_domain(vm_paddr_t maxaddr)
{
	struct amdvi_domain *dom;
	int i;

	dom = malloc(sizeof(struct amdvi_domain), M_AMDVI, M_ZERO | M_WAITOK);
	dom->id = amdvi_domainId();
	//dom->maxaddr = maxaddr;
#ifdef AMDVI_DEBUG_CMD
	printf("Created domain #%d\n", dom->id);
#endif
	/*
	 * Host domain(#0) uses 1:1 hardware pass-through (Mode=0) unless
	 * hw.vmm.amdvi.host_ptp=1 is explicitly set.
	 */
	if (dom->id || amdvi_host_ptp)
		dom->ptp = malloc(PAGE_SIZE, M_AMDVI, M_WAITOK | M_ZERO);

	dom->ptp_level = amdvi_ptp_level;

	/*
	 * If host domain uses page tables, ensure all ACPI IVMD unity/RW
	 * regions (e.g. BIOS-reserved APU UMA carveouts above Maxmem) are
	 * identity-mapped.
	 */
	if (dom->id == 0 && dom->ptp != NULL) {
		for (i = 0; i < ivmd_count; i++) {
			if ((ivmd_list[i].flags & (ACPI_IVMD_UNITY |
			    ACPI_IVMD_READ | ACPI_IVMD_WRITE)) != 0 &&
			    ivmd_list[i].len > 0) {
				vm_paddr_t base = trunc_page(ivmd_list[i].addr);
				vm_paddr_t end = round_page(ivmd_list[i].addr +
				    ivmd_list[i].len);

				(void)amdvi_update_mapping(dom, base, base,
				    end - base, true);
			}
		}
	}

	amdvi_do_inv_domain(dom->id, true);
	SLIST_INSERT_HEAD(&dom_head, dom, next);

	return (dom);
}

static void
amdvi_free_ptp(uint64_t *ptp, int level)
{
	int i;

	if (level < 1)
		return;

	for (i = 0; i < NPTEPG ; i++) {
		if ((ptp[i] & AMDVI_PT_PRESENT) == 0)
			continue;
		/* XXX: Add super-page or PTE mapping > 4KB. */
#ifdef notyet
		/* Super-page mapping. */
		if (AMDVI_PD_SUPER(ptp[i]))
			continue;
#endif

		amdvi_free_ptp((uint64_t *)PHYS_TO_DMAP(ptp[i]
		    & AMDVI_PT_MASK), level - 1);
	}

	free(ptp, M_AMDVI);
}

static void
amdvi_destroy_domain(void *arg)
{
	struct amdvi_domain *domain;

	domain = (struct amdvi_domain *)arg;
	KASSERT(domain, ("domain is NULL"));
#ifdef AMDVI_DEBUG_CMD
	printf("Destroying domain %d\n", domain->id);
#endif
	if (domain->ptp)
		amdvi_free_ptp(domain->ptp, domain->ptp_level);

	amdvi_do_inv_domain(domain->id, false);
	SLIST_REMOVE(&dom_head, domain, amdvi_domain, next);
	free(domain, M_AMDVI);
}

static uint64_t
amdvi_set_pt(uint64_t *pt, int level, vm_paddr_t gpa,
    vm_paddr_t hpa, uint64_t pg_size, bool create)
{
	uint64_t *page, pa;
	int shift, index;
	const int PT_SHIFT = 9;
	const int PT_INDEX_MASK = (1 << PT_SHIFT) - 1;	/* Based on PT_SHIFT */

	if (!pg_size)
		return (0);

	if (hpa & (pg_size - 1)) {
		printf("HPA is not size aligned.\n");
		return (0);
	}
	if (gpa & (pg_size - 1)) {
		printf("HPA is not size aligned.\n");
		return (0);
	}
	shift = PML4SHIFT;
	while ((shift > PAGE_SHIFT) && (pg_size < (1UL << shift))) {
		index = (gpa >> shift) & PT_INDEX_MASK;

		if ((pt[index] == 0) && create) {
			page = malloc(PAGE_SIZE, M_AMDVI, M_WAITOK | M_ZERO);
			pa = vtophys(page);
			pt[index] = pa | AMDVI_PT_PRESENT | AMDVI_PT_RW |
			    ((level - 1) << AMDVI_PD_LEVEL_SHIFT);
		}
#ifdef AMDVI_DEBUG_PTE
		if ((gpa % 0x1000000) == 0)
			printf("[level%d, shift = %d]PTE:0x%lx\n",
			    level, shift, pt[index]);
#endif
#define PTE2PA(x)	((uint64_t)(x) & AMDVI_PT_MASK)
		pa = PTE2PA(pt[index]);
		pt = (uint64_t *)PHYS_TO_DMAP(pa);
		shift -= PT_SHIFT;
		level--;
	}

	/* Leaf entry. */
	index = (gpa >> shift) & PT_INDEX_MASK;

	if (create) {
		pt[index] = hpa | AMDVI_PT_RW | AMDVI_PT_PRESENT;
	} else
		pt[index] = 0;

#ifdef AMDVI_DEBUG_PTE
	if ((gpa % 0x1000000) == 0)
		printf("[Last level%d, shift = %d]PTE:0x%lx\n",
		    level, shift, pt[index]);
#endif
	return (1ULL << shift);
}

static uint64_t
amdvi_update_mapping(struct amdvi_domain *domain, vm_paddr_t gpa,
    vm_paddr_t hpa, uint64_t size, bool create)
{
	uint64_t mapped, *ptp, len;
	int level;

	KASSERT(domain, ("domain is NULL"));
	level = domain->ptp_level;
	KASSERT(level, ("Page table level is 0"));

	ptp = domain->ptp;
	KASSERT(ptp, ("PTP is NULL"));
	mapped = 0;
	while (mapped < size) {
		len = amdvi_set_pt(ptp, level, gpa + mapped, hpa + mapped,
		    PAGE_SIZE, create);
		if (!len) {
			printf("Error: Couldn't map HPA:0x%lx GPA:0x%lx\n",
			    hpa, gpa);
			return (0);
		}
		mapped += len;
	}

	return (mapped);
}

static int
amdvi_create_mapping(void *arg, vm_paddr_t gpa, vm_paddr_t hpa,
    uint64_t len, uint64_t *res_len)
{
	struct amdvi_domain *domain;

	domain = (struct amdvi_domain *)arg;

	if (domain->id && !domain->ptp) {
		printf("ptp is NULL");
		return (EINVAL);
	}

	/*
	 * If host domain is created w/o page table, skip IOMMU page
	 * table set-up.
	 */
	if (domain->ptp)
		*res_len = amdvi_update_mapping(domain, gpa, hpa, len, true);
	else
		*res_len = len;
	return (0);
}

static int
amdvi_remove_mapping(void *arg, vm_paddr_t gpa, uint64_t len, uint64_t *res_len)
{
	struct amdvi_domain *domain;

	domain = (struct amdvi_domain *)arg;
	/*
	 * If host domain is created w/o page table, skip IOMMU page
	 * table set-up.
	 */
	if (domain->ptp)
		*res_len = amdvi_update_mapping(domain, gpa, 0, len, false);
	else
		*res_len = len;
	return (0);
}

static struct amdvi_softc *
amdvi_find_iommu(uint16_t devid)
{
	struct amdvi_softc *softc;
	int i, j;

	for (i = 0; i < ivhd_count; i++) {
		softc = device_get_softc(ivhd_devs[i]);
		for (j = 0; j < softc->dev_cfg_cnt; j++)
			if ((devid >= softc->dev_cfg[j].start_id) &&
			    (devid <= softc->dev_cfg[j].end_id))
				return (softc);
	}

	return (NULL);
}

static void
amdvi_lookup_dev_cfg(struct amdvi_softc *softc, uint16_t devid, uint8_t *datap,
    bool *has_aliasp, uint16_t *alias_idp)
{
	struct ivhd_dev_cfg *cfg;
	uint16_t alias_id = 0;
	uint8_t data = 0;
	bool has_alias = false, exact_alias = false;
	int i;

	cfg = softc->dev_cfg;
	for (i = 0; i < softc->dev_cfg_cnt; i++, cfg++) {
		if (devid < cfg->start_id || devid > cfg->end_id)
			continue;
		data |= cfg->data;
		if (cfg->has_alias) {
			if (cfg->start_id == cfg->end_id) {
				has_alias = true;
				exact_alias = true;
				alias_id = cfg->alias_id;
			} else if (!exact_alias) {
				has_alias = true;
				alias_id = cfg->alias_id;
			}
		}
	}
	*datap = data;
	*has_aliasp = has_alias;
	*alias_idp = alias_id;
}

static bool
amdvi_dev_allow_ex(struct amdvi_softc *softc, uint16_t devid)
{
	int i;

	for (i = 0; i < ivmd_count; i++) {
		if (ivmd_list[i].pci_seg == softc->pci_seg &&
		    (ivmd_list[i].flags & ACPI_IVMD_EXCLUSION_RANGE) != 0 &&
		    devid >= ivmd_list[i].start_id &&
		    devid <= ivmd_list[i].end_id)
			return (true);
	}
	return (false);
}

static struct amdvi_intmap *
amdvi_intmap_find_locked(uint16_t devid)
{
	struct amdvi_intmap *im;

	sx_assert(&amdvi_ir_lock, SA_XLOCKED);
	LIST_FOREACH(im, &amdvi_intmap_head, next) {
		if (im->devid == devid)
			return (im);
	}
	return (NULL);
}

static void
amdvi_write_one_dte_intmap(uint16_t devid, const struct amdvi_intmap *im)
{
	union {
		struct amdvi_dte dte;
		uint64_t qw[4];
	} u;
	uint64_t *dst_qw;

	CTASSERT(sizeof(u) == sizeof(struct amdvi_dte));

	/*
	 * All interrupt remapping fields (IV, IntTabLen, IG, IntTabRoot,
	 * IntCtl) reside in qword 2 of the 32-byte DTE.  Update qword 2
	 * atomically so active DMA translation in qword 0 is undisturbed.
	 */
	dst_qw = (uint64_t *)&amdvi_dte[devid];
	bzero(&u, sizeof(u));
	u.qw[2] = atomic_load_64(&dst_qw[2]);

	if (im != NULL) {
		u.dte.intmap_valid = 1;
		u.dte.intmap_len = AMDVI_INTRMAP_LEN;
		u.dte.intmap_ign = 0;
		u.dte.intmap_base = im->table_pa >> 6;
		u.dte.intr_ctrl = AMDVI_DTE_INTCTL_MAP;
	} else {
		u.dte.intmap_valid = 0;
		u.dte.intmap_len = 0;
		u.dte.intmap_ign = 0;
		u.dte.intmap_base = 0;
		u.dte.intr_ctrl = AMDVI_DTE_INTCTL_ABORT;
	}

	atomic_store_rel_64(&dst_qw[2], u.qw[2]);
}

static void
amdvi_write_dte_intmap(struct amdvi_softc *softc, uint16_t devid,
    const struct amdvi_intmap *im)
{
	uint16_t alias_id = 0;
	uint8_t cfg_data = 0;
	bool has_alias = false;

	amdvi_lookup_dev_cfg(softc, devid, &cfg_data, &has_alias, &alias_id);
	amdvi_write_one_dte_intmap(devid, im);
	if (has_alias && alias_id != devid)
		amdvi_write_one_dte_intmap(alias_id, im);
}

static void
amdvi_inv_intmap(struct amdvi_softc *softc, uint16_t devid)
{
	uint16_t alias_id = 0;
	uint8_t cfg_data = 0;
	bool has_alias = false;

	KASSERT(softc != NULL, ("softc is NULL"));
	if ((softc->ctrl->control & AMDVI_CTRL_EN) == 0)
		return;

	amdvi_lookup_dev_cfg(softc, devid, &cfg_data, &has_alias, &alias_id);
	amdvi_cmd_inv_dte(softc, devid);
	amdvi_cmd_inv_intr_map(softc, devid);
	if (has_alias && alias_id != devid) {
		amdvi_cmd_inv_dte(softc, alias_id);
		amdvi_cmd_inv_intr_map(softc, alias_id);
	}
	amdvi_wait(softc);
}

static int
amdvi_map_msi(void *arg __unused, device_t dev __unused, uint16_t devid,
    uint16_t guest_idx, uint32_t host_apic_id, uint8_t host_vec, int numvec)
{
	struct amdvi_softc *softc;
	struct amdvi_intmap *im;
	size_t table_sz;
	void *table;
	int i;

	if (!amdvi_enable_intrmap)
		return (EOPNOTSUPP);
	if (numvec <= 0 || numvec > 32)
		return (EINVAL);
	if (guest_idx >= AMDVI_INTRMAP_ENTRIES ||
	    numvec > AMDVI_INTRMAP_ENTRIES - guest_idx ||
	    ((guest_idx & 0xffU) + (u_int)numvec) > 256)
		return (EINVAL);
	if ((u_int)host_vec + (u_int)numvec > 256)
		return (EINVAL);

	softc = amdvi_find_iommu(devid);
	if (softc == NULL)
		return (ENXIO);
	if (!softc->irte_x2apic && host_apic_id > 0xffU)
		return (EOPNOTSUPP);

	table_sz = AMDVI_INTRMAP_ENTRIES * (softc->irte_x2apic ?
	    sizeof(struct amdvi_irte128_x2) : sizeof(struct amdvi_irte32));

	sx_xlock(&amdvi_ir_lock);
	if (amdvi_dte == NULL) {
		sx_xunlock(&amdvi_ir_lock);
		return (ENXIO);
	}
	im = amdvi_intmap_find_locked(devid);
	if (im == NULL) {
		table = contigmalloc(table_sz, M_AMDVI, M_WAITOK | M_ZERO,
		    0, AMDVI_INTRMAP_MAXADDR, AMDVI_INTRMAP_ALIGN, 0);
		if (table == NULL) {
			sx_xunlock(&amdvi_ir_lock);
			return (ENOMEM);
		}
		im = malloc(sizeof(*im), M_AMDVI, M_WAITOK | M_ZERO);
		im->devid = devid;
		im->x2apic = softc->irte_x2apic;
		im->table = table;
		im->table_pa = vtophys(table);
		KASSERT((im->table_pa & 0x3f) == 0,
		    ("IntTab PA %#jx not 64-byte aligned",
		    (uintmax_t)im->table_pa));
		LIST_INSERT_HEAD(&amdvi_intmap_head, im, next);
	} else {
		/*
		 * Disable remapping while reprogramming an existing table so
		 * no stale entry can be observed mid-update.
		 */
		amdvi_write_dte_intmap(softc, devid, NULL);
		amdvi_inv_intmap(softc, devid);
		bzero(im->table, table_sz);
	}

	if (im->x2apic) {
		struct amdvi_irte128_x2 *irt = im->table;

		for (i = 0; i < numvec; i++) {
			struct amdvi_irte128_x2 *e = &irt[guest_idx + i];

			e->sup_iopf = 0;
			e->int_type = AMDVI_IRTE_INTTYPE_FIXED;
			e->rq_eoi = 0;
			e->dm = AMDVI_IRTE_DM_PHYSICAL;
			e->guest_mode = 0;
			e->dest_lo = host_apic_id & 0xffffffU;
			e->vector = (uint8_t)(host_vec + i);
			e->dest_hi = (host_apic_id >> 24) & 0xffU;
			atomic_thread_fence_rel();
			e->remap_en = 1;
		}
	} else {
		struct amdvi_irte32 *irt = im->table;

		for (i = 0; i < numvec; i++) {
			struct amdvi_irte32 *e = &irt[guest_idx + i];

			e->sup_iopf = 0;
			e->int_type = AMDVI_IRTE_INTTYPE_FIXED;
			e->rq_eoi = 0;
			e->dm = AMDVI_IRTE_DM_PHYSICAL;
			e->guest_mode = 0;
			e->dest = host_apic_id & 0xffU;
			e->vector = (uint8_t)(host_vec + i);
			atomic_thread_fence_rel();
			e->remap_en = 1;
		}
	}

	atomic_thread_fence_rel();
	amdvi_write_dte_intmap(softc, devid, im);
	amdvi_inv_intmap(softc, devid);
	sx_xunlock(&amdvi_ir_lock);

	return (0);
}

static int
amdvi_unmap_msi(void *arg __unused, device_t dev __unused, uint16_t devid)
{
	struct amdvi_softc *softc;
	struct amdvi_intmap *im;

	sx_xlock(&amdvi_ir_lock);
	im = amdvi_intmap_find_locked(devid);
	if (im == NULL) {
		sx_xunlock(&amdvi_ir_lock);
		return (0);
	}
	LIST_REMOVE(im, next);

	softc = amdvi_find_iommu(devid);
	if (softc != NULL && amdvi_dte != NULL) {
		amdvi_write_dte_intmap(softc, devid, NULL);
		amdvi_inv_intmap(softc, devid);
	}
	sx_xunlock(&amdvi_ir_lock);

	free(im->table, M_AMDVI);
	free(im, M_AMDVI);
	return (0);
}

static void
amdvi_write_one_dte(uint16_t devid, const struct amdvi_dte *src)
{
	struct amdvi_dte *dst;
	struct amdvi_dte tmp;

	dst = &amdvi_dte[devid];
	dst->dt_valid = 0;
	atomic_thread_fence_rel();

	tmp = *src;
	tmp.dt_valid = 0;
	*dst = tmp;
	atomic_thread_fence_rel();

	if (src->dt_valid) {
		dst->dt_valid = 1;
		atomic_thread_fence_rel();
	}
}

/*
 * Set-up device table entry.
 * IOMMU spec Rev 2.0, section 3.2.2.2, some of the fields must
 * be set concurrently, e.g. read and write bits.
 */
static void
amdvi_set_dte(struct amdvi_domain *domain, struct amdvi_softc *softc,
    uint16_t devid, bool enable)
{
	struct amdvi_dte dte;
	uint16_t alias_id = 0;
	uint8_t cfg_data = 0;
	bool has_alias = false;

	KASSERT(domain, ("domain is NULL for pci_rid:0x%x\n", devid));
	KASSERT(softc, ("softc is NULL for pci_rid:0x%x\n", devid));

	bzero(&dte, sizeof(dte));
	amdvi_lookup_dev_cfg(softc, devid, &cfg_data, &has_alias, &alias_id);

	/* Apply BIOS interrupt & system-management pass-through hints. */
	dte.init_pass = (cfg_data & ACPI_IVHD_INIT_PASS) != 0;
	dte.extintr_pass = (cfg_data & ACPI_IVHD_EINT_PASS) != 0;
	dte.nmi_pass = (cfg_data & ACPI_IVHD_NMI_PASS) != 0;
	dte.sysmgmt = (cfg_data & ACPI_IVHD_SYSTEM_MGMT) >> 4;
	dte.lint0_pass = (cfg_data & ACPI_IVHD_LINT0_PASS) != 0;
	dte.lint1_pass = (cfg_data & ACPI_IVHD_LINT1_PASS) != 0;

	if (amdvi_dev_allow_ex(softc, devid))
		dte.allow_ex = 1;

	/* If IOMMU and device support IOTLB, enable it. */
	if (enable && amdvi_dev_support_iotlb(softc, devid))
		dte.iotlb_enable = 1;

	/* Avoid duplicate I/O faults. */
	dte.sup_second_io_fault = 1;
	dte.sup_all_io_fault = amdvi_disable_io_fault;

	dte.dt_valid = 1;
	dte.domain_id = domain->id;
	/*
	 * Keep TV=1 in both enabled and disabled states:
	 * - enable && domain->ptp != NULL: host page tables active (Mode=4).
	 * - enable && domain->ptp == NULL: 1:1 pass-through (Mode=0, IR=IW=1).
	 * - !enable: all DMA blocked (Mode=0, IR=IW=0).
	 */
	dte.pt_valid = 1;

	sx_xlock(&amdvi_ir_lock);
	if (enable) {
		struct amdvi_intmap *im;

		if (domain->ptp != NULL) {
			dte.pt_base = vtophys(domain->ptp) >> 12;
			dte.pt_level = domain->ptp_level;
		}
		dte.read_allow = 1;
		dte.write_allow = 1;

		im = amdvi_intmap_find_locked(devid);
		if (im != NULL) {
			dte.intmap_valid = 1;
			dte.intmap_len = AMDVI_INTRMAP_LEN;
			dte.intmap_ign = 0;
			dte.intmap_base = im->table_pa >> 6;
			dte.intr_ctrl = AMDVI_DTE_INTCTL_MAP;
		}
	}

	amdvi_write_one_dte(devid, &dte);
	if (has_alias && alias_id != devid)
		amdvi_write_one_dte(alias_id, &dte);
	sx_xunlock(&amdvi_ir_lock);
}

static void
amdvi_inv_device(struct amdvi_softc *softc, uint16_t devid)
{
	uint16_t alias_id = 0;
	uint8_t cfg_data = 0;
	bool has_alias = false;

	KASSERT(softc, ("softc is NULL"));
	if ((softc->ctrl->control & AMDVI_CTRL_EN) == 0)
		return;

	amdvi_lookup_dev_cfg(softc, devid, &cfg_data, &has_alias, &alias_id);
	amdvi_cmd_inv_dte(softc, devid);
	if (has_alias && alias_id != devid)
		amdvi_cmd_inv_dte(softc, alias_id);
	if (amdvi_dev_support_iotlb(softc, devid))
		amdvi_cmd_inv_iotlb(softc, devid);
	amdvi_wait(softc);
}

static int
amdvi_add_device(void *arg, device_t dev __unused, uint16_t devid)
{
	struct amdvi_domain *domain;
	struct amdvi_softc *softc;
	int i;

	domain = (struct amdvi_domain *)arg;
	KASSERT(domain != NULL, ("domain is NULL"));
#ifdef AMDVI_DEBUG_CMD
	printf("Assigning device(%d.%d.%d) to domain:%d\n",
	    RID2PCI_STR(devid), domain->id);
#endif
	softc = amdvi_find_iommu(devid);
	if (softc == NULL)
		return (ENXIO);

	/* Map device-scoped ACPI IVMD unity ranges into translated domains. */
	if (domain->id != 0 && domain->ptp != NULL) {
		for (i = 0; i < ivmd_count; i++) {
			if (ivmd_list[i].pci_seg == softc->pci_seg &&
			    ivmd_list[i].type != ACPI_IVRS_TYPE_MEMORY1 &&
			    (ivmd_list[i].flags & ACPI_IVMD_UNITY) != 0 &&
			    devid >= ivmd_list[i].start_id &&
			    devid <= ivmd_list[i].end_id &&
			    ivmd_list[i].len > 0) {
				vm_paddr_t base = trunc_page(ivmd_list[i].addr);
				vm_paddr_t end = round_page(ivmd_list[i].addr +
				    ivmd_list[i].len);

				(void)amdvi_update_mapping(domain, base, base,
				    end - base, true);
			}
		}
	}

	amdvi_set_dte(domain, softc, devid, true);
	amdvi_inv_device(softc, devid);
	return (0);
}

static int
amdvi_remove_device(void *arg, device_t dev __unused, uint16_t devid)
{
	struct amdvi_domain *domain;
	struct amdvi_softc *softc;

	domain = (struct amdvi_domain *)arg;
#ifdef AMDVI_DEBUG_CMD
	printf("Remove device(0x%x) from domain:%d\n",
	       devid, domain->id);
#endif
	softc = amdvi_find_iommu(devid);
	if (softc == NULL)
		return (ENXIO);
	amdvi_unmap_msi(arg, dev, devid);
	amdvi_set_dte(domain, softc, devid, false);
	amdvi_inv_device(softc, devid);
	return (0);
}

static void
amdvi_enable(void)
{
	struct amdvi_ctrl *ctrl;
	struct amdvi_domain *host_dom, *dom;
	struct amdvi_softc *softc;
	struct ivhd_dev_cfg *cfg;
	uint64_t val;
	int i, j;

	host_dom = iommu_host_domain();
	for (i = 0; i < ivhd_count; i++) {
		softc = device_get_softc(ivhd_devs[i]);
		KASSERT(softc, ("softc is NULL\n"));
		ctrl = softc->ctrl;
		KASSERT(ctrl, ("ctrl is NULL\n"));

		/*
		 * Ensure non-PCI initiators listed in IVHD (IOAPIC, HPET,
		 * ACPI HID FCH devices) have valid DTEs in the host domain
		 * with their BIOS interrupt pass-through flags.
		 */
		if (host_dom != NULL) {
			cfg = softc->dev_cfg;
			for (j = 0; j < softc->dev_cfg_cnt; j++, cfg++) {
				if (cfg->is_special &&
				    cfg->start_id < PCI_NUM_DEV_MAX &&
				    amdvi_dte[cfg->start_id].dt_valid == 0) {
					amdvi_set_dte(host_dom, softc,
					    cfg->start_id, true);
				}
			}
		}

		val = ctrl->control;
		val &= ~(AMDVI_CTRL_DEVTABSEG_MASK | AMDVI_CTRL_INV_MASK |
		    AMDVI_CTRL_GAM_MASK | AMDVI_CTRL_NUMINTRREMAP_MASK |
		    AMDVI_CTRL_GAE | AMDVI_CTRL_XTEN | AMDVI_CTRL_INTCAPXTEN |
		    AMDVI_CTRL_HTT | AMDVI_CTRL_PPW | AMDVI_CTRL_RPPW |
		    AMDVI_CTRL_COH | AMDVI_CTRL_ISOC);
		val |= (AMDVI_CTRL_EN |
		    AMDVI_CTRL_CMD |
		    AMDVI_CTRL_ELOG |
		    AMDVI_CTRL_ELOGINT |
		    AMDVI_CTRL_INV_TO_1S);
		if (softc->irte_x2apic)
			val |= AMDVI_CTRL_GAE | AMDVI_CTRL_XTEN;

		if (softc->ivhd_flag & IVHD_FLAG_COH)
			val |= AMDVI_CTRL_COH;
		if (softc->ivhd_flag & IVHD_FLAG_HTT)
			val |= AMDVI_CTRL_HTT;
		if (softc->ivhd_flag & IVHD_FLAG_RPPW)
			val |= AMDVI_CTRL_RPPW;
		if (softc->ivhd_flag & IVHD_FLAG_PPW)
			val |= AMDVI_CTRL_PPW;
		if (softc->ivhd_flag & IVHD_FLAG_ISOC)
			val |= AMDVI_CTRL_ISOC;

		atomic_thread_fence_rel();
		ctrl->control = val;

		if ((softc->ext_feature & AMDVI_EX_FEA_IASUP) != 0) {
			amdvi_cmd_inv_all(softc);
		} else {
			SLIST_FOREACH(dom, &dom_head, next)
				amdvi_inv_domain(softc, dom->id);
		}
		amdvi_wait(softc);
	}
}

static void
amdvi_disable(void)
{
	struct amdvi_ctrl *ctrl;
	struct amdvi_softc *softc;
	int i;

	for (i = 0; i < ivhd_count; i++) {
		softc = device_get_softc(ivhd_devs[i]);
		KASSERT(softc, ("softc is NULL\n"));
		ctrl = softc->ctrl;
		KASSERT(ctrl, ("ctrl is NULL\n"));

		ctrl->control &= ~(AMDVI_CTRL_EN | AMDVI_CTRL_CMD |
		    AMDVI_CTRL_ELOG | AMDVI_CTRL_ELOGINT |
		    AMDVI_CTRL_GAE | AMDVI_CTRL_XTEN);
	}
}

static int
amdvi_invalidate_tlb(void *arg)
{
	struct amdvi_domain *domain;

	domain = (struct amdvi_domain *)arg;
	KASSERT(domain, ("domain is NULL"));
	amdvi_do_inv_domain(domain->id, false);
	return (0);
}

const struct iommu_ops iommu_ops_amd = {
	.init = amdvi_init,
	.cleanup = amdvi_cleanup,
	.enable = amdvi_enable,
	.disable = amdvi_disable,
	.create_domain = amdvi_create_domain,
	.destroy_domain = amdvi_destroy_domain,
	.create_mapping = amdvi_create_mapping,
	.remove_mapping = amdvi_remove_mapping,
	.add_device = amdvi_add_device,
	.remove_device = amdvi_remove_device,
	.invalidate_tlb = amdvi_invalidate_tlb,
	.map_msi = amdvi_map_msi,
	.unmap_msi = amdvi_unmap_msi,
};
