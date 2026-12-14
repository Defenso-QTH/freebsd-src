/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Defenso
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/*
 * Nested SVM, written from the AMD64 Architecture Programmer's Manual,
 * Volume 2, chapter 15 ("Secure Virtual Machine").
 *
 * What L1 sees:
 *  - CPUID advertises SVM with next-RIP saving, VMCB clean bits, flush by
 *    ASID and, when the host has them, decode assists.  Nested paging is not
 *    advertised, so L1 shadows L2's page tables itself and L2 runs on bhyve's
 *    nested page table for L1.
 *  - VMRUN, VMLOAD, VMSAVE, STGI, CLGI and INVLPGA, EFER.SVME, VM_CR and
 *    VM_HSAVE_PA.  SKINIT raises #UD.
 *
 * L1 must intercept physical interrupts and NMIs (every hypervisor in use
 * does); VMRUN fails with VMEXIT_INVALID otherwise.  L2 cannot use SVM.
 *
 * Exits of L2 go to bhyve first.  Physical interrupts, NMIs, SMIs, machine
 * checks and nested page faults stay with bhyve.  Anything else that L1
 * intercepts becomes a #VMEXIT to L1; the rest bhyve handles as if L1's
 * processor had run into it, since L2 runs on L1's virtual hardware.
 *
 * Exits are handled in the critical section around vmmops_run(), where guest
 * memory cannot be faulted in.  The guest pages that nested SVM needs (L1's
 * VMCB, permission maps, VMLOAD/VMSAVE areas) are held in a small per-vcpu
 * cache.  On a miss the exit is finished by svm_nested_exit() after the
 * critical section, through VM_EXITCODE_NESTED.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/pcpu.h>
#include <sys/proc.h>
#include <sys/reg.h>
#include <sys/sysctl.h>

#include <vm/vm.h>
#include <vm/pmap.h>

#include <machine/cpufunc.h>
#include <machine/psl.h>
#include <machine/segments.h>
#include <machine/specialreg.h>
#include <machine/vmm.h>

#include <dev/vmm/vmm_ktr.h>
#include <dev/vmm/vmm_mem.h>

#include "vlapic.h"
#include "vmm_stat.h"
#include "x86.h"
#include "vmcb.h"
#include "svm.h"
#include "svm_softc.h"
#include "svm_nested.h"

SYSCTL_DECL(_hw_vmm_svm);

static int nested_enable;
SYSCTL_INT(_hw_vmm_svm, OID_AUTO, nested, CTLFLAG_RWTUN, &nested_enable, 0,
    "Let virtual machines created from now on use SVM themselves");

static int nested_debug = 1;
SYSCTL_INT(_hw_vmm_svm, OID_AUTO, nested_debug, CTLFLAG_RWTUN, &nested_debug,
    0, "Report failed nested VMRUNs and unexpected nested exits");

static MALLOC_DEFINE(M_SVM_NESTED, "svm-nested", "nested svm");

static VMM_STAT_AMD(NESTED_VMRUN, "nested: VMRUNs into L2");
static VMM_STAT_AMD(NESTED_VMRUN_FAIL, "nested: VMRUNs that failed checks");
static VMM_STAT_AMD(NESTED_VMEXIT, "nested: #VMEXITs from L2 to L1");
static VMM_STAT_AMD(NESTED_VMEXIT_INTR, "nested: #VMEXITs to L1 for its interrupts");
static VMM_STAT_AMD(NESTED_L2_HOST, "nested: exits of L2 handled by bhyve");
static VMM_STAT_AMD(NESTED_DEFER, "nested: exits finished outside the "
    "critical section");

/* Exit codes not named in vmcb.h. */
#define	VMCB_EXIT_EXCP_BASE	0x40
#define	VMCB_EXIT_SMI		0x62
#define	VMCB_EXIT_INIT		0x63

/* SVM features (CPUID 0x8000000A, %edx) as seen by L1. */
#define	NESTED_SVM_NRIP_SAVE	BIT(3)
#define	NESTED_SVM_VMCB_CLEAN	BIT(5)
#define	NESTED_SVM_FLUSH_BY_ASID BIT(6)
#define	NESTED_SVM_DECODE_ASSIST BIT(7)

static uint32_t nested_features;
static uint32_t nested_nasid;

int
svm_nested_modinit(uint32_t svm_feature)
{
	u_int regs[4];

	nested_features = NESTED_SVM_NRIP_SAVE | NESTED_SVM_VMCB_CLEAN |
	    NESTED_SVM_FLUSH_BY_ASID;
	if (svm_feature & NESTED_SVM_DECODE_ASSIST)
		nested_features |= NESTED_SVM_DECODE_ASSIST;

	do_cpuid(0x8000000A, regs);
	nested_nasid = regs[1];
	return (0);
}

bool
svm_nested_vm_enabled(void)
{
	return (nested_enable != 0);
}

#define	NESTED_LOG(vcpu, fmt, ...) do {					\
	if (nested_debug)						\
		printf("vmm: vcpu %d: nested svm: " fmt "\n",		\
		    (vcpu)->vcpuid, ##__VA_ARGS__);			\
} while (0)

/*
 * Guest page cache.
 */

static void
nested_pages_init(struct svm_nested *n)
{
	int i;

	for (i = 0; i < SVM_NESTED_NPAGES; i++)
		n->pages[i].gpa = ~0UL;
}

static void
nested_pages_release(struct svm_nested *n)
{
	struct svm_nested_page *p;
	int i;

	for (i = 0; i < SVM_NESTED_NPAGES; i++) {
		p = &n->pages[i];
		if (p->gpa != ~0UL)
			vm_gpa_release(p->cookie);
		p->gpa = ~0UL;
		p->pinned = false;
	}
}

static void
nested_pages_unpin(struct svm_nested *n)
{
	int i;

	for (i = 0; i < SVM_NESTED_NPAGES; i++)
		n->pages[i].pinned = false;
}

/*
 * Map the guest physical address 'gpa' for the access 'prot'.  Returns 0 and
 * the host address, EAGAIN if the page must first be held, which cannot be
 * done unless 'can_sleep', or EFAULT if 'gpa' is not guest memory.
 */
static int
nested_page(struct svm_vcpu *vcpu, uint64_t gpa, int prot, bool can_sleep,
    bool pin, void **hvap)
{
	struct svm_nested *n = vcpu->nested;
	struct svm_nested_page *p, *victim;
	uint64_t page;
	void *cookie, *hva;
	int i;

	page = trunc_page(gpa);
	for (i = 0; i < SVM_NESTED_NPAGES; i++) {
		p = &n->pages[i];
		if (p->gpa == page && (p->prot & prot) == prot) {
			p->used = ++n->pages_clock;
			p->pinned |= pin;
			*hvap = (char *)p->hva + (gpa & PAGE_MASK);
			return (0);
		}
	}
	if (!can_sleep)
		return (EAGAIN);

	victim = NULL;
	for (i = 0; i < SVM_NESTED_NPAGES; i++) {
		p = &n->pages[i];
		if (p->pinned)
			continue;
		if (p->gpa == ~0UL) {
			victim = p;
			break;
		}
		if (victim == NULL || p->used < victim->used)
			victim = p;
	}
	KASSERT(victim != NULL, ("%s: all nested pages pinned", __func__));
	if (victim == NULL)
		return (EFAULT);

	hva = vm_gpa_hold(vcpu->vcpu, page, PAGE_SIZE, prot, &cookie);
	if (hva == NULL)
		return (EFAULT);
	if (victim->gpa != ~0UL)
		vm_gpa_release(victim->cookie);
	victim->gpa = page;
	victim->hva = hva;
	victim->cookie = cookie;
	victim->prot = prot;
	victim->pinned = pin;
	victim->used = ++n->pages_clock;
	*hvap = (char *)hva + (gpa & PAGE_MASK);
	return (0);
}

/*
 * vcpu setup.
 */

void
svm_nested_vcpu_init(struct svm_softc *sc, struct svm_vcpu *vcpu)
{
	struct svm_nested *n;
	struct vmcb_ctrl *ctrl;

	n = malloc(sizeof(*n), M_SVM_NESTED, M_WAITOK | M_ZERO);
	n->gif = true;
	n->vmcb01 = vcpu->vmcb;
	n->vmcb01_pa = vcpu->vmcb_pa;
	n->vmcb02 = malloc_aligned(sizeof(struct vmcb), PAGE_SIZE,
	    M_SVM_NESTED, M_WAITOK | M_ZERO);
	n->vmcb02_pa = vtophys(n->vmcb02);
	n->lastcpu = NOCPU;
	n->msrpm02 = contigmalloc(SVM_MSR_BITMAP_SIZE, M_SVM_NESTED, M_WAITOK,
	    0, ~(vm_paddr_t)0, PAGE_SIZE, 0);
	memcpy(n->msrpm02, sc->msr_bitmap, SVM_MSR_BITMAP_SIZE);
	nested_pages_init(n);

	ctrl = &n->vmcb02->ctrl;
	ctrl->iopm_base_pa = vtophys(sc->iopm_bitmap);
	ctrl->msrpm_base_pa = vtophys(n->msrpm02);
	ctrl->np_enable = 1;
	ctrl->n_cr3 = sc->nptp;
	ctrl->v_intr_masking = 1;

	vcpu->nested = n;
}

void
svm_nested_vcpu_cleanup(struct svm_vcpu *vcpu)
{
	struct svm_nested *n = vcpu->nested;

	if (n->guest_mode) {
		vcpu->vmcb = n->vmcb01;
		vcpu->vmcb_pa = n->vmcb01_pa;
	}
	nested_pages_release(n);
	free(n->msrpm02, M_SVM_NESTED);
	free(n->vmcb02, M_SVM_NESTED);
	free(n, M_SVM_NESTED);
	vcpu->nested = NULL;
}

/*
 * Make the VMCB of L2 (to_l2) or of L1 current.  Each VMCB keeps its own
 * ASID, since L1 and L2 translate addresses differently.
 */
static void
nested_switch(struct svm_vcpu *vcpu, bool to_l2)
{
	struct svm_nested *n = vcpu->nested;
	struct asid asid;
	long eptgen;
	int lastcpu;

	KASSERT(n->guest_mode != to_l2, ("%s: already in %s mode", __func__,
	    to_l2 ? "guest" : "host"));

	asid = vcpu->asid;
	vcpu->asid = n->asid;
	n->asid = asid;
	eptgen = vcpu->eptgen;
	vcpu->eptgen = n->eptgen;
	n->eptgen = eptgen;
	lastcpu = vcpu->lastcpu;
	vcpu->lastcpu = n->lastcpu;
	n->lastcpu = lastcpu;

	if (to_l2) {
		vcpu->vmcb = n->vmcb02;
		vcpu->vmcb_pa = n->vmcb02_pa;
	} else {
		vcpu->vmcb = n->vmcb01;
		vcpu->vmcb_pa = n->vmcb01_pa;
	}
	n->guest_mode = to_l2;

	/*
	 * The VMCB that becomes current may last have run on another host
	 * cpu: its ASID is then stale there.  svm_run() catches this only
	 * when it starts, and the switch can happen in its loop.
	 */
	if (vcpu->lastcpu != curcpu) {
		vcpu->asid.gen = 0;
		vcpu->lastcpu = curcpu;
	}
	svm_set_dirty(vcpu, 0xffffffff);
	vcpu->nextrip = vcpu->vmcb->state.rip;
}

/*
 * L1's intercepts.
 */

static bool
nested_intercepted(const struct vmcb_ctrl *c, uint64_t code)
{
	if (code < 0x20)
		return ((c->intercept[VMCB_CR_INTCPT] & BIT(code)) != 0);
	if (code < 0x40)
		return ((c->intercept[VMCB_DR_INTCPT] & BIT((code - 0x20))) != 0);
	if (code < 0x60)
		return ((c->intercept[VMCB_EXC_INTCPT] & BIT((code - 0x40))) != 0);
	if (code < 0x80)
		return ((c->intercept[VMCB_CTRL1_INTCPT] & BIT((code - 0x60))) !=
		    0);
	if (code < 0xA0)
		return ((c->intercept[VMCB_CTRL2_INTCPT] & BIT((code - 0x80))) !=
		    0);
	return (false);
}

/*
 * Whether L1's I/O permission map intercepts the access described by the
 * EXITINFO1 of an IOIO exit.  A map that cannot be read counts as
 * intercepting.
 */
static bool
nested_io_intercepted(struct svm_vcpu *vcpu, uint64_t info1)
{
	struct svm_nested *n = vcpu->nested;
	uint64_t iopm;
	uint8_t *byte;
	u_int bytes, port, p;

	port = (info1 >> 16) & 0xffff;
	if (info1 & BIT(6))
		bytes = 4;
	else if (info1 & BIT(5))
		bytes = 2;
	else
		bytes = 1;

	iopm = n->ctrl12.iopm_base_pa;
	for (p = port; p < port + bytes; p++) {
		if (nested_page(vcpu, iopm + p / 8, VM_PROT_READ, false, false,
		    (void **)&byte) != 0)
			return (true);
		if (*byte & (1 << (p % 8)))
			return (true);
	}
	return (false);
}

/*
 * Position of an MSR in an MSR permission map: byte offset and the bit for
 * reads; the next bit is for writes.  Returns false for MSRs outside the map,
 * which are always intercepted.
 */
static bool
nested_msrpm_pos(u_int msr, u_int *off, u_int *bit)
{
	u_int base;

	if (msr <= 0x1FFF)
		base = 0;
	else if (msr >= 0xC0000000 && msr <= 0xC0001FFF)
		base = 0x800;
	else if (msr >= 0xC0010000 && msr <= 0xC0011FFF)
		base = 0x1000;
	else
		return (false);
	*off = base + (msr & 0x1FFF) / 4;
	*bit = (msr % 4) * 2;
	return (true);
}

/* The two permission bits of 'msr' in L1's map: read, then write. */
static u_int
nested_msrpm_bits(struct svm_vcpu *vcpu, u_int msr)
{
	struct svm_nested *n = vcpu->nested;
	uint8_t *byte;
	u_int bit, off;

	if (!nested_msrpm_pos(msr, &off, &bit))
		return (3);
	if (nested_page(vcpu, n->ctrl12.msrpm_base_pa + off, VM_PROT_READ,
	    false, false, (void **)&byte) != 0)
		return (3);
	return ((*byte >> bit) & 3);
}

static bool
nested_msr_intercepted(struct svm_vcpu *vcpu, u_int msr, bool write)
{
	return ((nested_msrpm_bits(vcpu, msr) & (write ? 2 : 1)) != 0);
}

/*
 * bhyve lets L1 access these MSRs without an exit.  L2 may do the same
 * unless L1 intercepts them.
 */
static const u_int nested_l0_msrs[] = {
	MSR_GSBASE, MSR_FSBASE, MSR_KGSBASE, MSR_STAR, MSR_LSTAR, MSR_CSTAR,
	MSR_SF_MASK, MSR_SYSENTER_CS_MSR, MSR_SYSENTER_ESP_MSR,
	MSR_SYSENTER_EIP_MSR, MSR_PAT, MSR_TSC, MSR_EFER,
};

static void
nested_merge_msrpm(struct svm_vcpu *vcpu)
{
	struct svm_nested *n = vcpu->nested;
	const uint8_t *msrpm01;
	u_int bit, bits, i, msr, off;

	msrpm01 = vcpu->sc->msr_bitmap;
	for (i = 0; i < nitems(nested_l0_msrs); i++) {
		msr = nested_l0_msrs[i];
		if (!nested_msrpm_pos(msr, &off, &bit))
			continue;
		bits = (msrpm01[off] >> bit) & 3;
		if (n->ctrl12.intercept[VMCB_CTRL1_INTCPT] & VMCB_INTCPT_MSR)
			bits |= nested_msrpm_bits(vcpu, msr);
		n->msrpm02[off] = (n->msrpm02[off] & ~(3 << bit)) |
		    (bits << bit);
	}
}

/*
 * #VMEXIT from L2 to L1.  'hw' tells whether the processor produced this
 * exit, in which case the next RIP and decode assist fields of vmcb02 belong
 * to it; bhyve's own exits (L1's interrupts, exceptions bhyve raised) have
 * none.
 */
static void
nested_vmexit(struct svm_vcpu *vcpu, uint64_t code, uint64_t info1,
    uint64_t info2, uint64_t intinfo, bool hw)
{
	struct svm_nested *n = vcpu->nested;
	struct vmcb *v01, *v02, *v12;
	struct vmcb_state *s01, *s02, *s12;
	struct vmcb_ctrl *c02, *c12;

	KASSERT(n->guest_mode, ("%s: not in guest mode", __func__));

	v01 = n->vmcb01;
	v02 = n->vmcb02;
	v12 = n->vmcb12;
	s01 = &v01->state;
	s02 = &v02->state;
	s12 = &v12->state;
	c02 = &v02->ctrl;
	c12 = &v12->ctrl;

	/* An event L1 asked to inject and that L2 did not get. */
	if ((c02->eventinj & VMCB_EVENTINJ_VALID) != 0 &&
	    !VMCB_EXITINTINFO_VALID(intinfo))
		intinfo = c02->eventinj;
	c02->eventinj = 0;

	/* State of L2. */
	s12->es = s02->es;
	s12->cs = s02->cs;
	s12->ss = s02->ss;
	s12->ds = s02->ds;
	s12->gdt = s02->gdt;
	s12->idt = s02->idt;
	s12->cpl = s02->cpl;
	s12->efer = s02->efer;
	s12->cr4 = s02->cr4;
	s12->cr3 = s02->cr3;
	s12->cr2 = s02->cr2;
	s12->cr0 = s02->cr0;
	s12->dr7 = s02->dr7;
	s12->dr6 = s02->dr6;
	s12->rflags = s02->rflags;
	s12->rip = s02->rip;
	s12->rsp = s02->rsp;
	s12->rax = s02->rax;

	/* Exit information. */
	c12->exitcode = code;
	c12->exitinfo1 = info1;
	c12->exitinfo2 = info2;
	c12->exitintinfo = intinfo;
	if (hw) {
		c12->nrip = c02->nrip;
		c12->inst_len = c02->inst_len;
		memcpy(c12->inst_bytes, c02->inst_bytes,
		    sizeof(c12->inst_bytes));
	} else {
		c12->nrip = 0;
		c12->inst_len = 0;
	}
	c12->v_tpr = c02->v_tpr;
	c12->v_irq = c02->v_irq;
	c12->intr_shadow = c02->intr_shadow;
	c12->eventinj = 0;

	/*
	 * VMRUN and #VMEXIT leave the state that VMLOAD and VMSAVE handle in
	 * the processor: L1 now has L2's.
	 */
	s01->fs = s02->fs;
	s01->gs = s02->gs;
	s01->tr = s02->tr;
	s01->ldt = s02->ldt;
	s01->kernelgsbase = s02->kernelgsbase;
	s01->star = s02->star;
	s01->lstar = s02->lstar;
	s01->cstar = s02->cstar;
	s01->sfmask = s02->sfmask;
	s01->sysenter_cs = s02->sysenter_cs;
	s01->sysenter_esp = s02->sysenter_esp;
	s01->sysenter_eip = s02->sysenter_eip;

	/* Without nested paging L2 runs with L1's PAT, and may change it. */
	s01->g_pat = s02->g_pat;

	/* L1 resumes after its VMRUN with GIF clear and debugging off. */
	s01->dr7 = DBREG_DR7_RESERVED1;
	v01->ctrl.intr_shadow = 0;
	n->gif = false;

	nested_pages_unpin(n);
	nested_switch(vcpu, false);
	vmm_stat_incr(vcpu->vcpu, NESTED_VMEXIT, 1);
	SVM_CTR4(vcpu, "nested #VMEXIT %#lx info1 %#lx info2 %#lx "
	    "intinfo %#lx", code, info1, info2, intinfo);
}

/*
 * SVM instructions of L1.
 */

/* #UD and #GP conditions shared by the SVM instructions. */
static bool
nested_insn_allowed(struct svm_vcpu *vcpu)
{
	struct vmcb_state *s01 = &vcpu->vmcb->state;

	if (!vcpu->nested->svme || (s01->cr0 & CR0_PE) == 0 ||
	    (s01->rflags & PSL_VM) != 0) {
		vm_inject_ud(vcpu->vcpu);
		return (false);
	}
	if (s01->cpl != 0) {
		vm_inject_gp(vcpu->vcpu);
		return (false);
	}
	return (true);
}

/* The physical address that VMRUN, VMLOAD and VMSAVE take in rAX. */
static uint64_t
nested_rax(struct svm_vcpu *vcpu)
{
	struct vmcb_state *s01 = &vcpu->vmcb->state;

	if ((s01->efer & EFER_LMA) != 0 &&
	    (s01->cs.attrib & VMCB_CS_ATTRIB_L) != 0)
		return (s01->rax);
	return ((uint32_t)s01->rax);
}

static enum svm_nested_action
nested_defer(struct vm_exit *vmexit, uint64_t code)
{
	vmexit->exitcode = VM_EXITCODE_NESTED;
	vmexit->u.svm.exitcode = code;
	vmexit->u.svm.exitinfo1 = 0;
	vmexit->u.svm.exitinfo2 = 0;
	return (SVM_NESTED_DEFER);
}

/*
 * APMv2 "Canonicalization and Consistency Checks".  Reserved EFER bits are
 * left to the processor, which checks them against what it implements when
 * it runs L2's VMCB.
 */
static bool
nested_vmcb12_valid(struct svm_vcpu *vcpu, const struct vmcb_state *s,
    const struct vmcb_ctrl *c)
{
	uint32_t type, vector;

	if ((s->efer & EFER_SVM) == 0)
		return (false);
	if ((s->cr0 & CR0_CD) == 0 && (s->cr0 & CR0_NW) != 0)
		return (false);
	if ((s->cr0 >> 32) != 0 || (s->cr3 >> 52) != 0 || (s->cr4 >> 32) != 0)
		return (false);
	if ((s->dr6 >> 32) != 0 || (s->dr7 >> 32) != 0)
		return (false);
	if ((s->efer & EFER_LME) != 0 && (s->cr0 & CR0_PG) != 0) {
		if ((s->cr4 & CR4_PAE) == 0 || (s->cr0 & CR0_PE) == 0)
			return (false);
		if ((s->cs.attrib & VMCB_CS_ATTRIB_L) != 0 &&
		    (s->cs.attrib & VMCB_CS_ATTRIB_D) != 0)
			return (false);
	}
	if ((c->intercept[VMCB_CTRL2_INTCPT] & VMCB_INTCPT_VMRUN) == 0)
		return (false);
	if (c->asid == 0)
		return (false);
	if (c->eventinj & VMCB_EVENTINJ_VALID) {
		type = (c->eventinj >> 8) & 7;
		vector = c->eventinj & 0xff;
		if ((c->eventinj & VM_INTINFO_RSVD) != 0)
			return (false);
		switch (type) {
		case VMCB_EVENTINJ_TYPE_INTR:
		case VMCB_EVENTINJ_TYPE_NMI:
		case VMCB_EVENTINJ_TYPE_INTn:
			break;
		case VMCB_EVENTINJ_TYPE_EXCEPTION:
			if (vector >= 32 || vector == IDT_NMI)
				return (false);
			break;
		default:
			return (false);
		}
	}
	/* Nested paging is not offered to L1. */
	if (c->np_enable)
		return (false);
	return (true);
}

static void
nested_vmrun_fail(struct svm_vcpu *vcpu, struct vmcb *v12, const char *why)
{
	vmm_stat_incr(vcpu->vcpu, NESTED_VMRUN_FAIL, 1);
	NESTED_LOG(vcpu, "VMRUN %#lx failed: %s", vcpu->nested->vmcb12_pa,
	    why);
	v12->ctrl.exitcode = VMCB_EXIT_INVALID;
	v12->ctrl.exitinfo1 = 0;
	v12->ctrl.exitinfo2 = 0;
	v12->ctrl.exitintinfo = 0;
	nested_pages_unpin(vcpu->nested);
}

/* Build the VMCB that runs L2 from L1's VMCB and bhyve's needs. */
static void
nested_build_vmcb02(struct svm_vcpu *vcpu, const struct vmcb *v12)
{
	struct svm_nested *n = vcpu->nested;
	const struct vmcb_ctrl *c = &n->ctrl12;
	const struct vmcb_state *s12 = &v12->state;
	struct vmcb *v01 = n->vmcb01, *v02 = n->vmcb02;
	struct vmcb_state *s01 = &v01->state, *s02 = &v02->state;
	struct vmcb_ctrl *c02 = &v02->ctrl;
	int i;

	/*
	 * bhyve intercepts for L2 what it intercepts for L1, except the
	 * interrupt window and IRET, which it uses only to deliver L1's own
	 * interrupts and NMIs: those end L2's run instead.
	 */
	for (i = 0; i < 5; i++)
		c02->intercept[i] = v01->ctrl.intercept[i];
	c02->intercept[VMCB_CTRL1_INTCPT] &= ~(VMCB_INTCPT_VINTR |
	    VMCB_INTCPT_IRET);
	for (i = 0; i < 5; i++)
		c02->intercept[i] |= c->intercept[i];

	if (c->intercept[VMCB_CTRL1_INTCPT] & VMCB_INTCPT_PAUSE) {
		c02->pause_filthresh = c->pause_filthresh;
		c02->pause_filcnt = c->pause_filcnt;
	} else {
		c02->pause_filthresh = 0;
		c02->pause_filcnt = 0;
	}
	c02->iopm_base_pa = v01->ctrl.iopm_base_pa;
	c02->msrpm_base_pa = vtophys(n->msrpm02);
	c02->tsc_offset = v01->ctrl.tsc_offset + c->tsc_offset;
	c02->tlb_ctrl = VMCB_TLB_FLUSH_NOTHING;
	c02->v_tpr = c->v_tpr;
	c02->v_irq = c->v_irq;
	c02->v_intr_prio = c->v_intr_prio;
	c02->v_ign_tpr = c->v_ign_tpr;
	c02->v_intr_masking = 1;
	c02->v_intr_vector = c->v_intr_vector;
	c02->intr_shadow = c->intr_shadow;
	c02->exitcode = 0;
	c02->exitinfo1 = 0;
	c02->exitinfo2 = 0;
	c02->exitintinfo = 0;
	c02->np_enable = 1;
	c02->n_cr3 = vcpu->sc->nptp;
	c02->eventinj = c->eventinj;
	c02->lbr_virt_en = v01->ctrl.lbr_virt_en;
	c02->vmcb_clean = 0;
	c02->nrip = 0;
	c02->inst_len = 0;

	s02->es = s12->es;
	s02->cs = s12->cs;
	s02->ss = s12->ss;
	s02->ds = s12->ds;
	s02->gdt = s12->gdt;
	s02->idt = s12->idt;
	s02->cpl = s12->cpl;
	s02->efer = s12->efer | EFER_SVM;
	s02->cr4 = s12->cr4;
	s02->cr3 = s12->cr3;
	s02->cr0 = s12->cr0;
	s02->dr7 = s12->dr7;
	s02->dr6 = s12->dr6;
	s02->rflags = s12->rflags;
	s02->rip = s12->rip;
	s02->rsp = s12->rsp;
	s02->rax = s12->rax;
	s02->cr2 = s12->cr2;

	/* VMRUN does not load these: L2 gets what L1 had (from VMLOAD). */
	s02->fs = s01->fs;
	s02->gs = s01->gs;
	s02->tr = s01->tr;
	s02->ldt = s01->ldt;
	s02->kernelgsbase = s01->kernelgsbase;
	s02->star = s01->star;
	s02->lstar = s01->lstar;
	s02->cstar = s01->cstar;
	s02->sfmask = s01->sfmask;
	s02->sysenter_cs = s01->sysenter_cs;
	s02->sysenter_esp = s01->sysenter_esp;
	s02->sysenter_eip = s01->sysenter_eip;

	/* Without nested paging L2 runs with L1's PAT. */
	s02->g_pat = s01->g_pat;
	s02->dbgctl = s01->dbgctl;
}

static enum svm_nested_action
nested_vmrun(struct svm_vcpu *vcpu, struct vm_exit *vmexit, bool can_sleep)
{
	struct svm_nested *n = vcpu->nested;
	struct vmcb_ctrl *c = &n->ctrl12;
	struct vmcb *v01, *v12;
	uint64_t pa;
	void *hva;
	int error, i;

	v01 = vcpu->vmcb;
	if (!nested_insn_allowed(vcpu))
		return (SVM_NESTED_DONE);
	pa = nested_rax(vcpu);
	if ((pa & PAGE_MASK) != 0) {
		vm_inject_gp(vcpu->vcpu);
		return (SVM_NESTED_DONE);
	}
	error = nested_page(vcpu, pa, VM_PROT_RW, can_sleep, true, &hva);
	if (error == EAGAIN)
		return (nested_defer(vmexit, VMCB_EXIT_VMRUN));
	if (error != 0) {
		vm_inject_gp(vcpu->vcpu);
		return (SVM_NESTED_DONE);
	}
	v12 = hva;
	n->vmcb12_pa = pa;

	/*
	 * Copy the control area: L1, or another of its vcpus, may change
	 * its VMCB while L2 runs.
	 */
	memcpy(c, &v12->ctrl, sizeof(*c));
	c->iopm_base_pa &= ~(uint64_t)PAGE_MASK;
	c->msrpm_base_pa &= ~(uint64_t)PAGE_MASK;

	error = 0;
	if (c->intercept[VMCB_CTRL1_INTCPT] & VMCB_INTCPT_IO) {
		for (i = 0; i < 3 && error == 0; i++)
			error = nested_page(vcpu, c->iopm_base_pa +
			    i * PAGE_SIZE, VM_PROT_READ, can_sleep, true, &hva);
	}
	if (c->intercept[VMCB_CTRL1_INTCPT] & VMCB_INTCPT_MSR) {
		for (i = 0; i < 2 && error == 0; i++)
			error = nested_page(vcpu, c->msrpm_base_pa +
			    i * PAGE_SIZE, VM_PROT_READ, can_sleep, true, &hva);
	}
	if (error == EAGAIN) {
		nested_pages_unpin(n);
		return (nested_defer(vmexit, VMCB_EXIT_VMRUN));
	}
	if (error != 0) {
		nested_vmrun_fail(vcpu, v12, "permission map not in memory");
		return (SVM_NESTED_DONE);
	}

	if (!nested_vmcb12_valid(vcpu, &v12->state, c)) {
		nested_vmrun_fail(vcpu, v12, "consistency checks");
		return (SVM_NESTED_DONE);
	}
	if ((c->intercept[VMCB_CTRL1_INTCPT] &
	    (VMCB_INTCPT_INTR | VMCB_INTCPT_NMI)) !=
	    (VMCB_INTCPT_INTR | VMCB_INTCPT_NMI)) {
		nested_vmrun_fail(vcpu, v12,
		    "interrupts or NMIs not intercepted, not supported");
		return (SVM_NESTED_DONE);
	}

	/*
	 * L1 flushes its guests' TLB with TLB_CONTROL or by changing ASID.
	 * Either way L2 gets a fresh ASID; L1 cannot tell the difference.
	 */
	if (c->tlb_ctrl != VMCB_TLB_FLUSH_NOTHING || c->asid != n->asid12)
		n->flush = true;
	n->asid12 = c->asid;

	nested_build_vmcb02(vcpu, v12);
	nested_merge_msrpm(vcpu);

	/* L1 resumes after VMRUN on #VMEXIT. */
	v01->state.rip = vmexit->rip + vmexit->inst_length;
	n->vmcb12 = v12;
	n->gif = true;
	nested_switch(vcpu, true);
	if (n->flush) {
		vcpu->asid.gen = 0;
		n->flush = false;
	}

	vmexit->rip = vcpu->vmcb->state.rip;
	vmexit->inst_length = 0;
	vmm_stat_incr(vcpu->vcpu, NESTED_VMRUN, 1);
	SVM_CTR2(vcpu, "nested VMRUN %#lx rip %#lx", pa, vmexit->rip);
	return (SVM_NESTED_SWITCHED);
}

static enum svm_nested_action
nested_vmload_vmsave(struct svm_vcpu *vcpu, struct vm_exit *vmexit,
    uint64_t code, bool can_sleep)
{
	struct vmcb_state *s01, *s;
	uint64_t pa;
	void *hva;
	int error;

	if (!nested_insn_allowed(vcpu))
		return (SVM_NESTED_DONE);
	pa = nested_rax(vcpu);
	if ((pa & PAGE_MASK) != 0) {
		vm_inject_gp(vcpu->vcpu);
		return (SVM_NESTED_DONE);
	}
	error = nested_page(vcpu, pa, VM_PROT_RW, can_sleep, false, &hva);
	if (error == EAGAIN)
		return (nested_defer(vmexit, code));
	if (error != 0) {
		vm_inject_gp(vcpu->vcpu);
		return (SVM_NESTED_DONE);
	}
	s = &((struct vmcb *)hva)->state;
	s01 = &vcpu->vmcb->state;

	if (code == VMCB_EXIT_VMLOAD) {
		s01->fs = s->fs;
		s01->gs = s->gs;
		s01->tr = s->tr;
		s01->ldt = s->ldt;
		s01->kernelgsbase = s->kernelgsbase;
		s01->star = s->star;
		s01->lstar = s->lstar;
		s01->cstar = s->cstar;
		s01->sfmask = s->sfmask;
		s01->sysenter_cs = s->sysenter_cs;
		s01->sysenter_esp = s->sysenter_esp;
		s01->sysenter_eip = s->sysenter_eip;
	} else {
		s->fs = s01->fs;
		s->gs = s01->gs;
		s->tr = s01->tr;
		s->ldt = s01->ldt;
		s->kernelgsbase = s01->kernelgsbase;
		s->star = s01->star;
		s->lstar = s01->lstar;
		s->cstar = s01->cstar;
		s->sfmask = s01->sfmask;
		s->sysenter_cs = s01->sysenter_cs;
		s->sysenter_esp = s01->sysenter_esp;
		s->sysenter_eip = s01->sysenter_eip;
	}
	return (SVM_NESTED_DONE);
}

/*
 * An SVM instruction executed by L1 (not L2: L2 gets #UD).
 */
enum svm_nested_action
svm_nested_insn(struct svm_vcpu *vcpu, struct vm_exit *vmexit, uint64_t code)
{
	struct svm_nested *n = vcpu->nested;

	KASSERT(!n->guest_mode, ("%s: SVM instruction in L2", __func__));

	switch (code) {
	case VMCB_EXIT_VMRUN:
		return (nested_vmrun(vcpu, vmexit, false));
	case VMCB_EXIT_VMLOAD:
	case VMCB_EXIT_VMSAVE:
		return (nested_vmload_vmsave(vcpu, vmexit, code, false));
	case VMCB_EXIT_STGI:
		if (nested_insn_allowed(vcpu))
			n->gif = true;
		return (SVM_NESTED_DONE);
	case VMCB_EXIT_CLGI:
		if (nested_insn_allowed(vcpu))
			n->gif = false;
		return (SVM_NESTED_DONE);
	case VMCB_EXIT_INVLPGA:
		/* Flush all of L2's translations instead of one. */
		if (nested_insn_allowed(vcpu))
			n->flush = true;
		return (SVM_NESTED_DONE);
	default:
		vm_inject_ud(vcpu->vcpu);
		return (SVM_NESTED_DONE);
	}
}

/*
 * An exit of L2: reflect it to L1 if L1 intercepts it, else let bhyve handle
 * it on L1's behalf.
 */
enum svm_nested_action
svm_nested_l2_exit(struct svm_vcpu *vcpu, struct vm_exit *vmexit,
    uint64_t code, uint64_t info1, uint64_t info2)
{
	struct svm_nested *n = vcpu->nested;
	const struct vmcb_ctrl *c = &n->ctrl12;
	struct vmcb *v02 = vcpu->vmcb;
	bool reflect;

	switch (code) {
	case VMCB_EXIT_INTR:
	case VMCB_EXIT_NMI:
	case VMCB_EXIT_SMI:
	case VMCB_EXIT_INIT:
	case VMCB_EXIT_EXCP_BASE + IDT_MC:
	case VMCB_EXIT_NPF:
		/*
		 * These concern the host: physical events, or a page of L1
		 * that bhyve has not mapped yet (L2 uses L1's addresses).
		 */
		reflect = false;
		break;
	case VMCB_EXIT_INVALID:
		NESTED_LOG(vcpu, "VMCB of L2 rejected by the processor "
		    "(vmcb12 %#lx)", n->vmcb12_pa);
		reflect = true;
		break;
	case VMCB_EXIT_IO:
		reflect = (c->intercept[VMCB_CTRL1_INTCPT] &
		    VMCB_INTCPT_IO) != 0 && nested_io_intercepted(vcpu, info1);
		break;
	case VMCB_EXIT_MSR:
		reflect = (c->intercept[VMCB_CTRL1_INTCPT] &
		    VMCB_INTCPT_MSR) != 0 && nested_msr_intercepted(vcpu,
		    (u_int)vcpu->swctx.sctx_rcx, info1 != 0);
		break;
	default:
		reflect = nested_intercepted(c, code);
		break;
	}

	if (!reflect) {
		vmm_stat_incr(vcpu->vcpu, NESTED_L2_HOST, 1);
		return (SVM_NESTED_HOST);
	}
	nested_vmexit(vcpu, code, info1, info2, v02->ctrl.exitintinfo, true);
	vmexit->rip = vcpu->vmcb->state.rip;
	vmexit->inst_length = 0;
	return (SVM_NESTED_SWITCHED);
}

/* The event that bhyve still owes L2, which L1 must now deliver. */
static uint64_t
nested_take_l2_intinfo(struct svm_vcpu *vcpu)
{
	uint64_t info;

	if (vm_entry_intinfo(vcpu->vcpu, &info))
		return (info);
	return (0);
}

/*
 * Event injection while L2 is current.  Returns true if L2's run ended with
 * a #VMEXIT to L1, which then needs its own injection.
 */
bool
svm_nested_inj_events(struct svm_vcpu *vcpu, struct vlapic *vlapic)
{
	struct svm_nested *n = vcpu->nested;
	const struct vmcb_ctrl *c = &n->ctrl12;
	struct vmcb *v02 = vcpu->vmcb;
	struct vmcb_ctrl *c02 = &v02->ctrl;
	uint64_t errcode, info1, info2, intinfo;
	bool l1_masked;
	int vector;

	if (vcpu->nextrip != v02->state.rip)
		c02->intr_shadow = 0;

	/* An exception bhyve raised in L2 that L1 intercepts. */
	vm_get_intinfo(vcpu->vcpu, &info1, &info2);
	if (info2 & VM_INTINFO_VALID) {
		vector = VM_INTINFO_VECTOR(info2);
		if (c->intercept[VMCB_EXC_INTCPT] & BIT(vector)) {
			(void)vm_entry_intinfo(vcpu->vcpu, &intinfo);
			errcode = (info2 & VM_INTINFO_DEL_ERRCODE) ?
			    info2 >> 32 : 0;
			nested_vmexit(vcpu, VMCB_EXIT_EXCP_BASE + vector,
			    errcode, vector == IDT_PF ? v02->state.cr2 : 0,
			    info1, false);
			return (true);
		}
	}

	/*
	 * L1's NMIs and interrupts end L2's run: L1 intercepts them.  With
	 * V_INTR_MASKING L1's RFLAGS.IF from before VMRUN masks interrupts,
	 * otherwise L2's does.
	 */
	if (vm_nmi_pending(vcpu->vcpu)) {
		nested_vmexit(vcpu, VMCB_EXIT_NMI, 0, 0,
		    nested_take_l2_intinfo(vcpu), false);
		return (true);
	}
	l1_masked = (svm_nested_intr_rflags(vcpu) & PSL_I) == 0;
	if (!l1_masked && (vm_extint_pending(vcpu->vcpu) ||
	    vlapic_pending_intr(vlapic, NULL))) {
		vmm_stat_incr(vcpu->vcpu, NESTED_VMEXIT_INTR, 1);
		nested_vmexit(vcpu, VMCB_EXIT_INTR, 0, 0,
		    nested_take_l2_intinfo(vcpu), false);
		return (true);
	}

	/* An event of L2 interrupted by an exit that bhyve handled. */
	if ((c02->eventinj & VMCB_EVENTINJ_VALID) == 0 &&
	    vm_entry_intinfo(vcpu->vcpu, &intinfo)) {
		c02->eventinj = intinfo;
		SVM_CTR1(vcpu, "nested: reinjecting %#lx into L2", intinfo);
	}
	return (false);
}

/*
 * MSRs.
 */

int
svm_nested_rdmsr(struct svm_vcpu *vcpu, u_int num, uint64_t *val)
{
	struct svm_nested *n = vcpu->nested;

	switch (num) {
	case MSR_EFER:
		*val = vcpu->vmcb->state.efer;
		if (!n->guest_mode) {
			*val &= ~EFER_SVM;
			if (n->svme)
				*val |= EFER_SVM;
		}
		return (0);
	case MSR_VM_CR:
		*val = 0;
		return (0);
	case MSR_VM_HSAVE_PA:
		*val = n->hsave_pa;
		return (0);
	default:
		return (ENOENT);
	}
}

int
svm_nested_wrmsr(struct svm_vcpu *vcpu, u_int num, uint64_t val)
{
	struct svm_nested *n = vcpu->nested;

	switch (num) {
	case MSR_VM_CR:
		return (0);
	case MSR_VM_HSAVE_PA:
		if ((val & PAGE_MASK) != 0)
			vm_inject_gp(vcpu->vcpu);
		else
			n->hsave_pa = val;
		return (0);
	default:
		return (ENOENT);
	}
}

void
svm_nested_write_efer(struct svm_vcpu *vcpu, uint64_t efer)
{
	struct svm_nested *n = vcpu->nested;

	/* EFER.SVME of L2 lives in its VMCB. */
	if (n->guest_mode)
		return;
	n->svme = (efer & EFER_SVM) != 0;
	if (!n->svme)
		n->gif = true;
}

/*
 * CPUID of L1: show SVM.  L2 sees L1's processor without it.
 */
void
svm_nested_cpuid(struct svm_vcpu *vcpu, uint32_t func, uint64_t *rax,
    uint64_t *rbx, uint64_t *rcx, uint64_t *rdx)
{
	switch (func) {
	case 0x80000001:
		*rcx |= AMDID2_SVM;
		break;
	case 0x8000000A:
		*rax = 1;		/* SVM revision */
		*rbx = nested_nasid;
		*rcx = 0;
		*rdx = nested_features;
		break;
	}
}

/*
 * The part of a nested exit that needs guest memory, after the critical
 * section.
 */
int
svm_nested_exit(void *vcpui, struct vm_exit *vme)
{
	struct svm_vcpu *vcpu = vcpui;
	enum svm_nested_action action;
	uint64_t code;
	int error;

	if (vcpu->nested == NULL || vcpu->nested->guest_mode)
		return (EINVAL);

	vmm_stat_incr(vcpu->vcpu, NESTED_DEFER, 1);
	code = vme->u.svm.exitcode;
	switch (code) {
	case VMCB_EXIT_VMRUN:
		action = nested_vmrun(vcpu, vme, true);
		break;
	case VMCB_EXIT_VMLOAD:
	case VMCB_EXIT_VMSAVE:
		action = nested_vmload_vmsave(vcpu, vme, code, true);
		break;
	default:
		return (EINVAL);
	}

	KASSERT(action != SVM_NESTED_DEFER, ("%s: deferred twice", __func__));
	if (action == SVM_NESTED_SWITCHED) {
		/* Run L2 next: vm_run() starts the vcpu at 'nextrip'. */
		error = vm_set_register(vcpu->vcpu, VM_REG_GUEST_RIP,
		    vcpu->vmcb->state.rip);
		if (error != 0)
			return (error);
	}
	vme->exitcode = VM_EXITCODE_NESTED;
	return (0);
}
