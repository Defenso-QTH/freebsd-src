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

#ifndef _SVM_NESTED_H_
#define	_SVM_NESTED_H_

/*
 * Nested SVM: the guest (L1) runs its own guests (L2) with VMRUN.
 *
 * L1 describes each L2 in a VMCB in its own memory ("vmcb12").  bhyve runs
 * L2 on a VMCB of its own ("vmcb02") built from vmcb12 and from what bhyve
 * itself needs to intercept, and runs L1 on the vcpu's usual VMCB
 * ("vmcb01").  svm_vcpu->vmcb always points at the one that runs next.
 */

struct vlapic;
struct vm_exit;

/* Guest pages kept held so that they can be used in the critical section. */
#define	SVM_NESTED_NPAGES	8

struct svm_nested_page {
	uint64_t	gpa;		/* page address, or ~0 when unused */
	void		*hva;
	void		*cookie;
	int		prot;
	bool		pinned;		/* needed while L2 runs */
	uint64_t	used;		/* LRU stamp */
};

struct svm_nested {
	/* SVM state of the virtual processor as L1 sees it. */
	bool		svme;		/* EFER.SVME */
	bool		gif;		/* global interrupt flag */
	uint64_t	hsave_pa;	/* MSR_VM_HSAVE_PA */
	bool		guest_mode;	/* vmcb02 is current */

	struct vmcb	*vmcb01;
	uint64_t	vmcb01_pa;
	struct vmcb	*vmcb02;
	uint64_t	vmcb02_pa;

	/* ASID state of the VMCB that is not current. */
	struct asid	asid;
	long		eptgen;
	int		lastcpu;

	/* The VMCB L1 passed to VMRUN and a copy of its control area. */
	uint64_t	vmcb12_pa;
	struct vmcb	*vmcb12;
	struct vmcb_ctrl ctrl12;
	uint32_t	asid12;		/* ASID of the last L2 run */
	bool		flush;		/* L1 asked to flush its guests' TLB */

	/* MSR permission map for L2. */
	uint8_t		*msrpm02;

	struct svm_nested_page pages[SVM_NESTED_NPAGES];
	uint64_t	pages_clock;
};

/* Outcome of a nested exit handler called from svm_vmexit(). */
enum svm_nested_action {
	SVM_NESTED_HOST,	/* bhyve handles the exit as usual */
	SVM_NESTED_DONE,	/* handled, continue the current context */
	SVM_NESTED_SWITCHED,	/* handled, the current VMCB changed */
	SVM_NESTED_DEFER,	/* finish outside the critical section */
};

int	svm_nested_modinit(uint32_t svm_feature);
bool	svm_nested_vm_enabled(void);
void	svm_nested_vcpu_init(struct svm_softc *sc, struct svm_vcpu *vcpu);
void	svm_nested_vcpu_cleanup(struct svm_vcpu *vcpu);

static __inline bool
svm_nested_guest_mode(struct svm_vcpu *vcpu)
{
	return (vcpu->nested != NULL && vcpu->nested->guest_mode);
}

static __inline bool
svm_nested_gif(struct svm_vcpu *vcpu)
{
	return (vcpu->nested == NULL || vcpu->nested->gif);
}

/*
 * The RFLAGS whose IF masks the vcpu's interrupts.  While L2 runs that is
 * L1's from before VMRUN, unless L1 left V_INTR_MASKING off.
 */
static __inline uint64_t
svm_nested_intr_rflags(struct svm_vcpu *vcpu)
{
	struct svm_nested *n = vcpu->nested;

	if (n == NULL || !n->guest_mode || !n->ctrl12.v_intr_masking)
		return (vcpu->vmcb->state.rflags);
	return (n->vmcb01->state.rflags);
}

enum svm_nested_action svm_nested_l2_exit(struct svm_vcpu *vcpu,
	    struct vm_exit *vmexit, uint64_t code, uint64_t info1,
	    uint64_t info2);
enum svm_nested_action svm_nested_insn(struct svm_vcpu *vcpu,
	    struct vm_exit *vmexit, uint64_t code);
bool	svm_nested_inj_events(struct svm_vcpu *vcpu, struct vlapic *vlapic);
int	svm_nested_rdmsr(struct svm_vcpu *vcpu, u_int num, uint64_t *val);
int	svm_nested_wrmsr(struct svm_vcpu *vcpu, u_int num, uint64_t val);
void	svm_nested_write_efer(struct svm_vcpu *vcpu, uint64_t efer);
void	svm_nested_cpuid(struct svm_vcpu *vcpu, uint32_t func, uint64_t *rax,
	    uint64_t *rbx, uint64_t *rcx, uint64_t *rdx);
int	svm_nested_exit(void *vcpui, struct vm_exit *vme);

#endif /* _SVM_NESTED_H_ */
