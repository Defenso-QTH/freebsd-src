/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025 Beckhoff Automation GmbH & Co. KG
 * Author: Corvin Köhne <c.koehne@beckhoff.com>
 */

#include <dev/pci/pcireg.h>

#include <err.h>
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>

#include "debug.h"
#include "pci_passthru.h"

#define PCI_VENDOR_NVIDIA 0x10DE

static int
nvidia_gpu_probe(struct pci_devinst *const pi)
{
	struct passthru_softc *sc;
	uint16_t vendor;
	uint8_t class;

	sc = pi->pi_arg;

	vendor = pci_host_read_config(passthru_get_sel(sc), PCIR_VENDOR, 0x02);
	if (vendor != PCI_VENDOR_NVIDIA)
		return (ENXIO);

	class = pci_host_read_config(passthru_get_sel(sc), PCIR_CLASS, 0x01);
	if (class != PCIC_DISPLAY)
		return (ENXIO);

	return (0);
}

static int
nvidia_gpu_init(struct pci_devinst *const pi, nvlist_t *const nvl __unused)
{
	pci_set_cfgdata8(pi, PCIR_INTPIN, 1);

	return (0);
}

static struct passthru_dev nvidia_gpu = {
	.probe = nvidia_gpu_probe,
	.init = nvidia_gpu_init,
};
PASSTHRU_DEV_SET(nvidia_gpu);

/*
 * Qualcomm ath11k wireless adapters (QCA6390, WCN6855).
 *
 * Besides the MSI capability, these devices hold MSI addresses and data in
 * device registers, which their firmware uses to raise the copy engine and
 * data path ring interrupts.  The driver fills these registers with the
 * address and data it reads from the MSI capability.  In a guest, those are
 * the guest's values: the host does not recognize them, so the guest misses
 * the interrupts, and the device's writes reach the host's local APICs with
 * vectors the host never allocated.
 *
 * The driver reaches these registers through a 512 KiB window at offset
 * 0x80000 of BAR 0 (ATH11K_PCI_WINDOW_START, ATH11K_PCI_WINDOW_RANGE_MASK in
 * the driver).  Trap the window.  When the guest writes its MSI address there
 * as a 32-bit value, write the host MSI address instead, then expect the MSI
 * data 8 bytes later and write the host MSI data instead, keeping the vector
 * number in the low bits.  The host values come from the physical MSI
 * capability, which the host programs when the guest enables MSI.  QEMU's
 * proposed vfio quirk for these devices works the same way.
 */
#define	PCI_VENDOR_QCOM		0x17CB
#define	ATH11K_WINDOW_OFF	0x80000
#define	ATH11K_WINDOW_SIZE	0x80000
#define	ATH11K_NO_DATA_OFF	UINT64_MAX

struct ath11k_quirk {
	int		msicap;		/* physical MSI capability */
	uint64_t	data_off;	/* expected MSI data write, in window */
};

static int
ath11k_probe(struct pci_devinst *const pi)
{
	struct passthru_softc *sc;
	uint16_t vendor, device;

	sc = pi->pi_arg;

	vendor = pci_host_read_config(passthru_get_sel(sc), PCIR_VENDOR, 0x02);
	if (vendor != PCI_VENDOR_QCOM)
		return (ENXIO);

	device = pci_host_read_config(passthru_get_sel(sc), PCIR_DEVICE, 0x02);
	switch (device) {
	case 0x1101:	/* QCA6390 */
	case 0x1103:	/* WCN6855 */
		return (0);
	default:
		return (ENXIO);
	}
}

static int
ath11k_find_msicap(const struct pcisel *sel)
{
	int i, ptr;

	if ((pci_host_read_config(sel, PCIR_STATUS, 2) &
	    PCIM_STATUS_CAPPRESENT) == 0)
		return (0);

	ptr = pci_host_read_config(sel, PCIR_CAP_PTR, 1);
	for (i = 0; ptr != 0 && i < 48; i++) {
		if (pci_host_read_config(sel, ptr + PCICAP_ID, 1) == PCIY_MSI)
			return (ptr);
		ptr = pci_host_read_config(sel, ptr + PCICAP_NEXTPTR, 1);
	}

	return (0);
}

static uint64_t
ath11k_window_read(struct pci_devinst *pi, int baridx, uint64_t offset,
    int size)
{
	return (passthru_bar_read(pi->pi_arg, baridx,
	    ATH11K_WINDOW_OFF + offset, size));
}

static void
ath11k_window_write(struct pci_devinst *pi, int baridx, uint64_t offset,
    int size, uint64_t value)
{
	struct passthru_softc *sc;
	struct ath11k_quirk *q;
	const struct pcisel *sel;
	uint32_t mask, hostval;
	uint16_t msgctrl;
	int dataoff;

	sc = pi->pi_arg;
	q = passthru_get_quirk_arg(sc);
	sel = passthru_get_sel(sc);

	if (size == 4 && pi->pi_msi.enabled) {
		if (value == (uint32_t)pi->pi_msi.addr) {
			hostval = pci_host_read_config(sel,
			    q->msicap + PCIR_MSI_ADDR, 4);
			EPRINTLN("passthru %d/%d/%d: ath11k: BAR0+0x%jx: "
			    "MSI address 0x%jx -> 0x%x", sel->pc_bus,
			    sel->pc_dev, sel->pc_func,
			    (uintmax_t)(ATH11K_WINDOW_OFF + offset),
			    (uintmax_t)value, hostval);
			value = hostval;
			q->data_off = offset + 8;
		} else if (offset == q->data_off) {
			mask = pi->pi_msi.maxmsgnum - 1;
			if ((value & ~(uint64_t)mask) == pi->pi_msi.msg_data) {
				msgctrl = pci_host_read_config(sel,
				    q->msicap + PCIR_MSI_CTRL, 2);
				dataoff = (msgctrl & PCIM_MSICTRL_64BIT) != 0 ?
				    PCIR_MSI_DATA_64BIT : PCIR_MSI_DATA;
				hostval = pci_host_read_config(sel,
				    q->msicap + dataoff, 2);
				hostval += value & mask;
				EPRINTLN("passthru %d/%d/%d: ath11k: "
				    "BAR0+0x%jx: MSI data 0x%jx -> 0x%x",
				    sel->pc_bus, sel->pc_dev, sel->pc_func,
				    (uintmax_t)(ATH11K_WINDOW_OFF + offset),
				    (uintmax_t)value, hostval);
				value = hostval;
			}
			q->data_off = ATH11K_NO_DATA_OFF;
		}
	}

	passthru_bar_write(sc, baridx, ATH11K_WINDOW_OFF + offset, size,
	    value);
}

static int
ath11k_init(struct pci_devinst *const pi, nvlist_t *const nvl __unused)
{
	struct passthru_softc *sc;
	struct ath11k_quirk *q;
	int error, msicap;

	sc = pi->pi_arg;

	if ((pi->pi_bar[0].type != PCIBAR_MEM32 &&
	    pi->pi_bar[0].type != PCIBAR_MEM64) ||
	    pi->pi_bar[0].size < ATH11K_WINDOW_OFF + ATH11K_WINDOW_SIZE ||
	    pci_msix_table_bar(pi) == 0) {
		warnx("ath11k: unexpected BAR 0 layout, "
		    "MSI address quirk not applied");
		return (0);
	}

	msicap = ath11k_find_msicap(passthru_get_sel(sc));
	if (msicap == 0) {
		warnx("ath11k: no MSI capability, "
		    "MSI address quirk not applied");
		return (0);
	}

	q = calloc(1, sizeof(*q));
	if (q == NULL)
		return (ENOMEM);
	q->msicap = msicap;
	q->data_off = ATH11K_NO_DATA_OFF;
	passthru_set_quirk_arg(sc, q);

	error = passthru_set_bar_handler(sc, 0, ATH11K_WINDOW_OFF,
	    ATH11K_WINDOW_SIZE, ath11k_window_read, ath11k_window_write);
	if (error != 0) {
		passthru_set_quirk_arg(sc, NULL);
		free(q);
		return (error);
	}

	return (0);
}

static void
ath11k_deinit(struct pci_devinst *const pi)
{
	struct passthru_softc *sc;

	sc = pi->pi_arg;
	free(passthru_get_quirk_arg(sc));
	passthru_set_quirk_arg(sc, NULL);
}

static struct passthru_dev ath11k = {
	.probe = ath11k_probe,
	.init = ath11k_init,
	.deinit = ath11k_deinit,
};
PASSTHRU_DEV_SET(ath11k);
