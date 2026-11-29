/*
 * Copyright 2026 R5OS Contributors
 * SPDX-License-Identifier: MIT
 *
 * DCN 2.1 bisect probe (docs/DISPLAY-DCN.md, "Round 7: where the DMU
 * closes"). Read-only. It answers one question per boot: at which point
 * between the firmware and radeon_hd does the display block (DMU) stop
 * answering host reads?
 *
 * Under Linux with amdgpu blacklisted the firmware leaves DC_PINSTRAPS at
 * 0x00008000 (generated/hdmi-logs/round-7-linux/before.txt). Under R5 it
 * reads 0xffffffff already at radeon_hd's first DCN read. A read that the
 * DMU does not answer takes about 139 ms on the 5625U (PCIe completion
 * timeout, round 4), so every caller stops reading DC_PINSTRAPS after its
 * first all-ones value. MP1_C2PMSG_90 is the control: the SMU answers it
 * in every R5 boot (radeon_smu12_mode2_reset, "before 0x1").
 *
 * The device list is the DCN 2.1 rows of the radeon_hd table
 * (radeon_hd driver.cpp, RHD_DISPLAY_DCN 2.1). There are no writes.
 * Header only: the boot loader, the kernel, the PCI bus manager and
 * radeon_hd each include it.
 */
#ifndef _R5_DCN_BISECT_H
#define _R5_DCN_BISECT_H


#include <SupportDefs.h>


// Linux v6.12 dcn_2_1_0_offset.h: mmDC_PINSTRAPS 0x2880, BASE_IDX 2;
// renoir_ip_offset.h DMU_BASE seg 2 = 0x34c0 dwords. (0x34c0 + 0x2880) * 4.
#define R5_DCN_BISECT_PINSTRAPS		0x17500u
// Linux v6.12 mp_12_0_0_offset.h: mmMP1_SMN_C2PMSG_90 0x029a, BASE_IDX 0;
// MP1_BASE seg 0 = 0x16000 dwords. Same byte as r5_smu12.cpp.
#define R5_DCN_BISECT_MP1_C2PMSG_90	0x58a68u
// The register BAR must contain both bytes (512 KiB on the 5625U).
#define R5_DCN_BISECT_BAR_MIN		0x80000u
// PCI BAR 5 is the register BAR on GC 9.x (radeon_hd_pci_bar_mmio()).
#define R5_DCN_BISECT_BAR_INDEX		5


static inline bool
r5_dcn_bisect_device(uint16 vendor, uint16 device)
{
	static const uint16 kDevices[] = { 0x15e7, 0x1636, 0x1638, 0x164c };
	if (vendor != 0x1002)
		return false;
	for (uint32 i = 0; i < sizeof(kDevices) / sizeof(kDevices[0]); i++) {
		if (kDevices[i] == device)
			return true;
	}
	return false;
}


struct r5_dcn_bisect_sample {
	uint32	pinstraps;
	uint32	mp1;
	bool	skipped;
		// true when an earlier point already read all-ones
};


/*!	Reads one sample from the mapped register BAR. \a dead is the caller's
	state: once DC_PINSTRAPS read all-ones it is not read again (each such
	read costs a completion timeout).
*/
static inline r5_dcn_bisect_sample
r5_dcn_bisect_read(volatile const uint8* bar, bool* dead)
{
	r5_dcn_bisect_sample sample;
	sample.mp1 = *(volatile const uint32*)(bar + R5_DCN_BISECT_MP1_C2PMSG_90);
	if (*dead) {
		sample.pinstraps = 0xffffffff;
		sample.skipped = true;
		return sample;
	}
	sample.pinstraps = *(volatile const uint32*)(bar + R5_DCN_BISECT_PINSTRAPS);
	sample.skipped = false;
	if (sample.pinstraps == 0xffffffff)
		*dead = true;
	return sample;
}


#if defined(__x86_64__)

/*!	PCI configuration mechanism #1 (port 0xcf8/0xcfc), segment 0. Used
	only where the PCI bus manager is not up yet: the boot loader and the
	kernel before the device manager. Both run on one CPU at that point.
*/
static inline uint32
r5_dcn_bisect_cf8_read(uint8 bus, uint8 device, uint8 function, uint8 offset)
{
	uint32 address = 0x80000000u | ((uint32)bus << 16)
		| ((uint32)device << 11) | ((uint32)function << 8) | (offset & 0xfc);
	uint32 value;
	__asm__ __volatile__("outl %0, %w1" : : "a"(address), "Nd"(0xcf8));
	__asm__ __volatile__("inl %w1, %0" : "=a"(value) : "Nd"(0xcfc));
	return value;
}


/*!	Finds the first DCN 2.1 display function on segment 0. Function 0 only:
	the GPU is function 0 of its device. Returns false when there is none.
	The scan runs once per caller; later points use r5_dcn_bisect_config().
*/
static inline bool
r5_dcn_bisect_find(uint8* _bus, uint8* _device)
{
	for (uint32 bus = 0; bus < 256; bus++) {
		for (uint32 device = 0; device < 32; device++) {
			uint32 id = r5_dcn_bisect_cf8_read(bus, device, 0, 0x00);
			if ((id & 0xffff) == 0xffff)
				continue;
			if (!r5_dcn_bisect_device(id & 0xffff, id >> 16))
				continue;
			uint32 classCode = r5_dcn_bisect_cf8_read(bus, device, 0, 0x08);
			if ((classCode >> 24) != 0x03)
				continue;
			*_bus = bus;
			*_device = device;
			return true;
		}
	}
	return false;
}


/*!	The register BAR (physical, 0 when it is not a memory BAR) and the
	command register of the function found by r5_dcn_bisect_find().
*/
static inline uint64
r5_dcn_bisect_config(uint8 bus, uint8 device, uint32* _command)
{
	*_command = r5_dcn_bisect_cf8_read(bus, device, 0, 0x04);
	uint32 bar = r5_dcn_bisect_cf8_read(bus, device, 0,
		0x10 + 4 * R5_DCN_BISECT_BAR_INDEX);
	if ((bar & 1) != 0)
		return 0;
	// BAR 5 is a 32-bit memory BAR on GC 9.x (lspci, 5625U).
	return bar & ~(uint64)0xf;
}

#endif	// __x86_64__


#if defined(_KERNEL_MODE) && !defined(_BOOT_MODE) && defined(__x86_64__)

#include <KernelExport.h>
#include <OS.h>
#include <driver_settings.h>


/*!	One kernel bisect point. Off unless the radeon_hd settings say
	"dcn_bisect true" (written by boot-next). \a state and \a dead belong
	to the caller (one pair per module): \a state is 0 before the first
	call, 1 when on, -1 when off or no DCN 2.1 GPU. \a location keeps the
	bus (bits 8-15) and device (bits 0-7) between calls.
*/
static inline void
r5_dcn_bisect_kernel(const char* where, int32* state, bool* dead,
	uint32* location)
{
	if (*state < 0)
		return;
	if (*state == 0) {
		void* handle = load_driver_settings("radeon_hd");
		bool on = get_driver_boolean_parameter(handle, "dcn_bisect", false,
			true);
		unload_driver_settings(handle);
		uint8 foundBus = 0;
		uint8 foundDevice = 0;
		if (!on || !r5_dcn_bisect_find(&foundBus, &foundDevice)) {
			*state = -1;
			return;
		}
		*location = ((uint32)foundBus << 8) | foundDevice;
		*state = 1;
	}

	uint8 bus = (uint8)(*location >> 8);
	uint32 command = 0;
	uint64 bar = r5_dcn_bisect_config(bus, (uint8)*location, &command);
	if (bar == 0) {
		dprintf("R5 dcn bisect: %s: no memory BAR %d\n", where,
			R5_DCN_BISECT_BAR_INDEX);
		return;
	}

	void* registers = NULL;
	area_id area = map_physical_memory("r5 dcn bisect", (phys_addr_t)bar,
		R5_DCN_BISECT_BAR_MIN, B_ANY_KERNEL_ADDRESS, B_KERNEL_READ_AREA,
		&registers);
	if (area < 0) {
		dprintf("R5 dcn bisect: %s: map failed\n", where);
		return;
	}
	r5_dcn_bisect_sample sample = { 0xffffffff, 0xffffffff, true };
	bigtime_t start = system_time();
	if ((command & 0x2) != 0)
		sample = r5_dcn_bisect_read((const uint8*)registers, dead);
	bigtime_t took = system_time() - start;
	delete_area(area);

	dprintf("R5 dcn bisect: %s: bar 0x%" B_PRIx64 " bus %u cmd 0x%" B_PRIx32
		" pinstraps 0x%08" B_PRIx32 "%s mp1 0x%08" B_PRIx32 " us %" B_PRId64
		"\n", where, bar, bus, command & 0xffff, sample.pinstraps,
		sample.skipped ? " (not read)" : "", sample.mp1, took);
}

#endif	// _KERNEL_MODE && !_BOOT_MODE && __x86_64__


#endif	// _R5_DCN_BISECT_H
