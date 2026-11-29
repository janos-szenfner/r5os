/*
 * Copyright 2014-2021 Haiku, Inc. All rights reserved.
 * Copyright 2013-2014, Fredrik Holmqvist, fredrik.holmqvist@gmail.com.
 * Copyright 2014, Henry Harrington, henry.harrington@gmail.com.
 * All rights reserved.
 * Distributed under the terms of the MIT License.
 */


#include <string.h>

#include <KernelExport.h>

#include <arch/cpu.h>
#include <arch_cpu_defs.h>
#include <kernel.h>

#include <boot/kernel_args.h>
#include <boot/platform.h>
#include <boot/stage2.h>
#include <boot/stdio.h>

#include "arch_mmu.h"
#include "arch_start.h"
#include "acpi.h"
#include "console.h"
#include "cpu.h"
#include "debug.h"
#ifdef _BOOT_FDT_SUPPORT
#include "dtb.h"
#endif
#include "efi_platform.h"
#include "load_options.h"
#include "mmu.h"
#include "quirks.h"
#include "serial.h"
#include "smp.h"
#include "timer.h"


extern void (*__ctor_list)(void);
extern void (*__ctor_end)(void);


const efi_system_table		*kSystemTable;
const efi_boot_services		*kBootServices;
const efi_runtime_services	*kRuntimeServices;
efi_handle kImage;


static uint32 sBootOptions;

// SPDX-SnippetBegin
// SPDX-SnippetCopyrightText: 2026 R5OS Contributors
// SPDX-License-Identifier: MIT
// R5-DCN-BISECT (docs/DISPLAY-DCN.md, rounds 7 and 8): is the display block
// of a DCN 2.1 GPU readable at each loader step? Reads only. Since round 8
// only with "dcn_bisect true" in the radeon_hd settings, so only at the
// points after the loader read the settings (the GOP mode set and before
// the kernel). The samples are printed just before the kernel starts.
#if defined(__x86_64__)
#include <os/drivers/driver_settings.h>
	// explicit: the loader finds boot/driver_settings.h first
#include <r5_dcn_bisect.h>

struct r5_loader_dcn_point {
	const char*				where;
	r5_dcn_bisect_sample	sample;
	uint32					command;
};

static r5_loader_dcn_point sDcnPoints[8];
static uint32 sDcnPointCount;
static int32 sDcnState;
	// 0 not searched, 1 found, -1 no DCN 2.1 GPU
static uint64 sDcnBar;
static uint8 sDcnBus;
static uint8 sDcnDevice;
static bool sDcnDead;


extern "C" void
r5_loader_dcn_bisect(const char* where)
{
	if (sDcnState < 0)
		return;
	if (sDcnState == 0) {
		// The settings are loaded before the GOP mode set (loader main()).
		if (gKernelArgs.driver_settings == NULL)
			return;
		void* handle = load_driver_settings("radeon_hd");
		bool on = get_driver_boolean_parameter(handle, "dcn_bisect", false,
			true);
		unload_driver_settings(handle);
		if (!on) {
			sDcnState = -1;
			return;
		}
		if (!r5_dcn_bisect_find(&sDcnBus, &sDcnDevice)) {
			sDcnState = -1;
			return;
		}
		sDcnState = 1;
	}
	// The BAR is read again at each point: the firmware may move it.
	uint32 command = 0;
	sDcnBar = r5_dcn_bisect_config(sDcnBus, sDcnDevice, &command);
	if (sDcnBar == 0)
		command = 0;
	// Boot services keep physical memory, including the BARs, identity
	// mapped (UEFI 2.x, 2.3.4 x64 platforms). Without memory decode the
	// read would not reach the GPU, so it is not done.
	r5_dcn_bisect_sample sample = { 0xffffffff, 0xffffffff, true };
	if ((command & 0x2) != 0)
		sample = r5_dcn_bisect_read((const uint8*)(addr_t)sDcnBar, &sDcnDead);
	if (sDcnPointCount < sizeof(sDcnPoints) / sizeof(sDcnPoints[0])) {
		sDcnPoints[sDcnPointCount].where = where;
		sDcnPoints[sDcnPointCount].sample = sample;
		sDcnPoints[sDcnPointCount].command = command;
		sDcnPointCount++;
	}
}


static void
r5_loader_dcn_bisect_report()
{
	if (sDcnState <= 0)
		return;
	for (uint32 i = 0; i < sDcnPointCount; i++) {
		const r5_loader_dcn_point& point = sDcnPoints[i];
		dprintf("R5 dcn bisect: loader %s: bar 0x%" B_PRIx64 " bus %u cmd 0x%"
			B_PRIx32 " pinstraps 0x%08" B_PRIx32 "%s mp1 0x%08" B_PRIx32 "\n",
			point.where, sDcnBar, sDcnBus, point.command & 0xffff,
			point.sample.pinstraps, point.sample.skipped ? " (not read)" : "",
			point.sample.mp1);
	}
}
#else
extern "C" void r5_loader_dcn_bisect(const char*) {}
static void r5_loader_dcn_bisect_report() {}
#endif
// SPDX-SnippetEnd

extern "C" int main(stage2_args *args);
extern "C" void _start(void);
extern "C" void efi_enter_kernel(uint64 pml4, uint64 entry_point, uint64 stack);


static void
call_ctors(void)
{
	void (**f)(void);

	for (f = &__ctor_list; f < &__ctor_end; f++)
		(**f)();
}


extern "C" uint32
platform_boot_options()
{
	return sBootOptions;
}


template<class T> static void
convert_preloaded_image(preloaded_image* _image)
{
	T* image = static_cast<T*>(_image);
	fix_address(image->next);
	fix_address(image->name);
	fix_address(image->debug_string_table);
	fix_address(image->syms);
	fix_address(image->rel);
	fix_address(image->rela);
	fix_address(image->pltrel);
	fix_address(image->debug_symbols);
}


/*!	Convert all addresses in kernel_args to virtual addresses. */
static void
convert_kernel_args()
{
	fix_address(gKernelArgs.boot_volume);
	fix_address(gKernelArgs.vesa_modes);
	fix_address(gKernelArgs.edid_info);
	fix_address(gKernelArgs.debug_output);
	// SPDX-SnippetBegin
	// SPDX-SnippetCopyrightText: 2026 R5OS Contributors
	// SPDX-License-Identifier: MIT
	fix_address(gKernelArgs.previous_debug_output);
	// SPDX-SnippetEnd
	fix_address(gKernelArgs.boot_splash);

	arch_convert_kernel_args();

	if (gKernelArgs.kernel_image->elf_class == ELFCLASS64) {
		convert_preloaded_image<preloaded_elf64_image>(gKernelArgs.kernel_image);
	} else {
		convert_preloaded_image<preloaded_elf32_image>(gKernelArgs.kernel_image);
	}
	fix_address(gKernelArgs.kernel_image);

	// Iterate over the preloaded images. Must save the next address before
	// converting, as the next pointer will be converted.
	preloaded_image* image = gKernelArgs.preloaded_images;
	fix_address(gKernelArgs.preloaded_images);
	while (image != NULL) {
		preloaded_image* next = image->next;
		if (image->elf_class == ELFCLASS64) {
			convert_preloaded_image<preloaded_elf64_image>(image);
		} else {
			convert_preloaded_image<preloaded_elf32_image>(image);
		}
		image = next;
	}

	// Fix driver settings files.
	driver_settings_file* file = gKernelArgs.driver_settings;
	fix_address(gKernelArgs.driver_settings);
	while (file != NULL) {
		driver_settings_file* next = file->next;
		fix_address(file->next);
		fix_address(file->buffer);
		file = next;
	}
}


static addr_t
get_kernel_entry(void)
{
	if (gKernelArgs.kernel_image->elf_class == ELFCLASS64) {
		preloaded_elf64_image *image = static_cast<preloaded_elf64_image *>(
			gKernelArgs.kernel_image.Pointer());
		return image->elf_header.e_entry;
	} else if (gKernelArgs.kernel_image->elf_class == ELFCLASS32) {
		preloaded_elf32_image *image = static_cast<preloaded_elf32_image *>(
			gKernelArgs.kernel_image.Pointer());
		return image->elf_header.e_entry;
	}
	panic("Unknown kernel format! Not 32-bit or 64-bit!");
	return 0;
}


static void
get_kernel_regions(addr_range& text, addr_range& data)
{
	if (gKernelArgs.kernel_image->elf_class == ELFCLASS64) {
		preloaded_elf64_image *image = static_cast<preloaded_elf64_image *>(
			gKernelArgs.kernel_image.Pointer());
		text.start = image->text_region.start;
		text.size = image->text_region.size;
		data.start = image->data_region.start;
		data.size = image->data_region.size;
		return;
	} else if (gKernelArgs.kernel_image->elf_class == ELFCLASS32) {
		preloaded_elf32_image *image = static_cast<preloaded_elf32_image *>(
			gKernelArgs.kernel_image.Pointer());
		text.start = image->text_region.start;
		text.size = image->text_region.size;
		data.start = image->data_region.start;
		data.size = image->data_region.size;
		return;
	}
	panic("Unknown kernel format! Not 32-bit or 64-bit!");
}


extern "C" void
platform_start_kernel(void)
{
	smp_init_other_cpus();
#ifdef _BOOT_FDT_SUPPORT
	dtb_set_kernel_args();
#endif

	addr_t kernelEntry = get_kernel_entry();

	addr_range textRegion = {.start = 0, .size = 0}, dataRegion = {.start = 0, .size = 0};
	get_kernel_regions(textRegion, dataRegion);
	dprintf("kernel:\n");
	dprintf("  text: %#" B_PRIx64 ", %#" B_PRIx64 "\n", textRegion.start, textRegion.size);
	dprintf("  data: %#" B_PRIx64 ", %#" B_PRIx64 "\n", dataRegion.start, dataRegion.size);
	dprintf("  entry: %#lx\n", kernelEntry);

	// SPDX-SnippetBegin
	// SPDX-SnippetCopyrightText: 2026 R5OS Contributors
	// SPDX-License-Identifier: MIT
	r5_loader_dcn_bisect("before kernel");
	r5_loader_dcn_bisect_report();
	// SPDX-SnippetEnd
	debug_cleanup();

	arch_mmu_init();
	convert_kernel_args();

	// map in a kernel stack
	void *stack_address = NULL;
	if (platform_allocate_region(&stack_address,
			KERNEL_STACK_SIZE + KERNEL_STACK_GUARD_PAGES * B_PAGE_SIZE, 0) != B_OK) {
		panic("Unabled to allocate a stack");
	}
	gKernelArgs.cpu_kstack[0].start = fix_address((addr_t)stack_address);
	gKernelArgs.cpu_kstack[0].size = KERNEL_STACK_SIZE
		+ KERNEL_STACK_GUARD_PAGES * B_PAGE_SIZE;
	dprintf("Kernel stack at %#" B_PRIx64 "\n", gKernelArgs.cpu_kstack[0].start);

	// Apply any weird EFI quirks
	quirks_init();

	// Begin architecture-centric kernel entry.
	arch_start_kernel(kernelEntry);

	panic("Shouldn't get here!");
}


extern "C" void
platform_exit(void)
{
	kRuntimeServices->ResetSystem(EfiResetCold, EFI_SUCCESS, 0, NULL);
	return;
}


/**
 * efi_main - The entry point for the EFI application
 * @image: firmware-allocated handle that identifies the image
 * @systemTable: EFI system table
 */
extern "C" efi_status
efi_main(efi_handle image, efi_system_table *systemTable)
{
	stage2_args args;
	memset(&args, 0, sizeof(stage2_args));

	kImage = image;
	kSystemTable = systemTable;
	kBootServices = systemTable->BootServices;
	kRuntimeServices = systemTable->RuntimeServices;

	call_ctors();

	console_init();
	serial_init();
	serial_enable();

	sBootOptions = get_loader_boot_options() | console_check_boot_keys();

	// disable apm in case we ever load a 32-bit kernel...
	gKernelArgs.platform_args.apm.version = 0;

	cpu_init();
	acpi_init();
#ifdef _BOOT_FDT_SUPPORT
	dtb_init();
#endif
	timer_init();
	smp_init();

	main(&args);

	return EFI_SUCCESS;
}
