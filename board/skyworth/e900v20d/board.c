// SPDX-License-Identifier: GPL-2.0+
#include <bootm.h>
#include <cpu_func.h>
#include <dm.h>
#include <dm/root.h>
#include <env.h>
#include <image.h>
#include <init.h>
#include <usb.h>
#include <asm/cache.h>
#include <asm/global_data.h>
#include <asm/system.h>
#include <linux/sizes.h>

DECLARE_GLOBAL_DATA_PTR;

void dram_bank_mmu_setup(int bank)
{
	unsigned int i;

	/* Do not permit speculative accesses into reserved high memory. */
	for (i = 0; i < gd->ram_top >> MMU_SECTION_SHIFT; i++)
		set_section_dcache(i, DCACHE_DEFAULT_OPTION);
}

void enable_caches(void)
{
	dcache_enable();
}

int board_init(void)
{
	return 0;
}

int dram_init(void)
{
	ofnode node = ofnode_path("/memory@0");
	fdt_size_t size;

	if (ofnode_get_addr_size_index(node, 0, &size) != 0 || size != SZ_2G)
		return -EINVAL;
	gd->ram_size = size;

	return 0;
}

phys_addr_t board_get_usable_ram_top(phys_size_t total_size)
{
	/* Leave the secure carveout and the upper bank alone. */
	return min(gd->ram_top, (phys_addr_t)(SZ_1G - SZ_16M));
}

int board_late_init(void)
{
	if (env_set("usb_pgood_delay", "2100") ||
	    env_set("verify", "yes") || env_set("autostart", "yes"))
		return -EINVAL;

	return 0;
}

void board_preboot_os(void)
{
	if (images.os.type != IH_TYPE_STANDALONE || !env_get_autostart() ||
	    images.os.os != IH_OS_U_BOOT || images.ep != 0x12000000)
		return;

	/* The A32 bundle replaces low memory and does not return. */
	if (usb_started)
		usb_stop();
	dm_remove_devices_active();
	cleanup_before_linux();
}
