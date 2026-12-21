// SPDX-License-Identifier: GPL-2.0+
/*
 * Skyworth E900V20D (5800-2AMBG01) boot command:
 *   1. Verified FAT32 USB rescue bundle (E900RSC.IMG on USB port 0 or 1,
 *      accepting Android-v1 16 KiB wrapped or raw standalone uImage),
 *      followed by best-effort two-stage HS400 100 MHz calibration.
 *   2. eMMC p15 Android-v1 16 KiB wrapped standalone bundle, followed by
 *      two-stage hardware mix-mode HS400 100 MHz calibration.
 */
#include <blk.h>
#include <command.h>
#include <env.h>
#include <fs.h>
#include <histb_mmc.h>
#include <image.h>
#include <mapmem.h>
#include <mmc.h>
#include <usb.h>
#include <asm/unaligned.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/string.h>

#define RESCUE_NAME		"E900RSC.IMG"
#define V1_ADDR			0x01ffbfc0UL
#define V1_PAGE			0x4000UL
#define LEGACY_ADDR		(V1_ADDR + V1_PAGE)
#define LOAD_ENTRY		0x12000000UL
#define MAX_P15_BYTES		(15 * SZ_1M - V1_PAGE)
#define MAX_USB_INNER		0x00fc0000UL
#define MAX_USB_FILE		(MAX_USB_INNER + 2 * V1_PAGE)
#define MIN_EMMC_SECTORS	6950912ULL
#define P15_START_LBA		0x38000UL
#define P15_MAX_BLOCKS		0x7800UL
#define V1_HEADER_BLOCKS	(V1_PAGE / 512UL)

static bool valid_bundle(const void *buf, size_t size, size_t max_bytes)
{
	const struct legacy_img_hdr *hdr = buf;

	return size > sizeof(*hdr) && size <= max_bytes &&
	       image_check_magic(hdr) &&
	       image_check_hcrc(hdr) &&
	       image_get_size(hdr) == size - sizeof(*hdr) &&
	       image_get_load(hdr) == LOAD_ENTRY &&
	       image_get_ep(hdr) == LOAD_ENTRY &&
	       image_check_arch(hdr, IH_ARCH_ARM) &&
	       image_check_type(hdr, IH_TYPE_STANDALONE) &&
	       image_check_os(hdr, IH_OS_U_BOOT) &&
	       image_get_comp(hdr) == IH_COMP_GZIP &&
	       image_check_dcrc(hdr);
}

static bool valid_v1_header(const u8 *hdr, u32 *inner_bytes)
{
	if (memcmp(hdr, "ANDROID!", 8) ||
	    get_unaligned_le32(hdr + 36) != V1_PAGE ||
	    get_unaligned_le32(hdr + 40) != 1 ||
	    get_unaligned_le32(hdr + 16) != 0 ||
	    get_unaligned_le32(hdr + 24) != 0)
		return false;
	*inner_bytes = get_unaligned_le32(hdr + 8);
	return true;
}

static bool try_usb_slot(const char *part)
{
	loff_t size = 0, got = 0;
	u8 *buf, *dst;
	u32 inner_bytes = 0;
	size_t total, i;
	bool ok = false;

	if (fs_set_blk_dev("usb", part, FS_TYPE_FAT) ||
	    fs_size(RESCUE_NAME, &size) ||
	    size <= (loff_t)sizeof(struct legacy_img_hdr) ||
	    size > (loff_t)MAX_USB_FILE)
		return false;
	if (fs_set_blk_dev("usb", part, FS_TYPE_FAT) ||
	    fs_read(RESCUE_NAME, V1_ADDR, 0, size, &got) ||
	    got != size)
		return false;

	total = (size_t)size;
	buf = map_sysmem(V1_ADDR, total);
	if (total > V1_PAGE + sizeof(struct legacy_img_hdr) &&
	    valid_v1_header(buf, &inner_bytes)) {
		if (inner_bytes <= MAX_USB_INNER &&
		    V1_PAGE + inner_bytes <= total &&
		    total - (V1_PAGE + inner_bytes) < V1_PAGE) {
			ok = valid_bundle(buf + V1_PAGE, inner_bytes,
					  MAX_USB_INNER);
			for (i = V1_PAGE + inner_bytes; ok && i < total; i++)
				ok = !buf[i];
		}
	} else if (valid_bundle(buf, total, MAX_USB_INNER)) {
		dst = map_sysmem(LEGACY_ADDR, total);
		memmove(dst, buf, total);
		unmap_sysmem(dst);
		ok = true;
	}
	unmap_sysmem(buf);
	return ok;
}

static bool load_usb_rescue(void)
{
	static const char * const slots[] = { "0:1", "0:0", "1:1", "1:0" };
	unsigned int i;

	if (usb_started)
		usb_stop();
	if (usb_init() < 0)
		return false;
	usb_stor_scan(1);
	for (i = 0; i < ARRAY_SIZE(slots); i++) {
		if (try_usb_slot(slots[i])) {
			printf("MBG01: verified USB rescue (%s)\n", slots[i]);
			return true;
		}
	}
	return false;
}

static bool load_emmc_p15(struct mmc **out_mmc)
{
	struct mmc *mmc = find_mmc_device(0);
	struct blk_desc *blk;
	u8 *hdr, *body;
	u32 inner_bytes = 0;
	ulong body_blocks;
	bool ok;

	if (!mmc || mmc_init(mmc) || IS_SD(mmc))
		return false;
	blk = mmc_get_blk_desc(mmc);
	if (!blk || blk->blksz != 512 || blk->lba < MIN_EMMC_SECTORS ||
	    blk->hwpart != 0)
		return false;

	hdr = map_sysmem(V1_ADDR, V1_PAGE);
	if (blk_dread(blk, P15_START_LBA, V1_HEADER_BLOCKS, hdr) !=
	    V1_HEADER_BLOCKS || !valid_v1_header(hdr, &inner_bytes)) {
		unmap_sysmem(hdr);
		return false;
	}
	unmap_sysmem(hdr);

	if (inner_bytes <= sizeof(struct legacy_img_hdr) ||
	    inner_bytes > MAX_P15_BYTES)
		return false;
	body_blocks = DIV_ROUND_UP(inner_bytes, 512UL);
	if (V1_HEADER_BLOCKS + body_blocks > P15_MAX_BLOCKS)
		return false;

	body = map_sysmem(LEGACY_ADDR, body_blocks * 512UL);
	ok = blk_dread(blk, P15_START_LBA + V1_HEADER_BLOCKS, body_blocks,
		       body) == body_blocks &&
	     valid_bundle(body, inner_bytes, MAX_P15_BYTES);
	unmap_sysmem(body);
	if (!ok)
		return false;

	*out_mmc = mmc;
	return true;
}

static int e900_boot_cmd(struct cmd_tbl *cmdtp, int flag, int argc,
			 char *const argv[])
{
	struct mmc *mmc = NULL;
	bool usb_ok;

	if (argc != 1)
		return CMD_RET_USAGE;
	if (env_set("verify", "yes") || env_set("autostart", "yes"))
		return CMD_RET_FAILURE;

	usb_ok = load_usb_rescue();
	if (usb_started)
		usb_stop();
	if (usb_ok) {
		mmc = find_mmc_device(0);
		if (mmc && !mmc_init(mmc) && !IS_SD(mmc))
			(void)histb_mmc_calibrate_hs400(mmc);
		puts("MBG01: booting USB rescue\n");
		run_command("bootm 0x01ffffc0", 0);
		return CMD_RET_FAILURE;
	}

	if (!load_emmc_p15(&mmc)) {
		puts("MBG01: no valid p15 bundle\n");
		return CMD_RET_FAILURE;
	}
	(void)histb_mmc_calibrate_hs400(mmc);
	puts("MBG01: booting eMMC p15\n");
	run_command("bootm 0x01ffffc0", 0);
	return CMD_RET_FAILURE;
}

U_BOOT_CMD(e900boot, 1, 0, e900_boot_cmd,
	   "boot Skyworth E900V20D USB rescue or calibrated eMMC p15", "");
