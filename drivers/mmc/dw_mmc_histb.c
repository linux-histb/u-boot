// SPDX-License-Identifier: GPL-2.0+
/* GK6323V100C eMMC controller with fixed 1.8 V signalling. */
#include <dm.h>
#include <dwmmc.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <wait_bit.h>

#define CRG40			0xa0
#define EMMC_GATES		GENMASK(1, 0)
#define EMMC_RESET		BIT(4)
#define EMMC_SEL		GENMASK(10, 8)
#define EMMC_SAMPLE		GENMASK(14, 12)
#define EMMC_DRIVE		GENMASK(18, 16)
#define EMMC_BANK		BIT(19)
#define EMMC_TIMING		(EMMC_SEL | EMMC_SAMPLE | EMMC_DRIVE | EMMC_BANK)
#define EMMC_DLL		0x39c
#define DLL_DDR			GENMASK(3, 2)
#define DLL_ELEMENT		GENMASK(15, 8)
#define DLL_MODE		BIT(16)
#define DLL_ENABLE		BIT(19)

#define RST_N_REG		0x78
#define CARD_THRESHOLD		0x100
#define DDR_REG			0x10c
#define ENABLE_SHIFT		0x110
#define PAD_DRIVE		GENMASK(8, 4)
#define PAD_MUX			GENMASK(1, 0)

struct histb_mmc {
	struct dwmci_host host;
	void __iomem *crg;
	void __iomem *pads;
	u32 clock;
	u32 dll;
	bool restore_hs400;
};

struct histb_plat {
	struct mmc_config cfg;
	struct mmc mmc;
};

static const u8 emmc_pads[] = {
	0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x38,
};

static void histb_pads(struct histb_mmc *priv, u32 drive)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(emmc_pads); i++)
		clrsetbits_le32(priv->pads + emmc_pads[i],
				PAD_DRIVE | PAD_MUX, drive | 2);
}

static int histb_mmc_probe(struct udevice *dev)
{
	struct histb_mmc *priv = dev_get_priv(dev);
	struct histb_plat *plat = dev_get_plat(dev);
	struct mmc_uclass_priv *uc = dev_get_uclass_priv(dev);
	struct dwmci_host *host = &priv->host;
	void __iomem *strap = dev_read_addr_index_ptr(dev, 3);
	u32 clock, dll, taps, element;
	int ret;

	host->ioaddr = dev_read_addr_index_ptr(dev, 0);
	priv->pads = dev_read_addr_index_ptr(dev, 1);
	priv->crg = dev_read_addr_index_ptr(dev, 2);
	if (!host->ioaddr || !priv->pads || !priv->crg || !strap)
		return -EINVAL;
	if (!(readl(strap) & BIT(0)))
		return -ENODEV;

	/* Save an inherited HS400 sample or an explicit board DT fallback. */
	clock = readl(priv->crg + CRG40);
	dll = readl(priv->crg + EMMC_DLL);
	taps = (readl(priv->crg + EMMC_DLL + 4) & 0xff) / 8;
	element = FIELD_GET(DLL_ELEMENT, dll);
	if ((clock & (EMMC_BANK | EMMC_SEL | EMMC_DRIVE)) == BIT(17) &&
	    (dll & DLL_MODE) && element && element < taps) {
		priv->clock = clock & EMMC_TIMING;
		priv->dll = dll & (DLL_MODE | DLL_ENABLE | DLL_ELEMENT);
		priv->restore_hs400 = true;
	} else {
		u32 sample, elem;

		if (!dev_read_u32(dev, "hisilicon,emmc-fallback-sample", &sample) &&
		    !dev_read_u32(dev, "hisilicon,emmc-fallback-dll", &elem) &&
		    sample <= 7 && elem && elem <= 31) {
			priv->clock = BIT(17) | FIELD_PREP(EMMC_SAMPLE, sample);
			priv->dll = DLL_MODE | DLL_ENABLE |
				    FIELD_PREP(DLL_ELEMENT, elem);
			priv->restore_hs400 = true;
		}
	}

	/* Bank zero, 50 MHz, drive 135 degrees and sample 315 degrees. */
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING,
			EMMC_RESET | BIT(8) | FIELD_PREP(EMMC_DRIVE, 3) |
			FIELD_PREP(EMMC_SAMPLE, 7));
	udelay(1000);
	clrsetbits_le32(priv->crg + CRG40, EMMC_RESET, EMMC_GATES);
	clrbits_le32(priv->crg + EMMC_DLL, DLL_DDR);
	histb_pads(priv, 0x1d0);
	writel(0, host->ioaddr + RST_N_REG);
	udelay(100);
	writel(1, host->ioaddr + RST_N_REG);
	udelay(1000);
	clrbits_le32(host->ioaddr + DDR_REG, BIT(31));
	clrbits_le32(host->ioaddr + ENABLE_SHIFT, BIT(0));
	setbits_le32(host->ioaddr + DWMCI_GPIO, BIT(23));
	writel((512 << 16) | BIT(2) | BIT(0), host->ioaddr + CARD_THRESHOLD);

	host->name = dev->name;
	host->buswidth = 8;
	host->bus_hz = 50000000;
	host->fifo_depth = 256;
	host->mmc = &plat->mmc;
	host->mmc->priv = host;
	host->mmc->dev = dev;
	uc->mmc = host->mmc;
	dwmci_setup_cfg(&plat->cfg, host, host->bus_hz, 400000);
	ret = mmc_of_parse(dev, &plat->cfg);
	if (ret)
		return ret;

	return dwmci_probe(dev);
}

static int histb_mmc_remove(struct udevice *dev)
{
	struct histb_mmc *priv = dev_get_priv(dev);
	struct dwmci_host *host = &priv->host;
	u32 need = FIELD_GET(DLL_ELEMENT, priv->dll) + 1;
	int i, ret;

	/* Stop the output clock before handing the 100 MHz CIU to Linux. */
	dwmci_writel(host, DWMCI_CLKENA, 0);
	dwmci_writel(host, DWMCI_CMD, DWMCI_CMD_START | DWMCI_CMD_UPD_CLK |
		     DWMCI_CMD_PRV_DAT_WAIT);
	ret = wait_for_bit_le32(host->ioaddr + DWMCI_CMD, DWMCI_CMD_START,
				false, 100, false);
	if (ret || !priv->restore_hs400)
		return ret;
	histb_pads(priv, 0xa0);
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING, priv->clock);
	clrsetbits_le32(priv->crg + EMMC_DLL,
			DLL_MODE | DLL_ENABLE | DLL_ELEMENT | DLL_DDR, priv->dll);
	for (i = 0; i < 20; i++) {
		udelay(50);
		if ((readl(priv->crg + EMMC_DLL + 4) & 0xff) / 8 >= need)
			break;
	}

	return 0;
}

static int histb_mmc_bind(struct udevice *dev)
{
	struct histb_plat *plat = dev_get_plat(dev);

	return dwmci_bind(dev, &plat->mmc, &plat->cfg);
}

static const struct udevice_id histb_mmc_ids[] = {
	{ .compatible = "goke,gk6323v100c-dw-mshc" },
	{ }
};

U_BOOT_DRIVER(histb_mmc) = {
	.name = "histb_mmc",
	.id = UCLASS_MMC,
	.of_match = histb_mmc_ids,
	.ops = &dm_dwmci_ops,
	.bind = histb_mmc_bind,
	.probe = histb_mmc_probe,
	.remove = histb_mmc_remove,
	.flags = DM_FLAG_OS_PREPARE,
	.priv_auto = sizeof(struct histb_mmc),
	.plat_auto = sizeof(struct histb_plat),
};
