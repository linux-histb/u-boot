// SPDX-License-Identifier: GPL-2.0+
/*
 * Goke GK6323V100C eMMC controller with fixed 1.8 V signalling and
 * two-stage hardware mix-mode (0xf9830118 edge detector + SAP_DLL CMD21)
 * calibration for Linux 100 MHz HS400 handoff.
 */
#include <dm.h>
#include <dwmmc.h>
#include <histb_mmc.h>
#include <mmc.h>
#include <time.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/string.h>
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
#define EMMC_DLL_STATUS		0x3a0
#define DLL_DDR			GENMASK(3, 2)
#define DLL_ELEMENT		GENMASK(15, 8)
#define DLL_MODE		BIT(16)
#define DLL_ENABLE		BIT(19)

#define RST_N_REG		0x78
#define CARD_THRESHOLD		0x100
#define DDR_REG			0x10c
#define ENABLE_SHIFT		0x110
#define TUNING_CTRL		0x118
#define TUNING_EN		BIT(0)
#define TUNING_FOUND_EDGE	BIT(5)
#define PAD_DRIVE		GENMASK(8, 4)
#define PAD_MUX			GENMASK(1, 0)

#define TUNING_TMOUT_100M	((150000U << 8) | 0x40U)
#define CMD21_ERRORS		(DWMCI_INTMSK_RTO | DWMCI_INTMSK_RE | \
				 DWMCI_INTMSK_RCRC | DWMCI_DATA_ERR | \
				 DWMCI_DATA_TOUT)
#define CMD21_DONE		(DWMCI_INTMSK_CDONE | DWMCI_INTMSK_DTO)

static const u8 tuning_pattern_8bit[128] = {
	0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00,
	0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc, 0xcc,
	0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff, 0xff,
	0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee, 0xff,
	0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd, 0xdd,
	0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff, 0xbb,
	0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff, 0xff,
	0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee, 0xff,
	0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00,
	0x00, 0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc,
	0xcc, 0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff,
	0xff, 0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee,
	0xff, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd,
	0xdd, 0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff,
	0xbb, 0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff,
	0xff, 0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee,
};

struct histb_mmc {
	struct dwmci_host host;
	void __iomem *crg;
	void __iomem *pads;
	void __iomem *strap;
	u32 clock;
	u32 dll;
	bool boot_25m;
	bool calibrated;
};

struct histb_plat {
	struct mmc_config cfg;
	struct mmc mmc;
};

static const u8 emmc_pads[] = {
	0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x38,
};

static bool histb_r1_tran_ok(u32 r1)
{
	return !(r1 & (MMC_STATUS_MASK | BIT(25))) &&
	       (r1 & MMC_STATUS_CURR_STATE) == MMC_STATE_TRANS &&
	       !!(r1 & MMC_STATUS_RDY_FOR_DATA);
}

static void histb_pads(struct histb_mmc *priv, u32 drive)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(emmc_pads); i++)
		clrsetbits_le32(priv->pads + emmc_pads[i],
				PAD_DRIVE | PAD_MUX, drive | 2);
}

/*
 * Latch CLKENA/CLKDIV into CIU without DWMCI_CMD_PRV_DAT_WAIT so recovery
 * after an edge-tap data timeout cannot stall on DATA_STATE_MC_BUSY.
 */
static int histb_ciu_clk_sync(struct dwmci_host *host, u32 enable)
{
	u32 start = timer_get_us();

	while (dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) {
		if ((u32)(timer_get_us() - start) >= 10000)
			return -ETIMEDOUT;
	}
	dwmci_writel(host, DWMCI_CMDARG, 0);
	dwmci_writel(host, DWMCI_CLKENA, enable);
	dwmci_writel(host, DWMCI_CMD, DWMCI_CMD_START | DWMCI_CMD_UPD_CLK |
		     DWMCI_CMD_USE_HOLD_REG);
	start = timer_get_us();
	while (dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) {
		if ((u32)(timer_get_us() - start) >= 10000)
			return -ETIMEDOUT;
	}
	return 0;
}

static int histb_update_clk(struct dwmci_host *host, u32 enable)
{
	u32 start = timer_get_us();

	while ((dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) ||
	       (dwmci_readl(host, DWMCI_STATUS) & DWMCI_BUSY)) {
		if ((u32)(timer_get_us() - start) >= 50000)
			return -ETIMEDOUT;
	}
	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
	dwmci_writel(host, DWMCI_CMDARG, 0);
	dwmci_writel(host, DWMCI_CLKENA, enable);
	dwmci_writel(host, DWMCI_CMD, DWMCI_CMD_START | DWMCI_CMD_UPD_CLK |
		     DWMCI_CMD_PRV_DAT_WAIT);
	start = timer_get_us();
	while (dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) {
		if ((u32)(timer_get_us() - start) >= 10000)
			return -ETIMEDOUT;
	}
	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
	return 0;
}

static int histb_fifo_reset(struct dwmci_host *host)
{
	u32 start = timer_get_us();

	setbits_le32(host->ioaddr + DWMCI_CTRL, DWMCI_CTRL_FIFO_RESET);
	while (dwmci_readl(host, DWMCI_CTRL) & DWMCI_CTRL_FIFO_RESET) {
		if ((u32)(timer_get_us() - start) >= 5000)
			return -ETIMEDOUT;
	}
	return 0;
}

static int histb_ciu_fifo_reset(struct dwmci_host *host, u32 tmout,
				u32 tuning_en)
{
	u32 start = timer_get_us();

	setbits_le32(host->ioaddr + DWMCI_CTRL,
		     DWMCI_CTRL_RESET | DWMCI_CTRL_FIFO_RESET);
	while (dwmci_readl(host, DWMCI_CTRL) &
	       (DWMCI_CTRL_RESET | DWMCI_CTRL_FIFO_RESET)) {
		if ((u32)(timer_get_us() - start) >= 5000)
			return -ETIMEDOUT;
	}
	clrbits_le32(host->ioaddr + DWMCI_CTRL, DWMCI_DMA_EN | DWMCI_IDMAC_EN);
	clrbits_le32(host->ioaddr + DWMCI_BMOD, DWMCI_BMOD_IDMAC_EN);
	dwmci_writel(host, DWMCI_CTYPE, DWMCI_CTYPE_8BIT);
	dwmci_writel(host, DWMCI_CLKDIV, 0);
	dwmci_writel(host, DWMCI_CLKSRC, 0);
	dwmci_writel(host, DWMCI_TMOUT, tmout);
	clrbits_le32(host->ioaddr + DWMCI_UHS_REG, DWMCI_DDR_MODE);
	clrbits_le32(host->ioaddr + DDR_REG, BIT(31));
	clrbits_le32(host->ioaddr + ENABLE_SHIFT, BIT(0));
	if (tuning_en)
		setbits_le32(host->ioaddr + TUNING_CTRL, TUNING_EN);
	else
		clrbits_le32(host->ioaddr + TUNING_CTRL, TUNING_EN);
	setbits_le32(host->ioaddr + DWMCI_GPIO, BIT(23));
	writel((512 << 16) | BIT(2) | BIT(0), host->ioaddr + CARD_THRESHOLD);
	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
	return 0;
}

static void histb_reset_low_25m(struct histb_mmc *priv)
{
	struct dwmci_host *host = &priv->host;
	u32 start;

	(void)histb_ciu_clk_sync(host, 0);
	clrbits_le32(host->ioaddr + TUNING_CTRL, TUNING_EN);
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING,
			EMMC_RESET | FIELD_PREP(EMMC_SEL, 2) |
			FIELD_PREP(EMMC_DRIVE, 3) |
			FIELD_PREP(EMMC_SAMPLE, 7));
	udelay(1000);
	clrsetbits_le32(priv->crg + CRG40, EMMC_RESET, EMMC_GATES);
	clrsetbits_le32(priv->crg + EMMC_DLL, DLL_DDR | DLL_ELEMENT,
			DLL_MODE | DLL_ENABLE);
	histb_pads(priv, 0x1d0);
	writel(0, host->ioaddr + RST_N_REG);
	udelay(100);
	writel(1, host->ioaddr + RST_N_REG);
	udelay(1000);
	clrbits_le32(host->ioaddr + DDR_REG, BIT(31));
	clrbits_le32(host->ioaddr + ENABLE_SHIFT, BIT(0));
	setbits_le32(host->ioaddr + DWMCI_GPIO, BIT(23));
	writel((512 << 16) | BIT(2) | BIT(0), host->ioaddr + CARD_THRESHOLD);
	dwmci_writel(host, DWMCI_TMOUT, 0xffffffff);

	dwmci_writel(host, DWMCI_CTYPE, 0);
	dwmci_writel(host, DWMCI_CLKDIV, 32);
	dwmci_writel(host, DWMCI_CLKSRC, 0);
	if (!histb_ciu_clk_sync(host, 1)) {
		udelay(200);
		dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
		dwmci_writel(host, DWMCI_CMDARG, 0);
		dwmci_writel(host, DWMCI_CMD, DWMCI_CMD_START |
			     DWMCI_CMD_USE_HOLD_REG | BIT(15));
		start = timer_get_us();
		while (dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) {
			if ((u32)(timer_get_us() - start) >= 10000)
				break;
		}
		udelay(200);
		dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
		(void)histb_ciu_clk_sync(host, 0);
	}
}

static void histb_cmd21_recover(struct dwmci_host *host, u32 tuning_en)
{
	u32 start;

	udelay(10);
	start = timer_get_us();
	while ((dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) ||
	       (dwmci_readl(host, DWMCI_STATUS) & DWMCI_BUSY)) {
		if ((u32)(timer_get_us() - start) >= 2000) {
			(void)histb_ciu_fifo_reset(host, TUNING_TMOUT_100M,
						   tuning_en);
			(void)histb_ciu_clk_sync(host, 1);
			udelay(20);
			break;
		}
	}
	(void)histb_fifo_reset(host);
	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
}

static int histb_send_cmd21(struct dwmci_host *host, u32 tuning_en)
{
	u32 buf[32];
	u32 words = 0, start, raw, st, cnt;

	if ((dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) ||
	    (dwmci_readl(host, DWMCI_STATUS) & DWMCI_BUSY))
		histb_cmd21_recover(host, tuning_en);
	if ((dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) ||
	    (dwmci_readl(host, DWMCI_STATUS) & DWMCI_BUSY))
		return -ETIMEDOUT;
	if (histb_fifo_reset(host))
		return -ETIMEDOUT;

	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
	dwmci_writel(host, DWMCI_BLKSIZ, sizeof(buf));
	dwmci_writel(host, DWMCI_BYTCNT, sizeof(buf));
	dwmci_writel(host, DWMCI_CMDARG, 0);
	dwmci_writel(host, DWMCI_CMD,
		     DWMCI_CMD_START | DWMCI_CMD_USE_HOLD_REG |
		     DWMCI_CMD_PRV_DAT_WAIT | DWMCI_CMD_RESP_EXP |
		     DWMCI_CMD_CHECK_CRC | DWMCI_CMD_DATA_EXP |
		     MMC_CMD_SEND_TUNING_BLOCK_HS200);

	start = timer_get_us();
	for (;;) {
		raw = dwmci_readl(host, DWMCI_RINTSTS);
		st = dwmci_readl(host, DWMCI_STATUS);
		if (raw & CMD21_ERRORS) {
			histb_cmd21_recover(host, tuning_en);
			return -EIO;
		}
		cnt = (st >> DWMCI_FIFO_SHIFT) & DWMCI_FIFO_MASK;
		while (cnt && words < ARRAY_SIZE(buf)) {
			buf[words++] = dwmci_readl(host, DWMCI_DATA);
			cnt--;
		}
		if ((raw & CMD21_DONE) == CMD21_DONE &&
		    words == ARRAY_SIZE(buf) &&
		    !(dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START) &&
		    !(st & DWMCI_BUSY))
			break;
		if ((u32)(timer_get_us() - start) >= 3500) {
			histb_cmd21_recover(host, tuning_en);
			return -ETIMEDOUT;
		}
	}

	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
	if (!histb_r1_tran_ok(dwmci_readl(host, DWMCI_RESP0)))
		return -EIO;
	return memcmp(buf, tuning_pattern_8bit, sizeof(buf)) ? -EIO : 0;
}

static int histb_check_status_100m(struct dwmci_host *host, u16 rca)
{
	u32 start, raw;

	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
	dwmci_writel(host, DWMCI_CMDARG, (u32)rca << 16);
	dwmci_writel(host, DWMCI_CMD,
		     DWMCI_CMD_START | DWMCI_CMD_USE_HOLD_REG |
		     DWMCI_CMD_PRV_DAT_WAIT | DWMCI_CMD_RESP_EXP |
		     DWMCI_CMD_CHECK_CRC | MMC_CMD_SEND_STATUS);
	start = timer_get_us();
	for (;;) {
		raw = dwmci_readl(host, DWMCI_RINTSTS);
		if (raw & (DWMCI_INTMSK_RTO | DWMCI_INTMSK_RE |
			   DWMCI_INTMSK_RCRC)) {
			dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
			return -EIO;
		}
		if ((raw & DWMCI_INTMSK_CDONE) &&
		    !(dwmci_readl(host, DWMCI_CMD) & DWMCI_CMD_START))
			break;
		if ((u32)(timer_get_us() - start) >= 5000) {
			dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
			return -ETIMEDOUT;
		}
	}
	dwmci_writel(host, DWMCI_RINTSTS, 0xffffffff);
	return histb_r1_tran_ok(dwmci_readl(host, DWMCI_RESP0)) ? 0 : -EIO;
}

static void histb_set_phase_only(struct histb_mmc *priv, u32 phase)
{
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING,
			BIT(17) | FIELD_PREP(EMMC_SAMPLE, phase));
	udelay(5);
}

static void histb_set_tap(struct histb_mmc *priv, u32 phase, u32 elem)
{
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING,
			BIT(17) | FIELD_PREP(EMMC_SAMPLE, phase));
	clrsetbits_le32(priv->crg + EMMC_DLL,
			DLL_DDR | DLL_ELEMENT | DLL_MODE | DLL_ENABLE,
			DLL_MODE | DLL_ENABLE | FIELD_PREP(DLL_ELEMENT, elem));
	udelay(5);
}

int histb_mmc_calibrate_hs400(struct mmc *mmc)
{
	struct udevice *dev;
	struct histb_mmc *priv;
	struct dwmci_host *host;
	struct mmc_cmd cmd = { 0 };
	u8 edge_found[8] = { 0 };
	u8 tap_pass[256] = { 0 };
	u32 orig_tmout = 0xffffffffU;
	u32 tested_cnt = 0, pass_cnt = 0;
	u32 taps = 0, taps2 = 0, total = 0, start;
	u32 start_ele = 0, end_ele = 0, end_adj = 0;
	u32 center = 0, best_len = 0, phase = 0, elem = 0, temp_phase;
	u32 step, ph, el, k;
	int f2p = -1, p2f = -1, edges = 0;
	int i, ret;

	if (!mmc || !mmc->dev || !mmc->has_init || IS_SD(mmc))
		return -EINVAL;

	dev = mmc->dev;
	priv = dev_get_priv(dev);
	host = &priv->host;
	if (!priv->boot_25m || !(readl(priv->strap) & BIT(0)))
		return -ENODEV;

	if (!(mmc->cardtype & EXT_CSD_CARD_TYPE_HS200_1_8V) ||
	    !(mmc->cardtype & EXT_CSD_CARD_TYPE_HS400_1_8V))
		return -EOPNOTSUPP;

	orig_tmout = dwmci_readl(host, DWMCI_TMOUT);
	if (!orig_tmout)
		orig_tmout = 0xffffffffU;

	cmd.cmdidx = MMC_CMD_SWITCH;
	cmd.resp_type = MMC_RSP_R1b;
	cmd.cmdarg = (MMC_SWITCH_MODE_WRITE_BYTE << 24) |
		     (EXT_CSD_HS_TIMING << 16) |
		     (EXT_CSD_TIMING_HS200 << 8);
	ret = dm_dwmci_ops.send_cmd(dev, &cmd, NULL);
	if (ret || (cmd.response[0] & (MMC_STATUS_MASK | BIT(25)))) {
		ret = ret ? ret : -EIO;
		goto fallback;
	}

	start = timer_get_us();
	while (dwmci_readl(host, DWMCI_STATUS) & DWMCI_BUSY) {
		if ((u32)(timer_get_us() - start) >= 700000) {
			ret = -ETIMEDOUT;
			goto fallback;
		}
	}

	ret = histb_update_clk(host, 0);
	if (ret)
		goto fallback;

	clrbits_le32(host->ioaddr + DWMCI_CTRL, DWMCI_DMA_EN | DWMCI_IDMAC_EN);
	clrbits_le32(host->ioaddr + DWMCI_BMOD, DWMCI_BMOD_IDMAC_EN);
	dwmci_writel(host, DWMCI_CTYPE, DWMCI_CTYPE_8BIT);
	dwmci_writel(host, DWMCI_CLKDIV, 0);
	dwmci_writel(host, DWMCI_CLKSRC, 0);
	dwmci_writel(host, DWMCI_TMOUT, TUNING_TMOUT_100M);
	clrbits_le32(host->ioaddr + DWMCI_UHS_REG, DWMCI_DDR_MODE);
	clrbits_le32(host->ioaddr + DDR_REG, BIT(31));
	clrbits_le32(host->ioaddr + ENABLE_SHIFT, BIT(0));
	setbits_le32(host->ioaddr + DWMCI_GPIO, BIT(23));
	writel((512 << 16) | BIT(2) | BIT(0), host->ioaddr + CARD_THRESHOLD);
	histb_pads(priv, 0xa0);

	/* Stage 1: hardware edge detector (DLL_MODE=0, TUNING_EN=1). */
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING, BIT(17) | EMMC_GATES);
	clrsetbits_le32(priv->crg + EMMC_DLL,
			DLL_DDR | DLL_ELEMENT | DLL_MODE | DLL_ENABLE,
			DLL_ENABLE);
	setbits_le32(host->ioaddr + TUNING_CTRL, TUNING_EN);
	udelay(300);

	ret = histb_ciu_clk_sync(host, 1);
	if (ret)
		goto fallback;
	udelay(100);

	for (i = 0; i < 8; i++) {
		histb_set_phase_only(priv, (u32)i);
		if (histb_send_cmd21(host, 1) != 0 ||
		    (dwmci_readl(host, TUNING_CTRL) & TUNING_FOUND_EDGE)) {
			edge_found[i] = 1;
			edges++;
		}
	}

	if (edges > 0 && edges < 8) {
		int cur_s = 0, cur_l = 0, best_s = -1, best_l = 0;

		for (i = 0; i < 16; i++) {
			int p = i & 7;

			if (!edge_found[p]) {
				if (!cur_l)
					cur_s = p;
				if (cur_l < 8)
					cur_l++;
				if (cur_l > best_l) {
					best_l = cur_l;
					best_s = cur_s;
				}
			} else {
				cur_l = 0;
			}
		}
		if (best_s >= 0 && best_l >= 2) {
			f2p = best_s;
			p2f = (best_s + best_l) & 7;
		}
	}

	if (f2p < 0 || p2f < 0) {
		ret = -EIO;
		goto fallback;
	}

	temp_phase = (u32)((f2p + ((p2f <= f2p ? p2f + 8 : p2f) - f2p) / 2) & 7);
	histb_set_phase_only(priv, temp_phase);
	(void)histb_send_cmd21(host, 1);

	/* Switch from hardware edge detector to fine slave DLL (Stage 2). */
	ret = histb_ciu_clk_sync(host, 0);
	if (ret)
		goto fallback;
	(void)histb_ciu_fifo_reset(host, TUNING_TMOUT_100M, 0);
	setbits_le32(priv->crg + EMMC_DLL, DLL_MODE | DLL_ENABLE);
	udelay(100);
	ret = histb_ciu_clk_sync(host, 1);
	if (ret)
		goto fallback;
	udelay(100);

	taps = (readl(priv->crg + EMMC_DLL_STATUS) & 0xff) / 8;
	udelay(50);
	taps2 = (readl(priv->crg + EMMC_DLL_STATUS) & 0xff) / 8;
	if (taps < 8 || taps > 31 ||
	    (taps > taps2 ? taps - taps2 : taps2 - taps) > 1) {
		ret = -EIO;
		goto fallback;
	}
	if (taps2 < taps)
		taps = taps2;
	total = 8 * taps;

	/* Stage 2: Full 8-phase fine DLL CMD21 sweep (el = 2..taps-1). */
	start_ele = (u32)f2p * taps;
	end_ele = (u32)p2f * taps;
	for (step = 0; step < 8; step++) {
		ph = (temp_phase + step) & 7U;
		for (el = 2; el < taps; el++) {
			u32 idx = ph * taps + el;

			tested_cnt++;
			histb_set_tap(priv, ph, el);
			if (histb_send_cmd21(host, 0) == 0) {
				tap_pass[idx] = 1;
				pass_cnt++;
			}
		}
	}

	if (pass_cnt == 0) {
		ret = -EIO;
		goto fallback;
	}

	if (pass_cnt < tested_cnt) {
		u32 cur_s = 0, cur_l = 0, win_s = 0, win_l = 0;

		for (ph = 0; ph < 8; ph++) {
			u32 prev_idx = ((ph + 7U) & 7U) * taps + (taps - 1U);
			u32 next_idx = ph * taps + 2U;
			u8 bridge = (tap_pass[prev_idx] &&
				     tap_pass[next_idx]) ? 1 : 0;

			tap_pass[ph * taps + 0U] = bridge;
			tap_pass[ph * taps + 1U] = bridge;
		}
		for (k = 0; k < 2 * total; k++) {
			u32 idx = k % total;

			if (tap_pass[idx]) {
				if (!cur_l)
					cur_s = idx;
				if (cur_l < total)
					cur_l++;
				if (cur_l > win_l) {
					win_l = cur_l;
					win_s = cur_s;
				}
			} else {
				cur_l = 0;
			}
		}
		if (win_l < 8 || win_l >= total) {
			ret = -EIO;
			goto fallback;
		}
		start_ele = win_s;
		end_ele = (win_s + win_l) % total;
	}

	end_adj = (end_ele <= start_ele) ? (end_ele + total) : end_ele;
	best_len = end_adj - start_ele;
	if (best_len < 8 || best_len >= total) {
		ret = -EIO;
		goto fallback;
	}

	center = ((start_ele + end_adj) / 2) % total;
	phase = center / taps;
	elem = center % taps;
	if (elem < 2)
		elem = 2;
	if (elem >= taps)
		elem = taps - 1;

	ret = histb_ciu_clk_sync(host, 0);
	if (ret)
		goto fallback;
	udelay(100);
	ret = histb_ciu_fifo_reset(host, orig_tmout, 0);
	if (ret)
		goto fallback;
	histb_set_tap(priv, phase, elem);
	ret = histb_ciu_clk_sync(host, 1);
	if (ret)
		goto fallback;
	udelay(200);

	for (i = 0; i < 5; i++) {
		ret = histb_send_cmd21(host, 0);
		if (ret)
			goto fallback;
	}
	ret = histb_check_status_100m(host, mmc->rca);
	if (ret)
		goto fallback;

	priv->clock = BIT(17) | FIELD_PREP(EMMC_SAMPLE, phase);
	priv->dll = DLL_MODE | DLL_ENABLE | FIELD_PREP(DLL_ELEMENT, elem);
	priv->calibrated = true;

	mmc->has_init = 0;
	printf("histb-mmc: HS400 tuned phase=%u elem=%u taps=%u win=%u/%u\n",
	       phase, elem, taps, best_len, total);
	return 0;

fallback:
	printf("histb-mmc: HS400 tune fallback (%d), keeping 25 MHz\n", ret);
	priv->calibrated = false;
	histb_reset_low_25m(priv);
	mmc->has_init = 0;
	return ret;
}

static int histb_mmc_probe(struct udevice *dev)
{
	struct histb_mmc *priv = dev_get_priv(dev);
	struct histb_plat *plat = dev_get_plat(dev);
	struct mmc_uclass_priv *uc = dev_get_uclass_priv(dev);
	struct dwmci_host *host = &priv->host;
	u32 clock, dll, taps, element, sel, sample = 0, fb_elem = 0;
	unsigned int i;
	int ret;

	host->ioaddr = dev_read_addr_index_ptr(dev, 0);
	priv->pads = dev_read_addr_index_ptr(dev, 1);
	priv->crg = dev_read_addr_index_ptr(dev, 2);
	priv->strap = dev_read_addr_index_ptr(dev, 3);
	if (!host->ioaddr || !priv->pads || !priv->crg || !priv->strap)
		return -EINVAL;
	if (!(readl(priv->strap) & BIT(0)))
		return -ENODEV;

	priv->boot_25m = dev_read_u32_default(dev, "max-frequency", 0) ==
			 25000000;
	priv->calibrated = false;
	clock = readl(priv->crg + CRG40);
	dll = readl(priv->crg + EMMC_DLL);
	taps = (readl(priv->crg + EMMC_DLL_STATUS) & 0xff) / 8;
	element = FIELD_GET(DLL_ELEMENT, dll);

	if (priv->boot_25m) {
		for (i = 0; i < ARRAY_SIZE(emmc_pads); i++) {
			u32 pad = readl(priv->pads + emmc_pads[i]);

			if (FIELD_GET(PAD_MUX, pad) != 2)
				return -ENODEV;
		}
	} else if ((clock & (EMMC_BANK | EMMC_SEL | EMMC_DRIVE)) == BIT(17) &&
		   (dll & DLL_MODE) && element && element < taps) {
		priv->clock = clock & EMMC_TIMING;
		priv->dll = dll & (DLL_MODE | DLL_ENABLE | DLL_ELEMENT);
		priv->calibrated = true;
	} else if (!dev_read_u32(dev, "hisilicon,emmc-fallback-sample",
				 &sample) &&
		   !dev_read_u32(dev, "hisilicon,emmc-fallback-dll",
				 &fb_elem) &&
		   sample < 8 && fb_elem && fb_elem < 32) {
		priv->clock = BIT(17) | FIELD_PREP(EMMC_SAMPLE, sample);
		priv->dll = DLL_MODE | DLL_ENABLE |
			    FIELD_PREP(DLL_ELEMENT, fb_elem);
		priv->calibrated = true;
	}

	sel = priv->boot_25m ? 2 : 1;
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING,
			EMMC_RESET | FIELD_PREP(EMMC_SEL, sel) |
			FIELD_PREP(EMMC_DRIVE, 3) |
			FIELD_PREP(EMMC_SAMPLE, 7));
	udelay(1000);
	clrsetbits_le32(priv->crg + CRG40, EMMC_RESET, EMMC_GATES);
	if (priv->boot_25m)
		clrsetbits_le32(priv->crg + EMMC_DLL, DLL_DDR | DLL_ELEMENT,
				DLL_MODE | DLL_ENABLE);
	else
		clrbits_le32(priv->crg + EMMC_DLL, DLL_DDR);
	histb_pads(priv, 0x1d0);
	writel(0, host->ioaddr + RST_N_REG);
	udelay(100);
	writel(1, host->ioaddr + RST_N_REG);
	udelay(1000);
	clrbits_le32(host->ioaddr + DDR_REG, BIT(31));
	clrbits_le32(host->ioaddr + ENABLE_SHIFT, BIT(0));
	clrbits_le32(host->ioaddr + TUNING_CTRL, TUNING_EN);

	host->name = dev->name;
	host->buswidth = 8;
	host->bus_hz = priv->boot_25m ? 25000000 : 50000000;
	host->fifo_depth = 256;
	host->mmc = &plat->mmc;
	host->mmc->priv = host;
	host->mmc->dev = dev;
	uc->mmc = host->mmc;
	dwmci_setup_cfg(&plat->cfg, host, host->bus_hz, 400000);
	ret = mmc_of_parse(dev, &plat->cfg);
	if (ret)
		return ret;

	if (priv->boot_25m)
		plat->cfg.host_caps &= ~(MMC_MODE_HS | MMC_MODE_HS_52MHz);

	ret = dwmci_probe(dev);
	if (ret)
		return ret;

	setbits_le32(host->ioaddr + DWMCI_GPIO, BIT(23));
	writel((512 << 16) | BIT(2) | BIT(0), host->ioaddr + CARD_THRESHOLD);
	return 0;
}

static int histb_mmc_remove(struct udevice *dev)
{
	struct histb_mmc *priv = dev_get_priv(dev);
	struct dwmci_host *host = &priv->host;
	u32 need = FIELD_GET(DLL_ELEMENT, priv->dll) + 1;
	int i, ret;

	ret = histb_ciu_clk_sync(host, 0);
	if (ret)
		return ret;

	clrbits_le32(host->ioaddr + TUNING_CTRL, TUNING_EN);
	clrbits_le32(host->ioaddr + DDR_REG, BIT(31));
	if (!priv->calibrated) {
		histb_pads(priv, 0x1d0);
		return 0;
	}

	histb_pads(priv, 0xa0);
	clrsetbits_le32(priv->crg + CRG40, EMMC_TIMING, priv->clock);
	clrsetbits_le32(priv->crg + EMMC_DLL,
			DLL_MODE | DLL_ENABLE | DLL_ELEMENT | DLL_DDR,
			priv->dll);
	for (i = 0; i < 20; i++) {
		udelay(50);
		if ((readl(priv->crg + EMMC_DLL_STATUS) & 0xff) / 8 >= need)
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
