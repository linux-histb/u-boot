// SPDX-License-Identifier: GPL-2.0+
#include <dm.h>
#include <sysreset.h>
#include <asm/io.h>
#include <linux/delay.h>

static int gk6323_reset(struct udevice *dev, enum sysreset_t type)
{
	void __iomem *wdt = dev_read_addr_index_ptr(dev, 0);
	void __iomem *gate = dev_read_addr_index_ptr(dev, 1);

	if (type != SYSRESET_COLD)
		return -EPROTONOSUPPORT;
	if (!wdt || !gate)
		return -EINVAL;

	clrsetbits_le32(gate, BIT(4), BIT(0));
	udelay(1000);
	writel(0x1acce551, wdt + 0xc00);
	writel(0x100, wdt);
	writel(3, wdt + 8);

	return -EINPROGRESS;
}

static const struct sysreset_ops gk6323_reset_ops = {
	.request = gk6323_reset,
};

static const struct udevice_id gk6323_reset_ids[] = {
	{ .compatible = "goke,gk6323v100c-reset" },
	{ }
};

U_BOOT_DRIVER(gk6323_reset) = {
	.name = "gk6323_reset",
	.id = UCLASS_SYSRESET,
	.of_match = gk6323_reset_ids,
	.ops = &gk6323_reset_ops,
};
