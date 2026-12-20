// SPDX-License-Identifier: GPL-2.0+
/* Shared GK6323V100C UTMI PHY and EHCI/OHCI reset domain. */
#include <dm.h>
#include <generic-phy.h>
#include <asm/io.h>
#include <linux/delay.h>

#define HOST_RESET	GENMASK(17, 12)
#define HOST_GATES	GENMASK(7, 0)
#define HOST_STOP	(BIT(0) | GENMASK(6, 3))
#define PHY_RESET	GENMASK(10, 8)
#define PHY_POR		(BIT(4) | BIT(6))
#define PHY_REF		(BIT(0) | BIT(2))
#define PHY_TEST	GENMASK(16, 15)

struct gk6323_usb {
	void __iomem *port[3];
	void __iomem *ctrl;
	void __iomem *peri;
};

static int gk6323_power_on(struct phy *phy)
{
	struct gk6323_usb *usb = dev_get_priv(phy->dev);
	void __iomem *clk = usb->ctrl + 4;
	int i;

	setbits_le32(usb->ctrl, HOST_RESET);
	udelay(400);
	setbits_le32(clk, PHY_POR | PHY_RESET);
	udelay(400);
	clrbits_le32(usb->peri, BIT(9) | BIT(0));
	udelay(200);
	setbits_le32(clk, PHY_REF);
	udelay(600);
	clrbits_le32(clk, PHY_TEST);
	udelay(200);
	clrbits_le32(clk, PHY_POR);
	udelay(1000);

	for (i = 0; i < ARRAY_SIZE(usb->port); i++) {
		setbits_le32(usb->port[i] + 0x14, GENMASK(1, 0));
		udelay(40);
	}

	for (i = 0; i < ARRAY_SIZE(usb->port); i++) {
		void __iomem *port = usb->port[i];

		clrsetbits_le32(port, GENMASK(3, 0), 0xb);
		clrsetbits_le32(port + 8, GENMASK(18, 16), 6 << 16);
		clrsetbits_le32(port, GENMASK(11, 8), 4 << 8);
		clrsetbits_le32(port + 0x10, GENMASK(6, 4), 5 << 4);
		setbits_le32(port, BIT(5));
		setbits_le32(port + 8, BIT(20));
		setbits_le32(port + 8, BIT(21));
	}

	clrbits_le32(clk, PHY_RESET);
	mdelay(4);
	setbits_le32(usb->ctrl, HOST_GATES);
	udelay(400);
	clrbits_le32(usb->ctrl, HOST_RESET);
	udelay(400);

	return 0;
}

static int gk6323_power_off(struct phy *phy)
{
	struct gk6323_usb *usb = dev_get_priv(phy->dev);

	clrbits_le32(usb->ctrl, HOST_STOP);
	udelay(400);
	setbits_le32(usb->ctrl + 4, PHY_POR | PHY_RESET);
	udelay(200);

	return 0;
}

static int gk6323_usb_probe(struct udevice *dev)
{
	struct gk6323_usb *usb = dev_get_priv(dev);
	int i;

	for (i = 0; i < ARRAY_SIZE(usb->port); i++) {
		usb->port[i] = dev_read_addr_index_ptr(dev, i);
		if (!usb->port[i])
			return -EINVAL;
	}
	usb->ctrl = dev_read_addr_index_ptr(dev, 3);
	usb->peri = dev_read_addr_index_ptr(dev, 4);

	return usb->ctrl && usb->peri ? 0 : -EINVAL;
}

static const struct phy_ops gk6323_usb_ops = {
	.power_on = gk6323_power_on,
	.power_off = gk6323_power_off,
};

static const struct udevice_id gk6323_usb_ids[] = {
	{ .compatible = "goke,gk6323v100c-usb2-phy" },
	{ }
};

U_BOOT_DRIVER(gk6323_usb) = {
	.name = "gk6323_usb",
	.id = UCLASS_PHY,
	.of_match = gk6323_usb_ids,
	.ops = &gk6323_usb_ops,
	.probe = gk6323_usb_probe,
	.priv_auto = sizeof(struct gk6323_usb),
};
