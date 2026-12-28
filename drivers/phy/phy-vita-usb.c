// SPDX-License-Identifier: GPL-2.0-only
/*
 * PlayStation Vita USB Host PHY driver (buses 0, 1, 2).
 *
 * Follows Sony's usbserv.skprx (3.65) host bring-up sequence:
 *   - Pervasive Misc +0x084 + bus*4 = 0 (host mode)
 *   - Pervasive Misc +0x17C bits [2*bus+1:2*bus] = 0 (power on)
 *   - Pervasive Reset/Gate +0x090 + bus*4: assert/gate off 0xB, then
 *     enable/release 0x9 (host + PHY; device bit 1 stays in reset)
 *   - Wait for Pervasive2 +0xF30 bit bus (PHY ready)
 *   - Optional Syscon VBUS enable: 0x0889 (bus 0), 0x089C (bus 2 DevKit/1000),
 *     0x08C5 (bus 2 PS TV / Dolce)
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/vita-syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/soc/sony/vita-usb.h>
#include <linux/spi/spi.h>
#include <linux/spinlock.h>

DEFINE_SPINLOCK(vita_usb_perv_lock);
EXPORT_SYMBOL_GPL(vita_usb_perv_lock);

#define VITA_USB_BUSES		3

#define PERV_MISC_USB_MODE(b)	(0x084 + (b) * 4)
#define PERV_MISC_USB_PWR	0x17c
#define PERV_USB_CTL(b)		(0x090 + (b) * 4)
#define PERV2_PHY_READY		0xf30

#define USB_BIT_HOST		BIT(0)
#define USB_BIT_DEV		BIT(1)
#define USB_BIT_PHY		BIT(3)
#define USB_MASK_ALL		(USB_BIT_HOST | USB_BIT_DEV | USB_BIT_PHY)
#define USB_MASK_HOST		(USB_BIT_HOST | USB_BIT_PHY)

#define SYSCON_CMD_ACC_POWER		0x0889
#define SYSCON_CMD_DEVKIT_USB_POWER	0x089c
#define SYSCON_CMD_DOLCE_USB_POWER	0x08c5

struct vita_usb_phy_ctrl;

struct vita_usb_phy_port {
	struct phy *phy;
	struct vita_usb_phy_ctrl *ctrl;
	unsigned int bus;
};

struct vita_usb_phy_ctrl {
	struct device *dev;
	void __iomem *misc;
	void __iomem *rst;
	void __iomem *gate;
	void __iomem *p2;
	struct vita_syscon *syscon;
	struct gpio_desc *bus2_en;
	spinlock_t lock;
	u32 powered_mask;
	struct vita_usb_phy_port ports[VITA_USB_BUSES];
};

static void __iomem *map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static void vita_usb_vbus(struct vita_usb_phy_ctrl *c, unsigned int bus, bool on)
{
	u32 hw;

	if (!c->syscon)
		return;
	hw = c->syscon->hardware_info & 0xff0000u;
	if (bus == 0) {
		c->syscon->short_command_write(c->syscon, SYSCON_CMD_ACC_POWER, on ? 1 : 0, 2);
	} else if (bus == 2) {
		u16 cmd = (c->syscon->hardware_flags[0] & 0x08) ?
			  SYSCON_CMD_DOLCE_USB_POWER :
			  (hw <= 0x600000u ? SYSCON_CMD_DEVKIT_USB_POWER : 0);
		if (cmd)
			c->syscon->short_command_write(c->syscon, cmd, on ? 1 : 0, 2);
	}
}

static int vita_usb_phy_hw_on(struct vita_usb_phy_ctrl *c, unsigned int b)
{
	unsigned long flags;
	u32 v;
	int ret;

	if (b == 2) {
		vita_usb_vbus(c, b, true);
		if (c->bus2_en)
			gpiod_set_value_cansleep(c->bus2_en, 1);
	}

	spin_lock_irqsave(&vita_usb_perv_lock, flags);
	writel(readl(c->rst + PERV_USB_CTL(b)) | USB_BIT_PHY, c->rst + PERV_USB_CTL(b));
	writel(readl(c->misc + PERV_MISC_USB_PWR) & ~(3u << (b * 2)),
	       c->misc + PERV_MISC_USB_PWR);
	writel(readl(c->rst + PERV_USB_CTL(b)) | USB_MASK_ALL, c->rst + PERV_USB_CTL(b));
	writel(readl(c->gate + PERV_USB_CTL(b)) & ~USB_MASK_ALL, c->gate + PERV_USB_CTL(b));
	writel(0, c->misc + PERV_MISC_USB_MODE(b)); /* host mode */
	writel(readl(c->gate + PERV_USB_CTL(b)) | USB_MASK_HOST, c->gate + PERV_USB_CTL(b));
	writel(readl(c->rst + PERV_USB_CTL(b)) & ~USB_MASK_HOST, c->rst + PERV_USB_CTL(b));
	readl(c->rst + PERV_USB_CTL(b));
	spin_unlock_irqrestore(&vita_usb_perv_lock, flags);

	ret = readl_poll_timeout(c->p2 + PERV2_PHY_READY, v, v & BIT(b), 1000, 200000);
	if (ret) {
		if (b == 2) {
			if (c->bus2_en)
				gpiod_set_value_cansleep(c->bus2_en, 0);
			vita_usb_vbus(c, b, false);
		}
		dev_err(c->dev, "USB%u host PHY ready timeout (p2=%#x)\n", b, v);
		return ret;
	}
	if (b != 2)
		vita_usb_vbus(c, b, true);
	dev_info(c->dev, "USB%u host PHY up\n", b);
	return 0;
}

static void vita_usb_phy_hw_off(struct vita_usb_phy_ctrl *c, unsigned int b)
{
	unsigned long flags;

	if (b == 2 && c->bus2_en)
		gpiod_set_value_cansleep(c->bus2_en, 0);
	vita_usb_vbus(c, b, false);
	spin_lock_irqsave(&vita_usb_perv_lock, flags);
	writel(readl(c->rst + PERV_USB_CTL(b)) | USB_MASK_HOST, c->rst + PERV_USB_CTL(b));
	writel(readl(c->gate + PERV_USB_CTL(b)) & ~USB_MASK_HOST, c->gate + PERV_USB_CTL(b));
	spin_unlock_irqrestore(&vita_usb_perv_lock, flags);
}

static int vita_usb_phy_power_on(struct phy *phy)
{
	struct vita_usb_phy_port *p = phy_get_drvdata(phy);
	struct vita_usb_phy_ctrl *c = p->ctrl;
	unsigned long flags;
	int ret = vita_usb_phy_hw_on(c, p->bus);

	if (!ret) {
		spin_lock_irqsave(&c->lock, flags);
		c->powered_mask |= BIT(p->bus);
		spin_unlock_irqrestore(&c->lock, flags);
	}
	return ret;
}

static int vita_usb_phy_power_off(struct phy *phy)
{
	struct vita_usb_phy_port *p = phy_get_drvdata(phy);
	struct vita_usb_phy_ctrl *c = p->ctrl;
	unsigned long flags;

	spin_lock_irqsave(&c->lock, flags);
	c->powered_mask &= ~BIT(p->bus);
	spin_unlock_irqrestore(&c->lock, flags);
	vita_usb_phy_hw_off(c, p->bus);
	return 0;
}

static const struct phy_ops vita_usb_phy_ops = {
	.power_on = vita_usb_phy_power_on,
	.power_off = vita_usb_phy_power_off,
	.owner = THIS_MODULE,
};

static struct phy *vita_usb_phy_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct vita_usb_phy_ctrl *c = dev_get_drvdata(dev);

	if (args->args_count != 1 || args->args[0] >= VITA_USB_BUSES)
		return ERR_PTR(-EINVAL);
	return c->ports[args->args[0]].phy;
}

static int vita_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct vita_usb_phy_ctrl *c;
	struct phy_provider *prov;
	unsigned int i;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	spin_lock_init(&c->lock);
	platform_set_drvdata(pdev, c);

	c->misc = map_shared(pdev, "misc");
	if (IS_ERR(c->misc))
		return PTR_ERR(c->misc);
	c->rst = map_shared(pdev, "reset");
	if (IS_ERR(c->rst))
		return PTR_ERR(c->rst);
	c->gate = map_shared(pdev, "gate");
	if (IS_ERR(c->gate))
		return PTR_ERR(c->gate);
	c->p2 = map_shared(pdev, "pervasive2");
	if (IS_ERR(c->p2))
		return PTR_ERR(c->p2);

	c->bus2_en = devm_gpiod_get_optional(dev, "bus2-enable", GPIOD_OUT_LOW);
	if (IS_ERR(c->bus2_en))
		return PTR_ERR(c->bus2_en);

	for (i = 0; i < VITA_USB_BUSES; i++) {
		c->ports[i].ctrl = c;
		c->ports[i].bus = i;
		c->ports[i].phy = devm_phy_create(dev, NULL, &vita_usb_phy_ops);
		if (IS_ERR(c->ports[i].phy))
			return PTR_ERR(c->ports[i].phy);
		phy_set_drvdata(c->ports[i].phy, &c->ports[i]);
	}

	np = of_parse_phandle(dev->of_node, "sony,syscon", 0);
	if (np) {
		struct device *sdev = bus_find_device(&spi_bus_type, NULL, np,
						      device_match_of_node);
		of_node_put(np);
		if (!sdev)
			return -EPROBE_DEFER;
		c->syscon = dev_get_drvdata(sdev);
		if (!c->syscon) {
			put_device(sdev);
			return -EPROBE_DEFER;
		}
		device_link_add(dev, sdev, DL_FLAG_AUTOREMOVE_CONSUMER);
		put_device(sdev);
	}

	prov = devm_of_phy_provider_register(dev, vita_usb_phy_xlate);
	return PTR_ERR_OR_ZERO(prov);
}

static int vita_usb_phy_suspend(struct device *dev)
{
	struct vita_usb_phy_ctrl *c = dev_get_drvdata(dev);
	unsigned long flags;
	u32 mask;
	unsigned int b;

	spin_lock_irqsave(&c->lock, flags);
	mask = c->powered_mask;
	spin_unlock_irqrestore(&c->lock, flags);

	for (b = 0; b < VITA_USB_BUSES; b++) {
		if (mask & BIT(b))
			vita_usb_phy_hw_off(c, b);
	}
	return 0;
}

static int vita_usb_phy_resume(struct device *dev)
{
	struct vita_usb_phy_ctrl *c = dev_get_drvdata(dev);
	unsigned long flags;
	u32 mask;
	unsigned int b;
	int ret = 0;

	spin_lock_irqsave(&c->lock, flags);
	mask = c->powered_mask;
	spin_unlock_irqrestore(&c->lock, flags);

	for (b = 0; b < VITA_USB_BUSES; b++) {
		if (mask & BIT(b)) {
			int err = vita_usb_phy_hw_on(c, b);
			if (err && !ret)
				ret = err;
		}
	}
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_usb_phy_pm_ops,
				vita_usb_phy_suspend, vita_usb_phy_resume);

static const struct of_device_id vita_usb_phy_of_match[] = {
	{ .compatible = "sony,vita-usb-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_usb_phy_of_match);

static struct platform_driver vita_usb_phy_driver = {
	.driver = {
		.name = "vita-usb-phy",
		.of_match_table = vita_usb_phy_of_match,
		.pm = pm_sleep_ptr(&vita_usb_phy_pm_ops),
	},
	.probe = vita_usb_phy_probe,
};
module_platform_driver(vita_usb_phy_driver);

MODULE_DESCRIPTION("PlayStation Vita USB Host PHY driver");
MODULE_LICENSE("GPL");
