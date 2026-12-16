// SPDX-License-Identifier: GPL-2.0-only
/*
 * ME173X PMIC wrap (PWRAP) access for the MT6320 PMIC on MT6589-family
 * SoCs.  Mainline mtk-pmic-wrap has no MT6589/MT6320 support, so this is
 * a minimal WACS2-only driver: single-register read/write transactions
 * over the AP-side PMIC_WRAP block.  The wrap FSM is already brought up
 * by the bootloader, so no init sequence is re-run here.
 *
 * Currently used to export the PMIC RTC 32K clock on the GPS/combo
 * RTC_GPIO output, which the MT6628 combo chip needs before its ROM
 * boots and the SDIO function answers.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/me173x-pwrap.h>

/* PMIC_WRAP AP-side registers (relative to the mapped base). */
#define ME173X_WRAP_WACS2_CMD		0xa4
#define ME173X_WRAP_WACS2_RDATA		0xa8
#define ME173X_WRAP_WACS2_VLDCLR	0xac

/* WACS2_RDATA fields */
#define ME173X_WACS_FSM(x)		(((x) >> 16) & 0x7)
#define ME173X_WACS_FSM_IDLE		0x00
#define ME173X_WACS_FSM_WFVLDCLR	0x06
#define ME173X_WACS_INIT_DONE		BIT(21)
#define ME173X_WACS_RDATA(x)		((x) & 0xffff)

/* MT6320 RTC registers (PMIC-internal addresses). */
#define ME173X_RTC_BBPU			0xe000
#define ME173X_RTC_BBPU_CBUSY		BIT(6)
#define ME173X_RTC_PDN1			0xe02c
#define ME173X_RTC_WRTGR		0xe03c
#define ME173X_RTC_CON			0xe03e
#define ME173X_RTC_CON_F32KOB		BIT(5)	/* 0: RTC_GPIO exports 32K */
#define ME173X_RTC_PDN1_USER_MASK	0xff00
#define ME173X_RTC_USER_GPS		9

#define ME173X_WRAP_TIMEOUT_US		10000

struct me173x_pwrap {
	void __iomem *base;
	struct mutex lock;
};

static struct me173x_pwrap *me173x_pwrap_dev;

static int me173x_pwrap_wait_idle(struct me173x_pwrap *wrap)
{
	unsigned int waited = 0;

	while (waited < ME173X_WRAP_TIMEOUT_US) {
		u32 reg = readl(wrap->base + ME173X_WRAP_WACS2_RDATA);
		u32 fsm = ME173X_WACS_FSM(reg);

		if (!(reg & ME173X_WACS_INIT_DONE))
			return -ENODEV;
		if (fsm == ME173X_WACS_FSM_IDLE)
			return 0;
		if (fsm == ME173X_WACS_FSM_WFVLDCLR)
			writel(1, wrap->base + ME173X_WRAP_WACS2_VLDCLR);
		udelay(10);
		waited += 10;
	}
	return -ETIMEDOUT;
}

int me173x_pwrap_read(u32 addr, u32 *data)
{
	struct me173x_pwrap *wrap = me173x_pwrap_dev;
	unsigned int waited = 0;
	int ret;

	if (!wrap)
		return -ENODEV;

	mutex_lock(&wrap->lock);
	ret = me173x_pwrap_wait_idle(wrap);
	if (ret)
		goto out;

	writel((addr >> 1) << 16, wrap->base + ME173X_WRAP_WACS2_CMD);
	while (waited < ME173X_WRAP_TIMEOUT_US) {
		u32 reg = readl(wrap->base + ME173X_WRAP_WACS2_RDATA);

		if (ME173X_WACS_FSM(reg) == ME173X_WACS_FSM_WFVLDCLR) {
			*data = ME173X_WACS_RDATA(reg);
			writel(1, wrap->base + ME173X_WRAP_WACS2_VLDCLR);
			ret = 0;
			goto out;
		}
		udelay(10);
		waited += 10;
	}
	ret = -ETIMEDOUT;
out:
	mutex_unlock(&wrap->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(me173x_pwrap_read);

int me173x_pwrap_write(u32 addr, u32 data)
{
	struct me173x_pwrap *wrap = me173x_pwrap_dev;
	int ret;

	if (!wrap)
		return -ENODEV;

	mutex_lock(&wrap->lock);
	ret = me173x_pwrap_wait_idle(wrap);
	if (!ret)
		writel(BIT(31) | ((addr >> 1) << 16) | (data & 0xffff),
		       wrap->base + ME173X_WRAP_WACS2_CMD);
	mutex_unlock(&wrap->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(me173x_pwrap_write);

bool me173x_pwrap_ready(void)
{
	return me173x_pwrap_dev != NULL;
}
EXPORT_SYMBOL_GPL(me173x_pwrap_ready);

static int me173x_rtc_write_trigger(void)
{
	unsigned int waited = 0;
	u32 bbpu;
	int ret;

	ret = me173x_pwrap_write(ME173X_RTC_WRTGR, 1);
	if (ret)
		return ret;
	while (waited < ME173X_WRAP_TIMEOUT_US) {
		ret = me173x_pwrap_read(ME173X_RTC_BBPU, &bbpu);
		if (ret)
			return ret;
		if (!(bbpu & ME173X_RTC_BBPU_CBUSY))
			return 0;
		udelay(10);
		waited += 10;
	}
	return -ETIMEDOUT;
}

/*
 * Export 32K on the PMIC RTC_GPIO pin used by the combo chip
 * (user GPS): clear the F32KOB block bit for the first user, then
 * set this user's PDN1 bit.  Mirrors rtc_gpio_enable_32k(RTC_GPIO_USER_GPS).
 */
int me173x_pwrap_rtc_export_32k_gps(void)
{
	u32 pdn1, con;
	int ret;

	ret = me173x_pwrap_read(ME173X_RTC_PDN1, &pdn1);
	if (ret)
		return ret;

	pr_err("me173x-pwrap: RTC_PDN1=0x%x (gps bit %s)\n", pdn1,
	       (pdn1 & BIT(ME173X_RTC_USER_GPS)) ? "set" : "clear");

	if (!(pdn1 & ME173X_RTC_PDN1_USER_MASK)) {
		ret = me173x_pwrap_read(ME173X_RTC_CON, &con);
		if (ret)
			return ret;
		con &= ~ME173X_RTC_CON_F32KOB;
		ret = me173x_pwrap_write(ME173X_RTC_CON, con);
		if (ret)
			return ret;
		ret = me173x_rtc_write_trigger();
		if (ret)
			return ret;
	}

	pdn1 |= BIT(ME173X_RTC_USER_GPS);
	ret = me173x_pwrap_write(ME173X_RTC_PDN1, pdn1);
	if (ret)
		return ret;
	ret = me173x_rtc_write_trigger();
	if (!ret)
		pr_err("me173x-pwrap: RTC 32K exported to GPS/combo (PDN1=0x%x)\n",
		       pdn1);
	return ret;
}
EXPORT_SYMBOL_GPL(me173x_pwrap_rtc_export_32k_gps);

static int me173x_pwrap_probe(struct platform_device *pdev)
{
	struct me173x_pwrap *wrap;
	struct resource *res;

	wrap = devm_kzalloc(&pdev->dev, sizeof(*wrap), GFP_KERNEL);
	if (!wrap)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	wrap->base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(wrap->base))
		return PTR_ERR(wrap->base);

	mutex_init(&wrap->lock);
	platform_set_drvdata(pdev, wrap);
	me173x_pwrap_dev = wrap;

	dev_info(&pdev->dev, "PMIC wrap ready (WACS2, MT6320)\n");
	return 0;
}

static void me173x_pwrap_remove(struct platform_device *pdev)
{
	me173x_pwrap_dev = NULL;
}

static const struct of_device_id me173x_pwrap_of_match[] = {
	{ .compatible = "mediatek,mt8125-pwrap" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_pwrap_of_match);

static struct platform_driver me173x_pwrap_driver = {
	.probe = me173x_pwrap_probe,
	.remove = me173x_pwrap_remove,
	.driver = {
		.name = "me173x-pwrap",
		.of_match_table = me173x_pwrap_of_match,
	},
};
module_platform_driver(me173x_pwrap_driver);

MODULE_DESCRIPTION("ME173X PMIC wrap (MT6320 PWRAP WACS2) driver");
MODULE_LICENSE("GPL");
