// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-dormant - observation only.
 *
 * History: periodic GPT/SPM timer reprogramming from here fought
 * the hardware and lost in every variant (all still died at the
 * ~330 s SPM timer wrap, and the EST-based variants panicked in
 * probe uevent).  Stock cooperation is different: the kernel
 * programs the SPM wake timer on every dormant entry and cleans
 * the timer event after wake (spm_clean_after_wakeup); the SPM
 * IRQ handler just clears ISR status.  Mainline has no dormant
 * entry path to program per-entry deadlines, so instead the SPM
 * regulator now owns the cooperative side: stock PCM reset at
 * probe plus an SPI112 handler that logs the wake status and
 * cleans the timer event (TIMER_EN off, ISR status cleared)
 * whenever the hardware fires it.
 *
 * This driver therefore only logs the inherited SPM/GPT state
 * at boot and never writes any timer register.  GPT4/GPT6 wraps
 * are proven innocent (passed alive at uptime 319.8 s in
 * 305d116ff); GPT6 must never be stopped (boot hangs); the GPT
 * driver stays disabled in DT (arch timer/counter timekeeping).
 */
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sizes.h>

#define ME173X_SPM_BASE		0x10006000
#define ME173X_SPM_PCM_CON1	0x314
#define ME173X_SPM_PCM_TIMER_VAL 0x35c
#define ME173X_SPM_PCM_TIMER_OUT 0x360

struct me173x_dormant {
	struct device *dev;
	void __iomem *spm;
};

static int me173x_dormant_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct me173x_dormant *d;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;

	d->spm = devm_ioremap(dev, ME173X_SPM_BASE, SZ_4K);
	if (!d->spm)
		return -ENOMEM;

	dev_info(dev, "inherited SPM PCM_CON1=0x%08x TIMER_VAL=0x%08x TIMER_OUT=0x%08x; observing only, SPM IRQ handler owns cleanup\n",
		 readl(d->spm + ME173X_SPM_PCM_CON1),
		 readl(d->spm + ME173X_SPM_PCM_TIMER_VAL),
		 readl(d->spm + ME173X_SPM_PCM_TIMER_OUT));

	platform_set_drvdata(pdev, d);
	return 0;
}

static const struct of_device_id me173x_dormant_of_match[] = {
	{ .compatible = "me173x,dormant" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_dormant_of_match);

static struct platform_driver me173x_dormant_driver = {
	.probe = me173x_dormant_probe,
	.driver = {
		.name = "me173x-dormant",
		.of_match_table = me173x_dormant_of_match,
	},
};
builtin_platform_driver(me173x_dormant_driver);

MODULE_DESCRIPTION("ME173X SPM state observation (cooperative cleanup in SPM regulator)");
MODULE_LICENSE("GPL");
