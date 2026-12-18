// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-dormant - one-time disarm of the bootloader SPM sleep timer.
 *
 * Base: last known-booting configuration (4050ad8f5).  Two things
 * from the failed experiments are deliberately NOT done here:
 *
 *  - No periodic GPT counter clearing (4050ad8f5 worker): it jumped
 *    the running counters every 30 s, caused tick-aligned stalls,
 *    and the machine still died at ~330 s.
 *  - No GPT register writes at all: stopping/resetting GPT6 (and
 *    GPT4) hangs the boot after logger init in every variant tried
 *    (9361ef72a, 17e1e9ad2+d7f85519d, fb2cbad59).  Whatever consumes
 *    the bootloader-started GPT counters (SPM PCM timer compare
 *    source and/or sampler syscnt) must keep them running; their
 *    IRQs are already masked by the SPM regulator probe.
 *
 * The only bootloader-armed thing disarmed here is the SPM PCM
 * sleep timer: the bootloader leaves PCM_TIMER_VAL at the
 * 0xffffffff sentinel, which is only safe while the vendor dormant
 * driver reprograms it on every idle entry.  We never enter
 * dormant, so clear CON1.TIMER_EN (with the config key) and
 * restore the sentinel, once, at probe.  No workqueue, no GPT
 * writes, nothing else touched.  GPT driver stays disabled in DT
 * (arch timer tick, arch counter clocksource/sched_clock).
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
#define ME173X_SPM_PROJECT_CODE	0x0b16
#define ME173X_SPM_CON1_CFG_KEY	(ME173X_SPM_PROJECT_CODE << 16)
#define ME173X_SPM_CON1_TIMER_EN BIT(5)

struct me173x_dormant {
	struct device *dev;
	void __iomem *spm;
};

static int me173x_dormant_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct me173x_dormant *d;
	u32 con1;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;

	d->spm = devm_ioremap(dev, ME173X_SPM_BASE, SZ_4K);
	if (!d->spm)
		return -ENOMEM;

	dev_info(dev, "inherited SPM PCM_CON1=0x%08x TIMER_VAL=0x%08x\n",
		 readl(d->spm + ME173X_SPM_PCM_CON1),
		 readl(d->spm + ME173X_SPM_PCM_TIMER_VAL));

	con1 = readl(d->spm + ME173X_SPM_PCM_CON1);
	writel(ME173X_SPM_CON1_CFG_KEY |
	       (con1 & ~ME173X_SPM_CON1_TIMER_EN),
	       d->spm + ME173X_SPM_PCM_CON1);
	readl(d->spm + ME173X_SPM_PCM_CON1);
	writel(0xffffffffU, d->spm + ME173X_SPM_PCM_TIMER_VAL);
	readl(d->spm + ME173X_SPM_PCM_TIMER_VAL);

	dev_info(dev, "SPM PCM timer disarmed: PCM_CON1=0x%08x TIMER_VAL=0x%08x (GPT counters untouched)\n",
		 readl(d->spm + ME173X_SPM_PCM_CON1),
		 readl(d->spm + ME173X_SPM_PCM_TIMER_VAL));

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

MODULE_DESCRIPTION("ME173X one-time SPM PCM timer disarm");
MODULE_LICENSE("GPL");
