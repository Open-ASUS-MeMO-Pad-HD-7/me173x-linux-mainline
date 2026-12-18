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
 *  - No writes to GPT6 whatsoever: stopping/resetting GPT6 hangs
 *    the boot after logger init in every variant tried
 *    (9361ef72a, 17e1e9ad2+d7f85519d, fb2cbad59).  The syscnt must
 *    keep running (SPM/clocksource timebase); its IRQ is already
 *    masked by the SPM regulator probe.
 *
 * The SPM PCM sleep timer is disarmed here (clear CON1.TIMER_EN
 * with the config key, restore the 0xffffffff sentinel, once at
 * probe): the sentinel is only safe while the vendor dormant
 * driver reprograms it on every idle entry, and we never enter
 * dormant.  That alone (63df7afd5) still died at ~330 s, so the
 * trigger is the wrap of GPT4 itself, the freerun counter the
 * bootloader started and the SPM compare snoops.  GPT4 - and
 * only GPT4 - is therefore put through the exact stock
 * __gpt_reset() sequence (stop, mask+ack its IRQ, CLK=0, clear
 * counter while stopped, CMP=0) and restarted freerun from zero
 * with CMP=0xffffffff and its IRQ masked.  GPT6 syscnt is never
 * touched: stopping it is what hung the boot in 9361ef72a /
 * d7f85519d / fb2cbad59.  No workqueue, GPT driver disabled in DT
 * (arch timer tick, arch counter clocksource/sched_clock).
 */
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sizes.h>

#define ME173X_GPT_BASE		0x10008000
#define ME173X_GPT_IRQ_EN	0x00
#define ME173X_GPT_IRQ_ACK	0x08
#define ME173X_GPT4_CTRL	(0x10 * 4)
#define ME173X_GPT4_CLK	(0x04 + 0x10 * 4)
#define ME173X_GPT4_CNT	(0x08 + 0x10 * 4)
#define ME173X_GPT4_CMP	(0x0c + 0x10 * 4)
#define ME173X_GPT_CTRL_CLEAR	BIT(1)
#define ME173X_GPT_CTRL_ENABLE	BIT(0)
#define ME173X_GPT_OP_FREERUN	(3 << 4)
#define ME173X_GPT4_IRQ_BIT	BIT(3)

#define ME173X_SPM_BASE		0x10006000
#define ME173X_SPM_PCM_CON1	0x314
#define ME173X_SPM_PCM_TIMER_VAL 0x35c
#define ME173X_SPM_PROJECT_CODE	0x0b16
#define ME173X_SPM_CON1_CFG_KEY	(ME173X_SPM_PROJECT_CODE << 16)
#define ME173X_SPM_CON1_TIMER_EN BIT(5)

struct me173x_dormant {
	struct device *dev;
	void __iomem *gpt;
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

	d->gpt = devm_ioremap(dev, ME173X_GPT_BASE, SZ_4K);
	if (!d->gpt)
		return -ENOMEM;
	d->spm = devm_ioremap(dev, ME173X_SPM_BASE, SZ_4K);
	if (!d->spm)
		return -ENOMEM;

	dev_info(dev, "inherited GPT4 CTRL=0x%08x CNT=0x%08x CMP=0x%08x IRQ_EN=0x%08x\n",
		 readl(d->gpt + ME173X_GPT4_CTRL),
		 readl(d->gpt + ME173X_GPT4_CNT),
		 readl(d->gpt + ME173X_GPT4_CMP),
		 readl(d->gpt + ME173X_GPT_IRQ_EN));

	/* GPT4 only: exact stock __gpt_reset(), then restart
	 * freerun from zero with CMP at max, IRQ masked.  GPT6
	 * syscnt is not touched at all (stopping it hangs boot).
	 */
	{
		u32 irq_en = readl(d->gpt + ME173X_GPT_IRQ_EN);

		writel(0, d->gpt + ME173X_GPT4_CTRL);
		writel(irq_en & ~ME173X_GPT4_IRQ_BIT,
		       d->gpt + ME173X_GPT_IRQ_EN);
		writel(ME173X_GPT4_IRQ_BIT, d->gpt + ME173X_GPT_IRQ_ACK);
		writel(0, d->gpt + ME173X_GPT4_CLK);
		writel(ME173X_GPT_CTRL_CLEAR, d->gpt + ME173X_GPT4_CTRL);
		readl(d->gpt + ME173X_GPT4_CTRL);
		writel(0, d->gpt + ME173X_GPT4_CMP);
		writel(0xffffffffU, d->gpt + ME173X_GPT4_CMP);
		writel(ME173X_GPT_OP_FREERUN | ME173X_GPT_CTRL_ENABLE,
		       d->gpt + ME173X_GPT4_CTRL);
		readl(d->gpt + ME173X_GPT4_CTRL);
		dev_info(dev, "GPT4 reset+restarted freerun: CTRL=0x%08x CNT=0x%08x IRQ_EN=0x%08x\n",
			 readl(d->gpt + ME173X_GPT4_CTRL),
			 readl(d->gpt + ME173X_GPT4_CNT),
			 readl(d->gpt + ME173X_GPT_IRQ_EN));
	}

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

	dev_info(dev, "SPM PCM timer disarmed: PCM_CON1=0x%08x TIMER_VAL=0x%08x (GPT6 untouched)\n",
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
