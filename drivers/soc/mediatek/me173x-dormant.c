// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-dormant - take ownership of inherited GPT/SPM idle state.
 *
 * LK/UEFI leaves GPT4 and GPT6 in freerun and GPT IRQ_EN bit 4 set.
 * Their 32-bit counters run at 13 MHz and wrap after ~330 seconds.
 * The mainline port has no vendor MCDI/DPIDLE entry path to manage
 * these inherited timers, so stop all GPT channels once at boot,
 * mask/ack their interrupts and explicitly disable the inherited
 * SPM PCM timer.  No periodic work and no GPT reprogramming after
 * probe: the ordinary ARM arch timer remains the Linux clockevent.
 */
#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sizes.h>

#define ME173X_GPT_BASE		0x10008000
#define ME173X_GPT_IRQ_EN	0x00
#define ME173X_GPT_IRQ_ACK	0x08
#define ME173X_GPT_CTRL(ch)	(0x10 * (ch))
#define ME173X_GPT_CLK(ch)	(0x04 + 0x10 * (ch))
#define ME173X_GPT_CNT(ch)	(0x08 + 0x10 * (ch))
#define ME173X_GPT_CMP(ch)	(0x0c + 0x10 * (ch))
#define ME173X_GPT_CTRL_CLEAR	BIT(1)
#define ME173X_GPT_CHANNELS	6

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
	unsigned int ch;
	u32 con1;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;

	/* Shared register blocks: map without requesting regions. */
	d->gpt = devm_ioremap(dev, ME173X_GPT_BASE, SZ_4K);
	if (!d->gpt)
		return -ENOMEM;
	d->spm = devm_ioremap(dev, ME173X_SPM_BASE, SZ_4K);
	if (!d->spm)
		return -ENOMEM;

	dev_info(dev, "inherited GPT IRQ_EN=0x%08x\n",
		 readl(d->gpt + ME173X_GPT_IRQ_EN));
	for (ch = 1; ch <= ME173X_GPT_CHANNELS; ch++)
		dev_info(dev, "inherited GPT%u CTRL=0x%08x CLK=0x%08x CNT=0x%08x CMP=0x%08x\n",
			 ch, readl(d->gpt + ME173X_GPT_CTRL(ch)),
			 readl(d->gpt + ME173X_GPT_CLK(ch)),
			 readl(d->gpt + ME173X_GPT_CNT(ch)),
			 readl(d->gpt + ME173X_GPT_CMP(ch)));

	/* Mirror the stock __gpt_reset() for every channel, in
	 * order: stop, mask+ack its IRQ, CLK=0, clear counter while
	 * stopped, CMP=0 (and CMPH=0 for the 64-bit GPT6).  The
	 * previous one-shot version wrote CLEAR to still-running
	 * counters (counter jumps to 0 under a pending compare),
	 * which glitched the SPM timer and hung the boot.  Channels
	 * stay stopped afterwards: the arch timer does all Linux
	 * clockevent/clocksource/sched_clock duty, as in stock
	 * after GPT1 is freed for dormant use.
	 */
	for (ch = 1; ch <= ME173X_GPT_CHANNELS; ch++) {
		u32 irq_en = readl(d->gpt + ME173X_GPT_IRQ_EN);

		writel(0, d->gpt + ME173X_GPT_CTRL(ch));
		writel(irq_en & ~(1U << (ch - 1)),
		       d->gpt + ME173X_GPT_IRQ_EN);
		writel(1U << (ch - 1), d->gpt + ME173X_GPT_IRQ_ACK);
		writel(0, d->gpt + ME173X_GPT_CLK(ch));
		writel(ME173X_GPT_CTRL_CLEAR, d->gpt + ME173X_GPT_CTRL(ch));
		readl(d->gpt + ME173X_GPT_CTRL(ch));
		writel(0, d->gpt + ME173X_GPT_CMP(ch));
		if (ch == 6)
			writel(0, d->gpt + ME173X_GPT_CTRL(ch) + 0x1c);
	}
	readl(d->gpt + ME173X_GPT_IRQ_EN);

	/* The 0xffffffff PCM timer value is only the vendor's disabled
	 * sentinel when CON1.PCM_TIMER_EN is clear.  Clear that enable
	 * explicitly, retaining the other firmware/programmed CON1 bits.
	 */
	con1 = readl(d->spm + ME173X_SPM_PCM_CON1);
	writel(ME173X_SPM_CON1_CFG_KEY |
	       (con1 & ~ME173X_SPM_CON1_TIMER_EN),
	       d->spm + ME173X_SPM_PCM_CON1);
	readl(d->spm + ME173X_SPM_PCM_CON1);
	writel(0xffffffffU, d->spm + ME173X_SPM_PCM_TIMER_VAL);
	readl(d->spm + ME173X_SPM_PCM_TIMER_VAL);

	for (ch = 1; ch <= ME173X_GPT_CHANNELS; ch++)
		dev_info(dev, "owned GPT%u CTRL=0x%08x CNT=0x%08x\n",
			 ch, readl(d->gpt + ME173X_GPT_CTRL(ch)),
			 readl(d->gpt + ME173X_GPT_CNT(ch)));
	dev_info(dev, "GPT IRQ_EN=0x%08x SPM PCM_CON1=0x%08x TIMER_VAL=0x%08x; inherited idle timers disarmed\n",
		 readl(d->gpt + ME173X_GPT_IRQ_EN),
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

MODULE_DESCRIPTION("ME173X inherited GPT/SPM idle-state ownership");
MODULE_LICENSE("GPL");
