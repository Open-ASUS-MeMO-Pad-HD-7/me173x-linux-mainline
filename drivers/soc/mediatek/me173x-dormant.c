// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-dormant - one-time disarm of bootloader-armed GPT/SPM timers.
 *
 * Base: last known-booting configuration (4050ad8f5).  The periodic
 * 30 s GPT-counter clearing worker of that version is removed: it
 * jumped the running counters under the SPM compare and caused
 * tick-aligned stalls, and the machine still died at ~330 s.
 *
 * The bootloader (LK/UEFI) leaves GPT4 (0x40) and GPT6 (0x60) in
 * freerun at 13 MHz; their 32-bit counters wrap ~330 s after the
 * bootloader started them, and the SPM PCM timer compare left at
 * 0xffffffff is stale.  We have no dormant idle path to reprogram
 * them per entry like stock, so disarm them once, exactly with the
 * stock __gpt_reset() sequence (stop, mask+ack IRQ, CLK=0, clear
 * counter while stopped, CMP=0):
 *
 *  - GPT6 (syscnt): reset and left stopped.  Mainline never reads
 *    it; the arch counter covers the role.
 *  - GPT4: reset, then restarted freerun from zero with
 *    CMP=0xffffffff and its IRQ masked.  GPT4 is the counter the
 *    bootloader/UEFI uses as uptime (GPT4_DAT) and the one left
 *    running for us; keep it running from a known zero instead of
 *    wrapping mid-boot under a stale compare.  Its IRQ stays
 *    masked (the SPM regulator also masks all GPT IRQs at probe).
 *  - SPM PCM timer: clear the TIMER_EN bit in CON1 (with the
 *    config key) and restore the 0xffffffff sentinel.
 *
 * The GPT driver stays disabled in DT (arch timer is the tick,
 * arch counter is sched_clock/clocksource), no periodic work, no
 * further GPT/SPM timer programming after probe.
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
#define ME173X_GPT_CTRL(ch)	(0x10 * (ch))
#define ME173X_GPT_CLK(ch)	(0x04 + 0x10 * (ch))
#define ME173X_GPT_CNT(ch)	(0x08 + 0x10 * (ch))
#define ME173X_GPT_CMP(ch)	(0x0c + 0x10 * (ch))
#define ME173X_GPT6_CMPH	(0x10 * 6 + 0x1c)
#define ME173X_GPT_CTRL_CLEAR	BIT(1)
#define ME173X_GPT_CTRL_ENABLE	BIT(0)
#define ME173X_GPT_OP_FREERUN	(3 << 4)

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

/* Stock __gpt_reset() for one channel. */
static void me173x_gpt_reset(void __iomem *gpt, unsigned int ch)
{
	u32 irq_en = readl(gpt + ME173X_GPT_IRQ_EN);

	writel(0, gpt + ME173X_GPT_CTRL(ch));
	writel(irq_en & ~(1U << (ch - 1)), gpt + ME173X_GPT_IRQ_EN);
	writel(1U << (ch - 1), gpt + ME173X_GPT_IRQ_ACK);
	writel(0, gpt + ME173X_GPT_CLK(ch));
	writel(ME173X_GPT_CTRL_CLEAR, gpt + ME173X_GPT_CTRL(ch));
	readl(gpt + ME173X_GPT_CTRL(ch));
	writel(0, gpt + ME173X_GPT_CMP(ch));
	if (ch == 6)
		writel(0, gpt + ME173X_GPT6_CMPH);
}

static int me173x_dormant_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct me173x_dormant *d;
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

	dev_info(dev, "inherited GPT4 CTRL=0x%08x CNT=0x%08x CMP=0x%08x; GPT6 CTRL=0x%08x CNT=0x%08x CMP=0x%08x; IRQ_EN=0x%08x\n",
		 readl(d->gpt + ME173X_GPT_CTRL(4)),
		 readl(d->gpt + ME173X_GPT_CNT(4)),
		 readl(d->gpt + ME173X_GPT_CMP(4)),
		 readl(d->gpt + ME173X_GPT_CTRL(6)),
		 readl(d->gpt + ME173X_GPT_CNT(6)),
		 readl(d->gpt + ME173X_GPT_CMP(6)),
		 readl(d->gpt + ME173X_GPT_IRQ_EN));

	/* GPT6 syscnt: reset and leave stopped. */
	me173x_gpt_reset(d->gpt, 6);

	/* GPT4: reset, then restart freerun from zero (CMP at max,
	 * IRQ masked) so the counter the bootloader left for uptime
	 * keeps running from a known state.
	 */
	me173x_gpt_reset(d->gpt, 4);
	writel(0xffffffffU, d->gpt + ME173X_GPT_CMP(4));
	writel(ME173X_GPT_OP_FREERUN | ME173X_GPT_CTRL_ENABLE,
	       d->gpt + ME173X_GPT_CTRL(4));
	readl(d->gpt + ME173X_GPT_CTRL(4));

	/* Disarm the inherited SPM PCM sleep timer once. */
	con1 = readl(d->spm + ME173X_SPM_PCM_CON1);
	writel(ME173X_SPM_CON1_CFG_KEY |
	       (con1 & ~ME173X_SPM_CON1_TIMER_EN),
	       d->spm + ME173X_SPM_PCM_CON1);
	readl(d->spm + ME173X_SPM_PCM_CON1);
	writel(0xffffffffU, d->spm + ME173X_SPM_PCM_TIMER_VAL);
	readl(d->spm + ME173X_SPM_PCM_TIMER_VAL);

	dev_info(dev, "owned GPT4 CTRL=0x%08x CNT=0x%08x; GPT6 CTRL=0x%08x CNT=0x%08x; IRQ_EN=0x%08x; SPM PCM_CON1=0x%08x TIMER_VAL=0x%08x\n",
		 readl(d->gpt + ME173X_GPT_CTRL(4)),
		 readl(d->gpt + ME173X_GPT_CNT(4)),
		 readl(d->gpt + ME173X_GPT_CTRL(6)),
		 readl(d->gpt + ME173X_GPT_CNT(6)),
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

MODULE_DESCRIPTION("ME173X one-time disarm of bootloader GPT/SPM timers");
MODULE_LICENSE("GPL");
