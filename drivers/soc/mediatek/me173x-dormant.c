// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-dormant - SPM PCM timer ownership for ASUS MeMO Pad HD 7.
 *
 * Differential evidence across boots (base 4050ad8f5):
 *  - 63df7afd5 (SPM TIMER_EN cleared once, GPT untouched): died
 *    ~330 s.  The inherited GPT4 wrap at uptime ~319 s passed.
 *  - 1e20dd99b (GPT4 reset+restart once, CMP=max): died ~330.6 s.
 *  - 305d116ff (GPT4 stop-clear-restarted every 30 s, CNT logs
 *    prove it never wraps): still died between uptime 319.8 s
 *    (alive) and the next sample; user-observed freeze at 330 s.
 * Neither GPT4 wrap nor GPT6 wrap (~319 s, passed in 305d116ff)
 * is the trigger.  The remaining 13 MHz 32-bit counter started
 * at boot is the SPM PCM timer counter: the SPM regulator's
 * PCM reset (~0.26 s uptime) releases it, TIMER_VAL is left at
 * the 0xffffffff sentinel, and its compare fires 330.4 s later,
 * gating the cluster (tick dead, KPD wakes one quantum).
 * Clearing CON1.TIMER_EN once in dormant probe (63df7afd5) did
 * not hold - the regulator's PCM reset runs after dormant and
 * the PCM firmware re-arms the timer with the sentinel value.
 *
 * Stock dormant reprograms TIMER_VAL on every idle entry
 * (spm_set_wakeup_event) so the compare is always the programmed
 * near-future deadline, never the wrap.  We have no idle-entry
 * hook, so reprogram periodically.  cfe87a8d3 read PCM_TIMER_OUT
 * for the estimate, but OUT is a wakeup snapshot (reads 0 while
 * AP is awake) and the resulting absolute VAL=780M died at the
 * wrap again (~330 s): equality was missed after the first
 * pass.  Estimate the internal counter from boottime instead
 * (13 MHz since PCM reset; origin error <15 s is absorbed by
 * the 60 s ahead delta) and set TIMER_VAL = est + 60 s ticks,
 * CON1.TIMER_EN with config key - exactly stock
 * spm_set_wakeup_event's register sequence.  The compare then
 * stays ~60 s ahead of the counter forever, wrap or not.
 * GPT registers are never written (GPT6 stop hangs the boot;
 * GPT4/GPT6 wraps are proven innocent).  GPT driver stays
 * disabled in DT; arch timer/counter do all Linux timekeeping.
 */
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#define ME173X_SPM_BASE		0x10006000
#define ME173X_SPM_PCM_CON1	0x314
#define ME173X_SPM_PCM_TIMER_VAL 0x35c
#define ME173X_SPM_PCM_TIMER_OUT 0x360
#define ME173X_SPM_PROJECT_CODE	0x0b16
#define ME173X_SPM_CON1_CFG_KEY	(ME173X_SPM_PROJECT_CODE << 16)
#define ME173X_SPM_CON1_TIMER_EN BIT(5)

#define ME173X_DORMANT_PERIOD_MS	30000
#define ME173X_PCM_AHEAD_TICKS	(60U * 13000000U)

struct me173x_dormant {
	struct device *dev;
	void __iomem *spm;
	struct delayed_work work;
};

static void me173x_spm_program_timer(struct me173x_dormant *d)
{
	u32 out = readl(d->spm + ME173X_SPM_PCM_TIMER_OUT);
	/* Estimate the free-running PCM timer counter (13 MHz
	 * since PCM reset) from boottime; origin error is well
	 * under the 60 s ahead delta.  TIMER_OUT is only a
	 * wakeup snapshot (0 while awake), logged for reference.
	 */
	u32 est = (u32)((ktime_get_boottime_ns() / 1000ULL) * 13ULL);
	u32 val = est + ME173X_PCM_AHEAD_TICKS;
	u32 con1 = readl(d->spm + ME173X_SPM_PCM_CON1);

	writel(val, d->spm + ME173X_SPM_PCM_TIMER_VAL);
	readl(d->spm + ME173X_SPM_PCM_TIMER_VAL);
	writel(ME173X_SPM_CON1_CFG_KEY | con1 | ME173X_SPM_CON1_TIMER_EN,
	       d->spm + ME173X_SPM_PCM_CON1);
	readl(d->spm + ME173X_SPM_PCM_CON1);
	dev_info(d->dev, "PCM timer programmed: OUT=0x%08x EST=0x%08x VAL=0x%08x CON1=0x%08x\n",
		 out, est, val, readl(d->spm + ME173X_SPM_PCM_CON1));
}

static void me173x_dormant_work(struct work_struct *work)
{
	struct me173x_dormant *d = container_of(to_delayed_work(work),
						struct me173x_dormant, work);

	me173x_spm_program_timer(d);
	schedule_delayed_work(&d->work,
			      msecs_to_jiffies(ME173X_DORMANT_PERIOD_MS));
}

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

	dev_info(dev, "inherited SPM PCM_CON1=0x%08x TIMER_VAL=0x%08x TIMER_OUT=0x%08x\n",
		 readl(d->spm + ME173X_SPM_PCM_CON1),
		 readl(d->spm + ME173X_SPM_PCM_TIMER_VAL),
		 readl(d->spm + ME173X_SPM_PCM_TIMER_OUT));

	INIT_DELAYED_WORK(&d->work, me173x_dormant_work);
	me173x_spm_program_timer(d);
	schedule_delayed_work(&d->work,
			      msecs_to_jiffies(ME173X_DORMANT_PERIOD_MS));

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

MODULE_DESCRIPTION("ME173X SPM PCM timer periodic programming");
MODULE_LICENSE("GPL");
