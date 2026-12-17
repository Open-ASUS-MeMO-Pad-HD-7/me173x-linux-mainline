// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-dormant - SPM sleep-timer ownership for ASUS MeMO Pad HD 7.
 *
 * The bootloader leaves SPM_PCM_TIMER_VAL at 0xffffffff (the vendor
 * "disable" sentinel, only safe when the dormant driver reprograms
 * it on every idle entry).  We have no dormant idle path, so the
 * stale compare fires exactly at the 32-bit GPT counter wrap
 * (~330 s after the bootloader started it): the SPM HW gates the
 * cluster, the tick dies, and only external IRQs (KPD = WAKE_SRC_KP)
 * wake it for one quantum at a time.
 *
 * Like stock mt_dormant, take ownership of that timer: every 30 s
 * reprogram it to "now + 60 s" on the GPT freerun counter, so the
 * compare is always in the near future and the stale wrap match
 * never happens.  Built in (not a module) because the timer must
 * be managed from the earliest boot stages.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define ME173X_SPM_BASE		0x10006000
#define ME173X_SPM_PCM_TIMER_VAL 0x35c
#define ME173X_GPT_BASE		0x10008000
#define ME173X_GPT_CNT_CH4	(0x08 + 0x10 * 4)
#define ME173X_GPT_CTRL_CH4	(0x10 * 4)
#define ME173X_GPT_CTRL_OP_FREERUN (3 << 4)
#define ME173X_GPT_CTRL_CLEAR	(1 << 1)
#define ME173X_GPT_CTRL_ENABLE	(1 << 0)
#define ME173X_GPT_RATE_HZ	13000000

#define ME173X_DORMANT_PERIOD_MS	30000
#define ME173X_DORMANT_AHEAD_S	60

struct me173x_dormant {
	struct device *dev;
	void __iomem *spm_base;
	void __iomem *gpt_base;
	struct delayed_work work;
};

static void me173x_dormant_reprogram(struct me173x_dormant *dorm)
{
	/*
	 * The only GPT counter still running is ch4, started by the
	 * bootloader (ch1/ch2/3/5 are stopped).  Its wrap at
	 * 2^32/13MHz ~ 330 s is the death trigger in every kernel
	 * configuration tried, via SPM HW logic that compares
	 * against it.  Own it like stock dormant owns its wake
	 * timer: restart the counter (CLEAR|ENABLE, freerun) and
	 * program the SPM compare 60 s ahead of the fresh zero, so
	 * neither the counter wrap nor a stale compare is ever
	 * reached.  Refreshed every 30 s.
	 */
	u32 val = (u32)(ME173X_DORMANT_AHEAD_S * ME173X_GPT_RATE_HZ);
	unsigned int ch;

	/* Restart every GPT channel counter (preserve mode/enable):
	 * whichever channel the bootloader/UEFI left running, its
	 * wrap must never be reached.  Channel 0 CTRL aliases the
	 * global IRQ_EN register, so start from channel 1. */
	for (ch = 1; ch <= 7; ch++) {
		u32 ctrl = readl(dorm->gpt_base + 0x10 * ch);

		writel(ctrl | ME173X_GPT_CTRL_CLEAR,
		       dorm->gpt_base + 0x10 * ch);
	}
	readl(dorm->gpt_base + ME173X_GPT_CTRL_CH4);
	writel(val, dorm->spm_base + ME173X_SPM_PCM_TIMER_VAL);
	readl(dorm->spm_base + ME173X_SPM_PCM_TIMER_VAL);
	dev_info(dorm->dev, "SPM timer armed +%ds GPT ch4 cnt=0x%08x val=0x%08x\n",
		 ME173X_DORMANT_AHEAD_S,
		 readl(dorm->gpt_base + ME173X_GPT_CNT_CH4), val);
}

static void me173x_dormant_work(struct work_struct *work)
{
	struct me173x_dormant *dorm = container_of(to_delayed_work(work),
						  struct me173x_dormant, work);

	me173x_dormant_reprogram(dorm);
	schedule_delayed_work(&dorm->work,
			      msecs_to_jiffies(ME173X_DORMANT_PERIOD_MS));
}

static int me173x_dormant_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct me173x_dormant *dorm;

	dorm = devm_kzalloc(dev, sizeof(*dorm), GFP_KERNEL);
	if (!dorm)
		return -ENOMEM;
	dorm->dev = dev;
	INIT_DELAYED_WORK(&dorm->work, me173x_dormant_work);

	/* Shared register blocks (also used by the SPM regulator and
	 * the disabled GPT driver); map without requesting regions.
	 */
	dorm->spm_base = devm_ioremap(dev, ME173X_SPM_BASE, SZ_4K);
	if (!dorm->spm_base)
		return -ENOMEM;
	dorm->gpt_base = devm_ioremap(dev, ME173X_GPT_BASE, SZ_4K);
	if (!dorm->gpt_base)
		return -ENOMEM;

	platform_set_drvdata(pdev, dorm);

	me173x_dormant_reprogram(dorm);
	schedule_delayed_work(&dorm->work,
			      msecs_to_jiffies(ME173X_DORMANT_PERIOD_MS));

	dev_info(dev, "SPM sleep timer owned (reprogram every %d ms)\n",
		 ME173X_DORMANT_PERIOD_MS);
	return 0;
}

static void me173x_dormant_remove(struct platform_device *pdev)
{
	struct me173x_dormant *dorm = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&dorm->work);
}

static int me173x_dormant_suspend(struct device *dev)
{
	struct me173x_dormant *dorm = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&dorm->work);
	return 0;
}

static int me173x_dormant_resume(struct device *dev)
{
	struct me173x_dormant *dorm = dev_get_drvdata(dev);

	me173x_dormant_reprogram(dorm);
	schedule_delayed_work(&dorm->work,
			      msecs_to_jiffies(ME173X_DORMANT_PERIOD_MS));
	return 0;
}

static const struct dev_pm_ops me173x_dormant_pm_ops = {
	.suspend = me173x_dormant_suspend,
	.resume = me173x_dormant_resume,
};

static const struct of_device_id me173x_dormant_of_match[] = {
	{ .compatible = "me173x,dormant" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_dormant_of_match);

static struct platform_driver me173x_dormant_driver = {
	.probe = me173x_dormant_probe,
	.remove = me173x_dormant_remove,
	.driver = {
		.name = "me173x-dormant",
		.of_match_table = me173x_dormant_of_match,
		.pm = &me173x_dormant_pm_ops,
	},
};
builtin_platform_driver(me173x_dormant_driver);

MODULE_DESCRIPTION("ME173X SPM dormant timer ownership");
MODULE_LICENSE("GPL");
