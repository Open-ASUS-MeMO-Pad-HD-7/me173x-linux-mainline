// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-kpd - MediaTek MT8125 keypad controller (ME173X Volume Up/Down).
 *
 * The keypad block at 0x10015000 scans a small matrix; KP_MEM1 bits are
 * active-low (1 = released).  On this board bit 0 is Volume Up and
 * bit 10 is Volume Down.  The init sequence (ungate INFRA/PERI clocks,
 * KP_DEBOUNCE=1024, KP_PMIC=1) matches the firmware keypad block setup.
 */
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <asm/barrier.h>

#define KP_STA		0x00
#define KP_MEM1		0x04
#define KP_DEBOUNCE	0x18
#define KP_PMIC		0x1c
#define KP_DEBOUNCE_VAL	1024

/*
 * Clock ungate registers.  INFRA (0x10001000) and PERICFG (0x10003000)
 * are shared with the clock drivers, so map them with devm_ioremap()
 * (no request_mem_region) instead of taking DT resources.
 */
#define INFRA_PDN_CLR_OFF	0x44	/* INFRA @ 0x10001000, bit16 = KP */
#define PERI_PDN0_CLR_OFF	0x10	/* PERICFG @ 0x10003000 */
#define INFRA_BASE		0x10001000
#define PERICFG_BASE		0x10003000

struct me173x_kpd_key {
	int bit;
	int code;
	const char *name;
};

static const struct me173x_kpd_key me173x_kpd_keys[] = {
	{ .bit = 0,  .code = KEY_VOLUMEUP,   .name = "VOL+" },
	{ .bit = 10, .code = KEY_VOLUMEDOWN, .name = "VOL-" },
};

struct me173x_kpd {
	struct device *dev;
	void __iomem *base;
	struct input_dev *input;
	struct work_struct work;
	int irq;
	u16 prev_mem1;
};

static void me173x_kpd_scan(struct me173x_kpd *kpd)
{
	u16 mem1 = readw(kpd->base + KP_MEM1);
	u16 changed = mem1 ^ kpd->prev_mem1;
	unsigned int i;

	if (changed) {
		dev_info(kpd->dev, "KP_MEM1=0x%04x KP_STA=0x%08x\n",
			 mem1, readl(kpd->base + KP_STA));
		for (i = 0; i < ARRAY_SIZE(me173x_kpd_keys); i++) {
			const struct me173x_kpd_key *key = &me173x_kpd_keys[i];
			bool pressed;

			if (!(changed & BIT(key->bit)))
				continue;
			pressed = !(mem1 & BIT(key->bit));
			dev_info(kpd->dev, "%s %s\n", key->name,
				 pressed ? "pressed" : "released");
			input_report_key(kpd->input, key->code, pressed);
		}
		input_sync(kpd->input);
	}
	kpd->prev_mem1 = mem1;
}

static void me173x_kpd_work(struct work_struct *work)
{
	struct me173x_kpd *kpd = container_of(work, struct me173x_kpd, work);

	me173x_kpd_scan(kpd);
	enable_irq(kpd->irq);
}

static irqreturn_t me173x_kpd_irq(int irq, void *dev_id)
{
	struct me173x_kpd *kpd = dev_id;
	u32 lo, hi, ctl, tval, cval_lo, cval_hi;

	asm volatile("mrrc p15, 0, %0, %1, c14" : "=r" (lo), "=r" (hi));
	asm volatile("mrc p15, 0, %0, c14, c2, 1" : "=r" (ctl));
	asm volatile("mrc p15, 0, %0, c14, c2, 0" : "=r" (tval));
	asm volatile("mrrc p15, 2, %0, %1, c14" : "=r" (cval_lo), "=r" (cval_hi));
	pr_err("KPDDBG cpu=%d CNTPCT=%08x.%08x CTL=%08x TVAL=%08x CVAL=%08x.%08x J=%lu\n",
	       smp_processor_id(), hi, lo, ctl, tval, cval_hi, cval_lo, jiffies);
	/* Manual rescue: re-arm the local timer in case the wrap guard fails. */
	asm volatile("mcr p15, 0, %0, c14, c2, 0" : : "r" (130000U));
	asm volatile("mcr p15, 0, %0, c14, c2, 1" : : "r" (1U));
	isb();

	pm_wakeup_event(kpd->dev, 0);
	disable_irq_nosync(irq);
	schedule_work(&kpd->work);
	return IRQ_HANDLED;
}

static int me173x_kpd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct me173x_kpd *kpd;
	struct input_dev *input;
	void __iomem *infra, *peri;
	unsigned int i;
	int ret;

	kpd = devm_kzalloc(dev, sizeof(*kpd), GFP_KERNEL);
	if (!kpd)
		return -ENOMEM;
	kpd->dev = dev;

	kpd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(kpd->base))
		return PTR_ERR(kpd->base);

	infra = devm_ioremap(dev, INFRA_BASE, SZ_4K);
	if (!infra)
		return -ENOMEM;
	peri = devm_ioremap(dev, PERICFG_BASE, SZ_4K);
	if (!peri)
		return -ENOMEM;

	/* Ungate the keypad clocks (firmware leaves all PERI clocks on). */
	writel(BIT(16), infra + INFRA_PDN_CLR_OFF);
	writel(~0U, peri + PERI_PDN0_CLR_OFF);
	writew(KP_DEBOUNCE_VAL, kpd->base + KP_DEBOUNCE);
	writel(1, kpd->base + KP_PMIC);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	kpd->input = input;
	input->name = "me173x-kpd";
	input->phys = "me173x-kpd/input0";
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x2454;
	input->id.product = 0x6575;
	input->id.version = 0x0010;
	input->dev.parent = dev;

	__set_bit(EV_KEY, input->evbit);
	for (i = 0; i < ARRAY_SIZE(me173x_kpd_keys); i++)
		__set_bit(me173x_kpd_keys[i].code, input->keybit);

	ret = input_register_device(input);
	if (ret)
		return ret;

	kpd->irq = platform_get_irq(pdev, 0);
	if (kpd->irq < 0)
		return kpd->irq;

	INIT_WORK(&kpd->work, me173x_kpd_work);
	kpd->prev_mem1 = 0xffff;

	ret = devm_request_irq(dev, kpd->irq, me173x_kpd_irq,
			       IRQF_TRIGGER_FALLING, "me173x-kpd", kpd);
	if (ret)
		return ret;

	if (of_property_read_bool(dev->of_node, "wakeup-source")) {
		device_init_wakeup(dev, true);
		ret = dev_pm_set_wake_irq(dev, kpd->irq);
		if (ret)
			dev_warn(dev, "dev_pm_set_wake_irq failed %d\n", ret);
	}

	/* Report a key held during boot as a fresh press. */
	me173x_kpd_scan(kpd);

	dev_info(dev, "keypad ready MEM1=0x%04x STA=0x%08x wakeup=%d\n",
		 readw(kpd->base + KP_MEM1), readl(kpd->base + KP_STA),
		 device_may_wakeup(dev));
	return 0;
}

static void me173x_kpd_remove(struct platform_device *pdev)
{
	struct me173x_kpd *kpd = platform_get_drvdata(pdev);

	if (device_may_wakeup(&pdev->dev))
		dev_pm_set_wake_irq(&pdev->dev, 0);
	cancel_work_sync(&kpd->work);
}

static const struct of_device_id me173x_kpd_of_match[] = {
	{ .compatible = "me173x,kpd" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_kpd_of_match);

static struct platform_driver me173x_kpd_driver = {
	.probe = me173x_kpd_probe,
	.remove = me173x_kpd_remove,
	.driver = {
		.name = "me173x-kpd",
		.of_match_table = me173x_kpd_of_match,
	},
};
module_platform_driver(me173x_kpd_driver);

MODULE_DESCRIPTION("ME173X (MT8125) keypad driver");
MODULE_LICENSE("GPL");
