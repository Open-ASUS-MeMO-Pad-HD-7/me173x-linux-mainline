// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-spm-regulator - MT8125 core voltage regulator via SPM DVS.
 *
 * The CPU core buck in the MT6320 PMIC is sequenced by the SPM DVS
 * hardware: writing a level (0..3) to SPM_AP_DVFS_CON_SET requests
 * the PMIC wrapper to switch the buck to the preset DVS voltage and
 * raises an ACK bit when done.  Level mapping follows the stock
 * DVFS table (PTP level 0): DVS0=1200mV, DVS1=1150mV, DVS2=1050mV,
 * DVS3=950mV.
 */
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/err.h>

#define ME173X_SPM_AP_DVFS_CON_SET	0x604
#define ME173X_SPM_POWERON_CONFIG_SET	0x000
#define ME173X_SPM_POWER_ON_VAL0	0x010
#define ME173X_SPM_POWER_ON_VAL1	0x014
#define ME173X_SPM_CPU_PWR_CON		0x208
#define ME173X_SPM_PCM_CON0		0x310
#define ME173X_SPM_PCM_CON1		0x314
#define ME173X_SPM_PCM_PWR_IO_EN	0x358
#define ME173X_SPM_CLK_CON		0x400
#define ME173X_SPM_WAKEUP_EVENT_MASK	0x810
#define ME173X_SPM_CPU_WAKEUP_EVENT	0x814
#define ME173X_SPM_SLEEP_ISR_MASK	0x900
#define ME173X_SPM_SLEEP_ISR_STATUS	0x904
#define ME173X_SPM_PCM_TIMER_VAL	0x35c
#define ME173X_SPM_PCM_TIMER_OUT	0x360
#define ME173X_SPM_PCM_EVENT_REG_STA	0x3c0
#define ME173X_SPM_PCM_FSM_STA		0x3c4
#define ME173X_SPM_SLEEP_TIMER_STA	0x720
#define ME173X_SPM_AP_STANBY_CON	0x608
#define ME173X_SPM_PWR_STATUS		0x60c
#define ME173X_SPM_PWR_STATUS_S		0x610
#define ME173X_GPT_BASE			0x10008000
#define ME173X_SPM_PROJECT_CODE		0x0b16

struct me173x_spm_reg {
	void __iomem *regs;
	unsigned int cached_sel; /* AP_DVFS_CON_SET level bits are write-only;
				  * reads return ACK+garbage (raw boot value
				  * 0x80000007), so cache the last selector. */
};

static const unsigned int me173x_vcore_voltages[] = {
	950000, 1050000, 1150000, 1200000,
};

static int me173x_spm_dvfs_set(struct me173x_spm_reg *reg, unsigned int level)
{
	void __iomem *con = reg->regs + ME173X_SPM_AP_DVFS_CON_SET;
	u32 v;
	int retry;

	pr_err("me173x-spm: dvfs set level %u\n", level);
	v = readl(con);
	writel((v & ~0x7) | level, con);
	readl(con);
	udelay(5);
	pr_err("me173x-spm: dvfs written, polling ack\n");

	for (retry = 0; retry < 2000; retry++) {
		if (readl(con) & (1u << 31))
			return 0;
		udelay(5);
	}
	return -ETIMEDOUT;
}

static int me173x_spm_set_voltage_sel(struct regulator_dev *rdev,
				      unsigned int selector)
{
	struct me173x_spm_reg *reg = rdev_get_drvdata(rdev);
	int ret = me173x_spm_dvfs_set(reg, 3 - selector);

	if (!ret)
		reg->cached_sel = selector;
	return ret;
}

static int me173x_spm_get_voltage_sel(struct regulator_dev *rdev)
{
	struct me173x_spm_reg *reg = rdev_get_drvdata(rdev);

	return reg->cached_sel;
}

static int me173x_spm_list_voltage(struct regulator_dev *rdev,
				   unsigned int selector)
{
	if (selector >= ARRAY_SIZE(me173x_vcore_voltages))
		return -EINVAL;
	return me173x_vcore_voltages[selector];
}

/* The DVS buck is always on in hardware; voltage level is the control.
 * Without enable/is_enabled the core refuses set_voltage with -EPERM
 * (regulator never becomes "enabled" from the core's point of view).
 */
static int me173x_spm_enable(struct regulator_dev *rdev)
{
	return 0;
}

static int me173x_spm_disable(struct regulator_dev *rdev)
{
	return 0;
}

static int me173x_spm_is_enabled(struct regulator_dev *rdev)
{
	return 1;
}

static const struct regulator_ops me173x_spm_reg_ops = {
	.set_voltage_sel = me173x_spm_set_voltage_sel,
	.get_voltage_sel = me173x_spm_get_voltage_sel,
	.list_voltage = me173x_spm_list_voltage,
	.enable = me173x_spm_enable,
	.disable = me173x_spm_disable,
	.is_enabled = me173x_spm_is_enabled,
};

static const struct regulator_desc me173x_spm_desc = {
	.of_match = "regulator-vcore",
	.name = "vcore",
	.volt_table = me173x_vcore_voltages,
	.n_voltages = ARRAY_SIZE(me173x_vcore_voltages),
	.ops = &me173x_spm_reg_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
};

/*
 * Cooperative SPM cleanup, mirroring stock: the stock IRQ handler
 * (mt_spm.c) only clears ISR mask/status, and the real cleanup
 * (spm_clean_after_wakeup in mt_spm_sleep.c) clears the PCM timer
 * enable, CPU wakeup event and wakeup mask after every wake.
 * Mainline has no dormant entry to program per-entry deadlines,
 * so when the hardware timer fires (wrap of the free-running PCM
 * counter, ~330 s after PCM reset) this handler runs the same
 * cleanup instead of leaving the cluster gated forever.
 */
static irqreturn_t me173x_spm_irq_handler(int irq, void *dev_id)
{
	struct me173x_spm_reg *reg = dev_id;
	u32 key = ME173X_SPM_PROJECT_CODE << 16;
	u32 con1;

	pr_warn_ratelimited("me173x-spm: wake IRQ ISR_STATUS=0x%08x TIMER_OUT=0x%08x EVENT_STA=0x%08x CPU_WAKE=0x%08x FSM=0x%08x\n",
		 readl(reg->regs + ME173X_SPM_SLEEP_ISR_STATUS),
		 readl(reg->regs + ME173X_SPM_PCM_TIMER_OUT),
		 readl(reg->regs + ME173X_SPM_PCM_EVENT_REG_STA),
		 readl(reg->regs + ME173X_SPM_CPU_WAKEUP_EVENT),
		 readl(reg->regs + ME173X_SPM_PCM_FSM_STA));

	/* Full stock spm_clean_after_wakeup() sequence (sync
	 * writes), not just the timer bits: the earlier subset
	 * left the cluster gated at the 330 s fire.
	 */
#define SPM_HANDLER_SYNC_WRITEL(v, r) do { writel(v, reg->regs + (r)); readl(reg->regs + (r)); } while (0)
	SPM_HANDLER_SYNC_WRITEL(readl(reg->regs + ME173X_SPM_POWER_ON_VAL1) &
				~1U, ME173X_SPM_POWER_ON_VAL1);
	SPM_HANDLER_SYNC_WRITEL(readl(reg->regs + ME173X_SPM_CLK_CON) &
				~(BIT(0) | BIT(1) | BIT(3)),
				ME173X_SPM_CLK_CON);
	SPM_HANDLER_SYNC_WRITEL(0, ME173X_SPM_PCM_PWR_IO_EN);
	SPM_HANDLER_SYNC_WRITEL(readl(reg->regs + ME173X_SPM_CLK_CON) &
				~BIT(5), ME173X_SPM_CLK_CON);
	con1 = readl(reg->regs + ME173X_SPM_PCM_CON1);
	SPM_HANDLER_SYNC_WRITEL(key | (con1 & ~BIT(5)), ME173X_SPM_PCM_CON1);
	SPM_HANDLER_SYNC_WRITEL(0, ME173X_SPM_CPU_WAKEUP_EVENT);
	/* Stock writes all-masked here and re-unmasks per entry;
	 * we have no entry hook, so keep WAKE_SRC_KP unmasked.
	 */
	SPM_HANDLER_SYNC_WRITEL(~(1U << 2), ME173X_SPM_WAKEUP_EVENT_MASK);
	/* Stock clean writes 0x0008 and per-entry programming
	 * writes 0 again before sleep; we have no entry hook, so
	 * keep all SPM ISR bits unmasked or the timer event never
	 * reaches the handler (21f88baec: handler never ran).
	 */
	SPM_HANDLER_SYNC_WRITEL(0, ME173X_SPM_SLEEP_ISR_MASK);
	SPM_HANDLER_SYNC_WRITEL(0x0018, ME173X_SPM_SLEEP_ISR_STATUS);
	/* Reactive re-arm, mirroring stock per-entry programming:
	 * give the SPM FSM a sane future deadline (TIMER_OUT at
	 * the fire + 60 s of 13 MHz ticks) with TIMER_EN set, so
	 * the next idle entry does not gate the cluster on a
	 * stale/wrapped compare.  Stock does this before WFI via
	 * spm_set_wakeup_event on every entry; we have no entry
	 * hook, so re-arm on the wake event itself.
	 */
	{
		u32 out = readl(reg->regs + ME173X_SPM_PCM_TIMER_OUT);
		u32 val = out + 60U * 13000000U;

		SPM_HANDLER_SYNC_WRITEL(val, ME173X_SPM_PCM_TIMER_VAL);
		con1 = readl(reg->regs + ME173X_SPM_PCM_CON1);
		SPM_HANDLER_SYNC_WRITEL(key | con1 | BIT(5),
					ME173X_SPM_PCM_CON1);
		pr_warn_ratelimited("me173x-spm: timer re-armed OUT=0x%08x VAL=0x%08x\n",
				    out, val);
	}
#undef SPM_HANDLER_SYNC_WRITEL

	return IRQ_HANDLED;
}

static int me173x_spm_reg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct me173x_spm_reg *reg;
	struct regulator_config config = { };
	struct regulator_dev *rdev;

	reg = devm_kzalloc(dev, sizeof(*reg), GFP_KERNEL);
	if (!reg)
		return -ENOMEM;

	reg->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(reg->regs))
		return PTR_ERR(reg->regs);

	/*
	 * The tablet dies at ~330 s uptime in every boot (tick and
	 * detector stop, external IRQs still run).  GPT sched_clock,
	 * GPT clocksource/clockevent and journald sync have been
	 * ruled out.  The SPM PCM firmware is left in whatever state
	 * LK/UEFI programmed; dump the relevant registers, then put
	 * the PCM through the vendor spm_module_init() sequence so
	 * its sleep/timer state is known-good instead of inherited.
	 * If the machine survives past 330 s after this, the PCM
	 * state left by the bootloader was the killer.
	 */
	{
		static const struct {
			const char *name;
			unsigned int off;
		} spm_regs[] = {
			{ "PWRON_CFG", ME173X_SPM_POWERON_CONFIG_SET },
			{ "PON_VAL0", ME173X_SPM_POWER_ON_VAL0 },
			{ "PON_VAL1", ME173X_SPM_POWER_ON_VAL1 },
			{ "CPU_PWR_CON", ME173X_SPM_CPU_PWR_CON },
			{ "PCM_CON0", ME173X_SPM_PCM_CON0 },
			{ "PCM_CON1", ME173X_SPM_PCM_CON1 },
			{ "PCM_PWR_IO_EN", ME173X_SPM_PCM_PWR_IO_EN },
			{ "CLK_CON", ME173X_SPM_CLK_CON },
			{ "WAKEUP_MASK", ME173X_SPM_WAKEUP_EVENT_MASK },
			{ "ISR_MASK", ME173X_SPM_SLEEP_ISR_MASK },
			{ "ISR_STATUS", ME173X_SPM_SLEEP_ISR_STATUS },
			{ "PCM_TIMER_VAL", ME173X_SPM_PCM_TIMER_VAL },
			{ "PCM_TIMER_OUT", ME173X_SPM_PCM_TIMER_OUT },
			{ "PCM_EVENT_STA", ME173X_SPM_PCM_EVENT_REG_STA },
			{ "PCM_FSM_STA", ME173X_SPM_PCM_FSM_STA },
			{ "SLEEP_TIMER_STA", ME173X_SPM_SLEEP_TIMER_STA },
			{ "AP_STANBY_CON", ME173X_SPM_AP_STANBY_CON },
			{ "PWR_STATUS", ME173X_SPM_PWR_STATUS },
			{ "PWR_STATUS_S", ME173X_SPM_PWR_STATUS_S },
		};
		unsigned int i;
		u32 key = ME173X_SPM_PROJECT_CODE << 16;

		for (i = 0; i < ARRAY_SIZE(spm_regs); i++)
			dev_info(dev, "SPM %s=0x%08x (bootloader state)\n",
				 spm_regs[i].name,
				 readl(reg->regs + spm_regs[i].off));

		/* Vendor spm_module_init() sequence (sync writes). */
#define SPM_SYNC_WRITEL(v, r) do { writel(v, reg->regs + (r)); readl(reg->regs + (r)); } while (0)
		SPM_SYNC_WRITEL(key | 1U, ME173X_SPM_POWERON_CONFIG_SET);
		SPM_SYNC_WRITEL(0, ME173X_SPM_POWER_ON_VAL0);
		SPM_SYNC_WRITEL(0x00215800, ME173X_SPM_POWER_ON_VAL1);
		SPM_SYNC_WRITEL(0, ME173X_SPM_PCM_PWR_IO_EN);
		SPM_SYNC_WRITEL(key | BIT(15), ME173X_SPM_PCM_CON0);
		SPM_SYNC_WRITEL(key, ME173X_SPM_PCM_CON0);
		SPM_SYNC_WRITEL(BIT(8) | BIT(9) | BIT(10), ME173X_SPM_CLK_CON);
		SPM_SYNC_WRITEL(0xffffffffU, ME173X_SPM_WAKEUP_EVENT_MASK);
		SPM_SYNC_WRITEL(0x0008, ME173X_SPM_SLEEP_ISR_MASK);
		SPM_SYNC_WRITEL(0x0018, ME173X_SPM_SLEEP_ISR_STATUS);
#undef SPM_SYNC_WRITEL
		/* Stock per-entry wakeup programming unmasks all SPM
		 * ISR bits (SLEEP_ISR_MASK=0) before WFI; without an
		 * entry hook, keep them unmasked from probe on so the
		 * timer event actually reaches our handler.
		 */
		writel(0, reg->regs + ME173X_SPM_SLEEP_ISR_MASK);
		readl(reg->regs + ME173X_SPM_SLEEP_ISR_MASK);
		dev_info(dev, "SPM PCM reset to vendor init state; ISR unmasked for handler\n");

		/*
		 * GPT dump + IRQ mask: the 32-bit GPT counters wrap at
		 * ~330 s (started by LK) and the machine dies at that
		 * instant in every configuration tried (GPT sched_clock
		 * removed, GPT driver disabled in DT).  Log the GPT
		 * channel state as left by the bootloader, then mask
		 * all GPT IRQs and ack any pending ones so a compare
		 * match at wrap cannot storm the CPU via SPI113.
		 * Linux does not use the GPT any more (arch timer +
		 * arch counter cover everything after the DT disable).
		 */
		void __iomem *gpt = NULL;

		{
			gpt = devm_ioremap(dev, ME173X_GPT_BASE, 0x80);
			unsigned int ch;

			if (gpt) {
				dev_info(dev, "GPT IRQ_EN=0x%08x ACK=0x%08x\n",
					 readl(gpt + 0x00), readl(gpt + 0x08));
				for (ch = 0; ch <= 7; ch++)
					dev_info(dev, "GPT ch%u CTRL=0x%08x CLK=0x%08x CNT=0x%08x CMP=0x%08x\n",
						 ch,
						 readl(gpt + 0x10 * ch),
						 readl(gpt + 0x04 + 0x10 * ch),
						 readl(gpt + 0x08 + 0x10 * ch),
						 readl(gpt + 0x0c + 0x10 * ch));
				writel(0x3f, gpt + 0x08);
				writel(0, gpt + 0x00);
				dev_info(dev, "GPT IRQs masked, pending acked\n");
			}
		}
		/*
		 * Disarm the SPM sleep timer properly: vendor dormant
		 * reprograms TIMER_VAL on every idle entry with the
		 * next tick deadline, so the 0xffffffff sentinel the
		 * bootloader left never fires there.  We never enter
		 * dormant, so the stale compare fires exactly at the
		 * GPT counter wrap (~330 s) and the SPM HW gates the
		 * cluster: tick dies, KPD (WAKE_SRC_KP) wakes one
		 * quantum at a time.  Restore the sentinel, keep the
		 * timer enable bit clear, disable dormant power gating
		 * (CLK_CON bit14) and stop GPT channel 5 outright.
		 */
		writel(0xffffffffU, reg->regs + ME173X_SPM_PCM_TIMER_VAL);
		readl(reg->regs + ME173X_SPM_PCM_TIMER_VAL);
		{
			u32 v = readl(reg->regs + ME173X_SPM_CLK_CON);

			writel(v | BIT(14), reg->regs + ME173X_SPM_CLK_CON);
			readl(reg->regs + ME173X_SPM_CLK_CON);
			dev_info(dev, "CLK_CON dormant-pwr-disable set (was 0x%08x)\n", v);
		}
		if (gpt) {
			writel(0, gpt + 0x10 * 5);
			readl(gpt + 0x10 * 5);
			dev_info(dev, "GPT ch5 stopped\n");
		}
		dev_info(dev, "SPM sleep timer disarmed\n");
	}

	/* Stock-cooperative SPM IRQ: when the hardware PCM timer
	 * fires, clean the timer event like stock does after wake
	 * instead of leaving the cluster gated (see handler).
	 */
	{
		int irq = platform_get_irq(pdev, 0);
		int ret = 0;

		if (irq > 0) {
			ret = devm_request_irq(dev, irq,
					       me173x_spm_irq_handler,
					       IRQF_TRIGGER_LOW,
					       "me173x-spm", reg);
			if (ret)
				dev_warn(dev, "SPM IRQ %d request failed: %d\n",
					 irq, ret);
			else {
				/* Wake source like stock
				 * mt_irq_unmask_for_sleep: SPI112 must
				 * be able to wake the CPU/cluster.
				 * Also leave WAKE_SRC_KP unmasked in
				 * the SPM wakeup mask so the keypad can
				 * wake the cluster (stock unmasks the
				 * selected sources per entry).
				 */
				enable_irq_wake(irq);
				writel(~(1U << 2),
				       reg->regs + ME173X_SPM_WAKEUP_EVENT_MASK);
				readl(reg->regs + ME173X_SPM_WAKEUP_EVENT_MASK);
				dev_info(dev, "SPM IRQ %d registered (cooperative timer cleanup)\n",
					 irq);
			}
		}
	}

	pr_err("me173x-spm: dvfs_con raw=0x%x\n",
	       readl(reg->regs + ME173X_SPM_AP_DVFS_CON_SET));
	/* Seed the selector cache from the boot level (clamped): the
	 * level bits are write-only, reads return ACK + garbage.
	 */
	{
		u32 level = readl(reg->regs + ME173X_SPM_AP_DVFS_CON_SET) & 0x7;
		static const int level_to_sel[] = { 3, 2, 1, 0, 0 };

		reg->cached_sel = level <= 4 ? level_to_sel[level] : 2;
	}

	config.dev = dev;
	config.of_node = dev->of_node;
	config.driver_data = reg;

	rdev = devm_regulator_register(dev, &me173x_spm_desc, &config);
	if (IS_ERR(rdev))
		return PTR_ERR(rdev);

	dev_info(dev, "MT8125 SPM core regulator registered\n");
	return 0;
}

static const struct of_device_id me173x_spm_reg_of_match[] = {
	{ .compatible = "me173x,spm-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_spm_reg_of_match);

static struct platform_driver me173x_spm_reg_driver = {
	.probe = me173x_spm_reg_probe,
	.driver = {
		.name = "me173x-spm-regulator",
		.of_match_table = me173x_spm_reg_of_match,
	},
};
builtin_platform_driver(me173x_spm_reg_driver);

MODULE_DESCRIPTION("MT8125 SPM core voltage regulator (ME173X)");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
