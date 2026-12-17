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
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/err.h>

#define ME173X_SPM_AP_DVFS_CON_SET	0x604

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

	/* Diagnostic: log ACK readbacks and cap the poll at the
	 * vendor retry count (100) instead of 2000.  The tablet
	 * froze right after the "polling ack" line at ~310 s uptime
	 * in every boot; this shows whether the ACK ever arrives
	 * and whether the poll itself is where it dies.
	 */
	for (retry = 0; retry < 100; retry++) {
		v = readl(con);
		if (retry < 3 || (v & (1u << 31)))
			pr_err("me173x-spm: poll try %d con=0x%08x\n",
			       retry, v);
		if (v & (1u << 31))
			return 0;
		udelay(5);
	}
	pr_err("me173x-spm: ack timeout after 100 tries\n");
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
