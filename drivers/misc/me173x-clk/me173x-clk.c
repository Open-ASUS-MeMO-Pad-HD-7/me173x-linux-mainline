// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-clk - CPU clock (ARMPLL) driver for MT8125 (ME173X).
 *
 * Registers the "cpu" clock consumed by cpufreq-dt.  Rate changes
 * follow the vendor DVFS sequence: raise CKDIV1, switch the CPU mux
 * to MAINPLL, program ARMPLL_CON1, settle, switch back to ARMPLL
 * and clear CKDIV1.  MAINPLL is the always-on system PLL left
 * running by the bootloader and is never gated here.
 */
#include <linux/clk-provider.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/slab.h>

#define ME173X_TOP_CKMUXSEL	0x000
#define ME173X_TOP_CKDIV1		0x008
#define ME173X_ARMPLL_CON1	0x204

#define ME173X_MUX_MAINPLL	0x08
#define ME173X_MUX_ARMPLL	0x04

struct me173x_cpu_clk {
	struct clk_hw hw;
	void __iomem *top;
	void __iomem *apmixed;
};

static void me173x_clk_sync_writel(u32 val, void __iomem *reg)
{
	writel(val, reg);
	readl(reg); /* mt65xx_reg_sync_writel() equivalent: flush write */
}

static unsigned long me173x_cpu_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct me173x_cpu_clk *clk = container_of(hw, struct me173x_cpu_clk, hw);
	u32 con1;
	u32 mux = readl(clk->top + ME173X_TOP_CKMUXSEL) & 0xC;

	if (mux != ME173X_MUX_ARMPLL)
		return 26000000; /* CLKSQ/MAINPLL transition states */

	con1 = readl(clk->apmixed + ME173X_ARMPLL_CON1);
	if (con1 >= 0x8009A000 && con1 < 0x810A0000)
		return 1001000000UL +
		       ((con1 - 0x8009A000) / 0x2000) * 13000000UL;
	if (con1 >= 0x810A0000 && con1 < 0x820A0000)
		return 520000000UL +
		       ((con1 - 0x810A0000) / 0x2000) * 6500000UL;
	/*
	 * Bootloader-programmed CON1 does not follow the DVFS encoding
	 * above; clamp to the boot OPP so cpufreq-dt starts from a
	 * sane rate (first transition reprograms CON1 in DVFS form).
	 */
	return 988000000UL;
}

static int me173x_cpu_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	/* OPP rates are programmed verbatim by set_rate(). */
	return 0;
}

static int me173x_cpu_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct me173x_cpu_clk *clk = container_of(hw, struct me173x_cpu_clk, hw);
	unsigned long khz = rate / 1000;
	u32 armpll, v;

	if (khz >= 1001000)
		armpll = 0x8009A000 + ((khz - 1001000) / 13000) * 0x2000;
	else if (khz >= 520000)
		armpll = 0x810A0000 + ((khz - 520000) / 6500) * 0x2000;
	else
		armpll = 0x820A0000 + ((khz - 260000) / 3250) * 0x2000;

	/* Switch via MAINPLL at a safe divider, program PLL, switch back. */
	pr_err("me173x-clk: set_rate %lu Hz step1 div\n", rate);
	me173x_clk_sync_writel(0x0A, clk->top + ME173X_TOP_CKDIV1);
	v = readl(clk->top + ME173X_TOP_CKMUXSEL) & ~0xC;
	me173x_clk_sync_writel(v | ME173X_MUX_MAINPLL,
			       clk->top + ME173X_TOP_CKMUXSEL);
	pr_err("me173x-clk: set_rate step2 mainpll\n");
	me173x_clk_sync_writel(armpll, clk->apmixed + ME173X_ARMPLL_CON1);
	mb();
	udelay(30); /* PLL settle (vendor PLL_SETTLE_TIME) */
	pr_err("me173x-clk: set_rate step3 con1 written\n");
	v = readl(clk->top + ME173X_TOP_CKMUXSEL) & ~0xC;
	me173x_clk_sync_writel(v | ME173X_MUX_ARMPLL,
			       clk->top + ME173X_TOP_CKMUXSEL);
	me173x_clk_sync_writel(0x00, clk->top + ME173X_TOP_CKDIV1);
	pr_err("me173x-clk: set_rate step4 done\n");
	return 0;
}

static const struct clk_ops me173x_cpu_clk_ops = {
	.recalc_rate = me173x_cpu_recalc_rate,
	.determine_rate = me173x_cpu_determine_rate,
	.set_rate = me173x_cpu_set_rate,
};

static int me173x_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct me173x_cpu_clk *clk;
	struct clk_hw_onecell_data *data;
	struct clk_init_data init = {
		.name = "cpu",
		.ops = &me173x_cpu_clk_ops,
	};
	int ret;

	clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
	if (!clk)
		return -ENOMEM;

	clk->top = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(clk->top))
		return PTR_ERR(clk->top);
	clk->apmixed = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(clk->apmixed))
		return PTR_ERR(clk->apmixed);

	clk->hw.init = &init;
	ret = devm_clk_hw_register(dev, &clk->hw);
	if (ret)
		return ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = 1;
	data->hws[0] = &clk->hw;

	ret = of_clk_add_hw_provider(dev->of_node, of_clk_hw_onecell_get, data);
	if (ret)
		return ret;

	dev_info(dev, "MT8125 CPU clock registered (current %lu Hz)\n",
		 me173x_cpu_recalc_rate(&clk->hw, 0));
	return 0;
}

static const struct of_device_id me173x_clk_of_match[] = {
	{ .compatible = "me173x,mt8125-clk" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_clk_of_match);

static struct platform_driver me173x_clk_driver = {
	.probe = me173x_clk_probe,
	.driver = {
		.name = "me173x-clk",
		.of_match_table = me173x_clk_of_match,
	},
};
builtin_platform_driver(me173x_clk_driver);

MODULE_DESCRIPTION("MT8125 CPU clock (ARMPLL) driver for ME173X");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
