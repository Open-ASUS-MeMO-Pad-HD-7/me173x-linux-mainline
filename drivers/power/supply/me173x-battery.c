// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-battery - BQ24156 charger + MT6320 AUXADC battery sensing
 * for ASUS MeMO Pad HD 7 (ME173X).
 *
 * The board charges through a TI BQ24156 on I2C4 (7-bit 0x6A, pins
 * routed by the MT6320 PMIC).  The MT6320's own charger stays off;
 * the PMIC is used for charger detection and for battery voltage
 * (AUXADC) sensing only.  Register values and the service logic
 * (watchdog kick, CE/HZ and LOW_CHG clearing, false charge-done
 * recovery) mirror the proven UEFI Me173xBatteryDxe implementation.
 *
 * Capacity currently comes from the stock OCV profile.  A full
 * MT6320 fuel-gauge (coulomb counter) port will be added to this
 * driver later.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/me173x-pwrap.h>
#include <linux/workqueue.h>

/* MT6589 I2C4 controller (same register layout as i2c-mt65xx). */
#define I2C_REG_DATA		0x00
#define I2C_REG_SLAVE_ADDR	0x04
#define I2C_REG_INTR_MASK	0x08
#define I2C_REG_INTR_STAT	0x0c
#define I2C_REG_CONTROL		0x10
#define I2C_REG_TRANSFER_LEN	0x14
#define I2C_REG_TRANSAC_LEN	0x18
#define I2C_REG_DELAY_LEN	0x1c
#define I2C_REG_TIMING		0x20
#define I2C_REG_START		0x24
#define I2C_REG_EXT_CONF	0x28
#define I2C_REG_FIFO_STAT	0x30
#define I2C_REG_FIFO_ADDR_CLR	0x38
#define I2C_REG_HS		0x48
#define I2C_REG_SOFTRESET	0x50
#define I2C_REG_PATH_DIR	0x60
#define I2C_IRQ_COMPLETE	BIT(0)
#define I2C_IRQ_ACK_ERROR	BIT(1)
#define I2C_IRQ_HS_NACK		BIT(2)
#define I2C_CONTROL_ACK_ERROR	BIT(5)
#define I2C_CONTROL_CLK_EXT	BIT(3)
#define BQ24156_ADDRESS		0x6a

/* BQ24156 registers */
#define BQ_CON0	0x00
#define BQ_CON1	0x01
#define BQ_CON2	0x02
#define BQ_CON3	0x03
#define BQ_CON4	0x04
#define BQ_CON5	0x05
#define BQ_CON6	0x06
#define BQ_CON0_STAT_MASK	0x30
#define BQ_CON0_STAT_SHIFT	4
#define BQ_CON0_FAULT_MASK	0x07
#define BQ_CON1_PROFILE		0xC8	/* 1.5 A input limit, TE on, CE=HZ=0 */
#define BQ_CON1_CE		BIT(2)
#define BQ_CON1_HZ		BIT(1)
#define BQ_CON5_LOW_CHG		BIT(5)

/* MT6320 PMIC registers */
#define PMIC_CHR_CON0		0x0000
#define PMIC_CHR_CON23		0x002E
#define PMIC_FGADC_CON0		0x0618
#define PMIC_INT_EN_A		0x0178
#define PMIC_INT_EN_B		0x017a
#define PMIC_INT_STATUS0	0x0184
#define PMIC_INT_STATUS1	0x0186
#define PMIC_AUXADC_ADC0	0x0512
#define PMIC_AUXADC_ADC11	0x0528
#define PMIC_AUXADC_CON0	0x0540
#define PMIC_AUXADC_CON1	0x0542
#define PMIC_AUXADC_CON14	0x055c
#define PMIC_TOP_CKPDN		0x0102
#define PMIC_WRP_CKPDN		0x011a
#define PMIC_GPIO_EXT_BASE	0xC000
#define PMIC_CHRDET		BIT(5)
#define PMIC_VCDT_HV_DET	BIT(7)
#define PMIC_AUXADC_CK_PDN	BIT(13)
#define PMIC_ADC_READY		BIT(15)
#define PMIC_ADC_VALUE_MASK	0x03ff
#define PMIC_AUXADC_START	BIT(0)
#define PMIC_AUXADC_AVG_MASK	(0x7U << 4)
#define PMIC_AUXADC_SPL_MASK	(0x1fU << 7)
#define PMIC_AUXADC_CHSEL_MASK	(0xfU << 7)
#define PMIC_AUXADC_NORM_SEL	BIT(2)
#define PMIC_AUXADC_LBAT_SEL	BIT(0)

/* I2C4 pin routing through PMIC GPIOEXT35/36 (mode 1, inputs, pull-up). */
#define ME173X_I2C4_MODE_ADDR	(PMIC_GPIO_EXT_BASE + 0xf8)
#define ME173X_I2C4_MODE_MASK	0x003fU
#define ME173X_I2C4_MODE_VAL	0x0009U
#define ME173X_I2C4_DIR_ADDR	(PMIC_GPIO_EXT_BASE + 0x14)
#define ME173X_I2C4_PULLEN_ADDR	(PMIC_GPIO_EXT_BASE + 0x32)
#define ME173X_I2C4_PULLSEL_ADDR (PMIC_GPIO_EXT_BASE + 0x52)
#define ME173X_I2C4_PINS_BITS	0x0018U

/* Charger SPM pin (GPIOEXT23 bit7), kept low as in Android. */
#define ME173X_SPM_MODE_ADDR	(PMIC_GPIO_EXT_BASE + 0xe0)
#define ME173X_SPM_MODE_MASK	(0x7U << 9)
#define ME173X_SPM_DIR_ADDR	(PMIC_GPIO_EXT_BASE + 0x0a)
#define ME173X_SPM_OUT_RST	(PMIC_GPIO_EXT_BASE + 0x8c)
#define ME173X_SPM_BIT		BIT(7)

#define PERI_PDN0_BASE	0x10003000
#define PERI_PDN0_CLR	0x10
#define PERI_I2C4_GATE	BIT(30)

#define ME173X_SHUNT_MILLIOHM	68
#define BQ_CON4_FAST_CHARGE	0x43	/* UEFI/Android profile: 1.35 A */
#define ME173X_SERVICE_MS	1000

struct me173x_battery {
	struct device *dev;
	void __iomem *i2c_base;
	void __iomem *peri_base;
	struct mutex lock;
	struct delayed_work work;
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;

	bool i2c_pins_configured;
	bool bq_configured;
	bool spm_pin_configured;

	bool charger_present;
	u32 voltage_mv;
	int charge_current_ma;	/* measured into the battery, >= 0 */
	int percent;
	int status;
	u8 bq_con0, bq_con1, bq_con4, bq_con5;
	int input_limit_ma;
	u8 last_log_con1, last_log_con4, last_log_con5;
	u32 last_log_mv;
	int last_log_percent;
	int last_log_status;
	u16 last_int_status1;
	u16 last_chr_con23;
};

/* ----- PMIC (MT6320) access via pwrap ----- */

static int me173x_pmic_read(struct me173x_battery *bat, u32 addr, u16 *val)
{
	u32 data;
	int ret = me173x_pwrap_read(addr, &data);

	if (!ret)
		*val = (u16)data;
	return ret;
}

static int me173x_pmic_write(struct me173x_battery *bat, u32 addr, u16 val)
{
	return me173x_pwrap_write(addr, val);
}

static int me173x_pmic_update(struct me173x_battery *bat, u32 addr,
			      u16 mask, u16 value)
{
	u16 reg;
	int ret = me173x_pmic_read(bat, addr, &reg);

	if (ret)
		return ret;
	reg = (reg & (u16)~mask) | (value & mask);
	return me173x_pmic_write(bat, addr, reg);
}

/* ----- I2C4 controller (MMIO, polled; matches the UEFI driver) ----- */

static int me173x_i2c4_configure_pins(struct me173x_battery *bat)
{
	int ret;

	if (bat->i2c_pins_configured)
		return 0;

	ret = me173x_pmic_update(bat, ME173X_I2C4_MODE_ADDR,
				 ME173X_I2C4_MODE_MASK, ME173X_I2C4_MODE_VAL);
	if (ret)
		return ret;
	ret = me173x_pmic_write(bat, ME173X_I2C4_DIR_ADDR,
				ME173X_I2C4_PINS_BITS);
	if (ret)
		return ret;
	ret = me173x_pmic_write(bat, ME173X_I2C4_PULLEN_ADDR,
				ME173X_I2C4_PINS_BITS);
	if (ret)
		return ret;
	ret = me173x_pmic_write(bat, ME173X_I2C4_PULLSEL_ADDR,
				ME173X_I2C4_PINS_BITS);
	if (!ret)
		bat->i2c_pins_configured = true;
	return ret;
}

static int me173x_i2c4_configure(struct me173x_battery *bat)
{
	unsigned int sample, step, rate, diff;
	unsigned int best_sample = 1, best_step = 1, best_diff = 36000;
	u32 timing;
	int ret;

	/* I2C4 gate is bit 30 of PERI_PDN0; PMIC-side block is I2C0. */
	writel(PERI_I2C4_GATE, bat->peri_base + PERI_PDN0_CLR);
	ret = me173x_pmic_update(bat, PMIC_WRP_CKPDN, BIT(0), 0);
	if (ret)
		return ret;
	ret = me173x_i2c4_configure_pins(bat);
	if (ret)
		return ret;

	writel(1, bat->i2c_base + I2C_REG_PATH_DIR);
	writel(1, bat->i2c_base + I2C_REG_SOFTRESET);

	/* 36 MHz PMIC-wrapper clock, 100 kHz bus (same search as UEFI). */
	for (sample = 1; sample <= 8; sample++) {
		for (step = 1; step <= 64; step++) {
			rate = 18000 / (sample * step);
			if (rate > 100)
				continue;
			diff = 100 - rate;
			if (diff < best_diff) {
				best_diff = diff;
				best_sample = sample;
				best_step = step;
			}
		}
	}
	timing = ((best_sample - 1) << 8) | (best_step - 1);
	writel(timing, bat->i2c_base + I2C_REG_TIMING);
	writel(2, bat->i2c_base + I2C_REG_DELAY_LEN);
	writel(readl(bat->i2c_base + I2C_REG_HS) & ~BIT(0),
	       bat->i2c_base + I2C_REG_HS);
	writel(0x8001, bat->i2c_base + I2C_REG_EXT_CONF);
	writel(I2C_CONTROL_ACK_ERROR | I2C_CONTROL_CLK_EXT,
	       bat->i2c_base + I2C_REG_CONTROL);
	writel(0, bat->i2c_base + I2C_REG_START);
	return 0;
}

static int me173x_i2c4_wait(struct me173x_battery *bat, u32 *status)
{
	unsigned int i;

	for (i = 0; i < 100000; i++) {
		u32 st = readl(bat->i2c_base + I2C_REG_INTR_STAT);

		if (st & (I2C_IRQ_ACK_ERROR | I2C_IRQ_HS_NACK)) {
			*status = st;
			return -EIO;
		}
		if (st & I2C_IRQ_COMPLETE) {
			*status = st;
			return 0;
		}
		udelay(1);
	}
	*status = 0xffffffff;
	return -ETIMEDOUT;
}

static void me173x_i2c4_finish(struct me173x_battery *bat)
{
	writel(I2C_IRQ_COMPLETE | I2C_IRQ_ACK_ERROR | I2C_IRQ_HS_NACK,
	       bat->i2c_base + I2C_REG_INTR_STAT);
	writel(0, bat->i2c_base + I2C_REG_INTR_MASK);
	writel(1, bat->i2c_base + I2C_REG_SOFTRESET);
}

static int me173x_i2c4_write(struct me173x_battery *bat,
			     const u8 *data, unsigned int len)
{
	unsigned int i;
	u32 status;
	int ret;

	if (len == 0 || len > 8)
		return -EINVAL;
	ret = me173x_i2c4_configure(bat);
	if (ret)
		return ret;

	writel(I2C_IRQ_COMPLETE | I2C_IRQ_ACK_ERROR | I2C_IRQ_HS_NACK,
	       bat->i2c_base + I2C_REG_INTR_STAT);
	writel(BQ24156_ADDRESS << 1, bat->i2c_base + I2C_REG_SLAVE_ADDR);
	writel(len, bat->i2c_base + I2C_REG_TRANSFER_LEN);
	writel(1, bat->i2c_base + I2C_REG_TRANSAC_LEN);
	writel(I2C_IRQ_COMPLETE | I2C_IRQ_ACK_ERROR | I2C_IRQ_HS_NACK,
	       bat->i2c_base + I2C_REG_INTR_MASK);
	writel(1, bat->i2c_base + I2C_REG_FIFO_ADDR_CLR);
	writel(I2C_CONTROL_ACK_ERROR | I2C_CONTROL_CLK_EXT,
	       bat->i2c_base + I2C_REG_CONTROL);
	for (i = 0; i < len; i++)
		writel(data[i], bat->i2c_base + I2C_REG_DATA);

	writel(1, bat->i2c_base + I2C_REG_START);
	ret = me173x_i2c4_wait(bat, &status);
	me173x_i2c4_finish(bat);
	return ret;
}

static int me173x_i2c4_read(struct me173x_battery *bat, u8 *data,
			    unsigned int len)
{
	unsigned int i;
	u32 status;
	int ret;

	if (len == 0 || len > 8)
		return -EINVAL;
	ret = me173x_i2c4_configure(bat);
	if (ret)
		return ret;

	writel(I2C_IRQ_COMPLETE | I2C_IRQ_ACK_ERROR | I2C_IRQ_HS_NACK,
	       bat->i2c_base + I2C_REG_INTR_STAT);
	writel((BQ24156_ADDRESS << 1) | 1,
	       bat->i2c_base + I2C_REG_SLAVE_ADDR);
	writel(len, bat->i2c_base + I2C_REG_TRANSFER_LEN);
	writel(1, bat->i2c_base + I2C_REG_TRANSAC_LEN);
	writel(I2C_IRQ_COMPLETE | I2C_IRQ_ACK_ERROR | I2C_IRQ_HS_NACK,
	       bat->i2c_base + I2C_REG_INTR_MASK);
	writel(1, bat->i2c_base + I2C_REG_FIFO_ADDR_CLR);
	writel(I2C_CONTROL_ACK_ERROR | I2C_CONTROL_CLK_EXT,
	       bat->i2c_base + I2C_REG_CONTROL);
	writel(1, bat->i2c_base + I2C_REG_START);

	ret = me173x_i2c4_wait(bat, &status);
	if (!ret && (readl(bat->i2c_base + I2C_REG_FIFO_STAT) & BIT(0)))
		ret = -EIO;
	if (!ret) {
		for (i = 0; i < len; i++)
			data[i] = (u8)readl(bat->i2c_base + I2C_REG_DATA);
	}
	me173x_i2c4_finish(bat);
	return ret;
}

/* ----- BQ24156 register access ----- */

static int me173x_bq_read(struct me173x_battery *bat, u8 reg, u8 *val)
{
	int tries, ret = -EIO;

	for (tries = 0; tries < 3; tries++) {
		ret = me173x_i2c4_write(bat, &reg, 1);
		if (ret)
			continue;
		ret = me173x_i2c4_read(bat, val, 1);
		if (!ret)
			break;
	}
	return ret;
}

static int me173x_bq_write(struct me173x_battery *bat, u8 reg, u8 val)
{
	u8 data[2] = { reg, val };
	int tries, ret = -EIO;

	for (tries = 0; tries < 3; tries++) {
		ret = me173x_i2c4_write(bat, data, sizeof(data));
		if (!ret)
			break;
	}
	return ret;
}

/* BQ24156 charge current with the board's 68 mohm sense resistor:
 * 550 mA + 800/400/200/100 mA for CON4 bits 6/5/4/3.
 */
static int me173x_bq_charge_current_ma(u8 con4)
{
	int ma = 550;

	if (con4 & BIT(6))
		ma += 800;
	if (con4 & BIT(5))
		ma += 400;
	if (con4 & BIT(4))
		ma += 200;
	if (con4 & BIT(3))
		ma += 100;
	return ma;
}

static int me173x_bq_input_limit_ma(u8 con1)
{
	static const int limits[] = { 100, 500, 900, 1500 };

	return limits[(con1 >> 6) & 0x3];
}

/* ----- MT6320 AUXADC battery voltage (source 1) / sense (source 0) ----- */

static int me173x_auxadc_read_mv(struct me173x_battery *bat, u8 source,
				 u32 *mv)
{
	u32 sum = 0;
	int sample, count, ret;
	u16 result, trimmed;

	if (source == 1) {
		ret = me173x_pmic_update(bat, PMIC_AUXADC_CON14,
					 PMIC_AUXADC_NORM_SEL | PMIC_AUXADC_LBAT_SEL,
					 PMIC_AUXADC_NORM_SEL | PMIC_AUXADC_LBAT_SEL);
	} else {
		ret = me173x_pmic_update(bat, PMIC_AUXADC_CON14,
					 PMIC_AUXADC_NORM_SEL, 0);
	}
	if (ret)
		return ret;

	ret = me173x_pmic_update(bat, PMIC_TOP_CKPDN, PMIC_AUXADC_CK_PDN, 0);
	if (ret)
		return ret;
	ret = me173x_pmic_update(bat, PMIC_AUXADC_CON0, PMIC_AUXADC_SPL_MASK,
				 (u16)(3U << 7));
	if (ret)
		return ret;
	ret = me173x_pmic_update(bat, PMIC_AUXADC_CON0, PMIC_AUXADC_AVG_MASK,
				 (u16)(3U << 4));
	if (ret)
		return ret;
	ret = me173x_pmic_update(bat, PMIC_AUXADC_CON1,
				 PMIC_AUXADC_CHSEL_MASK, 0);
	if (ret)
		return ret;

	for (sample = 0; sample < 4; sample++) {
		ret = me173x_pmic_update(bat, PMIC_AUXADC_CON1,
					 PMIC_AUXADC_START, 0);
		if (ret)
			return ret;
		ret = me173x_pmic_update(bat, PMIC_AUXADC_CON1,
					 PMIC_AUXADC_START, PMIC_AUXADC_START);
		if (ret)
			return ret;

		for (count = 0; count < 5000; count++) {
			ret = me173x_pmic_read(bat, PMIC_AUXADC_ADC0, &result);
			if (ret)
				return ret;
			if (result & PMIC_ADC_READY)
				break;
			udelay(10);
		}
		if (count == 5000)
			return -ETIMEDOUT;

		ret = me173x_pmic_read(bat, PMIC_AUXADC_ADC11, &trimmed);
		if (ret)
			return ret;
		sum += (u32)(trimmed & PMIC_ADC_VALUE_MASK);
	}

	/* Stock divider ratio: 4x the ADC input (1.2 V full scale). */
	*mv = (sum / 4) * 4 * 1200 / 1024;
	me173x_pmic_update(bat, PMIC_AUXADC_CON0, PMIC_AUXADC_SPL_MASK,
			   (u16)(1U << 7));
	return 0;
}

/* ----- stock OCV profile (MTK battery_profile_t2_bat2, 25 C) ----- */

struct me173x_batt_point {
	u16 voltage_mv;
	u8 dod;
};

static const struct me173x_batt_point me173x_batt_profile[] = {
	{ 4190, 0 }, { 4171, 1 }, { 4155, 3 }, { 4141, 4 }, { 4127, 5 },
	{ 4114, 7 }, { 4101, 8 }, { 4089, 9 }, { 4077, 11 }, { 4066, 12 },
	{ 4053, 14 }, { 4041, 15 }, { 4029, 16 }, { 4018, 18 }, { 4007, 19 },
	{ 3997, 20 }, { 3987, 22 }, { 3978, 23 }, { 3969, 24 }, { 3961, 26 },
	{ 3952, 27 }, { 3944, 28 }, { 3935, 30 }, { 3927, 31 }, { 3919, 33 },
	{ 3912, 34 }, { 3904, 35 }, { 3896, 37 }, { 3887, 38 }, { 3876, 39 },
	{ 3863, 41 }, { 3851, 42 }, { 3842, 43 }, { 3834, 45 }, { 3827, 46 },
	{ 3821, 47 }, { 3816, 49 }, { 3811, 50 }, { 3807, 52 }, { 3803, 53 },
	{ 3799, 54 }, { 3795, 56 }, { 3792, 57 }, { 3789, 58 }, { 3786, 60 },
	{ 3784, 61 }, { 3781, 62 }, { 3779, 64 }, { 3778, 65 }, { 3776, 66 },
	{ 3774, 68 }, { 3772, 69 }, { 3769, 71 }, { 3764, 72 }, { 3759, 73 },
	{ 3754, 75 }, { 3749, 76 }, { 3744, 77 }, { 3740, 79 }, { 3736, 80 },
	{ 3731, 81 }, { 3725, 83 }, { 3718, 84 }, { 3711, 85 }, { 3704, 87 },
	{ 3695, 88 }, { 3685, 89 }, { 3681, 91 }, { 3677, 92 }, { 3672, 94 },
	{ 3662, 95 }, { 3629, 96 }, { 3570, 98 }, { 3490, 99 }, { 3370, 100 },
};

static int me173x_percent_from_voltage(u32 mv)
{
	unsigned int i;

	if (mv >= me173x_batt_profile[0].voltage_mv)
		return 100;
	if (mv <= me173x_batt_profile[ARRAY_SIZE(me173x_batt_profile) - 1].voltage_mv)
		return 0;

	for (i = 1; i < ARRAY_SIZE(me173x_batt_profile); i++) {
		if (mv >= me173x_batt_profile[i].voltage_mv) {
			u32 hi_v = me173x_batt_profile[i - 1].voltage_mv;
			u32 lo_v = me173x_batt_profile[i].voltage_mv;
			u32 lo_dod = me173x_batt_profile[i - 1].dod;
			u32 hi_dod = me173x_batt_profile[i].dod;
			u32 dod;

			dod = lo_dod + ((hi_v - mv) * (hi_dod - lo_dod)) / (hi_v - lo_v);
			return 100 - (int)dod;
		}
	}
	return 0;
}

/* ----- charger service (mirrors the UEFI ServiceCharger) ----- */

static int me173x_spm_pin_low(struct me173x_battery *bat)
{
	int ret;

	if (bat->spm_pin_configured)
		return 0;
	ret = me173x_pmic_update(bat, ME173X_SPM_MODE_ADDR,
				 ME173X_SPM_MODE_MASK, 0);
	if (ret)
		return ret;
	ret = me173x_pmic_write(bat, ME173X_SPM_DIR_ADDR, ME173X_SPM_BIT);
	if (ret)
		return ret;
	ret = me173x_pmic_write(bat, ME173X_SPM_OUT_RST, ME173X_SPM_BIT);
	if (!ret)
		bat->spm_pin_configured = true;
	return ret;
}

static int me173x_bq_configure(struct me173x_battery *bat)
{
	/* Same register profile as UEFI Me173xBatteryDxe/Android:
	 * CON1 = 0xC8: 1.5 A input limit, charge enabled.
	 * CON4 = 0x43: fast charge 1.35 A.
	 */
	if (me173x_bq_write(bat, BQ_CON6, 0xA8) ||
	    me173x_bq_write(bat, BQ_CON0, 0x80) ||
	    me173x_bq_write(bat, BQ_CON1, BQ_CON1_PROFILE) ||
	    me173x_bq_write(bat, BQ_CON2, 0xAA) ||
	    me173x_bq_write(bat, BQ_CON5, 0x04) ||
	    me173x_bq_write(bat, BQ_CON4, BQ_CON4_FAST_CHARGE))
		return -EIO;
	return 0;
}

static void me173x_battery_service(struct me173x_battery *bat)
{
	u16 chr_con0;
	u32 isense_mv = 0, bat_sense_mv = 0, vbatt_mv = 0;
	u8 con0 = 0, con1 = 0, con4 = 0, con5 = 0;
	int ret;

	ret = me173x_pmic_read(bat, PMIC_CHR_CON0, &chr_con0);
	if (ret)
		return;

	/* Kick the PMIC charger watchdog (TD=0, ~4 s timeout). */
	{
		u16 chr_con23 = 0, int_sta1 = 0;

		me173x_pmic_read(bat, PMIC_INT_STATUS1, &int_sta1);
		if (int_sta1 != bat->last_int_status1) {
			dev_info(bat->dev, "PMIC INT_STATUS1 0x%04x -> 0x%04x\n",
				 bat->last_int_status1, int_sta1);
			bat->last_int_status1 = int_sta1;
		}
		if (!me173x_pmic_read(bat, PMIC_CHR_CON23, &chr_con23)) {
			bat->last_chr_con23 = chr_con23;
			if (!(chr_con23 & BIT(4)) || (chr_con23 & 0xf)) {
				me173x_pmic_write(bat, PMIC_CHR_CON23,
						  (chr_con23 & ~0x1f) | BIT(4) | BIT(8));
				dev_warn(bat->dev, "PMIC CHRWDT reprogrammed (was 0x%04x)\n",
					 chr_con23);
			} else {
				me173x_pmic_write(bat, PMIC_CHR_CON23,
						  chr_con23 | BIT(8));
			}
		}
	}

	bat->charger_present = (chr_con0 & PMIC_CHRDET) &&
			       !(chr_con0 & PMIC_VCDT_HV_DET);
	if (!bat->charger_present) {
		bat->bq_configured = false;
		bat->charge_current_ma = 0;
		if (bat->voltage_mv)
			bat->status = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
		return;
	}

	if (!bat->bq_configured) {
		/* Configure once per cable insertion; rewriting the
		 * profile periodically makes the charger bounce.
		 */
		if (!me173x_bq_configure(bat))
			bat->bq_configured = true;
	} else {
		/* Kick the charger watchdog, keep the UEFI/Android profile
		 * and clear the low-current mode the chip re-enters itself.
		 * The BQ24156 may autonomously drop IINLIM to 500 mA or the
		 * charge current to 550 mA even on a capable charger, so put
		 * both back whenever it changes them.
		 */
		me173x_bq_write(bat, BQ_CON0, 0x80);
		if (!me173x_bq_read(bat, BQ_CON1, &con1) &&
		    con1 != BQ_CON1_PROFILE)
			me173x_bq_write(bat, BQ_CON1, BQ_CON1_PROFILE);
		if (!me173x_bq_read(bat, BQ_CON4, &con4) &&
		    con4 != BQ_CON4_FAST_CHARGE)
			me173x_bq_write(bat, BQ_CON4, BQ_CON4_FAST_CHARGE);
		if (!me173x_bq_read(bat, BQ_CON5, &con5) &&
		    (con5 & BQ_CON5_LOW_CHG))
			me173x_bq_write(bat, BQ_CON5, con5 & ~BQ_CON5_LOW_CHG);
	}

	/* Measure battery voltage and the charge shunt drop. */
	if (!me173x_auxadc_read_mv(bat, 1, &isense_mv) &&
	    !me173x_auxadc_read_mv(bat, 0, &bat_sense_mv)) {
		vbatt_mv = isense_mv;
		bat->voltage_mv = vbatt_mv;
		bat->percent = me173x_percent_from_voltage(vbatt_mv);
		if (isense_mv > bat_sense_mv)
			bat->charge_current_ma =
				(int)((isense_mv - bat_sense_mv) * 1000U /
				      ME173X_SHUNT_MILLIOHM);
		else
			bat->charge_current_ma = 0;
	}

	if (bat->bq_configured) {
		/* False "charge done" at a low battery: toggle CE to
		 * start a fresh charge cycle (Android does the same).
		 */
		if (!me173x_bq_read(bat, BQ_CON0, &con0) &&
		    (((con0 & BQ_CON0_STAT_MASK) >> BQ_CON0_STAT_SHIFT) == 2) &&
		    vbatt_mv && vbatt_mv < 4100) {
			if (!me173x_bq_read(bat, BQ_CON1, &con1)) {
				me173x_bq_write(bat, BQ_CON1,
						(con1 & ~BQ_CON1_HZ) | BQ_CON1_CE);
				msleep(10);
				me173x_bq_write(bat, BQ_CON1,
						con1 & ~(BQ_CON1_CE | BQ_CON1_HZ));
				me173x_bq_write(bat, BQ_CON0, 0x80);
			}
		}
		me173x_spm_pin_low(bat);
	}

	if (me173x_bq_read(bat, BQ_CON0, &bat->bq_con0) ||
	    me173x_bq_read(bat, BQ_CON1, &bat->bq_con1) ||
	    me173x_bq_read(bat, BQ_CON4, &bat->bq_con4) ||
	    me173x_bq_read(bat, BQ_CON5, &bat->bq_con5)) {
		/* Charger stopped answering; reconfigure next tick. */
		bat->bq_configured = false;
		bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
		return;
	}

	bat->input_limit_ma = me173x_bq_input_limit_ma(bat->bq_con1);
	switch ((bat->bq_con0 & BQ_CON0_STAT_MASK) >> BQ_CON0_STAT_SHIFT) {
	case 1:
		bat->status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case 2:
		bat->status = POWER_SUPPLY_STATUS_FULL;
		break;
	case 0:
		bat->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}
	if (bat->status != POWER_SUPPLY_STATUS_CHARGING)
		bat->charge_current_ma = 0;

	/* Bring-up visibility: log whenever the picture changes. */
	if (bat->voltage_mv != bat->last_log_mv ||
	    bat->percent != bat->last_log_percent ||
	    bat->status != bat->last_log_status ||
	    bat->bq_con1 != bat->last_log_con1 ||
	    bat->bq_con4 != bat->last_log_con4 ||
	    bat->bq_con5 != bat->last_log_con5) {
		bat->last_log_mv = bat->voltage_mv;
		bat->last_log_percent = bat->percent;
		bat->last_log_status = bat->status;
		bat->last_log_con1 = bat->bq_con1;
		bat->last_log_con4 = bat->bq_con4;
		bat->last_log_con5 = bat->bq_con5;
		dev_info(bat->dev,
			 "VBAT=%u mV pct=%d I=%d mA status=%d charger=%d input=%d mA CON0=0x%02x CON1=0x%02x CON4=0x%02x CON5=0x%02x\n",
			 bat->voltage_mv, bat->percent, bat->charge_current_ma,
			 bat->status, bat->charger_present,
			 bat->input_limit_ma, bat->bq_con0,
			 bat->bq_con1, bat->bq_con4, bat->bq_con5);
	}
}

static void me173x_battery_work(struct work_struct *work)
{
	struct me173x_battery *bat = container_of(to_delayed_work(work),
						  struct me173x_battery, work);
	u32 old_voltage = bat->voltage_mv;
	int old_percent = bat->percent, old_status = bat->status;
	bool old_present = bat->charger_present;

	mutex_lock(&bat->lock);
	me173x_battery_service(bat);
	mutex_unlock(&bat->lock);

	if (bat->voltage_mv != old_voltage || bat->percent != old_percent ||
	    bat->status != old_status || bat->charger_present != old_present) {
		power_supply_changed(bat->bat_psy);
		power_supply_changed(bat->usb_psy);
	}

	schedule_delayed_work(&bat->work,
			      msecs_to_jiffies(ME173X_SERVICE_MS));
}

/* ----- power_supply properties (cached values only) ----- */

static int me173x_bat_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct me173x_battery *bat = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = bat->status;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!bat->voltage_mv)
			return -ENODATA;
		val->intval = (int)(bat->voltage_mv * 1000U);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* positive = discharging (power_supply convention) */
		if (bat->status == POWER_SUPPLY_STATUS_CHARGING ||
		    bat->status == POWER_SUPPLY_STATUS_FULL)
			val->intval = -bat->charge_current_ma * 1000;
		else
			val->intval = 0;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		/* mV x mA = uW, no division needed. */
		val->intval = (int)(bat->voltage_mv *
				    (bat->status == POWER_SUPPLY_STATUS_CHARGING ||
				     bat->status == POWER_SUPPLY_STATUS_FULL ?
				     -bat->charge_current_ma :
				     bat->charge_current_ma));
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = bat->percent;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		if (bat->percent >= 100)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
		else if (bat->percent >= 95)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
		else if (bat->percent >= 80)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
		else if (bat->percent >= 20)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
		else
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = bat->voltage_mv != 0;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		switch (bat->status) {
		case POWER_SUPPLY_STATUS_CHARGING:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case POWER_SUPPLY_STATUS_FULL:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		}
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = (bat->bq_con0 & BQ_CON0_FAULT_MASK) ?
			      POWER_SUPPLY_HEALTH_UNKNOWN :
			      POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = 3700000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = 4200000;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		/* 3688 mAh at 3.7 V nominal, in uWh */
		val->intval = 3688 * 3700;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int me173x_usb_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct me173x_battery *bat = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = bat->charger_present;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = bat->charger_present ? 5000000 : 0;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = bat->charger_present ?
			      bat->input_limit_ma * 1000 : 0;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = (bat->charger_present &&
			       bat->status == POWER_SUPPLY_STATUS_CHARGING) ?
			      me173x_bq_charge_current_ma(bat->bq_con4) * 1000 :
			      0;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = bat->status;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = bat->charger_present ?
			      POWER_SUPPLY_USB_TYPE_SDP :
			      POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static enum power_supply_property me173x_bat_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
};

static enum power_supply_property me173x_usb_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static struct power_supply_desc me173x_bat_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = me173x_bat_properties,
	.num_properties = ARRAY_SIZE(me173x_bat_properties),
	.get_property = me173x_bat_get_property,
};

static struct power_supply_desc me173x_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = me173x_usb_properties,
	.num_properties = ARRAY_SIZE(me173x_usb_properties),
	.get_property = me173x_usb_get_property,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
};

static int me173x_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config psy_cfg = { };
	struct me173x_battery *bat;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;
	bat->dev = dev;
	bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
	mutex_init(&bat->lock);
	INIT_DELAYED_WORK(&bat->work, me173x_battery_work);

	bat->input_limit_ma = 1500;

	bat->i2c_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bat->i2c_base))
		return PTR_ERR(bat->i2c_base);

	/* PERI_PDN0_CLR is shared with other blocks; map without
	 * requesting the region (see me173x-kpd for the same pattern).
	 */
	bat->peri_base = devm_ioremap(dev, PERI_PDN0_BASE, SZ_4K);
	if (!bat->peri_base)
		return -ENOMEM;

	if (!me173x_pwrap_ready()) {
		dev_err(dev, "MT6320 pwrap driver not ready\n");
		return -EPROBE_DEFER;
	}

	platform_set_drvdata(pdev, bat);

	/*
	 * The PMIC charger watchdog (CHRWDT) is armed by the
	 * bootloader.  Like the stock charger driver, keep it
	 * enabled with the shortest timeout (TD=0) and kick it
	 * every second from the service work; mask its interrupt
	 * so a missed kick can never storm the CPU.  (Disabling
	 * it outright was tried first and the machine still died
	 * at ~330 s, so this may not be the (only) culprit - the
	 * CHR_CON23/INT_STATUS1 logs below will show it.)
	 */
	{
		u16 chr_con23 = 0, int_en = 0, after = 0;

		if (!me173x_pmic_read(bat, PMIC_CHR_CON23, &chr_con23)) {
			u16 want = (chr_con23 & ~0x1f) | BIT(4) | BIT(8);

			dev_info(dev, "PMIC CHR_CON23=0x%04x TD=%u EN=%d WR=%d\n",
				 chr_con23, chr_con23 & 0xf,
				 !!(chr_con23 & BIT(4)), !!(chr_con23 & BIT(8)));
			me173x_pmic_write(bat, PMIC_CHR_CON23, want);
			me173x_pmic_read(bat, PMIC_CHR_CON23, &after);
			dev_info(dev, "PMIC CHRWDT TD=0 EN=1 set, CHR_CON23=0x%04x\n",
				 after);
		}
		if (!me173x_pmic_read(bat, PMIC_INT_EN_A, &int_en) &&
		    (int_en & BIT(8))) {
			me173x_pmic_write(bat, PMIC_INT_EN_A, int_en & ~BIT(8));
			dev_info(dev, "PMIC watchdog interrupt masked (INT_EN 0x%04x)\n",
				 int_en);
		}
		{
			u16 fg = 0, ia = 0, ib = 0, sa = 0, sb = 0;

			me173x_pmic_read(bat, PMIC_FGADC_CON0, &fg);
			me173x_pmic_read(bat, PMIC_INT_EN_A, &ia);
			me173x_pmic_read(bat, PMIC_INT_EN_B, &ib);
			me173x_pmic_read(bat, PMIC_INT_STATUS0, &sa);
			me173x_pmic_read(bat, PMIC_INT_STATUS1, &sb);
			dev_info(dev, "PMIC FGADC_CON0=0x%04x INT_EN=0x%04x/0x%04x INT_STA=0x%04x/0x%04x\n",
				 fg, ia, ib, sa, sb);
		}
	}

	psy_cfg.drv_data = bat;
	bat->bat_psy = devm_power_supply_register(dev, &me173x_bat_desc,
						  &psy_cfg);
	if (IS_ERR(bat->bat_psy))
		return PTR_ERR(bat->bat_psy);
	bat->usb_psy = devm_power_supply_register(dev, &me173x_usb_desc,
						  &psy_cfg);
	if (IS_ERR(bat->usb_psy))
		return PTR_ERR(bat->usb_psy);

	schedule_delayed_work(&bat->work, 0);

	ret = me173x_i2c4_configure(bat);
	if (ret)
		dev_warn(dev, "I2C4 configure failed %d (will retry)\n", ret);

	dev_info(dev, "BQ24156 charger ready, target %d mA\n",
		 me173x_bq_charge_current_ma(BQ_CON4_FAST_CHARGE));
	return 0;
}

static void me173x_battery_remove(struct platform_device *pdev)
{
	struct me173x_battery *bat = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&bat->work);
	/*
	 * The BQ24156 itself keeps the last programmed profile; its
	 * watchdog stops charging on its own once kicking stops.
	 */
	mutex_destroy(&bat->lock);
}

static int me173x_battery_suspend(struct device *dev)
{
	struct me173x_battery *bat = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&bat->work);
	return 0;
}

static int me173x_battery_resume(struct device *dev)
{
	struct me173x_battery *bat = dev_get_drvdata(dev);

	/* The BQ watchdog expires during suspend; reconfigure fully. */
	bat->bq_configured = false;
	bat->i2c_pins_configured = false;
	bat->spm_pin_configured = false;
	schedule_delayed_work(&bat->work, 0);
	return 0;
}

static const struct dev_pm_ops me173x_battery_pm_ops = {
	.suspend = me173x_battery_suspend,
	.resume = me173x_battery_resume,
};

static const struct of_device_id me173x_battery_of_match[] = {
	{ .compatible = "me173x,battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_battery_of_match);

static struct platform_driver me173x_battery_driver = {
	.probe = me173x_battery_probe,
	.remove = me173x_battery_remove,
	.driver = {
		.name = "me173x-battery",
		.of_match_table = me173x_battery_of_match,
		.pm = &me173x_battery_pm_ops,
	},
};
module_platform_driver(me173x_battery_driver);

MODULE_DESCRIPTION("ME173X battery charger (BQ24156) and battery monitor");
MODULE_LICENSE("GPL");
