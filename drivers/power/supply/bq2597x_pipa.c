// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI BQ25970 / Southchip SC8551 / NuVolta NU2105 2:1 charge pump driver
 * for Xiaomi Pad 6 (pipa / SM8250).
 *
 * Pure-integer ADC scaling, hardware OVP/OCP/UCP/watchdog protection, and
 * fault-latching IRQ handler designed for safe USB-PD PPS coordination with
 * pipa_fg_monitor.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>

#include "bq2597x_pipa.h"

#define BQ2597X_REG_BAT_OVP		0x00
#define BQ2597X_REG_BAT_OVP_ALM		0x01
#define BQ2597X_REG_BAT_OCP		0x02
#define BQ2597X_REG_BAT_OCP_ALM		0x03
#define BQ2597X_REG_BAT_UCP_ALM		0x04
#define BQ2597X_REG_AC_OVP		0x05
#define BQ2597X_REG_BUS_OVP		0x06
#define BQ2597X_REG_BUS_OVP_ALM		0x07
#define BQ2597X_REG_BUS_OCP		0x08
#define BQ2597X_REG_BUS_OCP_ALM		0x09
#define BQ2597X_REG_CONVERTER_STAT	0x0a
#define BQ2597X_REG_CONTROL		0x0b
#define BQ2597X_REG_CHG_CTRL		0x0c
#define BQ2597X_REG_INT_STAT		0x0d
#define BQ2597X_REG_INT_FLAG		0x0e
#define BQ2597X_REG_INT_MASK		0x0f
#define BQ2597X_REG_FLT_STAT		0x10
#define BQ2597X_REG_FLT_FLAG		0x11
#define BQ2597X_REG_FLT_MASK		0x12
#define BQ2597X_REG_PART_INFO		0x13
#define BQ2597X_REG_ADC_CTRL		0x14
#define BQ2597X_REG_ADC_FN_DIS		0x15
#define BQ2597X_REG_ADC_BASE		0x16
#define BQ2597X_REG_TDIE_ALM		0x2a
#define BQ2597X_REG_REGULATION_CTRL	0x2b
#define BQ2597X_REG_REGULATION_CFG	0x2c
#define BQ2597X_REG_REGULATION_FLAG	0x2d
#define BQ2597X_REG_DEGLITCH		0x2e
#define SC8551_REG_ADC_CAL		0x34

#define BQ2597X_DEV_ID_BQ25970		0x10
#define BQ2597X_DEV_ID_BQ25968		0x16
#define BQ2597X_DEV_ID_SC8551		0x00
#define BQ2597X_DEV_ID_SC8551A		0x51
#define BQ2597X_DEV_ID_NU2105		0xc0

#define BQ2597X_CHG_EN_BIT		BIT(7)
#define BQ2597X_TSBUS_DIS_BIT		BIT(2)
#define BQ2597X_TSBAT_DIS_BIT		BIT(1)
#define BQ2597X_TDIE_DIS_BIT		BIT(0)

#define BQ2597X_REG_RST_BIT		BIT(7)
#define BQ2597X_WDT_DIS_BIT		BIT(2)
#define BQ2597X_WDT_TIME_MASK		GENMASK(1, 0)
#define BQ2597X_WDT_5S			2

#define BQ2597X_STAT_TSHUT_FLAG		BIT(7)
#define BQ2597X_STAT_TSHUT_STAT		BIT(6)
#define BQ2597X_STAT_VBUS_ERR_LO	BIT(5)
#define BQ2597X_STAT_VBUS_ERR_HI	BIT(4)
#define BQ2597X_STAT_SS_TIMEOUT		BIT(3)
#define BQ2597X_STAT_CONV_SWITCHING	BIT(2)
#define BQ2597X_STAT_CONV_OCP		BIT(1)
#define BQ2597X_STAT_PIN_DIAG_FAIL	BIT(0)

/* Software fault bitmask */
#define CP_FLT_BAT_OVP			BIT(0)
#define CP_FLT_BAT_OCP			BIT(1)
#define CP_FLT_BUS_OVP			BIT(2)
#define CP_FLT_BUS_OCP			BIT(3)
#define CP_FLT_TSHUT			BIT(4)
#define CP_FLT_CONV_OCP			BIT(5)
#define CP_FLT_SS_TIMEOUT		BIT(6)
#define CP_FLT_WD_TIMEOUT		BIT(7)
#define CP_FLT_TDIE_ALM			BIT(8)

enum bq2597x_vendor {
	VENDOR_BQ25970,
	VENDOR_BQ25968,
	VENDOR_SC8551,
	VENDOR_NU2105,
};

enum bq2597x_adc_ch {
	ADC_IBUS = 0,
	ADC_VBUS = 1,
	ADC_VAC  = 2,
	ADC_VOUT = 3,
	ADC_VBAT = 4,
	ADC_IBAT = 5,
	ADC_TBUS = 6,
	ADC_TBAT = 7,
	ADC_TDIE = 8,
};

struct bq2597x_pipa {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
	struct kref ref;
	enum bq2597x_vendor vendor;
	u8 part_info;
	u32 bat_ovp_mv;
	u32 bus_ovp_mv;
	u32 bus_ovp_alm_mv;
	u32 bus_ocp_ma;
	u32 bus_ocp_alm_ma;
	u32 ac_ovp_v;
	u32 fault_latched;
	bool enabled;
};

static DEFINE_MUTEX(g_cp_lock);
static struct bq2597x_pipa *g_cp_instance;

static const struct regmap_config bq2597x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x36,
};

static void bq2597x_pipa_release(struct kref *ref)
{
	struct bq2597x_pipa *cp = container_of(ref, struct bq2597x_pipa, ref);

	kfree(cp);
}

struct bq2597x_pipa *bq2597x_pipa_get(void)
{
	struct bq2597x_pipa *cp;

	mutex_lock(&g_cp_lock);
	cp = g_cp_instance;
	if (cp)
		kref_get(&cp->ref);
	mutex_unlock(&g_cp_lock);
	return cp;
}
EXPORT_SYMBOL_GPL(bq2597x_pipa_get);

void bq2597x_pipa_put(struct bq2597x_pipa *cp)
{
	if (cp)
		kref_put(&cp->ref, bq2597x_pipa_release);
}
EXPORT_SYMBOL_GPL(bq2597x_pipa_put);

const char *bq2597x_pipa_vendor_name(struct bq2597x_pipa *cp)
{
	if (!cp)
		return "none";

	switch (cp->vendor) {
	case VENDOR_SC8551:
		return "SC8551";
	case VENDOR_NU2105:
		return "NU2105";
	case VENDOR_BQ25968:
		return "BQ25968";
	default:
		return "BQ25970";
	}
}
EXPORT_SYMBOL_GPL(bq2597x_pipa_vendor_name);

static int bq2597x_read_adc(struct bq2597x_pipa *cp, enum bq2597x_adc_ch ch,
			    int *out)
{
	u8 buf[2];
	s16 raw;
	int ret;

	ret = regmap_bulk_read(cp->regmap, BQ2597X_REG_ADC_BASE + (ch << 1),
			       buf, 2);
	if (ret)
		return ret;

	raw = (s16)(((u16)buf[0] << 8) | buf[1]);

	if (cp->vendor == VENDOR_SC8551) {
		switch (ch) {
		case ADC_IBUS:
			*out = DIV_ROUND_CLOSEST((int)raw * 15625, 10000);
			break;
		case ADC_VBUS:
			*out = DIV_ROUND_CLOSEST((int)raw * 375, 100);
			break;
		case ADC_VAC:
			*out = (int)raw * 5;
			break;
		case ADC_VOUT:
			*out = DIV_ROUND_CLOSEST((int)raw * 125, 100);
			break;
		case ADC_VBAT:
			*out = DIV_ROUND_CLOSEST((int)raw * 12575, 10000);
			break;
		case ADC_IBAT:
			*out = DIV_ROUND_CLOSEST((int)raw * 3125, 1000);
			break;
		case ADC_TDIE:
			/* 0.5 C/LSB -> deci-C */
			*out = (int)raw * 5;
			break;
		default:
			*out = raw;
			break;
		}
	} else if (cp->vendor == VENDOR_NU2105) {
		if (ch == ADC_VBAT)
			*out = DIV_ROUND_CLOSEST((int)raw * 10018, 10000);
		else if (ch == ADC_TDIE)
			*out = (int)raw * 5;
		else
			*out = raw;
	} else {
		if (ch == ADC_TDIE)
			*out = (int)raw * 5;
		else
			*out = raw;
	}

	return 0;
}

static int bq2597x_configure_protections(struct bq2597x_pipa *cp)
{
	u32 bat_ovp_base = (cp->vendor == VENDOR_SC8551) ? 3500 : 3475;
	u8 val;
	int ret;

	/* BAT OVP enabled (bit 7 = 0), threshold = bat_ovp_mv (4550 mV) */
	val = clamp_t(u32, (cp->bat_ovp_mv - bat_ovp_base) / 25, 0, 0x3f);
	ret = regmap_write(cp->regmap, BQ2597X_REG_BAT_OVP, val);
	if (ret)
		return ret;

	/* BAT OVP alarm disabled, BAT OCP/UCP disabled (handled via BUS OCP + FG) */
	regmap_update_bits(cp->regmap, BQ2597X_REG_BAT_OVP_ALM, BIT(7), BIT(7));
	regmap_update_bits(cp->regmap, BQ2597X_REG_BAT_OCP, BIT(7), BIT(7));
	regmap_update_bits(cp->regmap, BQ2597X_REG_BAT_OCP_ALM, BIT(7), BIT(7));
	regmap_update_bits(cp->regmap, BQ2597X_REG_BAT_UCP_ALM, BIT(7), BIT(7));

	/* AC OVP (14 V on BQ25970/SC8551, 12 V on NU2105) */
	val = clamp_t(u32, (cp->vendor == VENDOR_NU2105 ? 12 : cp->ac_ovp_v) - 11,
		      0, 7);
	ret = regmap_update_bits(cp->regmap, BQ2597X_REG_AC_OVP, 0x07, val);
	if (ret)
		return ret;

	/* BUS OVP threshold (12000 mV) */
	val = clamp_t(u32, (cp->bus_ovp_mv - 5950) / 50, 0, 0x7f);
	ret = regmap_update_bits(cp->regmap, BQ2597X_REG_BUS_OVP, 0x7f, val);
	if (ret)
		return ret;

	/* BUS OVP alarm enabled (bit 7 = 0, 11000 mV) */
	val = clamp_t(u32, (cp->bus_ovp_alm_mv - 6000) / 50, 0, 0x7f);
	ret = regmap_write(cp->regmap, BQ2597X_REG_BUS_OVP_ALM, val);
	if (ret)
		return ret;

	/* BUS OCP enabled (bit 7 = 0, 3800 mA) */
	val = clamp_t(u32, (cp->bus_ocp_ma - 1000) / 250, 0, 0x0f);
	ret = regmap_update_bits(cp->regmap, BQ2597X_REG_BUS_OCP, 0x8f, val);
	if (ret)
		return ret;

	/* BUS OCP alarm enabled (bit 7 = 0, 3500 mA) */
	val = clamp_t(u32, cp->bus_ocp_alm_ma / 50, 0, 0x7f);
	ret = regmap_write(cp->regmap, BQ2597X_REG_BUS_OCP_ALM, val);
	if (ret)
		return ret;

	/*
	 * Disable external TSBUS/TSBAT thermistors (not populated on pipa),
	 * keep internal TDIE protection enabled (bit 0 = 0), and keep CHG_EN=0.
	 */
	ret = regmap_update_bits(cp->regmap, BQ2597X_REG_CHG_CTRL,
				 BQ2597X_TSBUS_DIS_BIT | BQ2597X_TSBAT_DIS_BIT |
				 BQ2597X_TDIE_DIS_BIT,
				 BQ2597X_TSBUS_DIS_BIT | BQ2597X_TSBAT_DIS_BIT);
	if (ret)
		return ret;

	/* TDIE alarm at 125 C: (125 - 30) * 2 = 190 */
	regmap_write(cp->regmap, BQ2597X_REG_TDIE_ALM, 190);

	/* SS timeout 1500 ms (6 << 5), IBUS UCP rise 300 mA (0), sense R 2 mOhm */
	regmap_update_bits(cp->regmap, BQ2597X_REG_REGULATION_CTRL,
			   0xe0 | BIT(4) | BIT(2) | BIT(1), 6 << 5);

	/* Continuous 13-bit averaged ADC on IBUS, VBUS, VAC, VBAT, TDIE */
	regmap_write(cp->regmap, BQ2597X_REG_ADC_CTRL, 0x80 | (2 << 4) | BIT(3));
	/* REG_15 bits disable channels: enable VBUS(7), VAC(6), VBAT(4), TDIE(0); disable VOUT(5), IBAT(3), TSBUS(2), TSBAT(1) */
	regmap_write(cp->regmap, BQ2597X_REG_ADC_FN_DIS,
		     BIT(5) | BIT(3) | BIT(2) | BIT(1));
	if (cp->vendor == VENDOR_SC8551)
		regmap_write(cp->regmap, SC8551_REG_ADC_CAL, 0x01);

	/* Mask noisy ADC_DONE and disabled battery alarms, keep BUS/BAT OVP/OCP faults unmasked */
	regmap_write(cp->regmap, BQ2597X_REG_INT_MASK,
		     BIT(7) | BIT(6) | BIT(3) | BIT(0));
	regmap_write(cp->regmap, BQ2597X_REG_FLT_MASK,
		     BIT(6) | BIT(2) | BIT(1));

	return 0;
}

static int bq2597x_init_nu2105_defaults(struct bq2597x_pipa *cp)
{
	static const struct {
		u8 reg;
		u8 val;
	} seq[] = {
		{ 0x00, 0x3d }, { 0x01, 0x34 }, { 0x02, 0x3c }, { 0x03, 0x37 },
		{ 0x04, 0x28 }, { 0x05, 0x1d }, { 0x06, 0x51 }, { 0x07, 0x46 },
		{ 0x08, 0x0c }, { 0x09, 0x4c }, { 0x0b, 0x44 }, { 0x0c, 0x17 },
		{ 0x0f, 0x01 }, { 0x12, 0x0e }, { 0x14, 0xa8 }, { 0x15, 0x06 },
		{ 0x28, 0x28 }, { 0x29, 0x28 }, { 0x2a, 0xc8 }, { 0x2b, 0xe4 },
		{ 0x2c, 0x00 }, { 0x2d, 0x00 }, { 0x2e, 0x18 }, { 0x2f, 0x20 },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = regmap_write(cp->regmap, seq[i].reg, seq[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static u32 bq2597x_read_and_latch_faults_locked(struct bq2597x_pipa *cp)
{
	unsigned int flt_flag = 0, conv_stat = 0, ctrl = 0;
	u32 mask = 0;

	if (!regmap_read(cp->regmap, BQ2597X_REG_FLT_FLAG, &flt_flag)) {
		if (flt_flag & BIT(7))
			mask |= CP_FLT_BAT_OVP;
		if (flt_flag & BIT(6))
			mask |= CP_FLT_BAT_OCP;
		if (flt_flag & BIT(5))
			mask |= CP_FLT_BUS_OVP;
		if (flt_flag & BIT(4))
			mask |= CP_FLT_BUS_OCP;
		if (flt_flag & BIT(0))
			mask |= CP_FLT_TDIE_ALM;
	}

	if (!regmap_read(cp->regmap, BQ2597X_REG_CONVERTER_STAT, &conv_stat)) {
		if (conv_stat & (BQ2597X_STAT_TSHUT_FLAG | BQ2597X_STAT_TSHUT_STAT))
			mask |= CP_FLT_TSHUT;
		if (conv_stat & BQ2597X_STAT_CONV_OCP)
			mask |= CP_FLT_CONV_OCP;
		if (conv_stat & BQ2597X_STAT_SS_TIMEOUT)
			mask |= CP_FLT_SS_TIMEOUT;
	}

	if (!regmap_read(cp->regmap, BQ2597X_REG_CONTROL, &ctrl)) {
		if (ctrl & BIT(3))
			mask |= CP_FLT_WD_TIMEOUT;
	}

	if (mask)
		cp->fault_latched |= mask;

	return cp->fault_latched;
}

int bq2597x_pipa_get_telemetry(struct bq2597x_pipa *cp,
			       struct bq2597x_telemetry *t)
{
	unsigned int conv_stat = 0, chg_ctrl = 0;
	int ret;

	if (!cp || !t)
		return -EINVAL;

	memset(t, 0, sizeof(*t));
	mutex_lock(&cp->lock);

	ret = bq2597x_read_adc(cp, ADC_VBUS, &t->vbus_mv);
	if (ret)
		goto out;
	ret = bq2597x_read_adc(cp, ADC_VAC, &t->vac_mv);
	if (ret)
		goto out;
	ret = bq2597x_read_adc(cp, ADC_VBAT, &t->vbat_mv);
	if (ret)
		goto out;
	ret = bq2597x_read_adc(cp, ADC_IBUS, &t->ibus_ma);
	if (ret)
		goto out;
	ret = bq2597x_read_adc(cp, ADC_TDIE, &t->tdie_dc);
	if (ret)
		goto out;

	ret = regmap_read(cp->regmap, BQ2597X_REG_CHG_CTRL, &chg_ctrl);
	if (ret)
		goto out;
	t->charging = !!(chg_ctrl & BQ2597X_CHG_EN_BIT);

	ret = regmap_read(cp->regmap, BQ2597X_REG_CONVERTER_STAT, &conv_stat);
	if (ret)
		goto out;
	t->switching = !!(conv_stat & BQ2597X_STAT_CONV_SWITCHING);
	t->vbus_err_lo = !!(conv_stat & BQ2597X_STAT_VBUS_ERR_LO);
	t->vbus_err_hi = !!(conv_stat & BQ2597X_STAT_VBUS_ERR_HI);

	t->fault_mask = bq2597x_read_and_latch_faults_locked(cp);

out:
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(bq2597x_pipa_get_telemetry);

int bq2597x_pipa_set_enable(struct bq2597x_pipa *cp, bool enable)
{
	int ret;

	if (!cp)
		return -ENODEV;

	mutex_lock(&cp->lock);
	if (enable) {
		unsigned int ctrl = 0;

		ret = bq2597x_configure_protections(cp);
		if (ret)
			goto out;

		/* Enable 5s hardware watchdog unconditionally (never skip write) */
		ret = regmap_read(cp->regmap, BQ2597X_REG_CONTROL, &ctrl);
		if (ret)
			goto out;
		ctrl &= ~(BQ2597X_REG_RST_BIT | BQ2597X_WDT_DIS_BIT |
			  BQ2597X_WDT_TIME_MASK);
		ctrl |= BQ2597X_WDT_5S;
		ret = regmap_write(cp->regmap, BQ2597X_REG_CONTROL, ctrl);
		if (ret)
			goto out;

		ret = regmap_update_bits(cp->regmap, BQ2597X_REG_CHG_CTRL,
					 BQ2597X_CHG_EN_BIT, BQ2597X_CHG_EN_BIT);
		if (!ret)
			cp->enabled = true;
	} else {
		ret = regmap_update_bits(cp->regmap, BQ2597X_REG_CHG_CTRL,
					 BQ2597X_CHG_EN_BIT, 0);
		/* Disable watchdog once charge pump is safely off */
		regmap_update_bits(cp->regmap, BQ2597X_REG_CONTROL,
				   BQ2597X_WDT_DIS_BIT, BQ2597X_WDT_DIS_BIT);
		cp->enabled = false;
	}

out:
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(bq2597x_pipa_set_enable);

int bq2597x_pipa_kick_wdt(struct bq2597x_pipa *cp)
{
	unsigned int ctrl = 0;
	int ret = 0;

	if (!cp)
		return -ENODEV;

	mutex_lock(&cp->lock);
	if (cp->enabled) {
		/*
		 * Always issue an actual I2C write; regmap_update_bits() skips
		 * unchanged values, which lets the 5s hardware watchdog expire
		 * and shut down the charge pump.
		 */
		ret = regmap_read(cp->regmap, BQ2597X_REG_CONTROL, &ctrl);
		if (!ret) {
			ctrl &= ~(BQ2597X_REG_RST_BIT | BQ2597X_WDT_DIS_BIT |
				  BQ2597X_WDT_TIME_MASK);
			ctrl |= BQ2597X_WDT_5S;
			ret = regmap_write(cp->regmap, BQ2597X_REG_CONTROL,
					   ctrl);
		}
	}
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(bq2597x_pipa_kick_wdt);

void bq2597x_pipa_clear_faults(struct bq2597x_pipa *cp)
{
	unsigned int dummy;

	if (!cp)
		return;

	mutex_lock(&cp->lock);
	regmap_read(cp->regmap, BQ2597X_REG_CONTROL, &dummy);
	regmap_read(cp->regmap, BQ2597X_REG_INT_FLAG, &dummy);
	regmap_read(cp->regmap, BQ2597X_REG_FLT_FLAG, &dummy);
	regmap_read(cp->regmap, BQ2597X_REG_CONVERTER_STAT, &dummy);
	cp->fault_latched = 0;
	mutex_unlock(&cp->lock);
}
EXPORT_SYMBOL_GPL(bq2597x_pipa_clear_faults);

static irqreturn_t bq2597x_pipa_irq(int irq, void *data)
{
	struct bq2597x_pipa *cp = data;
	unsigned int int_flag = 0;
	u32 faults;

	mutex_lock(&cp->lock);
	regmap_read(cp->regmap, BQ2597X_REG_INT_FLAG, &int_flag);
	faults = bq2597x_read_and_latch_faults_locked(cp);

	if (faults && cp->enabled) {
		dev_warn(cp->dev,
			 "charge pump fault (mask=%#x int=%#x), disabling CP\n",
			 faults, int_flag);
		regmap_update_bits(cp->regmap, BQ2597X_REG_CHG_CTRL,
				   BQ2597X_CHG_EN_BIT, 0);
		regmap_update_bits(cp->regmap, BQ2597X_REG_CONTROL,
				   BQ2597X_WDT_DIS_BIT, BQ2597X_WDT_DIS_BIT);
		cp->enabled = false;
	}
	mutex_unlock(&cp->lock);

	return IRQ_HANDLED;
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct bq2597x_pipa *cp = dev_get_drvdata(dev);
	struct bq2597x_telemetry t;
	int ret;

	ret = bq2597x_pipa_get_telemetry(cp, &t);
	if (ret)
		return ret;

	return sysfs_emit(buf,
			  "vendor=%s id=0x%02x en=%d sw=%d vbus=%dmV vac=%dmV vbat=%dmV ibus=%dmA tdie=%d.%dC err_lo=%d err_hi=%d fault=0x%x\n",
			  bq2597x_pipa_vendor_name(cp), cp->part_info,
			  t.charging, t.switching, t.vbus_mv, t.vac_mv,
			  t.vbat_mv, t.ibus_ma, t.tdie_dc / 10,
			  abs(t.tdie_dc % 10), t.vbus_err_lo, t.vbus_err_hi,
			  t.fault_mask);
}
static DEVICE_ATTR_RO(status);

static struct attribute *bq2597x_pipa_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(bq2597x_pipa);

static int bq2597x_pipa_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bq2597x_pipa *cp;
	unsigned int part_info = 0;
	int ret;

	cp = kzalloc(sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;

	kref_init(&cp->ref);
	mutex_init(&cp->lock);
	cp->dev = dev;

	cp->regmap = devm_regmap_init_i2c(client, &bq2597x_regmap_config);
	if (IS_ERR(cp->regmap)) {
		ret = PTR_ERR(cp->regmap);
		goto err_put;
	}

	ret = regmap_read(cp->regmap, BQ2597X_REG_PART_INFO, &part_info);
	if (ret) {
		dev_err_probe(dev, ret, "failed to read charge pump ID\n");
		goto err_put;
	}

	cp->part_info = part_info;
	if (part_info == BQ2597X_DEV_ID_SC8551 ||
	    part_info == BQ2597X_DEV_ID_SC8551A)
		cp->vendor = VENDOR_SC8551;
	else if (part_info == BQ2597X_DEV_ID_NU2105)
		cp->vendor = VENDOR_NU2105;
	else if (part_info == BQ2597X_DEV_ID_BQ25968)
		cp->vendor = VENDOR_BQ25968;
	else
		cp->vendor = VENDOR_BQ25970;

	/* Safe pipa defaults, overridable via DT */
	cp->bat_ovp_mv = 4550;
	cp->bus_ovp_mv = 12000;
	cp->bus_ovp_alm_mv = 11000;
	cp->bus_ocp_ma = 3800;
	cp->bus_ocp_alm_ma = 3500;
	cp->ac_ovp_v = 14;

	of_property_read_u32(dev->of_node, "ti,bq2597x,bat-ovp-threshold",
			     &cp->bat_ovp_mv);
	of_property_read_u32(dev->of_node, "ti,bq2597x,bus-ovp-threshold",
			     &cp->bus_ovp_mv);
	of_property_read_u32(dev->of_node, "ti,bq2597x,bus-ovp-alarm-threshold",
			     &cp->bus_ovp_alm_mv);
	of_property_read_u32(dev->of_node, "ti,bq2597x,bus-ocp-threshold",
			     &cp->bus_ocp_ma);
	of_property_read_u32(dev->of_node, "ti,bq2597x,bus-ocp-alarm-threshold",
			     &cp->bus_ocp_alm_ma);
	of_property_read_u32(dev->of_node, "ti,bq2597x,ac-ovp-threshold",
			     &cp->ac_ovp_v);

	if (cp->vendor == VENDOR_NU2105)
		bq2597x_init_nu2105_defaults(cp);

	/* Ensure CP and watchdog start cleanly disabled with protections active */
	regmap_update_bits(cp->regmap, BQ2597X_REG_CHG_CTRL,
			   BQ2597X_CHG_EN_BIT, 0);
	regmap_update_bits(cp->regmap, BQ2597X_REG_CONTROL,
			   BQ2597X_WDT_DIS_BIT, BQ2597X_WDT_DIS_BIT);

	ret = bq2597x_configure_protections(cp);
	if (ret) {
		dev_err(dev, "failed to configure protections: %d\n", ret);
		goto err_put;
	}
	bq2597x_pipa_clear_faults(cp);

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						bq2597x_pipa_irq,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						"bq2597x-pipa", cp);
		if (ret) {
			dev_err_probe(dev, ret, "failed to request IRQ\n");
			goto err_put;
		}
	}

	i2c_set_clientdata(client, cp);

	mutex_lock(&g_cp_lock);
	g_cp_instance = cp;
	mutex_unlock(&g_cp_lock);

	dev_info(dev, "detected %s 2:1 charge pump (part_info=0x%02x)\n",
		 bq2597x_pipa_vendor_name(cp), cp->part_info);
	return 0;

err_put:
	kref_put(&cp->ref, bq2597x_pipa_release);
	return ret;
}

static void bq2597x_pipa_remove(struct i2c_client *client)
{
	struct bq2597x_pipa *cp = i2c_get_clientdata(client);

	bq2597x_pipa_set_enable(cp, false);

	mutex_lock(&g_cp_lock);
	if (g_cp_instance == cp)
		g_cp_instance = NULL;
	mutex_unlock(&g_cp_lock);

	kref_put(&cp->ref, bq2597x_pipa_release);
}

static void bq2597x_pipa_shutdown(struct i2c_client *client)
{
	struct bq2597x_pipa *cp = i2c_get_clientdata(client);

	if (cp)
		bq2597x_pipa_set_enable(cp, false);
}

static const struct of_device_id bq2597x_pipa_of_match[] = {
	{ .compatible = "ti,bq2597x-standalone" },
	{ }
};
MODULE_DEVICE_TABLE(of, bq2597x_pipa_of_match);

static struct i2c_driver bq2597x_pipa_driver = {
	.driver = {
		.name = "bq2597x-pipa",
		.of_match_table = bq2597x_pipa_of_match,
		.dev_groups = bq2597x_pipa_groups,
	},
	.probe = bq2597x_pipa_probe,
	.remove = bq2597x_pipa_remove,
	.shutdown = bq2597x_pipa_shutdown,
};
module_i2c_driver(bq2597x_pipa_driver);

MODULE_DESCRIPTION("Xiaomi Pad 6 BQ25970/SC8551/NU2105 2:1 charge pump driver");
MODULE_LICENSE("GPL");
