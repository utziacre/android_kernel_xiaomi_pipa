// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only PM8150B Fuel Gauge Gen4 and SMB5 charger telemetry driver
 * for Xiaomi Pad 6 (pipa / SM8250).
 *
 * Register layout and scaling follow Qualcomm's downstream fg-reg.h,
 * fg-util.c, smb5-reg.h, and smb5-lib.c (Copyright 2016-2021,
 * The Linux Foundation).
 *
 * This driver performs no writes to fuel gauge SRAM or SMB5 charger
 * control registers; all hardware charging limits and JEITA protections
 * remain under firmware control.
 */

#include <linux/bitops.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kobject.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* PM8150B Fuel Gauge Gen4 offsets relative to BATT_SOC base (0x4000) */
#define FG_PERPH_TYPE			0x004
#define FG_PERPH_SUBTYPE		0x005
#define FG_BATT_SOC_MONOTONIC		0x009
#define FG_BATT_SOC_MONOTONIC_CP	0x00a
#define FG_BATT_INFO_BATT_MISSING_STS	0x107
#define FG_BATT_INFO_VBATT_LSB		0x1a0
#define FG_BATT_INFO_IBATT_LSB		0x1a2
#define FG_BATT_INFO_VBATT_LSB_CP	0x1a6
#define FG_BATT_INFO_IBATT_LSB_CP	0x1a8

/* PM8150B SMB5 read-only status and configuration registers */
#define SMB5_CHGR_PERPH_TYPE		0x1004
#define SMB5_CHGR_PERPH_SUBTYPE		0x1005
#define SMB5_CHGR_STATUS_1		0x1006
#define SMB5_CHGR_STATUS_2		0x1007
#define SMB5_CHGR_STATUS_7		0x100d
#define SMB5_CHGR_CHARGING_EN_CMD	0x1042
#define SMB5_CHGR_FCC_CFG		0x1061
#define SMB5_CHGR_FV_CFG		0x1070
#define SMB5_DCDC_ICL_MAX_STATUS	0x1106
#define SMB5_DCDC_AICL_STATUS		0x1108
#define SMB5_DCDC_POWER_PATH_STATUS	0x110b
#define SMB5_DCDC_FSW_CFG		0x1150
#define SMB5_USBIN_APSD_STATUS		0x1307
#define SMB5_USBIN_APSD_RESULT		0x1308
#define SMB5_USBIN_INT_RT_STS		0x1310
#define SMB5_USBIN_CMD_IL		0x1340
#define SMB5_USBIN_ADAPTER_ALLOW_OVR	0x1344
#define SMB5_USBIN_ADAPTER_ALLOW_CFG	0x1360
#define SMB5_USBIN_OPTIONS_1_CFG	0x1362
#define SMB5_USBIN_LOAD_CFG		0x1365
#define SMB5_USBIN_ICL_OPTIONS		0x1366
#define SMB5_USBIN_ICL_CFG		0x1370
#define SMB5_USBIN_AICL_OPTIONS		0x1380
#define SMB5_TYPEC_MISC_STATUS		0x150b

#define PIPA_BATT_DESIGN_UAH		8840000
#define PIPA_TCPM_PSY_NAME		"tcpm-source-psy-c440000.spmi:pmic@2:typec@1500"

struct pipa_fg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *usb;
	struct class *xm_power_class;
	struct device *xm_charger;
	struct iio_channel *batt_therm;
	struct iio_channel *slave_therm;
	struct iio_channel *usb_voltage;
	struct iio_channel *usb_current;
	struct iio_channel *conn_therm;
	struct iio_channel *chg_temp;
	struct delayed_work poll_work;
	int last_quick_charge_type;
	bool tcpm_owned;
	u32 base;
};

static int pipa_tcpm_report(enum power_supply_property prop,
			    union power_supply_propval *val)
{
	struct power_supply *psy;
	union power_supply_propval online;
	int ret;

	psy = power_supply_get_by_name(PIPA_TCPM_PSY_NAME);
	if (!psy) {
		if (prop == POWER_SUPPLY_PROP_USB_TYPE) {
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			return 0;
		}
		return -ENODATA;
	}
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &online);
	if (!ret && online.intval != 1) {
		val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		ret = (prop == POWER_SUPPLY_PROP_USB_TYPE) ? 0 : -ENODATA;
	} else if (!ret) {
		ret = power_supply_get_property(psy, prop, val);
	}
	power_supply_put(psy);
	return ret;
}

static int pipa_apsd_usb_type(struct pipa_fg *fg, int *usb_type)
{
	unsigned int val;
	int ret;

	*usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	ret = regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &val);
	if (ret || !(val & BIT(4)))
		return ret;
	ret = regmap_read(fg->regmap, SMB5_USBIN_APSD_STATUS, &val);
	if (ret || !(val & BIT(0)))
		return ret;
	ret = regmap_read(fg->regmap, SMB5_USBIN_APSD_RESULT, &val);
	if (ret)
		return ret;

	if (val & BIT(3))
		*usb_type = POWER_SUPPLY_USB_TYPE_DCP;
	else if (val & BIT(2))
		*usb_type = POWER_SUPPLY_USB_TYPE_CDP;
	else if (val & BIT(0))
		*usb_type = POWER_SUPPLY_USB_TYPE_SDP;
	return 0;
}

/* Read live/shadow register pair to avoid publishing torn multi-byte samples. */
static int pipa_fg_sample(struct pipa_fg *fg, u32 reg, u32 copy,
			  unsigned int len, u8 *value)
{
	u8 shadow[2];
	int ret, i;

	for (i = 0; i < 5; i++) {
		ret = regmap_bulk_read(fg->regmap, fg->base + reg, value, len);
		if (ret)
			return ret;
		ret = regmap_bulk_read(fg->regmap, fg->base + copy, shadow, len);
		if (ret)
			return ret;
		if (!memcmp(value, shadow, len))
			return 0;
	}
	return -EAGAIN;
}

static int pipa_usb_get_property(struct power_supply *psy,
				 enum power_supply_property prop,
				 union power_supply_propval *val)
{
	struct pipa_fg *fg = power_supply_get_drvdata(psy);
	union power_supply_propval usb_type;
	unsigned int value;
	int ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_USB_TYPE:
		if (fg->tcpm_owned) {
			ret = pipa_tcpm_report(prop, val);
			if (ret)
				return ret;
			if (val->intval != POWER_SUPPLY_USB_TYPE_UNKNOWN)
				return 0;
		}
		return pipa_apsd_usb_type(fg, &val->intval);

	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		if (fg->tcpm_owned) {
			ret = pipa_tcpm_report(prop, val);
			if (!ret)
				return 0;
		}
		ret = pipa_usb_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
		if (ret)
			return ret;
		if (usb_type.intval == POWER_SUPPLY_USB_TYPE_DCP) {
			ret = regmap_read(fg->regmap, SMB5_USBIN_APSD_RESULT, &value);
			if (ret)
				return ret;
			if ((value & GENMASK(6, 0)) != BIT(3))
				return -ENODATA;
			ret = iio_read_channel_processed(fg->usb_voltage, &val->intval);
			if (ret < 0)
				return ret;
			if (val->intval < 4750000 || val->intval > 5500000)
				return -ENODATA;
			val->intval = 5000000;
			return 0;
		}
		if (usb_type.intval != POWER_SUPPLY_USB_TYPE_SDP &&
		    usb_type.intval != POWER_SUPPLY_USB_TYPE_CDP)
			return -ENODATA;
		val->intval = 5000000;
		return 0;

	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* PM8150B buck-mode sense gain is 0.2 V/A; invalid in source/boost mode. */
		ret = regmap_read(fg->regmap, SMB5_TYPEC_MISC_STATUS, &value);
		if (ret)
			return ret;
		if (value & BIT(6))
			return -ENODATA;
		ret = regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &value);
		if (ret)
			return ret;
		if (!(value & BIT(4))) {
			val->intval = 0;
			return 0;
		}
		ret = iio_read_channel_processed(fg->usb_current, &val->intval);
		if (ret < 0)
			return ret;
		val->intval = DIV_ROUND_CLOSEST(val->intval * 100, 20);
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = iio_read_channel_processed(fg->usb_voltage, &val->intval);
		return ret < 0 ? ret : 0;

	case POWER_SUPPLY_PROP_CURRENT_MAX:
		ret = regmap_read(fg->regmap, SMB5_DCDC_ICL_MAX_STATUS, &value);
		if (!ret)
			val->intval = value * 50000;
		return ret;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(fg->regmap, SMB5_USBIN_ICL_CFG, &value);
		if (!ret)
			val->intval = value * 50000;
		return ret;

	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &value);
		if (!ret)
			val->intval = !!(value & BIT(4));
		return ret;

	case POWER_SUPPLY_PROP_ONLINE:
		ret = regmap_read(fg->regmap, SMB5_DCDC_POWER_PATH_STATUS, &value);
		if (!ret)
			val->intval = (value & BIT(4)) && (value & BIT(0));
		return ret;

	default:
		return -EINVAL;
	}
}

static ssize_t real_type_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct pipa_fg *fg = power_supply_get_drvdata(psy);
	const char *name = "Unknown";
	unsigned int value;
	int ret;

	if (fg->tcpm_owned) {
		union power_supply_propval type;

		ret = pipa_tcpm_report(POWER_SUPPLY_PROP_USB_TYPE, &type);
		if (ret)
			return ret;
		if (type.intval == POWER_SUPPLY_USB_TYPE_PD) {
			name = "USB_PD";
			goto out;
		}
		if (type.intval == POWER_SUPPLY_USB_TYPE_C) {
			name = "USB_C";
			goto out;
		}
	}

	ret = regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &value);
	if (ret || !(value & BIT(4)))
		goto out;
	ret = regmap_read(fg->regmap, SMB5_USBIN_APSD_STATUS, &value);
	if (ret || !(value & BIT(0)))
		goto out;
	ret = regmap_read(fg->regmap, SMB5_USBIN_APSD_RESULT, &value);
	if (ret)
		return ret;

	if (value & BIT(6))
		name = "USB_HVDCP_3";
	else if (value & BIT(5))
		name = "USB_HVDCP";
	else if (value & BIT(4))
		name = "USB_FLOAT";
	else if (value & BIT(3))
		name = "USB_DCP";
	else if (value & BIT(2))
		name = "USB_CDP";
	else if (value & BIT(1))
		name = "USB_DCP";
	else if (value & BIT(0))
		name = "USB";
out:
	return sysfs_emit(buf, "%s\n", name);
}
static DEVICE_ATTR_RO(real_type);

static struct attribute *pipa_usb_compat_attrs[] = {
	&dev_attr_real_type.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pipa_usb_compat);

static enum power_supply_property pipa_usb_properties[] = {
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc pipa_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD),
	.properties = pipa_usb_properties,
	.num_properties = ARRAY_SIZE(pipa_usb_properties),
	.get_property = pipa_usb_get_property,
};

static int pipa_fg_get_property(struct power_supply *psy,
				enum power_supply_property prop,
				union power_supply_propval *val)
{
	struct pipa_fg *fg = power_supply_get_drvdata(psy);
	unsigned int status;
	u8 sample[2];
	int ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = regmap_read(fg->regmap, SMB5_CHGR_FCC_CFG, &status);
		if (!ret)
			val->intval = status * 50000;
		return ret;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = regmap_read(fg->regmap, SMB5_CHGR_FV_CFG, &status);
		if (!ret)
			val->intval = 3600000 + status * 10000;
		return ret;

	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = regmap_read(fg->regmap, SMB5_CHGR_STATUS_1, &status);
		if (ret)
			return ret;
		switch (status & GENMASK(2, 0)) {
		case 1:
		case 2:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case 3:
		case 4:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
		}
		return 0;

	case POWER_SUPPLY_PROP_HEALTH:
		ret = regmap_read(fg->regmap, SMB5_CHGR_STATUS_2, &status);
		if (ret)
			return ret;
		if (status & BIT(1)) {
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
			return 0;
		}
		ret = regmap_read(fg->regmap, SMB5_CHGR_STATUS_7, &status);
		if (ret)
			return ret;
		if (status & (BIT(2) | BIT(0)))
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else if (status & (BIT(3) | BIT(1)))
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (status & BIT(4))
			val->intval = POWER_SUPPLY_HEALTH_COOL;
		else if (status & BIT(5))
			val->intval = POWER_SUPPLY_HEALTH_WARM;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;

	case POWER_SUPPLY_PROP_TEMP: {
		int main_temp, slave_temp;

		ret = iio_read_channel_processed(fg->batt_therm, &main_temp);
		if (ret < 0)
			return ret;
		ret = iio_read_channel_processed(fg->slave_therm, &slave_temp);
		if (ret < 0)
			return ret;
		/* Match pipa downstream behavior: report hotter battery thermistor in deci-C. */
		val->intval = max(main_temp, slave_temp) / 100;
		return 0;
	}

	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(fg->regmap, fg->base + FG_BATT_INFO_BATT_MISSING_STS,
				  &status);
		if (!ret)
			val->intval = !(status & BIT(2));
		return ret;

	case POWER_SUPPLY_PROP_STATUS:
		ret = regmap_read(fg->regmap, SMB5_DCDC_POWER_PATH_STATUS, &status);
		if (ret)
			return ret;
		if (!(status & BIT(4)) || !(status & BIT(0))) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
		ret = regmap_read(fg->regmap, SMB5_CHGR_STATUS_1, &status);
		if (ret)
			return ret;
		switch (status & GENMASK(2, 0)) {
		case 1:
		case 2:
		case 3:
		case 4:
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case 5:
			val->intval = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}
		return 0;

	case POWER_SUPPLY_PROP_CAPACITY:
		ret = pipa_fg_sample(fg, FG_BATT_SOC_MONOTONIC,
				     FG_BATT_SOC_MONOTONIC_CP, 1, sample);
		if (ret)
			return ret;
		val->intval = DIV_ROUND_CLOSEST(sample[0] * 100, 255);
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = pipa_fg_sample(fg, FG_BATT_INFO_VBATT_LSB,
				     FG_BATT_INFO_VBATT_LSB_CP, 2, sample);
		if (ret)
			return ret;
		val->intval = div_u64((u64)get_unaligned_le16(sample) * 122070, 1000);
		return 0;

	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = pipa_fg_sample(fg, FG_BATT_INFO_IBATT_LSB,
				     FG_BATT_INFO_IBATT_LSB_CP, 2, sample);
		if (ret)
			return ret;
		/*
		 * FG-Gen4 reports positive current for discharge; negate to match
		 * Android battery ABI (positive charging, negative discharging).
		 */
		val->intval = -div_s64((s64)(s16)get_unaligned_le16(sample) * 488281,
				       1000);
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = PIPA_BATT_DESIGN_UAH;
		return 0;

	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = 0;
		return 0;

	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LIPO;
		return 0;

	default:
		return -EINVAL;
	}
}

static ssize_t charging_enabled_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = power_supply_get_drvdata(dev_get_drvdata(dev));
	unsigned int value;
	int ret = regmap_read(fg->regmap, SMB5_CHGR_CHARGING_EN_CMD, &value);

	return ret ? ret : sysfs_emit(buf, "%u\n", !!(value & BIT(0)));
}
static DEVICE_ATTR_RO(charging_enabled);
static struct device_attribute dev_attr_battery_charging_enabled =
	__ATTR(battery_charging_enabled, 0444, charging_enabled_show, NULL);

static struct attribute *pipa_battery_compat_attrs[] = {
	&dev_attr_charging_enabled.attr,
	&dev_attr_battery_charging_enabled.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pipa_battery_compat);

static enum power_supply_property pipa_fg_properties[] = {
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
};

static const struct power_supply_desc pipa_fg_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pipa_fg_properties,
	.num_properties = ARRAY_SIZE(pipa_fg_properties),
	.get_property = pipa_fg_get_property,
};

static ssize_t charge_temperatures_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);
	int main_temp, slave_temp, conn_temp, chg_temp, ret;

	ret = iio_read_channel_processed(fg->batt_therm, &main_temp);
	if (ret < 0)
		return ret;
	ret = iio_read_channel_processed(fg->slave_therm, &slave_temp);
	if (ret < 0)
		return ret;
	ret = iio_read_channel_processed(fg->conn_therm, &conn_temp);
	if (ret < 0)
		return ret;
	ret = iio_read_channel_processed(fg->chg_temp, &chg_temp);
	if (ret < 0)
		return ret;

	return sysfs_emit(buf, "battery=%d slave=%d connector=%d charger=%d mC\n",
			  main_temp, slave_temp, conn_temp, chg_temp);
}
static DEVICE_ATTR_RO(charge_temperatures);

static ssize_t smb5_snapshot_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);
	static const struct {
		const char *name;
		unsigned int reg;
	} regs[] = {
		{ "chgr_sts1", SMB5_CHGR_STATUS_1 },
		{ "chgr_sts2", SMB5_CHGR_STATUS_2 },
		{ "chgr_sts7", SMB5_CHGR_STATUS_7 },
		{ "chg_en", SMB5_CHGR_CHARGING_EN_CMD },
		{ "fcc_raw", SMB5_CHGR_FCC_CFG },
		{ "fv_raw", SMB5_CHGR_FV_CFG },
		{ "icl_max_raw", SMB5_DCDC_ICL_MAX_STATUS },
		{ "aicl_raw", SMB5_DCDC_AICL_STATUS },
		{ "pwr_path", SMB5_DCDC_POWER_PATH_STATUS },
		{ "fsw", SMB5_DCDC_FSW_CFG },
		{ "apsd_sts", SMB5_USBIN_APSD_STATUS },
		{ "apsd_res", SMB5_USBIN_APSD_RESULT },
		{ "usbin_rt", SMB5_USBIN_INT_RT_STS },
		{ "cmd_il", SMB5_USBIN_CMD_IL },
		{ "allow_ovr", SMB5_USBIN_ADAPTER_ALLOW_OVR },
		{ "allow_cfg", SMB5_USBIN_ADAPTER_ALLOW_CFG },
		{ "opt1", SMB5_USBIN_OPTIONS_1_CFG },
		{ "load_cfg", SMB5_USBIN_LOAD_CFG },
		{ "icl_opt", SMB5_USBIN_ICL_OPTIONS },
		{ "icl_cfg_raw", SMB5_USBIN_ICL_CFG },
		{ "aicl_opt", SMB5_USBIN_AICL_OPTIONS },
		{ "typec_misc", SMB5_TYPEC_MISC_STATUS },
	};
	unsigned int val;
	int i, ret, len = 0;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read(fg->regmap, regs[i].reg, &val);
		if (ret)
			return ret;
		len += sysfs_emit_at(buf, len, "%s%s=0x%02x",
				     i ? " " : "", regs[i].name, val);
	}
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(smb5_snapshot);

static struct attribute *pipa_fg_attrs[] = {
	&dev_attr_charge_temperatures.attr,
	&dev_attr_smb5_snapshot.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pipa_fg);

static int pipa_quick_charge_type(struct pipa_fg *fg)
{
	union power_supply_propval val;
	int ret;

	ret = pipa_usb_get_property(fg->usb, POWER_SUPPLY_PROP_PRESENT, &val);
	if (ret || !val.intval)
		return ret;
	ret = pipa_usb_get_property(fg->usb, POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret || !val.intval)
		return ret;
	ret = pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_HEALTH, &val);
	if (ret)
		return ret;
	if (val.intval != POWER_SUPPLY_HEALTH_GOOD &&
	    val.intval != POWER_SUPPLY_HEALTH_COOL &&
	    val.intval != POWER_SUPPLY_HEALTH_WARM)
		return 0;
	ret = pipa_usb_get_property(fg->usb, POWER_SUPPLY_PROP_USB_TYPE, &val);
	if (ret)
		return ret;
	return val.intval == POWER_SUPPLY_USB_TYPE_PD;
}

static ssize_t quick_charge_type_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	int type = pipa_quick_charge_type(dev_get_drvdata(dev));

	return type < 0 ? type : sysfs_emit(buf, "%d\n", type);
}
static DEVICE_ATTR_RO(quick_charge_type);

static struct attribute *pipa_charger_common_attrs[] = {
	&dev_attr_quick_charge_type.attr,
	NULL,
};

static const struct attribute_group pipa_charger_common_group = {
	.name = "charger_common",
	.attrs = pipa_charger_common_attrs,
};

static const struct attribute_group *pipa_xm_charger_groups[] = {
	&pipa_charger_common_group,
	NULL,
};

static void pipa_quick_charge_notify(struct pipa_fg *fg)
{
	char event[48];
	char *env[] = { event, NULL };
	int type = pipa_quick_charge_type(fg);

	if (type < 0 || type == fg->last_quick_charge_type)
		return;
	scnprintf(event, sizeof(event), "POWER_SUPPLY_QUICK_CHARGE_TYPE=%d", type);
	if (!kobject_uevent_env(&fg->usb->dev.kobj, KOBJ_CHANGE, env))
		fg->last_quick_charge_type = type;
}

static void pipa_xm_power_destroy(void *data)
{
	struct pipa_fg *fg = data;

	device_unregister(fg->xm_charger);
	class_destroy(fg->xm_power_class);
}

static int pipa_xm_power_register(struct pipa_fg *fg)
{
	fg->xm_power_class = class_create("xm_power");
	if (IS_ERR(fg->xm_power_class))
		return PTR_ERR(fg->xm_power_class);
	fg->xm_charger = device_create_with_groups(fg->xm_power_class, fg->dev,
						   0, fg, pipa_xm_charger_groups,
						   "charger");
	if (IS_ERR(fg->xm_charger)) {
		int ret = PTR_ERR(fg->xm_charger);

		class_destroy(fg->xm_power_class);
		return ret;
	}
	return devm_add_action_or_reset(fg->dev, pipa_xm_power_destroy, fg);
}

static void pipa_fg_poll(struct work_struct *work)
{
	struct pipa_fg *fg = container_of(to_delayed_work(work), struct pipa_fg,
					  poll_work);

	pipa_quick_charge_notify(fg);
	power_supply_changed(fg->psy);
	power_supply_changed(fg->usb);
	queue_delayed_work(system_freezable_wq, &fg->poll_work,
			   msecs_to_jiffies(5000));
}

static void pipa_fg_stop(void *data)
{
	struct pipa_fg *fg = data;

	cancel_delayed_work_sync(&fg->poll_work);
}

static irqreturn_t pipa_usb_plugin_irq(int irq, void *data)
{
	struct pipa_fg *fg = data;
	unsigned int present;

	if (!regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &present))
		dev_info(fg->dev, "USB plugin IRQ present=%d status=%#x\n",
			 !!(present & BIT(4)), present);
	pipa_quick_charge_notify(fg);
	power_supply_changed(fg->psy);
	power_supply_changed(fg->usb);
	return IRQ_HANDLED;
}

static void pipa_fg_log_initial_state(struct pipa_fg *fg)
{
	unsigned int chg_en = 0, fcc = 0, fv = 0, icl = 0, allow = 0, fsw = 0;
	union power_supply_propval soc = {}, vbatt = {}, ibatt = {}, temp = {};

	regmap_read(fg->regmap, SMB5_CHGR_CHARGING_EN_CMD, &chg_en);
	regmap_read(fg->regmap, SMB5_CHGR_FCC_CFG, &fcc);
	regmap_read(fg->regmap, SMB5_CHGR_FV_CFG, &fv);
	regmap_read(fg->regmap, SMB5_USBIN_ICL_CFG, &icl);
	regmap_read(fg->regmap, SMB5_USBIN_ADAPTER_ALLOW_CFG, &allow);
	regmap_read(fg->regmap, SMB5_DCDC_FSW_CFG, &fsw);

	pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_CAPACITY, &soc);
	pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbatt);
	pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_CURRENT_NOW, &ibatt);
	pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_TEMP, &temp);

	dev_info(fg->dev,
		 "read-only telemetry ready: soc=%d%% vbatt=%duV ibatt=%duA temp=%ddC fv=%duV fcc=%duA icl=%duA chg_en=%#x allow=%#x fsw=%#x\n",
		 soc.intval, vbatt.intval, ibatt.intval, temp.intval,
		 3600000 + fv * 10000, fcc * 50000, icl * 50000,
		 chg_en, allow, fsw);
}

static int pipa_fg_probe(struct platform_device *pdev)
{
	struct power_supply_config config = {};
	struct device_node *typec;
	struct pipa_fg *fg;
	unsigned int type, subtype;
	int ret, irq;

	if (!of_machine_is_compatible("xiaomi,pipa"))
		return -ENODEV;

	fg = devm_kzalloc(&pdev->dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->dev = &pdev->dev;
	fg->last_quick_charge_type = -1;
	platform_set_drvdata(pdev, fg);

	typec = of_find_compatible_node(NULL, NULL, "qcom,pm8150b-typec");
	fg->tcpm_owned = typec && of_device_is_available(typec);
	of_node_put(typec);

	fg->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!fg->regmap)
		return -EPROBE_DEFER;

	ret = of_property_read_u32(pdev->dev.of_node, "reg", &fg->base);
	if (ret)
		return ret;

	ret = regmap_read(fg->regmap, fg->base + FG_PERPH_TYPE, &type);
	if (ret)
		return ret;
	ret = regmap_read(fg->regmap, fg->base + FG_PERPH_SUBTYPE, &subtype);
	if (ret)
		return ret;
	if (type != 0x0d || subtype != 0x10)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "Unexpected FG peripheral %#x/%#x\n",
				     type, subtype);

	ret = regmap_read(fg->regmap, SMB5_CHGR_PERPH_TYPE, &type);
	if (ret)
		return ret;
	ret = regmap_read(fg->regmap, SMB5_CHGR_PERPH_SUBTYPE, &subtype);
	if (ret)
		return ret;
	if (type != 0x02 || subtype != 0x80)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "Unexpected charger peripheral %#x/%#x\n",
				     type, subtype);

	fg->batt_therm = devm_iio_channel_get(&pdev->dev, "batt-therm");
	if (IS_ERR(fg->batt_therm))
		return dev_err_probe(&pdev->dev, PTR_ERR(fg->batt_therm),
				     "Battery thermistor unavailable\n");
	fg->slave_therm = devm_iio_channel_get(&pdev->dev, "batt-slave-therm");
	if (IS_ERR(fg->slave_therm))
		return dev_err_probe(&pdev->dev, PTR_ERR(fg->slave_therm),
				     "Slave battery thermistor unavailable\n");
	fg->usb_voltage = devm_iio_channel_get(&pdev->dev, "usb-voltage");
	if (IS_ERR(fg->usb_voltage))
		return dev_err_probe(&pdev->dev, PTR_ERR(fg->usb_voltage),
				     "USB voltage ADC unavailable\n");
	fg->usb_current = devm_iio_channel_get(&pdev->dev, "usb-current");
	if (IS_ERR(fg->usb_current))
		return dev_err_probe(&pdev->dev, PTR_ERR(fg->usb_current),
				     "USB current ADC unavailable\n");
	fg->conn_therm = devm_iio_channel_get(&pdev->dev, "conn-therm");
	if (IS_ERR(fg->conn_therm))
		return dev_err_probe(&pdev->dev, PTR_ERR(fg->conn_therm),
				     "Connector thermistor unavailable\n");
	fg->chg_temp = devm_iio_channel_get(&pdev->dev, "chg-temp");
	if (IS_ERR(fg->chg_temp))
		return dev_err_probe(&pdev->dev, PTR_ERR(fg->chg_temp),
				     "Charger temperature ADC unavailable\n");

	config.drv_data = fg;
	config.fwnode = dev_fwnode(&pdev->dev);
	config.attr_grp = pipa_battery_compat_groups;
	fg->psy = devm_power_supply_register(&pdev->dev, &pipa_fg_desc, &config);
	if (IS_ERR(fg->psy))
		return PTR_ERR(fg->psy);

	config.attr_grp = pipa_usb_compat_groups;
	fg->usb = devm_power_supply_register(&pdev->dev, &pipa_usb_desc, &config);
	if (IS_ERR(fg->usb))
		return PTR_ERR(fg->usb);

	ret = pipa_xm_power_register(fg);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to register xm_power class\n");

	INIT_DEFERRABLE_WORK(&fg->poll_work, pipa_fg_poll);
	ret = devm_add_action_or_reset(&pdev->dev, pipa_fg_stop, fg);
	if (ret)
		return ret;

	irq = platform_get_irq_byname(pdev, "usb-plugin");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, pipa_usb_plugin_irq,
					IRQF_ONESHOT, "pipa-usb-plugin", fg);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "USB plugin IRQ unavailable\n");

	device_init_wakeup(&pdev->dev, true);
	enable_irq_wake(irq);
	queue_delayed_work(system_freezable_wq, &fg->poll_work,
			   msecs_to_jiffies(5000));

	pipa_fg_log_initial_state(fg);
	return 0;
}

static const struct of_device_id pipa_fg_match[] = {
	{ .compatible = "xiaomi,pipa-pm8150b-fg-monitor" },
	{}
};
MODULE_DEVICE_TABLE(of, pipa_fg_match);

static struct platform_driver pipa_fg_driver = {
	.probe = pipa_fg_probe,
	.driver = {
		.name = "pipa-fg-monitor",
		.dev_groups = pipa_fg_groups,
		.of_match_table = pipa_fg_match,
	},
};
module_platform_driver(pipa_fg_driver);

MODULE_DESCRIPTION("Xiaomi Pad 6 PM8150B read-only fuel gauge and SMB5 telemetry driver");
MODULE_LICENSE("GPL");
