// SPDX-License-Identifier: GPL-2.0-only
/*
 * PM8150B Fuel Gauge Gen4 telemetry and safe SMB5 charging / JEITA
 * protection driver for Xiaomi Pad 6 (pipa / SM8250).
 *
 * Register layout and scaling follow Qualcomm's downstream fg-reg.h,
 * fg-util.c, smb5-reg.h, and smb5-lib.c (Copyright 2016-2021,
 * The Linux Foundation).
 *
 * Fuel gauge SRAM remains strictly read-only. SMB5 charger control
 * enforces the pipa non-FFC float-voltage ceiling (4440 mV normal,
 * 4100 mV warm), dual-thermistor + connector + charger-die JEITA
 * protection with hysteresis, and bounded step-ramped USB-PD / DCP /
 * CDP input current limits while preserving hardware JEITA and AICL.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "bq2597x_pipa.h"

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

/* PM8150B REVID and FG_MEM_IF (base 0x4300) offsets for read-only SRAM access */
#define PM8150B_REVID_REV4		0x103
#define PM8150B_V1P0_REV4		0x01
#define FG_MEM_IF_OFFSET		0x300
#define FG_MEM_IF_PERPH_TYPE_VAL	0x0d
#define FG_MEM_IF_MEM_INTF_CFG		0x50
#define FG_MEM_ACCESS_REQ_BIT		BIT(7)
#define FG_IACS_SLCT_BIT		BIT(5)
#define FG_MEM_IF_IMA_CTL		0x51
#define FG_MEM_ACS_BURST_BIT		BIT(7)
#define FG_IMA_WR_EN_BIT		BIT(6)
#define FG_IMA_CTL_MASK			GENMASK(7, 6)
#define FG_MEM_IF_IMA_OPR_STS		0x54
#define FG_IACS_RDY_BIT			BIT(1)
#define FG_MEM_IF_IMA_EXP_STS		0x55
#define FG_IMA_EXP_ERR_MASK		(BIT(0) | BIT(1) | BIT(3) | BIT(4) | \
					 BIT(5) | BIT(7))
#define FG_MEM_IF_IMA_HW_STS		0x56
#define FG_MEM_IF_FG_BEAT_COUNT		0x57
#define FG_BEAT_COUNT_MASK		GENMASK(3, 0)
#define FG_MEM_IF_ADDR_LSB		0x61
#define FG_MEM_IF_ADDR_MSB		0x62
#define FG_MEM_IF_RD_DATA0		0x67

#define FG_SRAM_NOM_CAP_WORD		271
#define FG_SRAM_ACT_BATT_CAP_V1_WORD	285
#define FG_SRAM_ACT_BATT_CAP_V2_WORD	287
#define FG_SRAM_CYCLE_COUNT_WORD	291
#define FG_SRAM_CYCLE_BUCKETS		8
#define FG_SRAM_CC_SOC_SW_V1_WORD	458
#define FG_SRAM_CC_SOC_SW_V2_WORD	464
#define FG_CC_SOC_30BIT			GENMASK(29, 0)
#define FG_CAP_MIN_MAH			1000
#define FG_CAP_MAX_MAH			15000
#define FG_SRAM_RETRY_COUNT		3
#define FG_SRAM_HEALTH_TTL_MS		60000
#define FG_SRAM_CC_TTL_MS		10000

/* PM8150B SMB5 status and configuration registers */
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
#define SMB5_USBIN_CMD_ICL_OVERRIDE	0x1342
#define SMB5_USBIN_CMD_HVDCP_2		0x1343
#define SMB5_USBIN_ADAPTER_ALLOW_OVR	0x1344
#define SMB5_USBIN_ADAPTER_ALLOW_CFG	0x1360
#define SMB5_USBIN_OPTIONS_1_CFG	0x1362
#define SMB5_USBIN_LOAD_CFG		0x1365
#define SMB5_USBIN_ICL_OPTIONS		0x1366
#define SMB5_USBIN_ICL_CFG		0x1370
#define SMB5_USBIN_AICL_OPTIONS		0x1380
#define SMB5_TYPEC_MISC_STATUS		0x150b

#define SMB5_APSD_QC_3P0_BIT		BIT(6)
#define SMB5_HVDCP_AUTONOMOUS_EN_BIT	BIT(5)
#define SMB5_HVDCP_FORCE_5V_BIT		BIT(3)
#define SMB5_HVDCP_SINGLE_DECR_BIT	BIT(1)
#define SMB5_HVDCP_SINGLE_INCR_BIT	BIT(0)

#define PIPA_BATT_DESIGN_UAH		8840000
#define PIPA_TCPM_PSY_NAME		"tcpm-source-psy-c440000.spmi:pmic@2:typec@1500"

/* Safe pipa non-FFC charging and JEITA bounds (mV / mA / mC) */
#define PIPA_FV_BASE_MV			3600
#define PIPA_FV_STEP_MV			10
#define PIPA_FV_NORMAL_MV		4440
#define PIPA_FV_WARM_MV			4100
#define PIPA_WARM_VBATT_STOP_UV		4120000
#define PIPA_WARM_VBATT_RESUME_UV	4080000
#define PIPA_TAPER_VBATT_UV		4400000

#define PIPA_CURR_STEP_MA		50
#define PIPA_FCC_MIN_MA			500
#define PIPA_FCC_COLD_MA		850
#define PIPA_FCC_COOL_MA		1700
#define PIPA_FCC_WARM_MA		1500
#define PIPA_FCC_THERM_MID_MA		2200
#define PIPA_FCC_THERM_HIGH_MA		1500
#define PIPA_FCC_NORMAL_MAX_MA		3200
#define PIPA_FCC_PASSIVE_MAX_MA		2000

#define PIPA_ICL_BASE_MA		500
#define PIPA_ICL_STEP_RAMP_MA		250
#define PIPA_ICL_CDP_MAX_MA		1500
#define PIPA_ICL_DCP_MAX_MA		1800
#define PIPA_ICL_PD_5V_MAX_MA		3000
#define PIPA_ICL_PD_9V_MAX_MA		3000

#define PIPA_TEMP_HARD_COLD_MC		0
#define PIPA_TEMP_HARD_COLD_REC_MC	2000
#define PIPA_TEMP_COLD_MC		5000
#define PIPA_TEMP_COOL_MC		10000
#define PIPA_TEMP_WARM_MC		45000
#define PIPA_TEMP_HARD_HOT_MC		55000
#define PIPA_TEMP_HARD_HOT_REC_MC	53000

#define PIPA_CONN_WARN_MC		45000
#define PIPA_CONN_THROTTLE_MC		50000
#define PIPA_CONN_CUTOFF_MC		55000
#define PIPA_CONN_REC_MC		50000

#define PIPA_CHG_THROTTLE_MID_MC	58000
#define PIPA_CHG_THROTTLE_HIGH_MC	65000
#define PIPA_CHG_CUTOFF_MC		75000
#define PIPA_CHG_REC_MC			68000

/* Safe 2:1 PPS charge pump bounds */
#define PIPA_CP_TEMP_MIN_MC		15000
#define PIPA_CP_TEMP_EXIT_MIN_MC	12000
#define PIPA_CP_TEMP_WARM_MC		40000
#define PIPA_CP_TEMP_MAX_MC		45000
#define PIPA_CP_CONN_WARN_MC		43000
#define PIPA_CP_CONN_START_MAX_MC	48000
#define PIPA_CP_CONN_EXIT_MAX_MC	50000
#define PIPA_CP_CHG_START_MAX_MC	62000
#define PIPA_CP_CHG_EXIT_MAX_MC		65000
#define PIPA_CP_TDIE_WARM_DC		850
#define PIPA_CP_TDIE_EXIT_DC		1100
#define PIPA_CP_VBAT_START_MIN_MV	3500
#define PIPA_CP_VBAT_START_MAX_MV	4360
#define PIPA_CP_VBAT_TARGET_MV		4420
#define PIPA_CP_VBAT_HARD_MAX_MV	4440
#define PIPA_CP_SOC_START_MAX		85
#define PIPA_CP_SOC_EXIT_MAX		88
#define PIPA_CP_IBUS_MAX_MA		3000
#define PIPA_CP_IBUS_WARM_MA		2000
#define PIPA_CP_IBAT_MAX_MA		5600
#define PIPA_CP_IBAT_WARM_MA		3800
#define PIPA_CP_VBUS_MAX_MV		10500
#define PIPA_CP_TAPER_VBAT_MV		4410
#define PIPA_CP_TAPER_IBUS_MA		800
#define PIPA_CP_TAPER_TICKS		6
#define PIPA_CP_QC3_MAX_PULSES		30
#define PIPA_CP_QC3_IBUS_MAX_MA		2600
#define PIPA_CP_QC3_IBAT_MAX_MA		4800

enum pipa_cp_state {
	PIPA_CP_IDLE = 0,
	PIPA_CP_PREP,
	PIPA_CP_ACTIVE,
};

enum pipa_cp_mode {
	PIPA_CP_MODE_NONE = 0,
	PIPA_CP_MODE_PPS,
	PIPA_CP_MODE_QC3,
};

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
	struct delayed_work cp_work;
	int usb_irq;
	struct mutex policy_lock;
	struct mutex sram_lock;
	struct bq2597x_pipa *cp;
	enum pipa_cp_state cp_state;
	enum pipa_cp_mode cp_mode;
	int qc3_pulse_cnt;
	bool cp_enabled;
	bool cp_wake_locked;
	unsigned int cp_prep_ticks;
	unsigned int cp_taper_ticks;
	unsigned int pps_vmax_mv;
	unsigned int pps_imax_ma;
	unsigned int pps_vreq_mv;
	unsigned int pps_ireq_ma;
	unsigned long pps_last_req_jiffies;
	unsigned long cp_cooldown_until;
	int last_quick_charge_type;
	bool tcpm_owned;
	bool charging_control;
	bool user_charging_disabled;
	bool jeita_suspend;
	bool icl_override_active;
	bool sram_available;
	bool sram_is_v1;
	bool sram_cap_valid;
	bool sram_cycle_valid;
	bool sram_cc_valid;
	unsigned int pmic_rev4;
	u16 sram_nom_cap_mah;
	u16 sram_act_cap_mah;
	u16 sram_cycle_buckets[FG_SRAM_CYCLE_BUCKETS];
	s32 sram_cc_soc_sw;
	int cached_charge_full_uah;
	int cached_cycle_count;
	int cached_charge_counter_uah;
	unsigned long sram_health_updated;
	unsigned long sram_cc_updated;
	int sw_health;
	int pd_authentication;
	int last_chg_temp_mc;
	unsigned int chg_glitch_cnt;
	unsigned int user_fcc_max_ua;
	unsigned int applied_icl_ma;
	unsigned int applied_fcc_ma;
	unsigned int applied_fv_mv;
	u32 base;
	u32 mem_if_base;
};

static bool pipa_tcpm_is_pd(int usb_type)
{
	return usb_type == POWER_SUPPLY_USB_TYPE_PD ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_SPR_AVS;
}

static bool pipa_tcpm_is_pps(int usb_type)
{
	return usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS;
}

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
	if (!ret && online.intval < 1) {
		val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		ret = (prop == POWER_SUPPLY_PROP_USB_TYPE) ? 0 : -ENODATA;
	} else if (!ret) {
		ret = power_supply_get_property(psy, prop, val);
	}
	power_supply_put(psy);
	return ret;
}

static int pipa_tcpm_set_prop(enum power_supply_property prop, int intval)
{
	struct power_supply *psy;
	union power_supply_propval val = { .intval = intval };
	int ret;

	psy = power_supply_get_by_name(PIPA_TCPM_PSY_NAME);
	if (!psy)
		return -ENODEV;
	ret = power_supply_set_property(psy, prop, &val);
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

	if (val & (SMB5_APSD_QC_3P0_BIT | BIT(5) | BIT(3)))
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

static int pipa_fg_ima_wait_ready(struct pipa_fg *fg)
{
	unsigned int opr_sts;
	int ret, tries = 40;

	usleep_range(30, 35);
	while (tries--) {
		ret = regmap_read(fg->regmap,
				  fg->mem_if_base + FG_MEM_IF_IMA_OPR_STS,
				  &opr_sts);
		if (ret)
			return ret;
		if (opr_sts & FG_IACS_RDY_BIT)
			return 0;
		usleep_range(1000, 1500);
	}
	return -ETIMEDOUT;
}

/*
 * Strictly read-only FG Gen4 SRAM IMA access (2 bytes per word).
 * Holds sram_lock in caller; always releases MEM_ACCESS_REQ | IACS_SLCT.
 */
static int pipa_fg_ima_read_words(struct pipa_fg *fg, u16 word_addr,
				  u16 *out, unsigned int nwords)
{
	unsigned int val, start_beat, end_beat, attempt, i;
	u8 addr[2], data[2];
	int ret;

	if (!fg->sram_available)
		return -ENODEV;

	for (attempt = 0; attempt < FG_SRAM_RETRY_COUNT; attempt++) {
		for (i = 0; i < 5; i++) {
			ret = regmap_read(fg->regmap,
					  fg->mem_if_base + FG_MEM_IF_MEM_INTF_CFG,
					  &val);
			if (ret)
				return ret;
			if (!(val & FG_MEM_ACCESS_REQ_BIT))
				break;
			usleep_range(4000, 4100);
		}
		if (i == 5)
			return -EBUSY;

		ret = regmap_read(fg->regmap,
				  fg->mem_if_base + FG_MEM_IF_IMA_HW_STS, &val);
		if (ret)
			return ret;
		if ((val & 0x0f) != (val >> 4))
			return -EIO;

		ret = regmap_read(fg->regmap,
				  fg->mem_if_base + FG_MEM_IF_IMA_EXP_STS, &val);
		if (ret)
			return ret;
		if (val & FG_IMA_EXP_ERR_MASK)
			return -EIO;

		ret = regmap_update_bits(fg->regmap,
					 fg->mem_if_base + FG_MEM_IF_MEM_INTF_CFG,
					 FG_MEM_ACCESS_REQ_BIT | FG_IACS_SLCT_BIT,
					 FG_MEM_ACCESS_REQ_BIT | FG_IACS_SLCT_BIT);
		if (ret)
			return ret;

		/* Single-word read mode (IMA_WR_EN=0, MEM_ACS_BURST=0). */
		ret = regmap_update_bits(fg->regmap,
					 fg->mem_if_base + FG_MEM_IF_IMA_CTL,
					 FG_IMA_CTL_MASK, 0);
		if (ret)
			goto release;

		ret = pipa_fg_ima_wait_ready(fg);
		if (ret)
			goto release;

		ret = regmap_read(fg->regmap,
				  fg->mem_if_base + FG_MEM_IF_FG_BEAT_COUNT,
				  &start_beat);
		if (ret)
			goto release;
		start_beat &= FG_BEAT_COUNT_MASK;

		for (i = 0; i < nwords; i++) {
			put_unaligned_le16(word_addr + i, addr);
			ret = regmap_bulk_write(fg->regmap,
						fg->mem_if_base + FG_MEM_IF_ADDR_LSB,
						addr, 2);
			if (ret)
				goto release;

			ret = pipa_fg_ima_wait_ready(fg);
			if (ret)
				goto release;

			ret = regmap_bulk_read(fg->regmap,
					       fg->mem_if_base + FG_MEM_IF_RD_DATA0,
					       data, 2);
			if (ret)
				goto release;

			ret = regmap_read(fg->regmap,
					  fg->mem_if_base + FG_MEM_IF_IMA_EXP_STS,
					  &val);
			if (ret)
				goto release;
			if (val & FG_IMA_EXP_ERR_MASK) {
				ret = -EAGAIN;
				goto release;
			}

			out[i] = get_unaligned_le16(data);
		}

		ret = regmap_read(fg->regmap,
				  fg->mem_if_base + FG_MEM_IF_FG_BEAT_COUNT,
				  &end_beat);
		if (ret)
			goto release;
		end_beat &= FG_BEAT_COUNT_MASK;

		if (start_beat != end_beat)
			ret = -EAGAIN;

release:
		regmap_update_bits(fg->regmap,
				   fg->mem_if_base + FG_MEM_IF_MEM_INTF_CFG,
				   FG_MEM_ACCESS_REQ_BIT | FG_IACS_SLCT_BIT, 0);
		if (ret != -EAGAIN)
			return ret;
	}

	return -EAGAIN;
}

static bool pipa_fg_cap_mah_valid(u16 mah)
{
	return mah >= FG_CAP_MIN_MAH && mah <= FG_CAP_MAX_MAH;
}

static void pipa_fg_sram_refresh(struct pipa_fg *fg, bool force)
{
	u16 act_word, cc_word, word, cc_words[2];
	u16 buckets[FG_SRAM_CYCLE_BUCKETS];
	bool do_health, do_cc;
	int full_uah, ret, i;
	unsigned int sum = 0;
	bool all_ffff = true;
	u8 soc_sample;
	s32 cc_soc;

	if (!fg->sram_available)
		return;

	do_health = force || !fg->sram_health_updated ||
		    time_after_eq(jiffies,
				  fg->sram_health_updated +
				  msecs_to_jiffies(FG_SRAM_HEALTH_TTL_MS));
	do_cc = force || do_health || !fg->sram_cc_updated ||
		time_after_eq(jiffies,
			      fg->sram_cc_updated +
			      msecs_to_jiffies(FG_SRAM_CC_TTL_MS));
	if (!do_health && !do_cc)
		return;

	act_word = fg->sram_is_v1 ? FG_SRAM_ACT_BATT_CAP_V1_WORD :
				    FG_SRAM_ACT_BATT_CAP_V2_WORD;
	cc_word = fg->sram_is_v1 ? FG_SRAM_CC_SOC_SW_V1_WORD :
				   FG_SRAM_CC_SOC_SW_V2_WORD;

	mutex_lock(&fg->sram_lock);

	if (do_health) {
		fg->sram_health_updated = jiffies;

		ret = pipa_fg_ima_read_words(fg, FG_SRAM_NOM_CAP_WORD, &word, 1);
		if (!ret)
			fg->sram_nom_cap_mah = word;
		else
			dev_warn_ratelimited(fg->dev,
					     "FG SRAM nom_cap read failed: %d\n",
					     ret);

		ret = pipa_fg_ima_read_words(fg, act_word, &word, 1);
		if (!ret) {
			fg->sram_act_cap_mah = word;
			if (pipa_fg_cap_mah_valid(word)) {
				fg->sram_cap_valid = true;
				WRITE_ONCE(fg->cached_charge_full_uah,
					   (int)word * 1000);
			} else if (pipa_fg_cap_mah_valid(fg->sram_nom_cap_mah)) {
				fg->sram_cap_valid = false;
				WRITE_ONCE(fg->cached_charge_full_uah,
					   (int)fg->sram_nom_cap_mah * 1000);
			}
		} else {
			dev_warn_ratelimited(fg->dev,
					     "FG SRAM act_cap read failed: %d\n",
					     ret);
		}

		for (i = 0; i < FG_SRAM_CYCLE_BUCKETS; i++) {
			ret = pipa_fg_ima_read_words(fg,
						     FG_SRAM_CYCLE_COUNT_WORD + i,
						     &buckets[i], 1);
			if (ret)
				break;
			if (buckets[i] != 0xffff)
				all_ffff = false;
			sum += buckets[i];
		}
		if (!ret && !all_ffff) {
			memcpy(fg->sram_cycle_buckets, buckets, sizeof(buckets));
			fg->sram_cycle_valid = true;
			/* Normalize across 8 SOC buckets to match fg-alg.c. */
			WRITE_ONCE(fg->cached_cycle_count,
				   sum / FG_SRAM_CYCLE_BUCKETS);
		} else if (ret) {
			dev_warn_ratelimited(fg->dev,
					     "FG SRAM cycle_count[%d] read failed: %d\n",
					     i, ret);
		}
	}

	full_uah = READ_ONCE(fg->cached_charge_full_uah);
	if (full_uah <= 0)
		full_uah = PIPA_BATT_DESIGN_UAH;

	if (do_cc) {
		fg->sram_cc_updated = jiffies;
		ret = pipa_fg_ima_read_words(fg, cc_word, cc_words, 2);
		if (!ret) {
			cc_soc = (s32)((u32)cc_words[0] |
				       ((u32)cc_words[1] << 16));
			fg->sram_cc_soc_sw = cc_soc;
			if (cc_soc >= 0 &&
			    cc_soc <= (s32)(FG_CC_SOC_30BIT +
					    (FG_CC_SOC_30BIT >> 4))) {
				s64 counter = div_s64((s64)cc_soc * full_uah,
						      FG_CC_SOC_30BIT);

				fg->sram_cc_valid = true;
				WRITE_ONCE(fg->cached_charge_counter_uah,
					   (int)clamp_t(s64, counter, 0, full_uah));
			} else {
				fg->sram_cc_valid = false;
			}
		} else {
			fg->sram_cc_valid = false;
			dev_warn_ratelimited(fg->dev,
					     "FG SRAM cc_soc_sw read failed: %d\n",
					     ret);
		}

		if (!fg->sram_cc_valid &&
		    !pipa_fg_sample(fg, FG_BATT_SOC_MONOTONIC,
				    FG_BATT_SOC_MONOTONIC_CP, 1, &soc_sample)) {
			int soc_pct = DIV_ROUND_CLOSEST(soc_sample * 100, 255);

			WRITE_ONCE(fg->cached_charge_counter_uah,
				   (int)div_s64((s64)soc_pct * full_uah, 100));
		}
	}

	mutex_unlock(&fg->sram_lock);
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
			if (val->intval == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS)
				val->intval = POWER_SUPPLY_USB_TYPE_PD_PPS;
			else if (val->intval == POWER_SUPPLY_USB_TYPE_PD_SPR_AVS)
				val->intval = POWER_SUPPLY_USB_TYPE_PD;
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

static void pipa_quick_charge_notify(struct pipa_fg *fg);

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
		if (pipa_tcpm_is_pd(type.intval)) {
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

static ssize_t pd_authentication_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct pipa_fg *fg = power_supply_get_drvdata(psy);

	return sysfs_emit(buf, "%d\n", READ_ONCE(fg->pd_authentication));
}

static ssize_t pd_authentication_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct pipa_fg *fg = power_supply_get_drvdata(psy);
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;

	if (READ_ONCE(fg->pd_authentication) != val) {
		WRITE_ONCE(fg->pd_authentication, val);
		dev_info(fg->dev, "pd_authentication=%d\n", val);
		power_supply_changed(psy);
		pipa_quick_charge_notify(fg);
		if (val)
			mod_delayed_work(system_freezable_wq, &fg->poll_work,
					 msecs_to_jiffies(250));
	}
	return count;
}
static DEVICE_ATTR_RW(pd_authentication);

static struct attribute *pipa_usb_compat_attrs[] = {
	&dev_attr_real_type.attr,
	&dev_attr_pd_authentication.attr,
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
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS),
	.properties = pipa_usb_properties,
	.num_properties = ARRAY_SIZE(pipa_usb_properties),
	.get_property = pipa_usb_get_property,
};

static void pipa_charging_policy_update(struct pipa_fg *fg);

static int pipa_smb5_write_verify(struct pipa_fg *fg, unsigned int reg,
				  unsigned int mask, unsigned int val)
{
	unsigned int cur, verify;
	int ret;

	ret = regmap_read(fg->regmap, reg, &cur);
	if (ret)
		return ret;
	if ((cur & mask) == (val & mask))
		return 0;

	if (mask == 0xff)
		ret = regmap_write(fg->regmap, reg, val & 0xff);
	else
		ret = regmap_update_bits(fg->regmap, reg, mask, val);
	if (ret)
		return ret;

	ret = regmap_read(fg->regmap, reg, &verify);
	if (ret)
		return ret;
	if ((verify & mask) != (val & mask)) {
		dev_err_ratelimited(fg->dev,
				    "SMB5 reg %#x verify mismatch: want=%#x got=%#x\n",
				    reg, val & mask, verify & mask);
		return -EIO;
	}
	return 0;
}

static int pipa_smb5_set_fv_mv(struct pipa_fg *fg, unsigned int fv_mv)
{
	unsigned int raw;
	int ret;

	fv_mv = clamp(fv_mv, (unsigned int)PIPA_FV_BASE_MV,
		      (unsigned int)PIPA_FV_NORMAL_MV);
	raw = (fv_mv - PIPA_FV_BASE_MV) / PIPA_FV_STEP_MV;
	ret = pipa_smb5_write_verify(fg, SMB5_CHGR_FV_CFG, 0xff, raw);
	if (!ret && fg->applied_fv_mv != fv_mv) {
		dev_info(fg->dev, "SMB5 FV updated: %u mV (raw=%#x)\n",
			 fv_mv, raw);
		fg->applied_fv_mv = fv_mv;
	}
	return ret;
}

static int pipa_smb5_set_fcc_ma(struct pipa_fg *fg, unsigned int fcc_ma)
{
	unsigned int raw;
	int ret;

	fcc_ma = clamp(fcc_ma, (unsigned int)PIPA_FCC_MIN_MA,
		       (unsigned int)PIPA_FCC_NORMAL_MAX_MA);
	raw = fcc_ma / PIPA_CURR_STEP_MA;
	ret = pipa_smb5_write_verify(fg, SMB5_CHGR_FCC_CFG, 0xff, raw);
	if (!ret && fg->applied_fcc_ma != fcc_ma) {
		dev_info(fg->dev, "SMB5 FCC updated: %u mA (raw=%#x)\n",
			 fcc_ma, raw);
		fg->applied_fcc_ma = fcc_ma;
	}
	return ret;
}

static int pipa_smb5_set_charging_en(struct pipa_fg *fg, bool enable)
{
	return pipa_smb5_write_verify(fg, SMB5_CHGR_CHARGING_EN_CMD, BIT(0),
				      enable ? BIT(0) : 0);
}

static void pipa_smb5_reset_icl(struct pipa_fg *fg)
{
	unsigned int raw = PIPA_ICL_BASE_MA / PIPA_CURR_STEP_MA;

	pipa_smb5_write_verify(fg, SMB5_USBIN_ICL_CFG, 0xff, raw);
	if (fg->icl_override_active) {
		pipa_smb5_write_verify(fg, SMB5_USBIN_LOAD_CFG, BIT(4), 0);
		fg->icl_override_active = false;
	}
	fg->applied_icl_ma = PIPA_ICL_BASE_MA;
}

static int pipa_smb5_apply_icl_ma(struct pipa_fg *fg, unsigned int icl_ma)
{
	unsigned int raw;
	int ret;

	icl_ma = clamp(icl_ma, (unsigned int)PIPA_ICL_BASE_MA,
		       (unsigned int)PIPA_ICL_PD_5V_MAX_MA);
	if (icl_ma <= PIPA_ICL_BASE_MA) {
		pipa_smb5_reset_icl(fg);
		return 0;
	}

	raw = icl_ma / PIPA_CURR_STEP_MA;
	/*
	 * Configure ICL before enabling HC override; preserve USB2/USB3 and
	 * AICL configuration bits.
	 */
	ret = pipa_smb5_write_verify(fg, SMB5_USBIN_ICL_CFG, 0xff, raw);
	if (ret)
		goto fail;
	ret = pipa_smb5_write_verify(fg, SMB5_USBIN_ICL_OPTIONS, BIT(0), BIT(0));
	if (ret)
		goto fail;
	ret = pipa_smb5_write_verify(fg, SMB5_USBIN_CMD_ICL_OVERRIDE, BIT(0), 0);
	if (ret)
		goto fail;
	ret = pipa_smb5_write_verify(fg, SMB5_USBIN_LOAD_CFG, BIT(4), BIT(4));
	if (ret)
		goto fail;

	fg->icl_override_active = true;
	if (fg->applied_icl_ma != icl_ma) {
		dev_info(fg->dev, "SMB5 ICL updated: %u mA (raw=%#x)\n",
			 icl_ma, raw);
		fg->applied_icl_ma = icl_ma;
	}
	return 0;

fail:
	pipa_smb5_reset_icl(fg);
	return ret;
}

static bool pipa_pd_regs_safe(struct pipa_fg *fg)
{
	static const struct {
		unsigned int reg;
		unsigned int mask;
		unsigned int val;
	} checks[] = {
		{ SMB5_USBIN_ADAPTER_ALLOW_CFG, 0x0f, 0x0c },
		{ SMB5_USBIN_ADAPTER_ALLOW_OVR, 0x0f, 0x00 },
		{ SMB5_DCDC_FSW_CFG, 0xff, 0x08 },
		{ SMB5_USBIN_OPTIONS_1_CFG, BIT(6) | BIT(5) | BIT(2), 0x00 },
	};
	unsigned int val;
	int i;

	for (i = 0; i < ARRAY_SIZE(checks); i++) {
		if (regmap_read(fg->regmap, checks[i].reg, &val))
			return false;
		if ((val & checks[i].mask) != checks[i].val) {
			dev_warn_ratelimited(fg->dev,
					     "PD reg check blocked: reg=%#x mask=%#x got=%#x want=%#x\n",
					     checks[i].reg, checks[i].mask,
					     val & checks[i].mask,
					     checks[i].val);
			return false;
		}
	}
	return true;
}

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
		if (fg->cp_state == PIPA_CP_ACTIVE) {
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			return 0;
		}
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
		else if (fg->sw_health != POWER_SUPPLY_HEALTH_GOOD)
			val->intval = fg->sw_health;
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
		if (fg->cp_state == PIPA_CP_ACTIVE) {
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
			return 0;
		}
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

	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = READ_ONCE(fg->cached_charge_counter_uah);
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = READ_ONCE(fg->cached_charge_full_uah);
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = PIPA_BATT_DESIGN_UAH;
		return 0;

	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = READ_ONCE(fg->cached_cycle_count);
		return 0;

	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LIPO;
		return 0;

	default:
		return -EINVAL;
	}
}

static int pipa_fg_set_property(struct power_supply *psy,
				enum power_supply_property prop,
				const union power_supply_propval *val)
{
	struct pipa_fg *fg = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		if (val->intval < 0)
			return -EINVAL;
		mutex_lock(&fg->policy_lock);
		fg->user_fcc_max_ua = min_t(unsigned int, val->intval,
					    PIPA_FCC_NORMAL_MAX_MA * 1000);
		mutex_unlock(&fg->policy_lock);
		pipa_charging_policy_update(fg);
		power_supply_changed(fg->psy);
		return 0;
	default:
		return -EINVAL;
	}
}

static int pipa_fg_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property prop)
{
	return prop == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX;
}

static ssize_t charging_enabled_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = power_supply_get_drvdata(dev_get_drvdata(dev));
	unsigned int value;
	int ret = regmap_read(fg->regmap, SMB5_CHGR_CHARGING_EN_CMD, &value);

	return ret ? ret : sysfs_emit(buf, "%u\n", !!(value & BIT(0)));
}

static ssize_t charging_enabled_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct pipa_fg *fg = power_supply_get_drvdata(dev_get_drvdata(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&fg->policy_lock);
	fg->user_charging_disabled = !enable;
	mutex_unlock(&fg->policy_lock);

	pipa_charging_policy_update(fg);
	power_supply_changed(fg->psy);
	return count;
}
static DEVICE_ATTR_RW(charging_enabled);
static struct device_attribute dev_attr_battery_charging_enabled =
	__ATTR(battery_charging_enabled, 0644, charging_enabled_show,
	       charging_enabled_store);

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
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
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
	.set_property = pipa_fg_set_property,
	.property_is_writeable = pipa_fg_property_is_writeable,
};

static ssize_t charging_control_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", fg->charging_control ? 1 : 0);
}

static ssize_t charging_control_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&fg->policy_lock);
	fg->charging_control = enable;
	mutex_unlock(&fg->policy_lock);

	pipa_charging_policy_update(fg);
	power_supply_changed(fg->psy);
	power_supply_changed(fg->usb);
	return count;
}
static DEVICE_ATTR_RW(charging_control);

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

static ssize_t cp_enabled_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", fg->cp_enabled ? 1 : 0);
}

static ssize_t cp_enabled_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&fg->policy_lock);
	fg->cp_enabled = enable;
	if (enable)
		fg->cp_cooldown_until = 0;
	mutex_unlock(&fg->policy_lock);

	pipa_charging_policy_update(fg);
	return count;
}
static DEVICE_ATTR_RW(cp_enabled);

static ssize_t cp_status_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);
	static const char * const state_names[] = { "idle", "prep", "active" };
	static const char * const mode_names[] = { "none", "pps", "qc3" };
	struct bq2597x_telemetry t = {};
	const char *vendor = "none";
	enum pipa_cp_state cp_state;
	enum pipa_cp_mode cp_mode;
	int qc3_pulses;
	unsigned int pps_vreq, pps_ireq;
	bool cp_enabled, has_telem = false;

	mutex_lock(&fg->policy_lock);
	if (!fg->cp)
		fg->cp = bq2597x_pipa_get();
	if (fg->cp) {
		vendor = bq2597x_pipa_vendor_name(fg->cp);
		has_telem = !bq2597x_pipa_get_telemetry(fg->cp, &t);
	}
	cp_state = fg->cp_state;
	cp_mode = fg->cp_mode;
	cp_enabled = fg->cp_enabled;
	qc3_pulses = fg->qc3_pulse_cnt;
	pps_vreq = fg->pps_vreq_mv;
	pps_ireq = fg->pps_ireq_ma;
	mutex_unlock(&fg->policy_lock);

	if (!has_telem)
		return sysfs_emit(buf, "state=%s mode=%s vendor=%s enabled=%u qc3_pulses=%d\n",
				  state_names[cp_state],
				  mode_names[cp_mode], vendor,
				  cp_enabled ? 1 : 0, qc3_pulses);

	return sysfs_emit(buf,
			  "state=%s mode=%s vendor=%s enabled=%u qc3_pulses=%d pps_vreq=%umV pps_ireq=%umA vbus=%dmV vbat=%dmV ibus=%dmA tdie=%d.%dC sw=%d fault=0x%x\n",
			  state_names[cp_state], mode_names[cp_mode],
			  vendor, cp_enabled ? 1 : 0, qc3_pulses,
			  pps_vreq, pps_ireq,
			  t.vbus_mv, t.vbat_mv, t.ibus_ma,
			  t.tdie_dc / 10, abs(t.tdie_dc % 10),
			  t.switching, t.fault_mask);
}
static DEVICE_ATTR_RO(cp_status);

static ssize_t fg_sram_health_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);
	u16 buckets[FG_SRAM_CYCLE_BUCKETS];
	u16 nom_mah, act_mah;
	bool avail, is_v1, cap_valid, cycle_valid, cc_valid;
	unsigned int rev4;
	int full_uah, cc_uah, cycles, i, len;
	s32 cc_soc;

	mutex_lock(&fg->sram_lock);
	avail = fg->sram_available;
	is_v1 = fg->sram_is_v1;
	rev4 = fg->pmic_rev4;
	cap_valid = fg->sram_cap_valid;
	cycle_valid = fg->sram_cycle_valid;
	cc_valid = fg->sram_cc_valid;
	nom_mah = fg->sram_nom_cap_mah;
	act_mah = fg->sram_act_cap_mah;
	cc_soc = fg->sram_cc_soc_sw;
	full_uah = fg->cached_charge_full_uah;
	cc_uah = fg->cached_charge_counter_uah;
	cycles = fg->cached_cycle_count;
	memcpy(buckets, fg->sram_cycle_buckets, sizeof(buckets));
	mutex_unlock(&fg->sram_lock);

	len = sysfs_emit(buf,
			 "avail=%u rev4=%#x map=%s cap_valid=%u nom_mah=%u act_mah=%u charge_full_uah=%d cc_valid=%u cc_soc_sw=%d charge_counter_uah=%d cycle_valid=%u cycle_count=%d buckets=",
			 avail, rev4, is_v1 ? "v1" : "v2", cap_valid,
			 nom_mah, act_mah, full_uah, cc_valid, cc_soc, cc_uah,
			 cycle_valid, cycles);
	for (i = 0; i < FG_SRAM_CYCLE_BUCKETS; i++)
		len += sysfs_emit_at(buf, len, "%s%u", i ? "," : "", buckets[i]);
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(fg_sram_health);

static struct attribute *pipa_fg_attrs[] = {
	&dev_attr_charge_temperatures.attr,
	&dev_attr_charging_control.attr,
	&dev_attr_cp_enabled.attr,
	&dev_attr_cp_status.attr,
	&dev_attr_fg_sram_health.attr,
	&dev_attr_smb5_snapshot.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pipa_fg);

static bool pipa_usb_is_present(struct pipa_fg *fg)
{
	unsigned int val = 0;

	if (regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &val))
		return false;
	return !!(val & BIT(4));
}

static unsigned int pipa_compute_icl_target(struct pipa_fg *fg,
					    int *contract_uv_out)
{
	unsigned int usbin_rt = 0, pwr_path = 0, typec_misc = 0;
	unsigned int cmd_il = 0, aicl_opt = 0, apsd_sts = 0, apsd_res = 0;
	union power_supply_propval val = {};
	int ret;

	*contract_uv_out = 5000000;

	if (regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &usbin_rt))
		return PIPA_ICL_BASE_MA;
	if (!(usbin_rt & BIT(4)))
		return PIPA_ICL_BASE_MA;
	/* Input OV/UV/collapse fault: fall back immediately to 500 mA. */
	if (usbin_rt & (BIT(3) | BIT(2) | BIT(0)))
		return PIPA_ICL_BASE_MA;

	if (regmap_read(fg->regmap, SMB5_TYPEC_MISC_STATUS, &typec_misc))
		return PIPA_ICL_BASE_MA;
	/* Source / boost mode: never override ICL. */
	if (typec_misc & BIT(6))
		return PIPA_ICL_BASE_MA;

	if (regmap_read(fg->regmap, SMB5_DCDC_POWER_PATH_STATUS, &pwr_path))
		return PIPA_ICL_BASE_MA;
	if ((pwr_path & (BIT(4) | BIT(0))) != (BIT(4) | BIT(0)))
		return PIPA_ICL_BASE_MA;

	if (regmap_read(fg->regmap, SMB5_USBIN_CMD_IL, &cmd_il) ||
	    (cmd_il & BIT(0)))
		return PIPA_ICL_BASE_MA;

	/* Require hardware AICL enabled before raising ICL above 500 mA. */
	if (regmap_read(fg->regmap, SMB5_USBIN_AICL_OPTIONS, &aicl_opt) ||
	    !(aicl_opt & BIT(2)))
		return PIPA_ICL_BASE_MA;

	if (!fg->charging_control)
		return PIPA_ICL_BASE_MA;

	if (fg->tcpm_owned) {
		ret = pipa_tcpm_report(POWER_SUPPLY_PROP_USB_TYPE, &val);
		if (!ret && pipa_tcpm_is_pd(val.intval) &&
		    pipa_pd_regs_safe(fg)) {
			union power_supply_propval vmax = {}, imax = {};
			unsigned int pd_ma, cap_ma;

			if (!pipa_tcpm_report(POWER_SUPPLY_PROP_VOLTAGE_MAX, &vmax) &&
			    !pipa_tcpm_report(POWER_SUPPLY_PROP_CURRENT_MAX, &imax) &&
			    vmax.intval >= 4750000 && vmax.intval <= 9500000 &&
			    imax.intval >= PIPA_ICL_BASE_MA * 1000) {
				*contract_uv_out = vmax.intval;
				pd_ma = imax.intval / 1000;
				cap_ma = (vmax.intval >= 8500000) ?
					 PIPA_ICL_PD_9V_MAX_MA :
					 PIPA_ICL_PD_5V_MAX_MA;
				return clamp(pd_ma, (unsigned int)PIPA_ICL_BASE_MA,
					     cap_ma);
			}
		} else if (!ret && val.intval == POWER_SUPPLY_USB_TYPE_C) {
			union power_supply_propval imax = {};

			if (!pipa_tcpm_report(POWER_SUPPLY_PROP_CURRENT_MAX, &imax) &&
			    imax.intval >= PIPA_ICL_BASE_MA * 1000) {
				unsigned int cap_ma = PIPA_ICL_DCP_MAX_MA;

				if (!regmap_read(fg->regmap, SMB5_USBIN_APSD_STATUS,
						 &apsd_sts) &&
				    (apsd_sts & BIT(0)) &&
				    !regmap_read(fg->regmap, SMB5_USBIN_APSD_RESULT,
						 &apsd_res) &&
				    (apsd_res & BIT(0)) &&
				    !(apsd_res & (SMB5_APSD_QC_3P0_BIT | BIT(5) |
						  BIT(3) | BIT(2))))
					cap_ma = PIPA_ICL_CDP_MAX_MA;
				return clamp((unsigned int)(imax.intval / 1000),
					     (unsigned int)PIPA_ICL_BASE_MA,
					     cap_ma);
			}
		}
	}

	if (!regmap_read(fg->regmap, SMB5_USBIN_APSD_STATUS, &apsd_sts) &&
	    (apsd_sts & BIT(0)) &&
	    !regmap_read(fg->regmap, SMB5_USBIN_APSD_RESULT, &apsd_res)) {
		if (apsd_res & (SMB5_APSD_QC_3P0_BIT | BIT(5) | BIT(3)))
			return PIPA_ICL_DCP_MAX_MA;
		if (apsd_res & BIT(2))
			return PIPA_ICL_CDP_MAX_MA;
	}

	return PIPA_ICL_BASE_MA;
}

static void pipa_cp_update_wakelock_locked(struct pipa_fg *fg, bool hold)
{
	if (hold && !fg->cp_wake_locked) {
		fg->cp_wake_locked = true;
		pm_stay_awake(fg->dev);
	} else if (!hold && fg->cp_wake_locked) {
		fg->cp_wake_locked = false;
		pm_relax(fg->dev);
	}
}

static int pipa_qc3_pulse_locked(struct pipa_fg *fg, bool up)
{
	int ret;

	if (up) {
		if (fg->qc3_pulse_cnt >= PIPA_CP_QC3_MAX_PULSES)
			return -ERANGE;
		ret = regmap_write(fg->regmap, SMB5_USBIN_CMD_HVDCP_2,
				   SMB5_HVDCP_SINGLE_INCR_BIT);
		if (!ret)
			fg->qc3_pulse_cnt++;
	} else {
		ret = regmap_write(fg->regmap, SMB5_USBIN_CMD_HVDCP_2,
				   SMB5_HVDCP_SINGLE_DECR_BIT);
		if (!ret && fg->qc3_pulse_cnt > 0)
			fg->qc3_pulse_cnt--;
	}
	return ret;
}

static void pipa_qc3_reset_5v_locked(struct pipa_fg *fg)
{
	regmap_update_bits(fg->regmap, SMB5_USBIN_OPTIONS_1_CFG,
			   SMB5_HVDCP_AUTONOMOUS_EN_BIT, 0);
	regmap_write(fg->regmap, SMB5_USBIN_CMD_HVDCP_2,
		     SMB5_HVDCP_FORCE_5V_BIT);
	fg->qc3_pulse_cnt = 0;
}

static bool pipa_apsd_is_qc3(struct pipa_fg *fg)
{
	unsigned int apsd_sts = 0, apsd_res = 0;

	if (regmap_read(fg->regmap, SMB5_USBIN_APSD_STATUS, &apsd_sts) ||
	    !(apsd_sts & BIT(0)))
		return false;
	if (regmap_read(fg->regmap, SMB5_USBIN_APSD_RESULT, &apsd_res))
		return false;
	return !!(apsd_res & SMB5_APSD_QC_3P0_BIT);
}

static void pipa_cp_stop_locked(struct pipa_fg *fg, const char *reason,
				unsigned int cooldown_sec)
{
	if (fg->cp_state == PIPA_CP_IDLE) {
		pipa_cp_update_wakelock_locked(fg, false);
		return;
	}

	dev_info(fg->dev, "%s charge pump stopping: %s\n",
		 fg->cp_mode == PIPA_CP_MODE_QC3 ? "QC3" : "PPS", reason);
	if (fg->cp)
		bq2597x_pipa_set_enable(fg->cp, false);

	if (fg->cp_mode == PIPA_CP_MODE_QC3)
		pipa_qc3_reset_5v_locked(fg);
	else if (fg->cp_mode == PIPA_CP_MODE_PPS)
		/* Return TCPM to fixed PDO (1 = TCPM_PSY_FIXED_ONLINE) */
		pipa_tcpm_set_prop(POWER_SUPPLY_PROP_ONLINE, 1);

	fg->cp_state = PIPA_CP_IDLE;
	fg->cp_mode = PIPA_CP_MODE_NONE;
	pipa_cp_update_wakelock_locked(fg, false);
	fg->cp_prep_ticks = 0;
	fg->cp_taper_ticks = 0;
	fg->pps_vreq_mv = 0;
	fg->pps_ireq_ma = 0;
	if (cooldown_sec)
		fg->cp_cooldown_until = jiffies + cooldown_sec * HZ;
}

/*
 * Coordinate 2:1 charge pump with USB-PD PPS or QC3.0 (D+/D- pulse) under
 * strict thermal, voltage, current, and hardware watchdog limits. Returns true
 * if the charge pump currently owns charging (caller should keep SMB5 paused).
 */
static bool pipa_cp_step_locked(struct pipa_fg *fg, int t_cold, int t_hot,
				int conn_temp, int chg_temp, int vbatt_uv,
				bool usb_sink)
{
	union power_supply_propval usb_type = {}, soc = {}, ibatt = {};
	union power_supply_propval vmax = {}, imax = {};
	struct bq2597x_telemetry t;
	int vbatt_mv = vbatt_uv / 1000;
	int ibatt_ma = 0;
	unsigned int ibus_limit, ibat_limit, next_vreq;
	bool is_pps = false, is_qc3 = false;

	if (!usb_sink) {
		pipa_cp_stop_locked(fg, "usb unplugged", 0);
		fg->cp_cooldown_until = 0;
		return false;
	}

	if (!fg->charging_control || !fg->cp_enabled ||
	    fg->user_charging_disabled || fg->jeita_suspend) {
		pipa_cp_stop_locked(fg, "policy disabled", 30);
		return false;
	}

	if (!fg->cp)
		fg->cp = bq2597x_pipa_get();
	if (!fg->cp)
		return false;

	if (pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_CAPACITY, &soc))
		soc.intval = 100;
	if (!pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_CURRENT_NOW, &ibatt))
		ibatt_ma = max(0, ibatt.intval / 1000);

	if (fg->cp_state == PIPA_CP_IDLE) {
		if (time_before(jiffies, fg->cp_cooldown_until))
			return false;
		if (t_cold < PIPA_CP_TEMP_MIN_MC || t_hot >= PIPA_CP_TEMP_MAX_MC ||
		    conn_temp >= PIPA_CP_CONN_START_MAX_MC ||
		    chg_temp >= PIPA_CP_CHG_START_MAX_MC)
			return false;
		if (vbatt_mv < PIPA_CP_VBAT_START_MIN_MV ||
		    vbatt_mv > PIPA_CP_VBAT_START_MAX_MV ||
		    soc.intval >= PIPA_CP_SOC_START_MAX)
			return false;
		if (fg->user_fcc_max_ua && fg->user_fcc_max_ua < 2500000)
			return false;
		if (bq2597x_pipa_get_telemetry(fg->cp, &t) || t.tdie_dc >= 1000) {
			if (READ_ONCE(fg->pd_authentication))
				dev_warn_ratelimited(fg->dev,
						     "PPS skip: cp telemetry unavailable or hot (tdie=%d)\n",
						     t.tdie_dc);
			return false;
		}

		if (fg->tcpm_owned &&
		    !pipa_tcpm_report(POWER_SUPPLY_PROP_USB_TYPE, &usb_type)) {
			if (pipa_pd_regs_safe(fg) &&
			    pipa_tcpm_is_pps(usb_type.intval))
				is_pps = true;
			else if (!pipa_tcpm_is_pd(usb_type.intval) &&
				 pipa_apsd_is_qc3(fg))
				is_qc3 = true;
			else if (READ_ONCE(fg->pd_authentication))
				dev_info_ratelimited(fg->dev,
						     "PPS skip: usb_type=%d vbatt=%dmV soc=%d%%\n",
						     usb_type.intval, vbatt_mv,
						     soc.intval);
		} else if (!fg->tcpm_owned && pipa_apsd_is_qc3(fg)) {
			is_qc3 = true;
		}

		if (!is_pps && !is_qc3)
			return false;

		bq2597x_pipa_clear_faults(fg->cp);

		if (is_pps) {
			int pps_ret;

			/* Activate USB-PD PPS (2 = TCPM_PSY_PPS_ONLINE) */
			pps_ret = pipa_tcpm_set_prop(POWER_SUPPLY_PROP_ONLINE, 2);
			if (pps_ret) {
				dev_warn_ratelimited(fg->dev,
						     "PPS activate failed: ret=%d\n",
						     pps_ret);
				fg->cp_cooldown_until = jiffies +
					(pps_ret == -EAGAIN ? 2 : 30) * HZ;
				return false;
			}

			if (pipa_tcpm_report(POWER_SUPPLY_PROP_VOLTAGE_MAX, &vmax) ||
			    pipa_tcpm_report(POWER_SUPPLY_PROP_CURRENT_MAX, &imax) ||
			    vmax.intval < 9000000 || imax.intval < 2000000) {
				dev_warn_ratelimited(fg->dev,
						     "PPS caps rejected: vmax=%d imax=%d\n",
						     vmax.intval, imax.intval);
				pipa_tcpm_set_prop(POWER_SUPPLY_PROP_ONLINE, 1);
				fg->cp_cooldown_until = jiffies + 60 * HZ;
				return false;
			}

			fg->pps_vmax_mv = min_t(unsigned int, vmax.intval / 1000,
						PIPA_CP_VBUS_MAX_MV);
			fg->pps_imax_ma = min_t(unsigned int, imax.intval / 1000,
						PIPA_CP_IBUS_MAX_MA);
			fg->pps_ireq_ma = (fg->pps_imax_ma / 50) * 50;
			fg->pps_vreq_mv = clamp_t(unsigned int,
						  ((2 * vbatt_mv + 200) / 20) * 20,
						  7200, fg->pps_vmax_mv);

			pipa_smb5_set_charging_en(fg, false);
			pipa_smb5_reset_icl(fg);

			pps_ret = pipa_tcpm_set_prop(POWER_SUPPLY_PROP_VOLTAGE_NOW,
						     fg->pps_vreq_mv * 1000);
			if (!pps_ret) {
				union power_supply_propval cur_now = {};

				if (pipa_tcpm_report(POWER_SUPPLY_PROP_CURRENT_NOW,
						     &cur_now) ||
				    cur_now.intval != (int)(fg->pps_ireq_ma * 1000))
					pps_ret = pipa_tcpm_set_prop(
						POWER_SUPPLY_PROP_CURRENT_NOW,
						fg->pps_ireq_ma * 1000);
			}
			if (pps_ret) {
				dev_warn_ratelimited(fg->dev,
						     "PPS request failed: ret=%d vreq=%umV ireq=%umA\n",
						     pps_ret, fg->pps_vreq_mv,
						     fg->pps_ireq_ma);
				pipa_tcpm_set_prop(POWER_SUPPLY_PROP_ONLINE, 1);
				fg->cp_cooldown_until = jiffies + 30 * HZ;
				return false;
			}

			fg->pps_last_req_jiffies = jiffies;
			fg->cp_mode = PIPA_CP_MODE_PPS;
			dev_info(fg->dev,
				 "PPS prep: vendor=%s vbat=%dmV vreq=%umV ireq=%umA (max %umV/%umA)\n",
				 bq2597x_pipa_vendor_name(fg->cp), vbatt_mv,
				 fg->pps_vreq_mv, fg->pps_ireq_ma,
				 fg->pps_vmax_mv, fg->pps_imax_ma);
		} else {
			/* QC3.0 2:1 charge pump: take manual D+/D- control */
			pipa_smb5_set_charging_en(fg, false);
			pipa_smb5_reset_icl(fg);
			regmap_update_bits(fg->regmap, SMB5_USBIN_OPTIONS_1_CFG,
					   SMB5_HVDCP_AUTONOMOUS_EN_BIT, 0);
			fg->qc3_pulse_cnt = 0;
			fg->cp_mode = PIPA_CP_MODE_QC3;
			dev_info(fg->dev,
				 "QC3 prep: vendor=%s vbat=%dmV vbus=%dmV\n",
				 bq2597x_pipa_vendor_name(fg->cp), vbatt_mv,
				 t.vbus_mv);
		}

		fg->cp_state = PIPA_CP_PREP;
		pipa_cp_update_wakelock_locked(fg, true);
		fg->cp_prep_ticks = 0;
		fg->cp_taper_ticks = 0;
		return true;
	}

	if (bq2597x_pipa_get_telemetry(fg->cp, &t)) {
		pipa_cp_stop_locked(fg, "telemetry read error", 60);
		return false;
	}

	if (t_cold < PIPA_CP_TEMP_EXIT_MIN_MC || t_hot >= PIPA_CP_TEMP_MAX_MC ||
	    conn_temp >= PIPA_CP_CONN_EXIT_MAX_MC ||
	    chg_temp >= PIPA_CP_CHG_EXIT_MAX_MC ||
	    t.tdie_dc >= PIPA_CP_TDIE_EXIT_DC ||
	    vbatt_mv >= PIPA_CP_VBAT_HARD_MAX_MV ||
	    soc.intval >= PIPA_CP_SOC_EXIT_MAX) {
		pipa_cp_stop_locked(fg, "thermal/voltage/soc limit", 120);
		return false;
	}

	if (t.fault_mask) {
		dev_warn(fg->dev, "charge pump fault mask=%#x\n", t.fault_mask);
		pipa_cp_stop_locked(fg, "hardware fault", 120);
		return false;
	}

	if (fg->cp_state == PIPA_CP_PREP) {
		if (fg->cp_mode == PIPA_CP_MODE_PPS) {
			union power_supply_propval online = {};

			if (pipa_tcpm_report(POWER_SUPPLY_PROP_ONLINE, &online) ||
			    online.intval != 2) {
				dev_info(fg->dev,
					 "PPS prep aborted: tcpm online=%d (dropped out of PPS)\n",
					 online.intval);
				pipa_cp_stop_locked(fg, "tcpm exited pps", 30);
				return false;
			}
		}
		fg->cp_prep_ticks++;
		if (!t.vbus_err_hi && !t.vbus_err_lo &&
		    t.vbus_mv >= 2 * vbatt_mv + 60 &&
		    t.vbus_mv <= 2 * vbatt_mv + 700) {
			if (bq2597x_pipa_set_enable(fg->cp, true)) {
				pipa_cp_stop_locked(fg, "cp enable failed", 60);
				return false;
			}
			fg->cp_state = PIPA_CP_ACTIVE;
			dev_info(fg->dev,
				 "%s 2:1 charge pump active: vbus=%dmV vbat=%dmV pulses=%d\n",
				 fg->cp_mode == PIPA_CP_MODE_QC3 ? "QC3" : "PPS",
				 t.vbus_mv, t.vbat_mv, fg->qc3_pulse_cnt);
			return true;
		}

		if (fg->cp_mode == PIPA_CP_MODE_QC3) {
			if (t.vbus_mv < 2 * vbatt_mv + 120 &&
			    t.vbus_mv < PIPA_CP_VBUS_MAX_MV &&
			    fg->qc3_pulse_cnt < PIPA_CP_QC3_MAX_PULSES) {
				pipa_qc3_pulse_locked(fg, true);
				msleep(15);
				if (t.vbus_mv < 2 * vbatt_mv - 300 &&
				    fg->qc3_pulse_cnt < PIPA_CP_QC3_MAX_PULSES)
					pipa_qc3_pulse_locked(fg, true);
			} else if (t.vbus_mv > 2 * vbatt_mv + 650) {
				pipa_qc3_pulse_locked(fg, false);
			}
			if (fg->cp_prep_ticks >= 20) {
				pipa_cp_stop_locked(fg, "qc3 vbus settle timeout", 60);
				return false;
			}
			return true;
		}

		if (fg->cp_prep_ticks >= 8) {
			dev_warn(fg->dev,
				 "PPS settle timeout: vbus=%dmV vbat=%dmV vreq=%umV err_lo=%d err_hi=%d\n",
				 t.vbus_mv, vbatt_mv, fg->pps_vreq_mv,
				 t.vbus_err_lo, t.vbus_err_hi);
			pipa_cp_stop_locked(fg, "vbus settle timeout", 60);
			return false;
		}
		return true;
	}

	/* PIPA_CP_ACTIVE */
	if (!t.charging) {
		pipa_cp_stop_locked(fg, "cp stopped switching", 60);
		return false;
	}

	if (bq2597x_pipa_kick_wdt(fg->cp)) {
		pipa_cp_stop_locked(fg, "wdt kick failed", 60);
		return false;
	}

	if (vbatt_mv >= PIPA_CP_TAPER_VBAT_MV && t.ibus_ma < PIPA_CP_TAPER_IBUS_MA) {
		if (++fg->cp_taper_ticks >= PIPA_CP_TAPER_TICKS) {
			pipa_cp_stop_locked(fg, "taper complete", 180);
			return false;
		}
	} else {
		fg->cp_taper_ticks = 0;
	}

	if (fg->cp_mode == PIPA_CP_MODE_QC3) {
		ibus_limit = PIPA_CP_QC3_IBUS_MAX_MA;
		ibat_limit = PIPA_CP_QC3_IBAT_MAX_MA;
		if (t_hot >= PIPA_CP_TEMP_WARM_MC ||
		    t.tdie_dc >= PIPA_CP_TDIE_WARM_DC ||
		    conn_temp >= PIPA_CP_CONN_WARN_MC) {
			ibus_limit = min(ibus_limit, (unsigned int)PIPA_CP_IBUS_WARM_MA);
			ibat_limit = min(ibat_limit, (unsigned int)PIPA_CP_IBAT_WARM_MA);
		}
		if (fg->user_fcc_max_ua)
			ibat_limit = min(ibat_limit, fg->user_fcc_max_ua / 1000);

		if (vbatt_mv > PIPA_CP_VBAT_TARGET_MV ||
		    t.ibus_ma > (int)ibus_limit + 100 ||
		    ibatt_ma > (int)ibat_limit + 200 ||
		    t.vbus_mv > PIPA_CP_VBUS_MAX_MV) {
			pipa_qc3_pulse_locked(fg, false);
		} else if (vbatt_mv < PIPA_CP_VBAT_TARGET_MV - 20 &&
			   t.ibus_ma + 200 < (int)ibus_limit &&
			   ibatt_ma + 350 < (int)ibat_limit &&
			   t.vbus_mv + 200 < PIPA_CP_VBUS_MAX_MV) {
			pipa_qc3_pulse_locked(fg, true);
		}

		pipa_smb5_set_charging_en(fg, false);
		pipa_smb5_reset_icl(fg);
		return true;
	}

	/* PIPA_CP_MODE_PPS */
	ibus_limit = fg->pps_imax_ma;
	ibat_limit = PIPA_CP_IBAT_MAX_MA;
	if (t_hot >= PIPA_CP_TEMP_WARM_MC ||
	    t.tdie_dc >= PIPA_CP_TDIE_WARM_DC ||
	    conn_temp >= PIPA_CP_CONN_WARN_MC) {
		ibus_limit = min(ibus_limit, (unsigned int)PIPA_CP_IBUS_WARM_MA);
		ibat_limit = min(ibat_limit, (unsigned int)PIPA_CP_IBAT_WARM_MA);
	}
	if (fg->user_fcc_max_ua)
		ibat_limit = min(ibat_limit, fg->user_fcc_max_ua / 1000);

	next_vreq = fg->pps_vreq_mv;
	if (vbatt_mv > PIPA_CP_VBAT_TARGET_MV ||
	    t.ibus_ma > (int)ibus_limit + 100 ||
	    ibatt_ma > (int)ibat_limit + 200) {
		unsigned int min_vreq = max_t(unsigned int, 7000,
					      ((2 * vbatt_mv + 80) / 20) * 20);
		next_vreq = (fg->pps_vreq_mv > min_vreq + 40) ?
			    fg->pps_vreq_mv - 40 : min_vreq;
	} else if (vbatt_mv < PIPA_CP_VBAT_TARGET_MV - 20 &&
		   t.ibus_ma + 150 < (int)ibus_limit &&
		   ibatt_ma + 300 < (int)ibat_limit) {
		next_vreq = min(fg->pps_vreq_mv + 20, fg->pps_vmax_mv);
	}

	if (next_vreq != fg->pps_vreq_mv ||
	    time_after_eq(jiffies, fg->pps_last_req_jiffies + msecs_to_jiffies(4000))) {
		/*
		 * USB PD 3.0 requires the sink to refresh PPS Request before
		 * tPPSRequest (10 s) expires, otherwise the charger sends a
		 * Hard Reset and drops out of PPS.
		 */
		if (!pipa_tcpm_set_prop(POWER_SUPPLY_PROP_VOLTAGE_NOW,
					next_vreq * 1000)) {
			fg->pps_vreq_mv = next_vreq;
			fg->pps_last_req_jiffies = jiffies;
		}
	}

	pipa_smb5_set_charging_en(fg, false);
	pipa_smb5_reset_icl(fg);
	return true;
}

static void pipa_charging_policy_update(struct pipa_fg *fg)
{
	int main_temp, slave_temp, conn_temp, chg_temp, vbus_uv = 0;
	int t_cold, t_hot, contract_uv = 5000000, ret;
	unsigned int chgr_sts2 = 0, chgr_sts7 = 0, usbin_rt = 0, typec_misc = 0;
	unsigned int fv_mv = PIPA_FV_NORMAL_MV;
	unsigned int fcc_ma = PIPA_FCC_NORMAL_MAX_MA;
	unsigned int icl_target_ma = PIPA_ICL_BASE_MA;
	unsigned int next_icl_ma;
	union power_supply_propval vbatt = {};
	bool prev_suspend, usb_sink;

	mutex_lock(&fg->policy_lock);

	/*
	 * Always enforce the safe non-FFC float-voltage ceiling even if an
	 * ADC channel read transiently fails.
	 */
	ret = iio_read_channel_processed(fg->batt_therm, &main_temp);
	if (ret < 0)
		goto fail_safe;
	ret = iio_read_channel_processed(fg->slave_therm, &slave_temp);
	if (ret < 0)
		goto fail_safe;
	ret = iio_read_channel_processed(fg->conn_therm, &conn_temp);
	if (ret < 0)
		goto fail_safe;
	ret = iio_read_channel_processed(fg->chg_temp, &chg_temp);
	if (ret < 0)
		goto fail_safe;

	/* Filter impossible single-sample charger ADC spikes (e.g. >150C). */
	if (chg_temp > 150000) {
		if (fg->chg_glitch_cnt < 3) {
			fg->chg_glitch_cnt++;
			dev_warn_ratelimited(fg->dev,
					     "ignoring transient chg_temp spike=%d mC (%u/3)\n",
					     chg_temp, fg->chg_glitch_cnt);
			chg_temp = fg->last_chg_temp_mc;
		}
	} else {
		fg->chg_glitch_cnt = 0;
		fg->last_chg_temp_mc = chg_temp;
	}

	if (pipa_fg_get_property(fg->psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbatt))
		vbatt.intval = 0;

	regmap_read(fg->regmap, SMB5_CHGR_STATUS_2, &chgr_sts2);
	regmap_read(fg->regmap, SMB5_CHGR_STATUS_7, &chgr_sts7);
	regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &usbin_rt);
	regmap_read(fg->regmap, SMB5_TYPEC_MISC_STATUS, &typec_misc);

	t_cold = min(main_temp, slave_temp);
	t_hot = max(main_temp, slave_temp);
	prev_suspend = fg->jeita_suspend;

	/* Hard JEITA / connector / charger thermal cutoff with hysteresis. */
	if (t_cold < PIPA_TEMP_HARD_COLD_MC ||
	    t_hot >= PIPA_TEMP_HARD_HOT_MC ||
	    conn_temp >= PIPA_CONN_CUTOFF_MC ||
	    chg_temp >= PIPA_CHG_CUTOFF_MC ||
	    (chgr_sts2 & BIT(1)) ||
	    (chgr_sts7 & GENMASK(3, 0)) ||
	    (t_hot >= PIPA_TEMP_WARM_MC && vbatt.intval >= PIPA_WARM_VBATT_STOP_UV)) {
		fg->jeita_suspend = true;
	} else if (fg->jeita_suspend &&
		   t_cold >= PIPA_TEMP_HARD_COLD_REC_MC &&
		   t_hot <= PIPA_TEMP_HARD_HOT_REC_MC &&
		   conn_temp <= PIPA_CONN_REC_MC &&
		   chg_temp <= PIPA_CHG_REC_MC &&
		   !(t_hot >= PIPA_TEMP_WARM_MC &&
		     vbatt.intval >= PIPA_WARM_VBATT_RESUME_UV)) {
		fg->jeita_suspend = false;
	}

	if (fg->jeita_suspend != prev_suspend)
		dev_warn(fg->dev,
			 "JEITA charging %s (batt=%d/%d conn=%d chg=%d mC vbatt=%d uV sts2=%#x sts7=%#x)\n",
			 fg->jeita_suspend ? "SUSPENDED" : "RESUMED",
			 main_temp, slave_temp, conn_temp, chg_temp,
			 vbatt.intval, chgr_sts2, chgr_sts7);

	/* Report accurate software JEITA health state. */
	if (t_cold < PIPA_TEMP_HARD_COLD_MC)
		fg->sw_health = POWER_SUPPLY_HEALTH_COLD;
	else if (t_hot >= PIPA_TEMP_HARD_HOT_MC ||
		 conn_temp >= PIPA_CONN_CUTOFF_MC ||
		 chg_temp >= PIPA_CHG_CUTOFF_MC)
		fg->sw_health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (t_hot >= PIPA_TEMP_WARM_MC)
		fg->sw_health = POWER_SUPPLY_HEALTH_WARM;
	else if (t_cold < PIPA_TEMP_COOL_MC)
		fg->sw_health = POWER_SUPPLY_HEALTH_COOL;
	else
		fg->sw_health = POWER_SUPPLY_HEALTH_GOOD;

	/* Select safe FV and FCC for the current thermal and voltage band. */
	if (fg->jeita_suspend) {
		fv_mv = (t_hot >= PIPA_TEMP_WARM_MC) ?
			PIPA_FV_WARM_MV : PIPA_FV_NORMAL_MV;
		fcc_ma = PIPA_FCC_MIN_MA;
	} else if (t_cold < PIPA_TEMP_COLD_MC) {
		fcc_ma = PIPA_FCC_COLD_MA;
	} else if (t_cold < PIPA_TEMP_COOL_MC) {
		fcc_ma = PIPA_FCC_COOL_MA;
	} else if (t_hot >= PIPA_TEMP_WARM_MC) {
		fv_mv = PIPA_FV_WARM_MV;
		fcc_ma = PIPA_FCC_WARM_MA;
	} else {
		fcc_ma = fg->charging_control ?
			 PIPA_FCC_NORMAL_MAX_MA : PIPA_FCC_PASSIVE_MAX_MA;
		if (chg_temp >= PIPA_CHG_THROTTLE_HIGH_MC ||
		    vbatt.intval >= PIPA_TAPER_VBATT_UV)
			fcc_ma = min(fcc_ma, (unsigned int)PIPA_FCC_THERM_HIGH_MA);
		else if (chg_temp >= PIPA_CHG_THROTTLE_MID_MC ||
			 conn_temp >= PIPA_CONN_WARN_MC)
			fcc_ma = min(fcc_ma, (unsigned int)PIPA_FCC_THERM_MID_MA);
	}

	if (fg->user_fcc_max_ua) {
		unsigned int user_ma = fg->user_fcc_max_ua / 1000;

		fcc_ma = min(fcc_ma, max(user_ma, (unsigned int)PIPA_FCC_MIN_MA));
	}

	pipa_smb5_set_fv_mv(fg, fv_mv);
	pipa_smb5_set_fcc_ma(fg, fcc_ma);

	usb_sink = (usbin_rt & BIT(4)) && !(typec_misc & BIT(6));
	if (pipa_cp_step_locked(fg, t_cold, t_hot, conn_temp, chg_temp,
				vbatt.intval, usb_sink)) {
		mutex_unlock(&fg->policy_lock);
		return;
	}

	pipa_smb5_set_charging_en(fg, !fg->user_charging_disabled &&
				      !fg->jeita_suspend);

	/* Bounded step-ramped USB ICL control; immediately reset on unplug. */
	if (!usb_sink) {
		pipa_smb5_reset_icl(fg);
		mutex_unlock(&fg->policy_lock);
		return;
	}

	icl_target_ma = pipa_compute_icl_target(fg, &contract_uv);

	if (fg->jeita_suspend || fg->user_charging_disabled ||
	    conn_temp >= PIPA_CONN_THROTTLE_MC ||
	    chg_temp >= PIPA_CHG_THROTTLE_HIGH_MC ||
	    (chgr_sts7 & GENMASK(5, 0))) {
		icl_target_ma = PIPA_ICL_BASE_MA;
	} else if (t_hot >= PIPA_TEMP_WARM_MC || t_cold < PIPA_TEMP_COLD_MC) {
		icl_target_ma = min(icl_target_ma, 1000U);
	} else if (chg_temp >= PIPA_CHG_THROTTLE_MID_MC ||
		   conn_temp >= PIPA_CONN_WARN_MC) {
		icl_target_ma = min(icl_target_ma, 1500U);
	}

	/* Round down to 50 mA SMB5 step. */
	icl_target_ma = (icl_target_ma / PIPA_CURR_STEP_MA) * PIPA_CURR_STEP_MA;
	icl_target_ma = max(icl_target_ma, (unsigned int)PIPA_ICL_BASE_MA);

	ret = iio_read_channel_processed(fg->usb_voltage, &vbus_uv);
	if (ret < 0)
		vbus_uv = 0;

	{
		int vbus_min_uv = (contract_uv >= 8500000) ? 8200000 : 4550000;

		if (vbus_uv > 0 && vbus_uv < vbus_min_uv) {
			/* Always back off on VBUS droop, even once at target ICL. */
			next_icl_ma = fg->applied_icl_ma >
				      PIPA_ICL_BASE_MA + PIPA_ICL_STEP_RAMP_MA ?
				      fg->applied_icl_ma - PIPA_ICL_STEP_RAMP_MA :
				      PIPA_ICL_BASE_MA;
			next_icl_ma = min(next_icl_ma, icl_target_ma);
		} else if (icl_target_ma <= fg->applied_icl_ma) {
			next_icl_ma = icl_target_ma;
		} else {
			next_icl_ma = min(icl_target_ma,
					  fg->applied_icl_ma +
					  PIPA_ICL_STEP_RAMP_MA);
		}
	}

	pipa_smb5_apply_icl_ma(fg, next_icl_ma);
	mutex_unlock(&fg->policy_lock);
	return;

fail_safe:
	pipa_cp_stop_locked(fg, "adc read error", 60);
	pipa_smb5_set_fv_mv(fg, PIPA_FV_NORMAL_MV);
	pipa_smb5_reset_icl(fg);
	mutex_unlock(&fg->policy_lock);
}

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
	if (pipa_tcpm_is_pd(val.intval) && READ_ONCE(fg->pd_authentication)) {
		union power_supply_propval vmax = {}, imax = {};
		u64 mw = 0;

		if (fg->tcpm_owned &&
		    !pipa_tcpm_report(POWER_SUPPLY_PROP_VOLTAGE_MAX, &vmax) &&
		    !pipa_tcpm_report(POWER_SUPPLY_PROP_CURRENT_MAX, &imax) &&
		    vmax.intval > 0 && imax.intval > 0)
			mw = div_u64((u64)vmax.intval * (u64)imax.intval, 1000000000ULL);
		/* 3 = QUICK_CHARGE_TURBE, 4 = QUICK_CHARGE_SUPER (>= 50W) */
		return mw >= 50000 ? 4 : 3;
	}
	if (READ_ONCE(fg->cp_state) == PIPA_CP_ACTIVE)
		return 2;
	return pipa_tcpm_is_pd(val.intval) ? 1 : 0;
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

static void pipa_fg_poll_common(struct pipa_fg *fg)
{
	enum pipa_cp_state cp_state;
	unsigned int interval_ms;

	pipa_fg_sram_refresh(fg, false);
	pipa_charging_policy_update(fg);
	pipa_quick_charge_notify(fg);
	power_supply_changed(fg->psy);
	power_supply_changed(fg->usb);

	cp_state = READ_ONCE(fg->cp_state);
	if (cp_state != PIPA_CP_IDLE) {
		/* Non-deferrable timer guarantees BQ2597x 5s WDT is always fed */
		mod_delayed_work(system_freezable_wq, &fg->cp_work,
				 msecs_to_jiffies(500));
	} else {
		cancel_delayed_work(&fg->cp_work);
		interval_ms = pipa_usb_is_present(fg) ? 2000 : 5000;
		mod_delayed_work(system_freezable_wq, &fg->poll_work,
				 msecs_to_jiffies(interval_ms));
	}
}

static void pipa_fg_poll(struct work_struct *work)
{
	struct pipa_fg *fg = container_of(to_delayed_work(work), struct pipa_fg,
					  poll_work);

	pipa_fg_poll_common(fg);
}

static void pipa_fg_cp_poll(struct work_struct *work)
{
	struct pipa_fg *fg = container_of(to_delayed_work(work), struct pipa_fg,
					  cp_work);

	pipa_fg_poll_common(fg);
}

static void pipa_fg_stop(void *data)
{
	struct pipa_fg *fg = data;

	if (fg->usb_irq > 0)
		disable_irq_wake(fg->usb_irq);
	cancel_delayed_work_sync(&fg->poll_work);
	cancel_delayed_work_sync(&fg->cp_work);
	mutex_lock(&fg->policy_lock);
	pipa_cp_stop_locked(fg, "driver stop", 0);
	if (fg->cp) {
		bq2597x_pipa_put(fg->cp);
		fg->cp = NULL;
	}
	mutex_unlock(&fg->policy_lock);
}

static irqreturn_t pipa_usb_plugin_irq(int irq, void *data)
{
	struct pipa_fg *fg = data;
	unsigned int present;

	if (!regmap_read(fg->regmap, SMB5_USBIN_INT_RT_STS, &present)) {
		dev_info(fg->dev, "USB plugin IRQ present=%d status=%#x\n",
			 !!(present & BIT(4)), present);
		if (!(present & BIT(4)))
			WRITE_ONCE(fg->pd_authentication, 0);
	}
	/*
	 * Defer policy/I2C telemetry to the freezable workqueue so waking
	 * from s2idle never pokes bq2597x over i2c16 before I2C resumes.
	 */
	pm_wakeup_event(fg->dev, 2000);
	mod_delayed_work(system_freezable_wq, &fg->poll_work, 0);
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
		 "charging control ready: soc=%d%% vbatt=%duV ibatt=%duA temp=%ddC fv=%duV fcc=%duA icl=%duA chg_en=%#x allow=%#x fsw=%#x\n",
		 soc.intval, vbatt.intval, ibatt.intval, temp.intval,
		 3600000 + fv * 10000, fcc * 50000, icl * 50000,
		 chg_en, allow, fsw);
	if (fg->sram_available)
		dev_info(fg->dev,
			 "FG SRAM health (rev4=%#x %s): nom=%umAh act=%umAh full=%duAh cc=%duAh cycles=%d [%u,%u,%u,%u,%u,%u,%u,%u]\n",
			 fg->pmic_rev4, fg->sram_is_v1 ? "v1" : "v2",
			 fg->sram_nom_cap_mah, fg->sram_act_cap_mah,
			 fg->cached_charge_full_uah,
			 fg->cached_charge_counter_uah,
			 fg->cached_cycle_count,
			 fg->sram_cycle_buckets[0], fg->sram_cycle_buckets[1],
			 fg->sram_cycle_buckets[2], fg->sram_cycle_buckets[3],
			 fg->sram_cycle_buckets[4], fg->sram_cycle_buckets[5],
			 fg->sram_cycle_buckets[6], fg->sram_cycle_buckets[7]);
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
	fg->charging_control = true;
	fg->cp_enabled = true;
	fg->sw_health = POWER_SUPPLY_HEALTH_GOOD;
	fg->applied_icl_ma = PIPA_ICL_BASE_MA;
	fg->cached_charge_full_uah = PIPA_BATT_DESIGN_UAH;
	mutex_init(&fg->policy_lock);
	mutex_init(&fg->sram_lock);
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

	fg->mem_if_base = fg->base + FG_MEM_IF_OFFSET;
	if (!regmap_read(fg->regmap, PM8150B_REVID_REV4, &fg->pmic_rev4))
		fg->sram_is_v1 = (fg->pmic_rev4 == PM8150B_V1P0_REV4);
	if (!regmap_read(fg->regmap, fg->mem_if_base + FG_PERPH_TYPE, &type) &&
	    type == FG_MEM_IF_PERPH_TYPE_VAL)
		fg->sram_available = true;
	else
		dev_warn(&pdev->dev,
			 "FG MEM_IF unavailable at %#x (type=%#x); using design capacity fallback\n",
			 fg->mem_if_base, type);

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

	device_init_wakeup(&pdev->dev, true);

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
	INIT_DELAYED_WORK(&fg->cp_work, pipa_fg_cp_poll);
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

	fg->usb_irq = irq;
	enable_irq_wake(irq);
	pipa_fg_sram_refresh(fg, true);
	pipa_charging_policy_update(fg);
	queue_delayed_work(system_freezable_wq, &fg->poll_work,
			   msecs_to_jiffies(2000));

	pipa_fg_log_initial_state(fg);
	return 0;
}

static int pipa_fg_resume(struct device *dev)
{
	struct pipa_fg *fg = dev_get_drvdata(dev);

	mod_delayed_work(system_freezable_wq, &fg->poll_work, 0);
	return 0;
}

static const struct dev_pm_ops pipa_fg_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(NULL, pipa_fg_resume)
};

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
		.pm = pm_sleep_ptr(&pipa_fg_pm_ops),
	},
};
module_platform_driver(pipa_fg_driver);

MODULE_DESCRIPTION("Xiaomi Pad 6 PM8150B fuel gauge and safe SMB5 charging driver");
MODULE_LICENSE("GPL");
