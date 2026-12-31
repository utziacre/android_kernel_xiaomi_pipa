// SPDX-License-Identifier: GPL-2.0-only
/*
 * NuVolta RX1665 reverse wireless charging driver for Xiaomi Smart Pen Gen 2
 * on Xiaomi Pad 6 (pipa / SM8250).
 *
 * Implements Hall-sensor magnetic pen detection (Hall3/Hall4), reverse TX
 * power-path control (TX_ON + boost enable), RX1665 SRAM telemetry (pen BLE
 * MAC, battery SOC, TX voltage/current/temperature), FOD configuration, and
 * the /sys/class/power_supply/wireless sysfs/uevent ABI expected by HyperOS.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define NU1665_REG_CMD			0x0000
#define NU1665_REG_DATA1		0x0001
#define NU1665_REG_DATA2		0x0002
#define NU1665_REG_DATA3		0x0003
#define NU1665_REG_INT_FLAG_0		0x0020
#define NU1665_REG_INT_FLAG_1		0x0021
#define NU1665_REG_INT_FLAG_2		0x0022
#define NU1665_REG_INT_FLAG_3		0x0023
#define NU1665_REG_RX_READY		0x0025
#define NU1665_REG_CMD_EXEC		0x0060
#define NU1665_REG_TRX_MODE_EN		0x0063
#define NU1665_REG_SRAM_BASE		0x1200

/* Reverse TX interrupt flags */
#define RTX_INT_EPT			BIT(0)
#define RTX_INT_START_DPING		BIT(1)
#define RTX_INT_GET_SS			BIT(2)
#define RTX_INT_GET_ID			BIT(3)
#define RTX_INT_GET_CFG			BIT(4)
#define RTX_INT_GET_PPP			BIT(5)
#define RTX_INT_GET_DPING		BIT(6)
#define RTX_INT_INIT_TX			BIT(7)
#define RTX_INT_GET_BLE_ADDR		BIT(8)

#define NU1665_FOD_GAIN			94
#define NU1665_FOD_OFFSET		0
#define NU1665_MAC_LEN			6
#define NU1665_SRAM_LEN			64

#define NU1665_DPING_TIMEOUT_MS		10000
#define NU1665_NO_RX_TIMEOUT_MS		100000
#define NU1665_SOC_100_MAX_COUNT	6
#define NU1665_IOUT_ERR_MAX_COUNT	5

enum nu1665_reverse_state {
	REVERSE_STATE_OPEN	= 0,
	REVERSE_STATE_TIMEOUT	= 1,
	REVERSE_STATE_ENDTRANS	= 2,
	REVERSE_STATE_FORWARD	= 3,
	REVERSE_STATE_TRANSFER	= 4,
	REVERSE_STATE_WAITPING	= 5,
};

struct nu1665_pipa {
	struct device *dev;
	struct i2c_client *client;
	struct regmap *regmap;
	struct power_supply *psy;

	struct gpio_desc *rx_irq_gpio;
	struct gpio_desc *hall3_gpio;
	struct gpio_desc *hall4_gpio;
	struct gpio_desc *tx_on_gpio;
	struct gpio_desc *boost_gpio;
	struct gpio_desc *wpc_det_gpio;

	int rx_irq;
	int hall3_irq;
	int hall4_irq;

	struct mutex lock;
	struct delayed_work hall_work;
	struct delayed_work poll_work;
	struct delayed_work dping_timeout_work;
	struct delayed_work no_rx_timeout_work;

	bool hall3_online;
	bool hall4_online;
	bool reverse_mode;
	int reverse_chg_state;
	int reverse_pen_soc;
	int last_valid_pen_soc;
	int reverse_vout;
	int reverse_iout;
	int reverse_temp;
	u8 pen_mac[NU1665_MAC_LEN];
	u64 pen_mac_u64;
	unsigned int soc_100_count;
	unsigned int curr_err_count;
	u8 sram_buf[NU1665_SRAM_LEN];
};

static const struct regmap_config nu1665_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
};

static int nu1665_read_byte(struct nu1665_pipa *chip, u16 reg, u8 *val)
{
	unsigned int tmp;
	int ret;

	ret = regmap_read(chip->regmap, reg, &tmp);
	if (!ret)
		*val = (u8)tmp;
	return ret;
}

static int nu1665_write_byte(struct nu1665_pipa *chip, u16 reg, u8 val)
{
	return regmap_write(chip->regmap, reg, val);
}

static bool nu1665_wait_rx_ready(struct nu1665_pipa *chip)
{
	u8 busy = 0;
	int i;

	for (i = 0; i < 100; i++) {
		if (nu1665_read_byte(chip, NU1665_REG_RX_READY, &busy))
			return false;
		if (busy != 0x55)
			return true;
		usleep_range(500, 1000);
	}
	return false;
}

static int nu1665_tx_info_update(struct nu1665_pipa *chip)
{
	int i, ret;

	ret = nu1665_write_byte(chip, NU1665_REG_CMD, 0x88);
	if (ret)
		return ret;
	ret = nu1665_write_byte(chip, NU1665_REG_CMD_EXEC, 0x01);
	if (ret)
		return ret;

	msleep(20);

	for (i = 0; i < NU1665_SRAM_LEN; i++) {
		ret = nu1665_read_byte(chip, NU1665_REG_SRAM_BASE + i,
				       &chip->sram_buf[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static void nu1665_clear_int(struct nu1665_pipa *chip)
{
	nu1665_write_byte(chip, NU1665_REG_CMD, 0x68);
	nu1665_write_byte(chip, NU1665_REG_CMD_EXEC, 0x01);
}

static int nu1665_enable_fod(struct nu1665_pipa *chip)
{
	int ret;

	if (!nu1665_wait_rx_ready(chip))
		return -ETIMEDOUT;

	ret = nu1665_write_byte(chip, NU1665_REG_CMD, 0x23);
	if (ret)
		return ret;
	ret = nu1665_write_byte(chip, NU1665_REG_DATA1, 0x01);
	if (ret)
		return ret;
	ret = nu1665_write_byte(chip, NU1665_REG_DATA2, NU1665_FOD_GAIN);
	if (ret)
		return ret;
	ret = nu1665_write_byte(chip, NU1665_REG_DATA3, NU1665_FOD_OFFSET);
	if (ret)
		return ret;
	return nu1665_write_byte(chip, NU1665_REG_CMD_EXEC, 0x04);
}

static int nu1665_effective_pen_soc(struct nu1665_pipa *chip)
{
	if (chip->reverse_mode && chip->reverse_pen_soc != 0xff)
		return chip->reverse_pen_soc;
	return chip->last_valid_pen_soc;
}

static void nu1665_notify_userspace(struct nu1665_pipa *chip)
{
	char env_mac[48], env_soc[48], env_state[48];
	char env_mode[48], env_h3[48], env_h4[48];
	char *env[] = {
		env_mac, env_soc, env_state, env_mode, env_h3, env_h4, NULL
	};
	int hall3 = chip->hall3_gpio ? gpiod_get_value_cansleep(chip->hall3_gpio) : 1;
	int hall4 = chip->hall4_gpio ? gpiod_get_value_cansleep(chip->hall4_gpio) : 1;

	if (!chip->psy)
		return;

	scnprintf(env_mac, sizeof(env_mac), "POWER_SUPPLY_PEN_MAC=%llx",
		  chip->pen_mac_u64);
	scnprintf(env_soc, sizeof(env_soc), "POWER_SUPPLY_REVERSE_PEN_SOC=%d",
		  nu1665_effective_pen_soc(chip));
	scnprintf(env_state, sizeof(env_state),
		  "POWER_SUPPLY_REVERSE_PEN_CHG_STATE=%d",
		  chip->reverse_chg_state);
	scnprintf(env_mode, sizeof(env_mode),
		  "POWER_SUPPLY_REVERSE_CHG_MODE=%d",
		  chip->reverse_mode ? 1 : 0);
	scnprintf(env_h3, sizeof(env_h3), "POWER_SUPPLY_REVERSE_CHG_HALL3=%d",
		  hall3);
	scnprintf(env_h4, sizeof(env_h4), "POWER_SUPPLY_REVERSE_CHG_HALL4=%d",
		  hall4);

	kobject_uevent_env(&chip->psy->dev.kobj, KOBJ_CHANGE, env);
	power_supply_changed(chip->psy);
}

static void nu1665_set_power_gpios(struct nu1665_pipa *chip, bool enable)
{
	if (enable) {
		gpiod_set_value_cansleep(chip->tx_on_gpio, 1);
		msleep(100);
		gpiod_set_value_cansleep(chip->boost_gpio, 1);
		msleep(100);
	} else {
		gpiod_set_value_cansleep(chip->boost_gpio, 0);
		msleep(100);
		gpiod_set_value_cansleep(chip->tx_on_gpio, 0);
	}
}

static int nu1665_set_reverse_chg_locked(struct nu1665_pipa *chip, bool enable,
					 int new_state)
{
	int ret = 0;

	if (enable) {
		if (chip->reverse_mode)
			return 0;

		dev_info(chip->dev, "starting reverse pen wireless charging\n");
		chip->reverse_pen_soc = 0xff;
		chip->soc_100_count = 0;
		chip->curr_err_count = 0;
		chip->reverse_chg_state = REVERSE_STATE_OPEN;

		nu1665_set_power_gpios(chip, true);
		ret = nu1665_write_byte(chip, NU1665_REG_TRX_MODE_EN, 0x01);
		if (ret) {
			dev_err(chip->dev,
				"failed to enable RX1665 TX mode: %d\n", ret);
			nu1665_set_power_gpios(chip, false);
			chip->reverse_mode = false;
			chip->reverse_chg_state = REVERSE_STATE_ENDTRANS;
			return ret;
		}

		chip->reverse_mode = true;
		pm_stay_awake(chip->dev);
		mod_delayed_work(system_freezable_wq, &chip->dping_timeout_work,
				 msecs_to_jiffies(NU1665_DPING_TIMEOUT_MS));
		return 0;
	}

	cancel_delayed_work(&chip->poll_work);
	cancel_delayed_work(&chip->dping_timeout_work);
	cancel_delayed_work(&chip->no_rx_timeout_work);

	if (chip->reverse_mode) {
		dev_info(chip->dev,
			 "stopping reverse pen wireless charging (state=%d)\n",
			 new_state);
		nu1665_write_byte(chip, NU1665_REG_TRX_MODE_EN, 0x00);
		nu1665_set_power_gpios(chip, false);
	}

	chip->reverse_mode = false;
	chip->reverse_pen_soc = 0xff;
	chip->reverse_vout = 0;
	chip->reverse_iout = 0;
	chip->soc_100_count = 0;
	chip->curr_err_count = 0;
	chip->reverse_chg_state = new_state;
	pm_relax(chip->dev);
	return 0;
}

static bool nu1665_parse_soc_locked(struct nu1665_pipa *chip)
{
	u8 raw_soc = chip->sram_buf[9];

	if (raw_soc == 0xff) {
		chip->reverse_pen_soc = 0xff;
		return false;
	}
	if (raw_soc > 100)
		return false;

	chip->reverse_pen_soc = min_t(int, raw_soc + 1, 100);
	chip->last_valid_pen_soc = chip->reverse_pen_soc;

	if (raw_soc == 100) {
		chip->soc_100_count++;
		if (chip->soc_100_count >= NU1665_SOC_100_MAX_COUNT) {
			dev_info(chip->dev,
				 "pen battery full (100%%), stopping reverse charging\n");
			nu1665_set_reverse_chg_locked(chip, false,
						      REVERSE_STATE_ENDTRANS);
			return true;
		}
	} else {
		chip->soc_100_count = 0;
	}

	return true;
}

static void nu1665_poll_work(struct work_struct *work)
{
	struct nu1665_pipa *chip = container_of(to_delayed_work(work),
						struct nu1665_pipa, poll_work);
	bool notify = false;
	unsigned int next_ms = 10000;

	mutex_lock(&chip->lock);
	if (!chip->reverse_mode) {
		mutex_unlock(&chip->lock);
		return;
	}

	if (!nu1665_tx_info_update(chip)) {
		chip->reverse_temp = (chip->sram_buf[15] << 8) | chip->sram_buf[14];
		chip->reverse_iout = (chip->sram_buf[17] << 8) | chip->sram_buf[16];
		chip->reverse_vout = (chip->sram_buf[19] << 8) | chip->sram_buf[18];

		if (chip->reverse_iout > 500 || chip->reverse_iout < 50) {
			if (++chip->curr_err_count >= NU1665_IOUT_ERR_MAX_COUNT) {
				dev_info(chip->dev,
					 "pen misaligned (iout=%dmA), stopping reverse charging\n",
					 chip->reverse_iout);
				nu1665_set_reverse_chg_locked(chip, false,
							      REVERSE_STATE_ENDTRANS);
				notify = true;
				goto out_unlock;
			}
		} else {
			chip->curr_err_count = 0;
		}

		notify = nu1665_parse_soc_locked(chip);
	}

	if (chip->reverse_mode) {
		next_ms = (chip->reverse_pen_soc == 0xff) ? 500 : 10000;
		queue_delayed_work(system_freezable_wq, &chip->poll_work,
				   msecs_to_jiffies(next_ms));
	}

out_unlock:
	mutex_unlock(&chip->lock);
	if (notify)
		nu1665_notify_userspace(chip);
}

static void nu1665_dping_timeout_work(struct work_struct *work)
{
	struct nu1665_pipa *chip = container_of(to_delayed_work(work),
						struct nu1665_pipa,
						dping_timeout_work);

	mutex_lock(&chip->lock);
	if (chip->reverse_mode)
		nu1665_set_reverse_chg_locked(chip, false, REVERSE_STATE_ENDTRANS);
	mutex_unlock(&chip->lock);

	nu1665_notify_userspace(chip);
}

static void nu1665_no_rx_timeout_work(struct work_struct *work)
{
	struct nu1665_pipa *chip = container_of(to_delayed_work(work),
						struct nu1665_pipa,
						no_rx_timeout_work);

	mutex_lock(&chip->lock);
	if (chip->reverse_mode)
		nu1665_set_reverse_chg_locked(chip, false, REVERSE_STATE_TIMEOUT);
	mutex_unlock(&chip->lock);

	nu1665_notify_userspace(chip);
}

static void nu1665_hall_work(struct work_struct *work)
{
	struct nu1665_pipa *chip = container_of(to_delayed_work(work),
						struct nu1665_pipa, hall_work);
	bool h3, h4, attached;

	/* Hall sensors are active-low: GPIO low (0) means pen magnetically attached */
	h3 = !gpiod_get_value_cansleep(chip->hall3_gpio);
	h4 = !gpiod_get_value_cansleep(chip->hall4_gpio);
	attached = h3 || h4;

	mutex_lock(&chip->lock);
	chip->hall3_online = h3;
	chip->hall4_online = h4;

	if (attached) {
		if (!chip->reverse_mode)
			nu1665_set_reverse_chg_locked(chip, true,
						      REVERSE_STATE_OPEN);
	} else {
		if (chip->reverse_mode ||
		    chip->reverse_chg_state != REVERSE_STATE_ENDTRANS)
			nu1665_set_reverse_chg_locked(chip, false,
						      REVERSE_STATE_ENDTRANS);
	}
	mutex_unlock(&chip->lock);

	nu1665_notify_userspace(chip);
}

static irqreturn_t nu1665_hall_irq(int irq, void *data)
{
	struct nu1665_pipa *chip = data;

	pm_wakeup_event(chip->dev, 500);
	mod_delayed_work(system_freezable_wq, &chip->hall_work,
			 msecs_to_jiffies(50));
	return IRQ_HANDLED;
}

static irqreturn_t nu1665_rx_irq(int irq, void *data)
{
	struct nu1665_pipa *chip = data;
	u8 b[4] = {};
	u32 flags;
	bool notify = false;

	if (gpiod_get_value_cansleep(chip->rx_irq_gpio))
		return IRQ_HANDLED;

	mutex_lock(&chip->lock);
	if (!chip->reverse_mode) {
		mutex_unlock(&chip->lock);
		return IRQ_HANDLED;
	}

	if (nu1665_read_byte(chip, NU1665_REG_INT_FLAG_0, &b[0]) ||
	    nu1665_read_byte(chip, NU1665_REG_INT_FLAG_1, &b[1]) ||
	    nu1665_read_byte(chip, NU1665_REG_INT_FLAG_2, &b[2]) ||
	    nu1665_read_byte(chip, NU1665_REG_INT_FLAG_3, &b[3])) {
		mutex_unlock(&chip->lock);
		return IRQ_HANDLED;
	}

	flags = (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) |
		((u32)b[3] << 24);
	nu1665_clear_int(chip);

	dev_dbg(chip->dev, "RX1665 IRQ flags=0x%08x\n", flags);

	if (flags & RTX_INT_EPT) {
		mod_delayed_work(system_freezable_wq, &chip->dping_timeout_work,
				 msecs_to_jiffies(NU1665_DPING_TIMEOUT_MS));
		if (!nu1665_tx_info_update(chip))
			dev_info(chip->dev, "pen TX EPT code=0x%02x\n",
				 chip->sram_buf[10]);
	}

	if (flags & RTX_INT_GET_DPING) {
		nu1665_set_reverse_chg_locked(chip, false, REVERSE_STATE_ENDTRANS);
		notify = true;
		goto out_unlock;
	}

	if (flags & RTX_INT_START_DPING) {
		if (!delayed_work_pending(&chip->no_rx_timeout_work))
			queue_delayed_work(system_freezable_wq,
					   &chip->no_rx_timeout_work,
					   msecs_to_jiffies(NU1665_NO_RX_TIMEOUT_MS));
	}

	if (flags & RTX_INT_GET_CFG) {
		cancel_delayed_work(&chip->dping_timeout_work);
		cancel_delayed_work(&chip->no_rx_timeout_work);
		nu1665_enable_fod(chip);
		msleep(50);
		chip->reverse_chg_state = REVERSE_STATE_TRANSFER;
		if (!nu1665_tx_info_update(chip))
			nu1665_parse_soc_locked(chip);
		mod_delayed_work(system_freezable_wq, &chip->poll_work,
				 msecs_to_jiffies(200));
		notify = true;
	}

	if (flags & RTX_INT_GET_BLE_ADDR) {
		if (!nu1665_tx_info_update(chip)) {
			u64 mac = 0;

			memcpy(chip->pen_mac, &chip->sram_buf[36], NU1665_MAC_LEN);
			memcpy(&mac, chip->pen_mac, NU1665_MAC_LEN);
			chip->pen_mac_u64 = mac;
			dev_info(chip->dev,
				 "pen BLE MAC: %02x:%02x:%02x:%02x:%02x:%02x\n",
				 chip->pen_mac[0], chip->pen_mac[1],
				 chip->pen_mac[2], chip->pen_mac[3],
				 chip->pen_mac[4], chip->pen_mac[5]);
			nu1665_parse_soc_locked(chip);
			notify = true;
		}
	}

out_unlock:
	mutex_unlock(&chip->lock);
	if (notify)
		nu1665_notify_userspace(chip);
	return IRQ_HANDLED;
}

static int nu1665_psy_get_prop(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = (chip->hall3_online || chip->hall4_online) ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chip->reverse_mode ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = chip->reverse_mode ? chip->reverse_vout * 1000 : 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = chip->reverse_mode ? chip->reverse_iout * 1000 : 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property nu1665_psy_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static ssize_t pen_mac_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%llx\n", chip->pen_mac_u64);
}
static DEVICE_ATTR_RO(pen_mac);

static ssize_t reverse_pen_soc_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", nu1665_effective_pen_soc(chip));
}
static DEVICE_ATTR_RO(reverse_pen_soc);

static ssize_t reverse_pen_chg_state_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", chip->reverse_chg_state);
}
static DEVICE_ATTR_RO(reverse_pen_chg_state);

static ssize_t reverse_chg_state_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", chip->reverse_chg_state);
}
static DEVICE_ATTR_RO(reverse_chg_state);

static ssize_t reverse_chg_mode_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", chip->reverse_mode ? 1 : 0);
}

static ssize_t reverse_chg_mode_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&chip->lock);
	if (enable && !(chip->hall3_online || chip->hall4_online)) {
		dev_info(chip->dev, "pen detached, ignoring reverse charge enable\n");
	} else {
		nu1665_set_reverse_chg_locked(chip, enable,
					      enable ? REVERSE_STATE_OPEN :
						       REVERSE_STATE_ENDTRANS);
	}
	mutex_unlock(&chip->lock);

	nu1665_notify_userspace(chip);
	return count;
}
static DEVICE_ATTR_RW(reverse_chg_mode);

static ssize_t reverse_chg_hall3_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n",
			  gpiod_get_value_cansleep(chip->hall3_gpio));
}
static DEVICE_ATTR_RO(reverse_chg_hall3);

static ssize_t reverse_chg_hall4_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n",
			  gpiod_get_value_cansleep(chip->hall4_gpio));
}
static DEVICE_ATTR_RO(reverse_chg_hall4);

static ssize_t reverse_vout_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", chip->reverse_mode ? chip->reverse_vout : 0);
}
static DEVICE_ATTR_RO(reverse_vout);

static ssize_t reverse_iout_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct nu1665_pipa *chip = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", chip->reverse_mode ? chip->reverse_iout : 0);
}
static DEVICE_ATTR_RO(reverse_iout);

static struct attribute *nu1665_psy_attrs[] = {
	&dev_attr_pen_mac.attr,
	&dev_attr_reverse_pen_soc.attr,
	&dev_attr_reverse_pen_chg_state.attr,
	&dev_attr_reverse_chg_state.attr,
	&dev_attr_reverse_chg_mode.attr,
	&dev_attr_reverse_chg_hall3.attr,
	&dev_attr_reverse_chg_hall4.attr,
	&dev_attr_reverse_vout.attr,
	&dev_attr_reverse_iout.attr,
	NULL,
};
ATTRIBUTE_GROUPS(nu1665_psy);

static const struct power_supply_desc nu1665_psy_desc = {
	.name = "wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = nu1665_psy_props,
	.num_properties = ARRAY_SIZE(nu1665_psy_props),
	.get_property = nu1665_psy_get_prop,
};

static int nu1665_pipa_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct nu1665_pipa *chip;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	chip->client = client;
	chip->reverse_pen_soc = 0xff;
	chip->last_valid_pen_soc = -1;
	chip->reverse_chg_state = REVERSE_STATE_ENDTRANS;
	mutex_init(&chip->lock);

	chip->regmap = devm_regmap_init_i2c(client, &nu1665_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "failed to init regmap\n");

	chip->rx_irq_gpio = devm_gpiod_get(dev, "rx-irq", GPIOD_IN);
	if (IS_ERR(chip->rx_irq_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->rx_irq_gpio),
				     "failed to get rx-irq gpio\n");

	chip->hall3_gpio = devm_gpiod_get(dev, "hall3", GPIOD_IN);
	if (IS_ERR(chip->hall3_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->hall3_gpio),
				     "failed to get hall3 gpio\n");

	chip->hall4_gpio = devm_gpiod_get(dev, "hall4", GPIOD_IN);
	if (IS_ERR(chip->hall4_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->hall4_gpio),
				     "failed to get hall4 gpio\n");

	chip->tx_on_gpio = devm_gpiod_get(dev, "tx-on", GPIOD_OUT_LOW);
	if (IS_ERR(chip->tx_on_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->tx_on_gpio),
				     "failed to get tx-on gpio\n");

	chip->boost_gpio = devm_gpiod_get(dev, "reverse-boost", GPIOD_OUT_LOW);
	if (IS_ERR(chip->boost_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->boost_gpio),
				     "failed to get reverse-boost gpio\n");

	chip->wpc_det_gpio = devm_gpiod_get_optional(dev, "wpc-det", GPIOD_IN);
	if (IS_ERR(chip->wpc_det_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->wpc_det_gpio),
				     "failed to get wpc-det gpio\n");

	INIT_DELAYED_WORK(&chip->hall_work, nu1665_hall_work);
	INIT_DELAYED_WORK(&chip->poll_work, nu1665_poll_work);
	INIT_DELAYED_WORK(&chip->dping_timeout_work, nu1665_dping_timeout_work);
	INIT_DELAYED_WORK(&chip->no_rx_timeout_work, nu1665_no_rx_timeout_work);

	chip->hall3_online = !gpiod_get_value_cansleep(chip->hall3_gpio);
	chip->hall4_online = !gpiod_get_value_cansleep(chip->hall4_gpio);

	psy_cfg.drv_data = chip;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.attr_grp = nu1665_psy_groups;
	chip->psy = devm_power_supply_register(dev, &nu1665_psy_desc, &psy_cfg);
	if (IS_ERR(chip->psy))
		return dev_err_probe(dev, PTR_ERR(chip->psy),
				     "failed to register wireless power supply\n");

	chip->rx_irq = gpiod_to_irq(chip->rx_irq_gpio);
	if (chip->rx_irq < 0)
		return chip->rx_irq;
	i2c_set_clientdata(client, chip);
	device_init_wakeup(dev, true);

	ret = devm_request_threaded_irq(dev, chip->rx_irq, NULL, nu1665_rx_irq,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"nu1665-rx-irq", chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request rx irq\n");

	chip->hall3_irq = gpiod_to_irq(chip->hall3_gpio);
	if (chip->hall3_irq < 0)
		return chip->hall3_irq;
	ret = devm_request_threaded_irq(dev, chip->hall3_irq, NULL,
					nu1665_hall_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"nu1665-hall3", chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request hall3 irq\n");

	chip->hall4_irq = gpiod_to_irq(chip->hall4_gpio);
	if (chip->hall4_irq < 0)
		return chip->hall4_irq;
	ret = devm_request_threaded_irq(dev, chip->hall4_irq, NULL,
					nu1665_hall_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"nu1665-hall4", chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request hall4 irq\n");

	enable_irq_wake(chip->hall3_irq);
	enable_irq_wake(chip->hall4_irq);

	/* Start reverse charging immediately if stylus is already attached at boot */
	if (chip->hall3_online || chip->hall4_online)
		queue_delayed_work(system_freezable_wq, &chip->hall_work,
				   msecs_to_jiffies(1000));

	dev_info(dev, "RX1665 stylus wireless charger ready (hall3=%d hall4=%d)\n",
		 !chip->hall3_online, !chip->hall4_online);
	return 0;
}

static void nu1665_pipa_remove(struct i2c_client *client)
{
	struct nu1665_pipa *chip = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&chip->hall_work);
	mutex_lock(&chip->lock);
	nu1665_set_reverse_chg_locked(chip, false, REVERSE_STATE_ENDTRANS);
	mutex_unlock(&chip->lock);
	cancel_delayed_work_sync(&chip->poll_work);
	cancel_delayed_work_sync(&chip->dping_timeout_work);
	cancel_delayed_work_sync(&chip->no_rx_timeout_work);
}

static void nu1665_pipa_shutdown(struct i2c_client *client)
{
	struct nu1665_pipa *chip = i2c_get_clientdata(client);

	if (!chip)
		return;
	mutex_lock(&chip->lock);
	nu1665_set_reverse_chg_locked(chip, false, REVERSE_STATE_ENDTRANS);
	mutex_unlock(&chip->lock);
}

static const struct of_device_id nu1665_pipa_of_match[] = {
	{ .compatible = "nuvolta,rx1665" },
	{ }
};
MODULE_DEVICE_TABLE(of, nu1665_pipa_of_match);

static struct i2c_driver nu1665_pipa_driver = {
	.driver = {
		.name = "nu1665-pipa",
		.of_match_table = nu1665_pipa_of_match,
	},
	.probe = nu1665_pipa_probe,
	.remove = nu1665_pipa_remove,
	.shutdown = nu1665_pipa_shutdown,
};
module_i2c_driver(nu1665_pipa_driver);

MODULE_DESCRIPTION("Xiaomi Pad 6 NuVolta RX1665 magnetic stylus wireless charger driver");
MODULE_LICENSE("GPL");
