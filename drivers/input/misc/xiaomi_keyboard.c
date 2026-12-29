// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi Pad 6 (pipa) PogoPin keyboard and touchpad controller driver.
 * Hardware GPIOs:
 *   rst-gpio    = TLMM 141
 *   in-irq-gpio = TLMM 83
 *   vdd-gpio    = TLMM 127
 *   pinctrl     = TLMM 155
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#define XIAOMI_KB_TAG "xiaomi-keyboard"

struct xiaomi_keyboard_data {
	struct platform_device *pdev;
	struct gpio_desc *rst_gpiod;
	struct gpio_desc *in_irq_gpiod;
	struct gpio_desc *vdd_gpiod;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_active;
	struct pinctrl_state *pins_suspend;
	struct mutex rw_mutex;
	int irq;
	int keyboard_conn_status;
	bool keyboard_is_enable;
};

static void xiaomi_keyboard_reset(struct xiaomi_keyboard_data *mdata)
{
	if (!mdata || !mdata->rst_gpiod)
		return;
	dev_info(&mdata->pdev->dev, "keyboard IC reset\n");
	gpiod_set_value_cansleep(mdata->rst_gpiod, 0);
	msleep(100);
	gpiod_set_value_cansleep(mdata->rst_gpiod, 1);
}

static void xiaomi_keyboard_set_power(struct xiaomi_keyboard_data *mdata, bool on)
{
	if (!mdata)
		return;
	if (on && !mdata->keyboard_is_enable) {
		if (mdata->vdd_gpiod)
			gpiod_set_value_cansleep(mdata->vdd_gpiod, 1);
		msleep(20);
		if (mdata->rst_gpiod)
			gpiod_set_value_cansleep(mdata->rst_gpiod, 1);
		mdata->keyboard_is_enable = true;
		dev_info(&mdata->pdev->dev, "keyboard power enabled\n");
	} else if (!on && mdata->keyboard_is_enable) {
		if (mdata->rst_gpiod)
			gpiod_set_value_cansleep(mdata->rst_gpiod, 0);
		if (mdata->vdd_gpiod)
			gpiod_set_value_cansleep(mdata->vdd_gpiod, 0);
		mdata->keyboard_is_enable = false;
		dev_info(&mdata->pdev->dev, "keyboard power disabled\n");
	}
}

static ssize_t xiaomi_keyboard_conn_status_show(struct device *dev,
						struct device_attribute *attr,
						char *buf)
{
	struct xiaomi_keyboard_data *mdata = dev_get_drvdata(dev);
	int value;

	mutex_lock(&mdata->rw_mutex);
	value = mdata->keyboard_conn_status;
	mutex_unlock(&mdata->rw_mutex);

	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t xiaomi_keyboard_conn_status_store(struct device *dev,
						 struct device_attribute *attr,
						 const char *buf, size_t count)
{
	struct xiaomi_keyboard_data *mdata = dev_get_drvdata(dev);

	if (sysfs_streq(buf, "reset") || sysfs_streq(buf, "host_reset")) {
		xiaomi_keyboard_reset(mdata);
	} else if (sysfs_streq(buf, "enable_keyboard")) {
		xiaomi_keyboard_set_power(mdata, true);
	} else if (sysfs_streq(buf, "disable_keyboard")) {
		xiaomi_keyboard_set_power(mdata, false);
	} else {
		dev_err(dev, "unknown cmd: %.*s\n", (int)count, buf);
		return -EINVAL;
	}

	return count;
}

static DEVICE_ATTR_RW(xiaomi_keyboard_conn_status);

static irqreturn_t xiaomi_keyboard_irq_func(int irq, void *data)
{
	struct xiaomi_keyboard_data *mdata = data;

	pm_wakeup_event(&mdata->pdev->dev, 500);
	mutex_lock(&mdata->rw_mutex);
	mdata->keyboard_conn_status = !mdata->keyboard_conn_status;
	mutex_unlock(&mdata->rw_mutex);

	sysfs_notify(&mdata->pdev->dev.kobj, NULL, "xiaomi_keyboard_conn_status");
	dev_info(&mdata->pdev->dev, "keyboard IRQ status=%d\n",
		 mdata->keyboard_conn_status);
	return IRQ_HANDLED;
}

static int xiaomi_keyboard_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xiaomi_keyboard_data *mdata;
	int ret;

	mdata = devm_kzalloc(dev, sizeof(*mdata), GFP_KERNEL);
	if (!mdata)
		return -ENOMEM;

	mdata->pdev = pdev;
	mutex_init(&mdata->rw_mutex);
	platform_set_drvdata(pdev, mdata);

	mdata->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(mdata->pinctrl)) {
		mdata->pins_active = pinctrl_lookup_state(mdata->pinctrl, "pm_kb_active");
		mdata->pins_suspend = pinctrl_lookup_state(mdata->pinctrl, "pm_kb_suspend");
		if (!IS_ERR(mdata->pins_active))
			pinctrl_select_state(mdata->pinctrl, mdata->pins_active);
	}

	mdata->vdd_gpiod = devm_gpiod_get_optional(dev, "xiaomi-keyboard,vdd", GPIOD_OUT_LOW);
	if (IS_ERR(mdata->vdd_gpiod))
		return dev_err_probe(dev, PTR_ERR(mdata->vdd_gpiod), "failed to get vdd gpio\n");

	mdata->rst_gpiod = devm_gpiod_get_optional(dev, "xiaomi-keyboard,rst", GPIOD_OUT_LOW);
	if (IS_ERR(mdata->rst_gpiod))
		return dev_err_probe(dev, PTR_ERR(mdata->rst_gpiod), "failed to get rst gpio\n");

	mdata->in_irq_gpiod = devm_gpiod_get_optional(dev, "xiaomi-keyboard,in-irq", GPIOD_IN);
	if (IS_ERR(mdata->in_irq_gpiod))
		return dev_err_probe(dev, PTR_ERR(mdata->in_irq_gpiod), "failed to get irq gpio\n");

	if (mdata->in_irq_gpiod) {
		mdata->irq = gpiod_to_irq(mdata->in_irq_gpiod);
		if (mdata->irq > 0) {
			ret = devm_request_threaded_irq(dev, mdata->irq, NULL,
							xiaomi_keyboard_irq_func,
							IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
							"xiaomi_keyboard_irq", mdata);
			if (ret)
				return dev_err_probe(dev, ret, "failed to request irq\n");
		}
	}

	ret = device_create_file(dev, &dev_attr_xiaomi_keyboard_conn_status);
	if (ret)
		return ret;

	device_init_wakeup(dev, true);
	xiaomi_keyboard_set_power(mdata, true);
	dev_info(dev, "pipa pogopin keyboard driver ready\n");
	return 0;
}

static void xiaomi_keyboard_remove(struct platform_device *pdev)
{
	struct xiaomi_keyboard_data *mdata = platform_get_drvdata(pdev);

	device_remove_file(&pdev->dev, &dev_attr_xiaomi_keyboard_conn_status);
	xiaomi_keyboard_set_power(mdata, false);
}

static const struct of_device_id xiaomi_keyboard_of_match[] = {
	{ .compatible = "xiaomi,keyboard" },
	{ }
};
MODULE_DEVICE_TABLE(of, xiaomi_keyboard_of_match);

static struct platform_driver xiaomi_keyboard_driver = {
	.probe  = xiaomi_keyboard_probe,
	.remove = xiaomi_keyboard_remove,
	.driver = {
		.name           = XIAOMI_KB_TAG,
		.of_match_table = xiaomi_keyboard_of_match,
	},
};
module_platform_driver(xiaomi_keyboard_driver);

MODULE_DESCRIPTION("Xiaomi Pad 6 PogoPin Keyboard/Touchpad Controller");
MODULE_LICENSE("GPL");
