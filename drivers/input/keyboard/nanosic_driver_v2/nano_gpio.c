// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nanosic WN8030 GPIO and Hall state management (adapted to gpiod for Linux 6.18)
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include "nano_macro.h"

static bool registered;
static struct gpio_desc *gpio_reset;
static struct gpio_desc *gpio_status;
static struct gpio_desc *gpio_vdd;
static struct gpio_desc *gpio_irq;
static struct gpio_desc *gpio_sleep;

int g_wakeup_irqno = -1;
bool g_panel_status = true; /* 1: on, 0: off */

/*
 * Track SW_LID (Hall North, gpio110) and SW_TABLET_MODE (Hall South, gpio121)
 * from gpio-keys without conflicting over GPIO ownership. Active-low Hall
 * sensors read 0 when triggered (switch == 1) and 1 when idle (switch == 0).
 */
static atomic_t g_hall_n_level = ATOMIC_INIT(1);
static atomic_t g_hall_s_level = ATOMIC_INIT(1);
static bool hall_handler_registered;

static void nanosic_hall_event(struct input_handle *handle,
			       unsigned int type, unsigned int code, int value)
{
	if (type != EV_SW)
		return;
	if (code == SW_LID)
		atomic_set(&g_hall_n_level, value ? 0 : 1);
	else if (code == SW_TABLET_MODE)
		atomic_set(&g_hall_s_level, value ? 0 : 1);
}

static int nanosic_hall_connect(struct input_handler *handler,
				struct input_dev *dev,
				const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	/* Ignore our own wakeup input_dev */
	if (dev->name && !strcmp(dev->name, "xiaomi keyboard WakeUp"))
		return -ENODEV;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "nanosic-hall";

	ret = input_register_handle(handle);
	if (ret) {
		kfree(handle);
		return ret;
	}

	ret = input_open_device(handle);
	if (ret) {
		input_unregister_handle(handle);
		kfree(handle);
		return ret;
	}

	if (test_bit(SW_LID, dev->swbit))
		atomic_set(&g_hall_n_level, test_bit(SW_LID, dev->sw) ? 0 : 1);
	if (test_bit(SW_TABLET_MODE, dev->swbit))
		atomic_set(&g_hall_s_level,
			   test_bit(SW_TABLET_MODE, dev->sw) ? 0 : 1);

	return 0;
}

static void nanosic_hall_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id nanosic_hall_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_SWBIT,
		.evbit = { BIT_MASK(EV_SW) },
		.swbit = { [BIT_WORD(SW_LID)] = BIT_MASK(SW_LID) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_SWBIT,
		.evbit = { BIT_MASK(EV_SW) },
		.swbit = { [BIT_WORD(SW_TABLET_MODE)] = BIT_MASK(SW_TABLET_MODE) },
	},
	{ }
};

static struct input_handler nanosic_hall_handler = {
	.event		= nanosic_hall_event,
	.connect	= nanosic_hall_connect,
	.disconnect	= nanosic_hall_disconnect,
	.name		= "nanosic-hall-listener",
	.id_table	= nanosic_hall_ids,
};

static irqreturn_t Nanosic_wakeup_irq(int irq, void *dev_id)
{
	if (!g_panel_status && gI2c_client != NULL) {
		pm_wakeup_event(gI2c_client->dev, 1000);

		spin_lock(&gI2c_client->input_report_lock);
		input_report_key(gI2c_client->input_dev, KEY_WAKEUP, 1);
		input_sync(gI2c_client->input_dev);
		input_report_key(gI2c_client->input_dev, KEY_WAKEUP, 0);
		input_sync(gI2c_client->input_dev);
		spin_unlock(&gI2c_client->input_report_lock);

		dbgprint(ERROR_LEVEL, "Nanosic_wakeup_irq wakeup panel\n");
	}

	return IRQ_HANDLED;
}

int Nanosic_GPIO_register(struct device *dev)
{
	int err;

	if (registered) {
		dbgprint(ERROR_LEVEL, "GPIO already registered\n");
		return 0;
	}

	gpio_reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(gpio_reset))
		return dev_err_probe(dev, PTR_ERR(gpio_reset),
				     "failed to get reset gpio\n");

	gpio_sleep = devm_gpiod_get(dev, "sleep", GPIOD_OUT_LOW);
	if (IS_ERR(gpio_sleep))
		return dev_err_probe(dev, PTR_ERR(gpio_sleep),
				     "failed to get sleep gpio\n");

	gpio_status = devm_gpiod_get(dev, "status", GPIOD_IN);
	if (IS_ERR(gpio_status))
		return dev_err_probe(dev, PTR_ERR(gpio_status),
				     "failed to get status gpio\n");

	gpio_irq = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(gpio_irq))
		return dev_err_probe(dev, PTR_ERR(gpio_irq),
				     "failed to get irq gpio\n");

	gpio_vdd = devm_gpiod_get(dev, "vdd", GPIOD_OUT_HIGH);
	if (IS_ERR(gpio_vdd))
		return dev_err_probe(dev, PTR_ERR(gpio_vdd),
				     "failed to get vdd gpio\n");

	msleep(2);

	gpiod_set_value_cansleep(gpio_reset, 1);
	gpiod_set_value_cansleep(gpio_sleep, 1);

	g_wakeup_irqno = gpiod_to_irq(gpio_status);
	if (g_wakeup_irqno > 0) {
		err = request_threaded_irq(g_wakeup_irqno, NULL,
					   Nanosic_wakeup_irq,
					   IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					   "8030_io_wakeup", &gpio_status);
		if (err < 0) {
			dbgprint(ERROR_LEVEL,
				 "Could not register 8030_io_wakeup irq=%d ret=%d\n",
				 g_wakeup_irqno, err);
			g_wakeup_irqno = -1;
			return err;
		}
	}

	if (!input_register_handler(&nanosic_hall_handler))
		hall_handler_registered = true;

	registered = true;
	g_panel_status = true;
	dbgprint(ALERT_LEVEL, "register gpio succeed (wakeup_irq=%d)\n",
		 g_wakeup_irqno);
	return 0;
}

int Nanosic_GPIO_recovery(struct nano_i2c_client *client, char *data, int datalen)
{
	int err = -1;
	char readbuf[I2C_DATA_LENGTH_READ] = { 0 };
	int read_retry = 30;
	int write_retry = 30;

	if (IS_ERR_OR_NULL(data) || IS_ERR_OR_NULL(client) || datalen < 0) {
		dbgprint(ERROR_LEVEL, "fail recovery reason invalid argument\n");
		return err;
	}

	if (!registered) {
		dbgprint(ERROR_LEVEL, "need register first\n");
		return err;
	}

	if (client->irqno < 0)
		Nanosic_timer_release();
	else
		free_irq(client->irqno, client);

	if (g_wakeup_irqno > 0)
		free_irq(g_wakeup_irqno, &gpio_status);

	gpiod_set_value_cansleep(gpio_reset, 0);
	mdelay(2);

	gpiod_direction_output(gpio_status, 0);
	gpiod_direction_output(gpio_sleep, 0);
	gpiod_direction_output(gpio_irq, 0);
	mdelay(2);

	gpiod_set_value_cansleep(gpio_status, 1);
	gpiod_set_value_cansleep(gpio_sleep, 1);
	mdelay(2);

	gpiod_set_value_cansleep(gpio_reset, 1);
	dbgprint(DEBUG_LEVEL, "control 803 reset\n");
	mdelay(350);

	while (read_retry > 0) {
		err = Nanosic_i2c_read(client, readbuf, sizeof(readbuf));
		if (err > 0) {
			rawdata_show("boot recv", readbuf, sizeof(readbuf));
			break;
		}
		mdelay(30);
		read_retry--;
	}

	if (err > 0) {
		mdelay(2);
		while (write_retry > 0) {
			err = Nanosic_i2c_write(client, data, datalen);
			if (err > 0) {
				dbgprint(DEBUG_LEVEL, "send recovery command succeed\n");
				break;
			}
			mdelay(30);
			write_retry--;
		}
	}

	gpiod_direction_input(gpio_status);
	gpiod_direction_input(gpio_irq);
	gpiod_set_value_cansleep(gpio_sleep, 1);

	if (client->irqno < 0) {
		Nanosic_timer_register(client);
	} else {
		err = request_threaded_irq(client->irqno, NULL, Nanosic_i2c_irq,
					   client->irqflags, "8030_io_irq", client);
		if (err < 0)
			dbgprint(ERROR_LEVEL, "re-register 8030_io_irq failed: %d\n", err);
	}

	g_wakeup_irqno = gpiod_to_irq(gpio_status);
	if (g_wakeup_irqno > 0) {
		err = request_threaded_irq(g_wakeup_irqno, NULL, Nanosic_wakeup_irq,
					   IRQF_TRIGGER_FALLING | IRQF_ONESHOT |
					   IRQF_NO_SUSPEND,
					   "8030_io_wakeup", &gpio_status);
		if (err < 0)
			dbgprint(ERROR_LEVEL, "re-register 8030_io_wakeup failed: %d\n", err);
	}

	return 0;
}

void Nanosic_GPIO_sleep(bool sleep)
{
	static int status = -1;

	if (!registered || !gpio_sleep)
		return;

	if ((status == 0 && !sleep) || (status == 1 && sleep))
		return;

	gpiod_set_value_cansleep(gpio_sleep, sleep ? 1 : 0);
	status = sleep ? 1 : 0;
	dbgprint(INFO_LEVEL, "set gpio sleep pin %d\n", sleep);
}

int Nanosic_GPIO_irqno(void)
{
	if (!gpio_irq)
		return -EINVAL;
	return gpiod_to_irq(gpio_irq);
}

int Nanosic_GPIO_irq_level(void)
{
	if (!gpio_irq)
		return 1;
	return gpiod_get_value_cansleep(gpio_irq);
}

void Nanosic_GPIO_reset(void)
{
	if (!gpio_reset)
		return;

	gpiod_set_value_cansleep(gpio_reset, 0);
	msleep(100);
	gpiod_set_value_cansleep(gpio_reset, 1);
	msleep(500);
	dbgprint(ALERT_LEVEL, "reset wn8030\n");
}

void Nanosic_GPIO_set(int gpio_pin, bool gpio_level)
{
	/* Debug sysfs hook disabled on gpiod-based platforms */
	dbgprint(DEBUG_LEVEL, "ignore raw gpio_set(%d, %d)\n", gpio_pin, gpio_level);
}

int Nanosic_Hall_notify(void)
{
	int err;
	int hall_n_value = atomic_read(&g_hall_n_level);
	int hall_s_value = atomic_read(&g_hall_s_level);
	unsigned char hall_data[66] = { 0x24, 0x20, 0x80, 0x80, 0xE1, 0x01, 0x00 };

	if (!gI2c_client)
		return -ENODEV;

	dbgprint(INFO_LEVEL, "hall_n:%d hall_s:%d\n", hall_n_value, hall_s_value);

	spin_lock(&gI2c_client->input_report_lock);
	if (hall_n_value == 0 && hall_s_value == 1)
		hall_data[6] = 0x01;
	else if (hall_n_value == 1 && hall_s_value == 0)
		hall_data[6] = 0x10;
	else if (hall_n_value == 1 && hall_s_value == 1)
		hall_data[6] = 0x11;

	err = Nanosic_chardev_client_write(hall_data, sizeof(hall_data));
	spin_unlock(&gI2c_client->input_report_lock);

	return err;
}

int Nanosic_RequestGensor_notify(void)
{
	unsigned char requestgensor_data[66] = {
		0x32, 0x00, 0x4E, 0x31, FIELD_HOST, FIELD_176X, 0x52, 0x00, 0x89
	};

	if (!gI2c_client)
		return -ENODEV;

	return Nanosic_i2c_write(gI2c_client, requestgensor_data,
				 sizeof(requestgensor_data));
}

void Nanosic_GPIO_release(void)
{
	if (!registered)
		return;

	if (hall_handler_registered) {
		input_unregister_handler(&nanosic_hall_handler);
		hall_handler_registered = false;
	}

	if (g_wakeup_irqno > 0) {
		free_irq(g_wakeup_irqno, &gpio_status);
		g_wakeup_irqno = -1;
	}

	registered = false;
}
