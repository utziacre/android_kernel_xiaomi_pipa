// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nanosic WN8030 PogoPin keyboard/touchpad I2C driver (adapted to Linux 6.18
 * gpiod and DRM panel follower).
 */

#include <drm/drm_panel.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include "nano_macro.h"

struct xiaomi_keyboard_data {
	struct drm_panel_follower panel_follower;
	bool panel_follower_registered;
	bool dev_pm_suspend;
	int irq;
	struct workqueue_struct *event_wq;
	struct work_struct resume_work;
	struct work_struct suspend_work;
};

static bool initial;
struct nano_i2c_client *gI2c_client;
static struct xiaomi_keyboard_data *mdata;

static int Nanosic_state_write(Screen_StatusType state)
{
	int i, ret = 0;
	struct nano_i2c_client *I2c_client = gI2c_client;
	char cmd[I2C_DATA_LENGTH_WRITE] = {
		0x32, 0x00, 0x4E, 0x31, 0x80, FIELD_176X, 0x25, 0x01
	};

	if (IS_ERR_OR_NULL(I2c_client))
		return -ENODEV;

	cmd[SCREEN_STATUS_OFFSET] = (char)state;
	for (i = 2; i < SCREEN_DATA_LENGTH; i++)
		cmd[SCREEN_DATA_LENGTH] += cmd[i];

	rawdata_show("write screen state cmd", cmd, sizeof(cmd));
	ret = Nanosic_i2c_write(I2c_client, cmd, sizeof(cmd));
	return ret;
}

static void keyboard_resume_work(struct work_struct *work)
{
	int ret;

	if (!mdata || READ_ONCE(mdata->dev_pm_suspend))
		return;

	dbgprint(ALERT_LEVEL, "keyboard_resume_work: enter\n");
	ret = Nanosic_cache_put();
	if (ret < 0)
		dbgprint(ERROR_LEVEL, "Nanosic_cache_put err:%d\n", ret);
	Nanosic_GPIO_sleep(true);
	g_panel_status = true;
	if (gI2c_client && gI2c_client->worker)
		Nanosic_workQueue_schedule(gI2c_client->worker);
	Nanosic_state_write(SCREEN_ON);
	ret = Nanosic_RequestGensor_notify();
	if (ret < 0)
		dbgprint(ERROR_LEVEL, "Nanosic_RequestGensor_notify err:%d\n", ret);
	ret = Nanosic_Hall_notify();
	if (ret < 0)
		dbgprint(ERROR_LEVEL, "Nanosic_Hall_notify err:%d\n", ret);
}

static void keyboard_suspend_work(struct work_struct *work)
{
	if (!mdata || READ_ONCE(mdata->dev_pm_suspend))
		return;

	dbgprint(ALERT_LEVEL, "keyboard_suspend_work: enter\n");
	Nanosic_state_write(SCREEN_OFF);
	Nanosic_GPIO_sleep(false);
	g_panel_status = false;
}

static int nanosic_panel_prepared(struct drm_panel_follower *follower)
{
	struct xiaomi_keyboard_data *kb = container_of(follower,
						       struct xiaomi_keyboard_data,
						       panel_follower);

	if (kb && kb->event_wq)
		queue_work(kb->event_wq, &kb->resume_work);
	return 0;
}

static int nanosic_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct xiaomi_keyboard_data *kb = container_of(follower,
						       struct xiaomi_keyboard_data,
						       panel_follower);

	if (kb && kb->event_wq)
		queue_work(kb->event_wq, &kb->suspend_work);
	return 0;
}

static const struct drm_panel_follower_funcs nanosic_panel_follower_funcs = {
	.panel_prepared = nanosic_panel_prepared,
	.panel_unpreparing = nanosic_panel_unpreparing,
};

static int xiaomi_keyboard_init(struct device *dev,
				struct nano_i2c_client *i2c_client)
{
	int ret = 0;

	mdata = kzalloc(sizeof(*mdata), GFP_KERNEL);
	if (!mdata)
		return -ENOMEM;

	mdata->dev_pm_suspend = false;
	mdata->irq = i2c_client->irqno;
	mdata->event_wq = alloc_workqueue("kb-event-queue",
					  WQ_UNBOUND | WQ_HIGHPRI | WQ_CPU_INTENSIVE, 1);
	if (!mdata->event_wq) {
		kfree(mdata);
		mdata = NULL;
		return -ENOMEM;
	}

	INIT_WORK(&mdata->resume_work, keyboard_resume_work);
	INIT_WORK(&mdata->suspend_work, keyboard_suspend_work);

	if (drm_is_panel_follower(dev)) {
		mdata->panel_follower.funcs = &nanosic_panel_follower_funcs;
		ret = drm_panel_add_follower(dev, &mdata->panel_follower);
		if (ret)
			dbgprint(ERROR_LEVEL,
				 "register drm panel follower failed: %d\n", ret);
		else
			mdata->panel_follower_registered = true;
	}

	dbgprint(ALERT_LEVEL, "xiaomi_keyboard_init: success (irq=%d)\n",
		 mdata->irq);
	return 0;
}

static void xiaomi_keyboard_remove(void)
{
	if (!mdata)
		return;

	if (mdata->panel_follower_registered) {
		drm_panel_remove_follower(&mdata->panel_follower);
		mdata->panel_follower_registered = false;
	}
	if (mdata->event_wq) {
		flush_workqueue(mdata->event_wq);
		destroy_workqueue(mdata->event_wq);
	}
	kfree(mdata);
	mdata = NULL;
}

static int xiaomi_keyboard_pm_suspend(struct device *dev)
{
	if (!mdata)
		return 0;

	WRITE_ONCE(mdata->dev_pm_suspend, true);
	Nanosic_PM_suspend();
	if (mdata->event_wq)
		flush_workqueue(mdata->event_wq);
	if (gI2c_client && gI2c_client->worker &&
	    gI2c_client->worker->worker_queue)
		flush_workqueue(gI2c_client->worker->worker_queue);

	if (mdata->irq > 0)
		enable_irq_wake(mdata->irq);
	if (g_wakeup_irqno > 0)
		enable_irq_wake(g_wakeup_irqno);
	return 0;
}

static int xiaomi_keyboard_pm_resume(struct device *dev)
{
	if (!mdata)
		return 0;

	if (mdata->irq > 0)
		disable_irq_wake(mdata->irq);
	if (g_wakeup_irqno > 0)
		disable_irq_wake(g_wakeup_irqno);
	Nanosic_PM_resume();
	WRITE_ONCE(mdata->dev_pm_suspend, false);
	return 0;
}

static const struct dev_pm_ops xiaomi_keyboard_pm_ops = {
	.suspend = xiaomi_keyboard_pm_suspend,
	.resume = xiaomi_keyboard_pm_resume,
};

static int nanosic_803_probe(struct i2c_client *client)
{
	struct nano_i2c_client *I2client = NULL;
	int irqno, ret;
	u32 irq_flags = IRQF_ONESHOT | IRQF_TRIGGER_RISING;

	if (IS_ERR_OR_NULL(client))
		return -EINVAL;

	dbgprint(ALERT_LEVEL, "probe adapter nr %d, addr 0x%x\n",
		 client->adapter->nr, client->addr);

	ret = Nanosic_GPIO_register(&client->dev);
	if (ret < 0)
		return ret;

	ret = Nanosic_chardev_register();
	if (ret < 0)
		goto err_gpio;

	ret = Nanosic_input_register();
	if (ret < 0)
		goto err_chardev;

	Nanosic_PM_init();

	irqno = Nanosic_GPIO_irqno();
	I2client = Nanosic_i2c_register(client, irqno, irq_flags);
	if (IS_ERR_OR_NULL(I2client)) {
		ret = -ENODEV;
		goto err_pm;
	}

	i2c_set_clientdata(client, I2client);
	gI2c_client = I2client;
	gI2c_client->dev = &client->dev;

	device_init_wakeup(&client->dev, true);

	ret = Nanosic_cache_init();
	if (ret < 0)
		goto err_i2c;

	ret = xiaomi_keyboard_init(&client->dev, I2client);
	if (ret < 0)
		goto err_cache;

	initial = true;
	dbgprint(ALERT_LEVEL, "probe nanosic driver done\n");
	return 0;

err_cache:
	Nanosic_cache_release();
err_i2c:
	device_init_wakeup(&client->dev, false);
	Nanosic_i2c_release(I2client);
	gI2c_client = NULL;
err_pm:
	Nanosic_PM_free();
	Nanosic_input_release();
err_chardev:
	Nanosic_chardev_release();
err_gpio:
	Nanosic_GPIO_release();
	return ret;
}

static void nanosic_803_remove(struct i2c_client *client)
{
	struct nano_i2c_client *I2client;

	if (!initial)
		return;

	I2client = i2c_get_clientdata(client);

	xiaomi_keyboard_remove();
	Nanosic_PM_free();
	Nanosic_chardev_release();
	Nanosic_input_release();
	Nanosic_i2c_release(I2client);
	Nanosic_GPIO_release();
	Nanosic_cache_release();
	device_init_wakeup(&client->dev, false);

	gI2c_client = NULL;
	initial = false;
	dbgprint(ALERT_LEVEL, "remove nanosic driver\n");
}

static const struct of_device_id nanosic_803_of_match[] = {
	{ .compatible = "nanosic,803" },
	{ }
};
MODULE_DEVICE_TABLE(of, nanosic_803_of_match);

static const struct i2c_device_id nanosic_803_i2c_id[] = {
	{ "nanosic,803", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, nanosic_803_i2c_id);

static struct i2c_driver nanosic_803_driver = {
	.probe		= nanosic_803_probe,
	.remove		= nanosic_803_remove,
	.driver = {
		.name	= "nanosic,803",
		.of_match_table = nanosic_803_of_match,
		.pm	= &xiaomi_keyboard_pm_ops,
	},
	.id_table	= nanosic_803_i2c_id,
};

static int __init nanosic_driver_init(void)
{
	return i2c_add_driver(&nanosic_803_driver);
}

static void __exit nanosic_driver_exit(void)
{
	i2c_del_driver(&nanosic_803_driver);
}

late_initcall(nanosic_driver_init);
module_exit(nanosic_driver_exit);

MODULE_DESCRIPTION("Xiaomi Pad 6 Nanosic WN8030 PogoPin keyboard/touchpad driver");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("bin.yuan@nanosic.com");
