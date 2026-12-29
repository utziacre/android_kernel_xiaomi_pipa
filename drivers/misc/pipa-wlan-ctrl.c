// SPDX-License-Identifier: GPL-2.0-only
/*
 * /dev/wlan driver-state control shim for Xiaomi Pad 6 (pipa).
 *
 * Android Wi-Fi HAL writes "ON" / "OFF" to WIFI_DRIVER_STATE_CTRL_PARAM
 * (/dev/wlan) to synchronize with an in-kernel WLAN driver (ath11k).
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <net/net_namespace.h>

#define PIPA_WLAN_IFNAME	"wlan0"
#define PIPA_WLAN_WAIT_MS	5000
#define PIPA_WLAN_POLL_MS	50

static bool pipa_wlan_iface_ready(void)
{
	struct net_device *ndev;

	ndev = dev_get_by_name(&init_net, PIPA_WLAN_IFNAME);
	if (!ndev)
		return false;

	dev_put(ndev);
	return true;
}

static ssize_t pipa_wlan_ctrl_write(struct file *file,
				    const char __user *user_buf,
				    size_t count, loff_t *ppos)
{
	char buf[8];
	size_t len;
	int waited_ms = 0;

	if (!count)
		return 0;

	len = min(count, sizeof(buf) - 1);
	if (copy_from_user(buf, user_buf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (!strncmp(buf, "ON", 2)) {
		while (!pipa_wlan_iface_ready() &&
		       waited_ms < PIPA_WLAN_WAIT_MS) {
			msleep(PIPA_WLAN_POLL_MS);
			waited_ms += PIPA_WLAN_POLL_MS;
		}
		if (!pipa_wlan_iface_ready())
			return -ENODEV;
	}

	return count;
}

static const struct file_operations pipa_wlan_ctrl_fops = {
	.owner = THIS_MODULE,
	.write = pipa_wlan_ctrl_write,
	.llseek = noop_llseek,
};

static struct miscdevice pipa_wlan_ctrl_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "wlan",
	.fops = &pipa_wlan_ctrl_fops,
	.mode = 0660,
};

static int __init pipa_wlan_ctrl_init(void)
{
	return misc_register(&pipa_wlan_ctrl_misc);
}

static void __exit pipa_wlan_ctrl_exit(void)
{
	misc_deregister(&pipa_wlan_ctrl_misc);
}

module_init(pipa_wlan_ctrl_init);
module_exit(pipa_wlan_ctrl_exit);

MODULE_DESCRIPTION("Xiaomi Pad 6 /dev/wlan HAL control shim");
MODULE_LICENSE("GPL");
