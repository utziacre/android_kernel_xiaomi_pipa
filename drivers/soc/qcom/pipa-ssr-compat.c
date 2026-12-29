// SPDX-License-Identifier: GPL-2.0-only
/*
 * Legacy msm_subsys enumeration and remoteproc vote bridge for xiaomi,pipa.
 *
 * Exposes /sys/bus/msm_subsys/devices/subsys{0..2}/{name,state} and
 * /dev/subsys_{adsp,cdsp,slpi} backed by real remoteproc references so
 * Qualcomm peripheral-manager userspace daemons (per_mgr / per_proxy) work
 * against mainline remoteproc drivers.
 */

#include <linux/device.h>
#include <linux/fs.h>
#include <linux/kobject.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

struct pipa_subsys {
	struct device dev;
	struct miscdevice misc;
	struct rproc *rproc;
	char misc_name[32];
};

static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct pipa_subsys *s = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", s->rproc->name);
}
static DEVICE_ATTR_RO(name);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct pipa_subsys *s = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n",
		READ_ONCE(s->rproc->state) == RPROC_RUNNING ? "ONLINE" : "OFFLINE");
}
static DEVICE_ATTR_RO(state);

static struct attribute *pipa_subsys_attrs[] = {
	&dev_attr_name.attr,
	&dev_attr_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pipa_subsys);

static const struct bus_type pipa_subsys_bus = {
	.name = "msm_subsys",
	.dev_groups = pipa_subsys_groups,
};

static int pipa_subsys_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct pipa_subsys *s = container_of(misc, struct pipa_subsys, misc);
	int ret;

	ret = rproc_boot(s->rproc);
	if (ret)
		return ret;

	file->private_data = s;
	return nonseekable_open(inode, file);
}

static int pipa_subsys_close(struct inode *inode, struct file *file)
{
	struct pipa_subsys *s = file->private_data;

	return rproc_shutdown(s->rproc);
}

static const struct file_operations pipa_subsys_fops = {
	.owner = THIS_MODULE,
	.open = pipa_subsys_open,
	.release = pipa_subsys_close,
};

static void pipa_subsys_release(struct device *dev)
{
	struct pipa_subsys *s = container_of(dev, struct pipa_subsys, dev);

	rproc_put(s->rproc);
	kfree(s);
}

static int match_remoteproc(struct device *dev, const void *data)
{
	return dev->class && !strcmp(dev->class->name, "remoteproc");
}

static const char * const rproc_paths[] = {
	"/soc/remoteproc@17300000",
	"/soc/remoteproc@8300000",
	"/soc/remoteproc@5c00000",
};
static struct pipa_subsys *subsystems[ARRAY_SIZE(rproc_paths)];

static int register_subsystem(unsigned int index)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct device *rdev;
	struct pipa_subsys *s;
	int ret;

	np = of_find_node_by_path(rproc_paths[index]);
	if (!np)
		return -ENODEV;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	rdev = device_find_child(&pdev->dev, NULL, match_remoteproc);
	if (!rdev || !pdev->dev.driver ||
	    !try_module_get(pdev->dev.driver->owner)) {
		put_device(rdev);
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}

	put_device(&pdev->dev);
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s) {
		rproc_put(dev_get_drvdata(rdev));
		return -ENOMEM;
	}

	s->rproc = dev_get_drvdata(rdev);
	device_initialize(&s->dev);
	s->dev.bus = &pipa_subsys_bus;
	s->dev.parent = s->rproc->dev.parent;
	s->dev.release = pipa_subsys_release;
	dev_set_drvdata(&s->dev, s);

	ret = dev_set_name(&s->dev, "subsys%u", index);
	if (ret)
		goto put_subsys;

	ret = device_add(&s->dev);
	if (ret)
		goto put_subsys;

	snprintf(s->misc_name, sizeof(s->misc_name), "subsys_%s", s->rproc->name);
	s->misc.minor = MISC_DYNAMIC_MINOR;
	s->misc.name = s->misc_name;
	s->misc.fops = &pipa_subsys_fops;
	s->misc.parent = &s->dev;
	s->misc.mode = 0640;

	ret = misc_register(&s->misc);
	if (ret) {
		device_del(&s->dev);
		goto put_subsys;
	}

	subsystems[index] = s;
	return 0;

put_subsys:
	put_device(&s->dev);
	return ret;
}

static void unregister_subsystems(void)
{
	int i;

	for (i = ARRAY_SIZE(subsystems) - 1; i >= 0; i--) {
		if (!subsystems[i])
			continue;
		misc_deregister(&subsystems[i]->misc);
		device_unregister(&subsystems[i]->dev);
		subsystems[i] = NULL;
	}
}

static int pipa_subsys_probe(struct platform_device *pdev)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(subsystems); i++) {
		ret = register_subsystem(i);
		if (ret) {
			unregister_subsystems();
			return dev_err_probe(&pdev->dev, ret,
					     "remoteproc bridge not ready\n");
		}
	}

	return 0;
}

static void pipa_subsys_remove(struct platform_device *pdev)
{
	unregister_subsystems();
}

static struct platform_driver pipa_subsys_driver = {
	.probe = pipa_subsys_probe,
	.remove = pipa_subsys_remove,
	.driver.name = "pipa-ssr-compat",
};
static struct platform_device *pipa_subsys_device;
static struct kobject *boot_adsp_kobj;

static ssize_t adsp_boot_store(struct kobject *kobj,
			       struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	return count;
}

static struct kobj_attribute adsp_boot_attr =
	__ATTR(boot, 0220, NULL, adsp_boot_store);

static int __init pipa_subsys_init(void)
{
	int ret;

	if (!of_machine_is_compatible("xiaomi,pipa"))
		return -ENODEV;

	boot_adsp_kobj = kobject_create_and_add("boot_adsp", kernel_kobj);
	if (boot_adsp_kobj) {
		ret = sysfs_create_file(boot_adsp_kobj, &adsp_boot_attr.attr);
		if (ret) {
			kobject_put(boot_adsp_kobj);
			boot_adsp_kobj = NULL;
		}
	}

	ret = bus_register(&pipa_subsys_bus);
	if (ret)
		goto remove_boot_adsp;

	ret = platform_driver_register(&pipa_subsys_driver);
	if (ret)
		goto unregister_bus;

	pipa_subsys_device = platform_device_register_simple("pipa-ssr-compat",
							     PLATFORM_DEVID_NONE,
							     NULL, 0);
	if (IS_ERR(pipa_subsys_device)) {
		ret = PTR_ERR(pipa_subsys_device);
		platform_driver_unregister(&pipa_subsys_driver);
		goto unregister_bus;
	}

	return 0;

unregister_bus:
	bus_unregister(&pipa_subsys_bus);
remove_boot_adsp:
	if (boot_adsp_kobj) {
		sysfs_remove_file(boot_adsp_kobj, &adsp_boot_attr.attr);
		kobject_put(boot_adsp_kobj);
		boot_adsp_kobj = NULL;
	}
	return ret;
}

static void __exit pipa_subsys_exit(void)
{
	platform_device_unregister(pipa_subsys_device);
	platform_driver_unregister(&pipa_subsys_driver);
	bus_unregister(&pipa_subsys_bus);
	if (boot_adsp_kobj) {
		sysfs_remove_file(boot_adsp_kobj, &adsp_boot_attr.attr);
		kobject_put(boot_adsp_kobj);
		boot_adsp_kobj = NULL;
	}
}
module_init(pipa_subsys_init);
module_exit(pipa_subsys_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Legacy msm_subsys enumeration and remoteproc vote bridge for xiaomi,pipa");
