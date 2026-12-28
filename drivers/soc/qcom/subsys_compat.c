// SPDX-License-Identifier: GPL-2.0-only
/*
 * The interface of the subsystem restart driver of Qualcomm's older kernels, on top of remoteproc.
 *
 * The vendor software of phones that shipped with those kernels starts a processor by opening
 * /dev/subsys_<name> or by writing to /sys/kernel/boot_<name>/boot, and follows its state through
 * /sys/bus/msm_subsys/devices/subsys<n>.
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/remoteproc/qcom_rproc.h>

struct compat_subsys {
	const char *name;		/* what the vendor software calls it */
	const char *compatible;		/* the remoteproc behind it */
	const char *ssr_name;		/* its name for the restart notifiers */
	const char *boot_dir;		/* /sys/kernel/<boot_dir>/boot, if it has one */
	struct device dev;
	struct cdev cdev;
	struct notifier_block nb;
	void *notifier;
	struct rproc *rproc;
	struct kobject *boot_kobj;
	struct kobj_attribute boot_attr;
	struct mutex lock;		/* protects rproc and count */
	unsigned int count;
	bool booted;			/* by the sysfs file */
	atomic_t crashes;
	bool registered;
};

static struct compat_subsys subsystems[] = {
	{ .name = "modem", .compatible = "qcom,sm6350-mpss-pas", .ssr_name = "mpss" },
	{ .name = "adsp", .compatible = "qcom,sm6350-adsp-pas", .ssr_name = "lpass",
	  .boot_dir = "boot_adsp" },
	{ .name = "cdsp", .compatible = "qcom,sm6350-cdsp-pas", .ssr_name = "cdsp",
	  .boot_dir = "boot_cdsp" },
};

static const struct bus_type subsys_bus = { .name = "msm_subsys" };
static struct class *subsys_class;
static dev_t subsys_devt;

static struct rproc *compat_find(struct compat_subsys *s)
{
	struct device_node *np;
	struct rproc *rproc;

	np = of_find_compatible_node(NULL, NULL, s->compatible);
	if (!np)
		return NULL;

	rproc = rproc_get_by_phandle(np->phandle);
	of_node_put(np);
	return rproc;
}

/* Take a reference on the processor and start it for the first user */
static int compat_get(struct compat_subsys *s)
{
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->count) {
		s->rproc = compat_find(s);
		if (!s->rproc) {
			ret = -ENODEV;
			goto out;
		}
		ret = rproc_boot(s->rproc);
		if (ret) {
			rproc_put(s->rproc);
			s->rproc = NULL;
			goto out;
		}
	}
	s->count++;
out:
	mutex_unlock(&s->lock);
	return ret;
}

static void compat_put(struct compat_subsys *s)
{
	mutex_lock(&s->lock);
	if (s->count && !--s->count) {
		rproc_shutdown(s->rproc);
		rproc_put(s->rproc);
		s->rproc = NULL;
	}
	mutex_unlock(&s->lock);
}

static int compat_open(struct inode *inode, struct file *file)
{
	struct compat_subsys *s = container_of(inode->i_cdev, struct compat_subsys, cdev);

	file->private_data = s;
	return compat_get(s);
}

static int compat_release(struct inode *inode, struct file *file)
{
	compat_put(file->private_data);
	return 0;
}

static const struct file_operations compat_fops = {
	.owner = THIS_MODULE,
	.open = compat_open,
	.release = compat_release,
};

static ssize_t name_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n", container_of(dev, struct compat_subsys, dev)->name);
}
static DEVICE_ATTR_RO(name);

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct compat_subsys *s = container_of(dev, struct compat_subsys, dev);
	struct rproc *rproc = compat_find(s);
	unsigned int state = rproc ? rproc->state : RPROC_OFFLINE;

	if (rproc)
		rproc_put(rproc);

	return sysfs_emit(buf, "%s\n", state == RPROC_RUNNING || state == RPROC_ATTACHED ? "ONLINE" :
			  state == RPROC_CRASHED ? "CRASHED" : "OFFLINE");
}
static DEVICE_ATTR_RO(state);

static ssize_t crash_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n",
			  atomic_read(&container_of(dev, struct compat_subsys, dev)->crashes));
}
static DEVICE_ATTR_RO(crash_count);

static ssize_t restart_level_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "RELATED\n");
}

static ssize_t restart_level_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(restart_level);

static struct attribute *compat_attrs[] = {
	&dev_attr_name.attr,
	&dev_attr_state.attr,
	&dev_attr_crash_count.attr,
	&dev_attr_restart_level.attr,
	NULL
};
ATTRIBUTE_GROUPS(compat);

static int compat_event(struct notifier_block *nb, unsigned long event, void *data)
{
	struct compat_subsys *s = container_of(nb, struct compat_subsys, nb);
	struct qcom_ssr_notify_data *info = data;

	if (event == QCOM_SSR_BEFORE_SHUTDOWN && info && info->crashed)
		atomic_inc(&s->crashes);
	if (event == QCOM_SSR_AFTER_POWERUP || event == QCOM_SSR_AFTER_SHUTDOWN)
		sysfs_notify(&s->dev.kobj, NULL, "state");

	return NOTIFY_DONE;
}

static ssize_t boot_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf,
			  size_t count)
{
	struct compat_subsys *s = container_of(attr, struct compat_subsys, boot_attr);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	if (on && !s->booted) {
		ret = compat_get(s);
		if (ret)
			return ret;
	} else if (!on && s->booted) {
		compat_put(s);
	}
	s->booted = on;

	return count;
}

static void compat_dev_release(struct device *dev) { }

static int compat_add(struct compat_subsys *s, int id)
{
	int ret;

	mutex_init(&s->lock);
	s->dev.bus = &subsys_bus;
	s->dev.groups = compat_groups;
	s->dev.release = compat_dev_release;
	dev_set_name(&s->dev, "subsys%d", id);
	ret = device_register(&s->dev);
	if (ret) {
		put_device(&s->dev);
		return ret;
	}

	cdev_init(&s->cdev, &compat_fops);
	ret = cdev_add(&s->cdev, subsys_devt + id, 1);
	if (ret)
		goto unregister;

	device_create(subsys_class, &s->dev, subsys_devt + id, NULL, "subsys_%s", s->name);

	s->nb.notifier_call = compat_event;
	s->notifier = qcom_register_ssr_notifier(s->ssr_name, &s->nb);

	if (s->boot_dir) {
		s->boot_kobj = kobject_create_and_add(s->boot_dir, kernel_kobj);
		sysfs_attr_init(&s->boot_attr.attr);
		s->boot_attr.attr.name = "boot";
		s->boot_attr.attr.mode = 0220;
		s->boot_attr.store = boot_store;
		if (s->boot_kobj && sysfs_create_file(s->boot_kobj, &s->boot_attr.attr))
			dev_warn(&s->dev, "no boot file\n");
	}
	s->registered = true;
	return 0;

unregister:
	device_unregister(&s->dev);
	return ret;
}

static void compat_remove(struct compat_subsys *s, int id)
{
	if (!s->registered)
		return;

	kobject_put(s->boot_kobj);
	if (!IS_ERR_OR_NULL(s->notifier))
		qcom_unregister_ssr_notifier(s->notifier, &s->nb);
	device_destroy(subsys_class, subsys_devt + id);
	cdev_del(&s->cdev);
	device_unregister(&s->dev);
}

static int __init compat_init(void)
{
	int i, ret;

	ret = alloc_chrdev_region(&subsys_devt, 0, ARRAY_SIZE(subsystems), "subsys");
	if (ret)
		return ret;

	subsys_class = class_create("subsys");
	if (IS_ERR(subsys_class)) {
		ret = PTR_ERR(subsys_class);
		goto free_region;
	}

	ret = bus_register(&subsys_bus);
	if (ret)
		goto destroy_class;

	for (i = 0; i < ARRAY_SIZE(subsystems); i++) {
		ret = compat_add(&subsystems[i], i);
		if (ret)
			pr_err("subsys_compat: %s: %d\n", subsystems[i].name, ret);
	}
	return 0;

destroy_class:
	class_destroy(subsys_class);
free_region:
	unregister_chrdev_region(subsys_devt, ARRAY_SIZE(subsystems));
	return ret;
}
module_init(compat_init);

static void __exit compat_exit(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(subsystems); i++)
		compat_remove(&subsystems[i], i);
	bus_unregister(&subsys_bus);
	class_destroy(subsys_class);
	unregister_chrdev_region(subsys_devt, ARRAY_SIZE(subsystems));
}
module_exit(compat_exit);

MODULE_DESCRIPTION("Subsystem restart interface of older Qualcomm kernels");
MODULE_LICENSE("GPL");
