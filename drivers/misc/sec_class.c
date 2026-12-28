// SPDX-License-Identifier: GPL-2.0-only
/*
 * The device class "sec", under which Samsung's Android services expect the
 * control files of several drivers.
 */

#include <linux/device.h>
#include <linux/module.h>
#include <linux/sec_class.h>

static struct class *sec_class;

struct device *sec_device_create(void *drvdata, const char *name,
				 const struct attribute_group **groups)
{
	return device_create_with_groups(sec_class, NULL, MKDEV(0, 0), drvdata,
					 groups, "%s", name);
}
EXPORT_SYMBOL_GPL(sec_device_create);

static int __init sec_class_init(void)
{
	sec_class = class_create("sec");

	return PTR_ERR_OR_ZERO(sec_class);
}
subsys_initcall(sec_class_init);

static void __exit sec_class_exit(void)
{
	class_destroy(sec_class);
}
module_exit(sec_class_exit);

MODULE_DESCRIPTION("Device class of Samsung's control files");
MODULE_LICENSE("GPL");
