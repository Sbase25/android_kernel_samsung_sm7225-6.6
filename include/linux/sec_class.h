/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SEC_CLASS_H
#define _LINUX_SEC_CLASS_H

struct attribute_group;
struct device;

/* Adds /sys/class/sec/<name>, where Samsung's Android services look */
struct device *sec_device_create(void *drvdata, const char *name,
				 const struct attribute_group **groups);

#endif
