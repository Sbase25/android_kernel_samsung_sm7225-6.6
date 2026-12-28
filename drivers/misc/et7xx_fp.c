// SPDX-License-Identifier: GPL-2.0-only
/*
 * Egis ET7xx optical fingerprint sensor behind the display
 *
 * The secure world reads the sensor over SPI by itself. What is left for
 * the kernel is power, reset, staying awake, and telling the vendor HAL
 * which sensor this is, in the way the Samsung 4.19 kernel did:
 *   Copyright (C) 2016-2020 Samsung Electronics. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>

#define FP_SENSOR_RESET		0x04
#define FP_POWER_CONTROL	0x05
#define FP_SET_SPI_CLOCK	0x06
#define FP_RESET_CONTROL	0x07
#define FP_DISABLE_SPI_CLOCK	0x10
#define FP_CPU_SPEEDUP		0x11
#define FP_SET_SENSOR_TYPE	0x14
#define FP_SPI_VALUE		0x1a
#define FP_MODEL_INFO		0x1f

#define MODEL_INFO_LEN		10

struct egis_ioc_transfer {
	__u64 tx_buf;
	__u64 rx_buf;
	__u32 len;
	__u32 speed_hz;
	__u16 delay_usecs;
	__u8 bits_per_word;
	__u8 cs_change;
	__u8 opcode;
	__u8 pad[3];
};

#define EGIS_IOC_MESSAGE	_IOW('k', 0, char[sizeof(struct egis_ioc_transfer)])

struct et7xx {
	struct device *dev;
	struct miscdevice misc;
	struct mutex lock;
	struct regulator *vdd;
	struct gpio_desc *reset;
	struct wakeup_source *ws;
	bool powered;
	u32 spi_speed;
	int sensor_type;
	const char *chipid;
	const char *model;
	const char *position;
	const char *rb;
};

static int et7xx_power(struct et7xx *fp, bool on)
{
	int ret;

	if (fp->powered == on)
		return 0;

	if (on) {
		ret = regulator_enable(fp->vdd);
		if (ret)
			return ret;
		usleep_range(2300, 2350);
		gpiod_set_value_cansleep(fp->reset, 1);
		usleep_range(13100, 13200);
	} else {
		gpiod_set_value_cansleep(fp->reset, 0);
		ret = regulator_disable(fp->vdd);
		if (ret)
			return ret;
	}
	fp->powered = on;

	return 0;
}

static long et7xx_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct et7xx *fp = container_of(file->private_data, struct et7xx, misc);
	char model[MODEL_INFO_LEN] = {};
	struct egis_ioc_transfer ioc;
	int ret = 0;

	if (cmd != EGIS_IOC_MESSAGE)
		return -ENOTTY;
	if (copy_from_user(&ioc, (void __user *)arg, sizeof(ioc)))
		return -EFAULT;

	mutex_lock(&fp->lock);
	switch (ioc.opcode) {
	case FP_SENSOR_RESET:
		gpiod_set_value_cansleep(fp->reset, 0);
		usleep_range(1050, 1100);
		gpiod_set_value_cansleep(fp->reset, 1);
		break;
	case FP_RESET_CONTROL:
		gpiod_set_value_cansleep(fp->reset, !!ioc.len);
		break;
	case FP_POWER_CONTROL:
		if (ioc.len <= 1)
			ret = et7xx_power(fp, ioc.len);
		break;
	case FP_SET_SPI_CLOCK:
		/* the secure world runs the bus, only stay awake for it */
		fp->spi_speed = ioc.speed_hz;
		__pm_stay_awake(fp->ws);
		break;
	case FP_DISABLE_SPI_CLOCK:
		__pm_relax(fp->ws);
		break;
	case FP_SET_SENSOR_TYPE:
		fp->sensor_type = (int)ioc.len;
		break;
	case FP_MODEL_INFO:
		strscpy(model, fp->model, sizeof(model));
		if (copy_to_user(u64_to_user_ptr(ioc.rx_buf), model, sizeof(model)))
			ret = -EFAULT;
		break;
	case FP_CPU_SPEEDUP:
	case FP_SPI_VALUE:
	case 0x16:
	case 0x17:
	case 0x19:
	case 0x1b:
	case 0x1c:
	case 0xa4:
	case 0xa5:
	case 0xa8:
		break;
	default:
		ret = -EFAULT;
	}
	mutex_unlock(&fp->lock);
	if (ret)
		dev_err(fp->dev, "command %#x: %d\n", ioc.opcode, ret);

	return ret;
}

static const struct file_operations et7xx_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = et7xx_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = no_llseek,
};

static ssize_t bfs_values_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct et7xx *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "\"FP_SPICLK\":\"%u\"\n", fp->spi_speed);
}
static DEVICE_ATTR_RO(bfs_values);

static ssize_t type_check_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct et7xx *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fp->sensor_type);
}
static DEVICE_ATTR_RO(type_check);

static ssize_t vendor_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "EGISTEC\n");
}
static DEVICE_ATTR_RO(vendor);

static ssize_t name_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct et7xx *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", fp->chipid);
}
static DEVICE_ATTR_RO(name);

static ssize_t adm_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}
static DEVICE_ATTR_RO(adm);

static ssize_t position_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct et7xx *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", fp->position);
}
static DEVICE_ATTR_RO(position);

static ssize_t rb_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct et7xx *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", fp->rb);
}
static DEVICE_ATTR_RO(rb);

static struct attribute *et7xx_attrs[] = {
	&dev_attr_bfs_values.attr,
	&dev_attr_type_check.attr,
	&dev_attr_vendor.attr,
	&dev_attr_name.attr,
	&dev_attr_adm.attr,
	&dev_attr_position.attr,
	&dev_attr_rb.attr,
	NULL
};
ATTRIBUTE_GROUPS(et7xx);

static struct class et7xx_class = {
	.name = "fingerprint",
};

static void et7xx_ws_unregister(void *ws)
{
	wakeup_source_unregister(ws);
}

static int et7xx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *sysfs;
	struct et7xx *fp;
	int ret;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->dev = dev;
	fp->sensor_type = -2; /* not known yet, the HAL tells */
	fp->spi_speed = 20000000;
	fp->chipid = "ET7XX";
	fp->model = "NONE";
	fp->position = "0.00,0.00,0.00,0.00,0.00,0.00,0.00,0.00";
	fp->rb = "525,-1,-1";
	of_property_read_string(dev->of_node, "etspi-chipid", &fp->chipid);
	of_property_read_string(dev->of_node, "etspi-modelinfo", &fp->model);
	of_property_read_string(dev->of_node, "etspi-position", &fp->position);
	of_property_read_string(dev->of_node, "etspi-rb", &fp->rb);
	mutex_init(&fp->lock);
	platform_set_drvdata(pdev, fp);

	fp->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(fp->vdd))
		return dev_err_probe(dev, PTR_ERR(fp->vdd), "no power\n");
	regulator_set_load(fp->vdd, 100000);

	fp->reset = devm_gpiod_get(dev, "sleep", GPIOD_OUT_LOW);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset), "no reset\n");

	fp->ws = wakeup_source_register(dev, "et7xx_wake_lock");
	if (!fp->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, et7xx_ws_unregister, fp->ws);
	if (ret)
		return ret;

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = "esfp0";
	fp->misc.fops = &et7xx_fops;
	fp->misc.parent = dev;
	ret = misc_register(&fp->misc);
	if (ret)
		return ret;

	sysfs = device_create_with_groups(&et7xx_class, NULL, MKDEV(0, 0), fp,
					  et7xx_groups, "fingerprint");
	if (IS_ERR(sysfs)) {
		misc_deregister(&fp->misc);
		return PTR_ERR(sysfs);
	}

	return 0;
}

static int et7xx_remove(struct platform_device *pdev)
{
	struct et7xx *fp = platform_get_drvdata(pdev);

	device_destroy(&et7xx_class, MKDEV(0, 0));
	misc_deregister(&fp->misc);
	et7xx_power(fp, false);

	return 0;
}

static const struct of_device_id et7xx_of_match[] = {
	{ .compatible = "etspi,et7xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, et7xx_of_match);

static struct platform_driver et7xx_driver = {
	.probe = et7xx_probe,
	.remove = et7xx_remove,
	.driver = {
		.name = "egis_fingerprint",
		.of_match_table = et7xx_of_match,
	},
};

static int __init et7xx_init(void)
{
	int ret = class_register(&et7xx_class);

	if (ret)
		return ret;
	ret = platform_driver_register(&et7xx_driver);
	if (ret)
		class_unregister(&et7xx_class);
	return ret;
}
module_init(et7xx_init);

static void __exit et7xx_exit(void)
{
	platform_driver_unregister(&et7xx_driver);
	class_unregister(&et7xx_class);
}
module_exit(et7xx_exit);

MODULE_DESCRIPTION("Egis ET7xx fingerprint sensor, secure mode");
MODULE_LICENSE("GPL");
