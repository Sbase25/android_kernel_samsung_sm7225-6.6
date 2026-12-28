// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shows the thermistors on the board of Samsung phones to Android, whose
 * thermal service reads /sys/class/sec/sec-<place>-thermistor/temperature.
 */

#include <linux/iio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/sec_class.h>

static ssize_t temperature_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct iio_channel *chan = dev_get_drvdata(dev);
	int ret, val;

	ret = iio_read_channel_processed(chan, &val);
	if (ret < 0)
		return ret;

	/* the converter gives thousandths of a degree, Android expects tenths */
	return sysfs_emit(buf, "%d\n", val / 100);
}
static DEVICE_ATTR_RO(temperature);

static struct attribute *sec_thermistor_attrs[] = {
	&dev_attr_temperature.attr,
	NULL
};
ATTRIBUTE_GROUPS(sec_thermistor);

static void sec_thermistor_remove(void *data)
{
	device_unregister(data);
}

static int sec_thermistor_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *sec;
	struct iio_channel *chan;
	const char *label;
	int ret;

	ret = device_property_read_string(dev, "label", &label);
	if (ret)
		return dev_err_probe(dev, ret, "no label\n");

	chan = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(chan))
		return dev_err_probe(dev, PTR_ERR(chan), "no measuring channel\n");

	sec = sec_device_create(chan, label, sec_thermistor_groups);
	if (IS_ERR(sec))
		return PTR_ERR(sec);

	return devm_add_action_or_reset(dev, sec_thermistor_remove, sec);
}

static const struct of_device_id sec_thermistor_of_match[] = {
	{ .compatible = "samsung,sec-thermistor" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sec_thermistor_of_match);

static struct platform_driver sec_thermistor_driver = {
	.probe = sec_thermistor_probe,
	.driver = {
		.name = "sec-thermistor",
		.of_match_table = sec_thermistor_of_match,
	},
};
module_platform_driver(sec_thermistor_driver);

MODULE_DESCRIPTION("Board thermistors for Samsung's Android services");
MODULE_LICENSE("GPL");
