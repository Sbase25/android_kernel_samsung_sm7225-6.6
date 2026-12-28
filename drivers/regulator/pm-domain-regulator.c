// SPDX-License-Identifier: GPL-2.0-only
/*
 * A power domain as a regulator
 *
 * The camera and video drivers of the Samsung Galaxy A52 5G switch the power of
 * their blocks with a regulator, while the clock controllers offer a power
 * domain for it. There is one device for each domain, so that the driver core
 * attaches the domain to it.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>

static int pd_regulator_enable(struct regulator_dev *rdev)
{
	return pm_runtime_resume_and_get(rdev_get_dev(rdev)->parent);
}

static int pd_regulator_disable(struct regulator_dev *rdev)
{
	pm_runtime_put_sync(rdev_get_dev(rdev)->parent);
	return 0;
}

static int pd_regulator_is_enabled(struct regulator_dev *rdev)
{
	return pm_runtime_active(rdev_get_dev(rdev)->parent);
}

static const struct regulator_ops pd_regulator_ops = {
	.enable = pd_regulator_enable,
	.disable = pd_regulator_disable,
	.is_enabled = pd_regulator_is_enabled,
};

static void pd_regulator_pm_disable(void *dev)
{
	pm_runtime_disable(dev);
}

static int pd_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = { .dev = dev, .of_node = dev->of_node };
	struct regulator_desc *desc;
	struct regulator_dev *rdev;
	int ret;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -EPROBE_DEFER, "no power domain\n");

	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;

	desc->name = devm_kstrdup(dev, dev_name(dev), GFP_KERNEL);
	if (!desc->name)
		return -ENOMEM;
	desc->type = REGULATOR_VOLTAGE;
	desc->owner = THIS_MODULE;
	desc->ops = &pd_regulator_ops;

	config.init_data = of_get_regulator_init_data(dev, dev->of_node, desc);
	if (!config.init_data)
		return -ENOMEM;

	pm_runtime_enable(dev);
	ret = devm_add_action_or_reset(dev, pd_regulator_pm_disable, dev);
	if (ret)
		return ret;

	rdev = devm_regulator_register(dev, desc, &config);

	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id pd_regulator_match[] = {
	{ .compatible = "samsung,a52-gdsc-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(of, pd_regulator_match);

static struct platform_driver pd_regulator_driver = {
	.probe = pd_regulator_probe,
	.driver = {
		.name = "pm-domain-regulator",
		.of_match_table = pd_regulator_match,
	},
};
module_platform_driver(pd_regulator_driver);

MODULE_DESCRIPTION("Power domain as a regulator");
MODULE_LICENSE("GPL");
