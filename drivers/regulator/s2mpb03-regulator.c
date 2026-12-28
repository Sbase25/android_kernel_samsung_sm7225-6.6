// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MPB03: seven linear regulators for the cameras of a phone
 */
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define S2MPB03_LDO1_CTRL	0x03	/* one register for each regulator */
#define   LDO_VSEL		GENMASK(5, 0)
#define   LDO_ENABLE		BIT(7)

static const struct regulator_ops s2mpb03_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.is_enabled = regulator_is_enabled_regmap,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
};

#define S2MPB03_LDO(_num, _min, _step) {				\
	.name = "s2mpb03-ldo" #_num,					\
	.of_match = "s2mpb03-ldo" #_num,				\
	.regulators_node = "regulators",				\
	.id = _num - 1,							\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.ops = &s2mpb03_ops,						\
	.min_uV = _min,							\
	.uV_step = _step,						\
	.n_voltages = LDO_VSEL + 1,					\
	.vsel_reg = S2MPB03_LDO1_CTRL + _num - 1,			\
	.vsel_mask = LDO_VSEL,						\
	.enable_reg = S2MPB03_LDO1_CTRL + _num - 1,			\
	.enable_mask = LDO_ENABLE,					\
	.enable_time = 150,						\
	.ramp_delay = 12000,						\
}

static const struct regulator_desc s2mpb03_ldos[] = {
	S2MPB03_LDO(1, 700000, 12500),
	S2MPB03_LDO(2, 700000, 12500),
	S2MPB03_LDO(3, 700000, 25000),
	S2MPB03_LDO(4, 700000, 12500),
	S2MPB03_LDO(5, 1800000, 25000),
	S2MPB03_LDO(6, 1800000, 25000),
	S2MPB03_LDO(7, 1800000, 25000),
};

static const struct regmap_config s2mpb03_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0b,
};

static int s2mpb03_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { .dev = dev };
	struct regulator_dev *rdev;
	struct regmap *regmap;
	unsigned int id;
	int ret, i;

	regmap = devm_regmap_init_i2c(client, &s2mpb03_regmap);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = regmap_read(regmap, 0, &id);
	if (ret)
		return dev_err_probe(dev, ret, "the chip does not answer\n");
	dev_dbg(dev, "revision %#x\n", id);

	config.regmap = regmap;
	for (i = 0; i < ARRAY_SIZE(s2mpb03_ldos); i++) {
		rdev = devm_regulator_register(dev, &s2mpb03_ldos[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "cannot register %s\n",
					     s2mpb03_ldos[i].name);
	}

	return 0;
}

static const struct of_device_id s2mpb03_of_match[] = {
	{ .compatible = "samsung,s2mpb03pmic" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpb03_of_match);

static struct i2c_driver s2mpb03_driver = {
	.driver = {
		.name = "s2mpb03",
		.of_match_table = s2mpb03_of_match,
	},
	.probe = s2mpb03_probe,
};
module_i2c_driver(s2mpb03_driver);

MODULE_DESCRIPTION("Samsung S2MPB03 regulator driver");
MODULE_LICENSE("GPL");
