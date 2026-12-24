// SPDX-License-Identifier: GPL-2.0-only
/*
 * Will Semiconductor WL2864C camera PMIC: seven LDOs on I2C
 *
 * Register layout and start-up values are from Motorola's vendor driver:
 * Copyright (C) 2019 Motorola Mobility LLC, author ChengLong
 */

#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define WL2864C_CHIP_REV	0x00
#define WL2864C_CURRENT_LIMIT	0x01
#define WL2864C_DISCHARGE	0x02
#define WL2864C_LDO_VOUT(n)	(0x02 + (n))	/* LDO 1 to 7 */
#define WL2864C_LDO12_SEQ	0x0a
#define WL2864C_LDO34_SEQ	0x0b
#define WL2864C_LDO56_SEQ	0x0c
#define WL2864C_LDO7_SEQ	0x0d
#define WL2864C_LDO_EN		0x0e
#define WL2864C_SEQ_STATUS	0x0f

static const struct regmap_config wl2864c_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = WL2864C_SEQ_STATUS,
};

static const struct regulator_ops wl2864c_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

#define WL2864C_LDO(_n, _supply, _min) {			\
	.name = "ldo" #_n,					\
	.of_match = "ldo" #_n,					\
	.regulators_node = "regulators",			\
	.supply_name = _supply,					\
	.id = (_n) - 1,						\
	.ops = &wl2864c_ops,					\
	.type = REGULATOR_VOLTAGE,				\
	.owner = THIS_MODULE,					\
	.n_voltages = 256,					\
	.min_uV = _min,						\
	.uV_step = 12500,					\
	.vsel_reg = WL2864C_LDO_VOUT(_n),			\
	.vsel_mask = 0xff,					\
	.enable_reg = WL2864C_LDO_EN,				\
	.enable_mask = BIT((_n) - 1),				\
}

static const struct regulator_desc wl2864c_ldos[] = {
	WL2864C_LDO(1, "vin1", 600000),
	WL2864C_LDO(2, "vin1", 600000),
	WL2864C_LDO(3, "vin2", 1200000),
	WL2864C_LDO(4, "vin2", 1200000),
	WL2864C_LDO(5, "vin2", 1200000),
	WL2864C_LDO(6, "vin2", 1200000),
	WL2864C_LDO(7, "vin2", 1200000),
};

/* All outputs off first, then the vendor's limits and no automatic sequence. */
static const struct reg_sequence wl2864c_init[] = {
	{ WL2864C_LDO_EN, 0x00 },
	{ WL2864C_CURRENT_LIMIT, 0x40 },
	{ WL2864C_DISCHARGE, 0x00 },
	{ WL2864C_LDO12_SEQ, 0x00 },
	{ WL2864C_LDO34_SEQ, 0x00 },
	{ WL2864C_LDO56_SEQ, 0x00 },
	{ WL2864C_LDO7_SEQ, 0x00 },
	{ WL2864C_SEQ_STATUS, 0x00 },
};

static int wl2864c_probe(struct i2c_client *client)
{
	struct regulator_config config = { .dev = &client->dev };
	struct regulator_dev *rdev;
	struct regmap *regmap;
	unsigned int i, rev;
	int ret;

	regmap = devm_regmap_init_i2c(client, &wl2864c_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(&client->dev, PTR_ERR(regmap),
				     "failed to set up the register map\n");

	/* Vendor code knows no fixed value, so only require an answer. */
	ret = regmap_read(regmap, WL2864C_CHIP_REV, &rev);
	if (ret)
		return dev_err_probe(&client->dev, ret, "chip does not answer\n");
	dev_info(&client->dev, "chip revision 0x%02x\n", rev);

	ret = regmap_multi_reg_write(regmap, wl2864c_init,
				     ARRAY_SIZE(wl2864c_init));
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to initialise the chip\n");

	i2c_set_clientdata(client, regmap);
	config.regmap = regmap;

	for (i = 0; i < ARRAY_SIZE(wl2864c_ldos); i++) {
		rdev = devm_regulator_register(&client->dev, &wl2864c_ldos[i],
					       &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&client->dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     wl2864c_ldos[i].name);
	}

	return 0;
}

static void wl2864c_shutdown(struct i2c_client *client)
{
	regmap_write(i2c_get_clientdata(client), WL2864C_LDO_EN, 0);
}

static const struct of_device_id wl2864c_of_match[] = {
	{ .compatible = "willsemi,wl2864c" },
	{ }
};
MODULE_DEVICE_TABLE(of, wl2864c_of_match);

static struct i2c_driver wl2864c_driver = {
	.driver = {
		.name = "wl2864c-regulator",
		.of_match_table = wl2864c_of_match,
	},
	.probe = wl2864c_probe,
	.shutdown = wl2864c_shutdown,
};
module_i2c_driver(wl2864c_driver);

MODULE_DESCRIPTION("Will Semiconductor WL2864C regulator driver");
MODULE_LICENSE("GPL");
