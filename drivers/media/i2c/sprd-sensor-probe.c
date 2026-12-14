// SPDX-License-Identifier: GPL-2.0-only
/*
 * Temporary probe helper for Unisoc wrapper sensor nodes
 * (sprd,sensor-main / sprd,sensor-sub). Powers the sensor through
 * the vendor DT supplies/GPIOs/clocks, reads candidate model-ID
 * registers at the wrapper address with sprd-I2C stale-read
 * controls, logs everything, then powers back down. Remove once
 * the real sensor chips are identified and proper drivers land.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

struct sprd_probe {
	struct i2c_client *client;
	struct regulator *vddio;
	struct regulator *vddcama;
	struct regulator *vddcamd;
	struct regulator *vddcammot;
	struct gpio_desc *reset;
	struct gpio_desc *powerdown;
	struct clk_bulk_data *clks;
	int nclks;
};

static const char *const sprd_probe_supplies[] = {
	"vddio", "vddcama", "vddcamd", "vddcammot",
};

static int sprd_probe_read8(struct i2c_client *client, u8 reg)
{
	return i2c_smbus_read_byte_data(client, reg);
}

static int sprd_probe_probe(struct i2c_client *client)
{
	struct sprd_probe *p;
	struct regulator *regs[4];
	int ret;
	int i;
	u8 regs_to_read[] = { 0x00, 0x01, 0x02, 0x03, 0xf0, 0xf1, 0xf2,
			      0x3000 >> 8, 0x30, 0x31 };

	p = devm_kzalloc(&client->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->client = client;
	i2c_set_clientdata(client, p);

	for (i = 0; i < ARRAY_SIZE(sprd_probe_supplies); i++) {
		regs[i] = devm_regulator_get_optional(&client->dev,
						      sprd_probe_supplies[i]);
		if (IS_ERR(regs[i])) {
			if (PTR_ERR(regs[i]) == -ENODEV)
				regs[i] = NULL;
			else
				return dev_err_probe(&client->dev,
						     PTR_ERR(regs[i]),
						     "get regulator %s",
						     sprd_probe_supplies[i]);
		}
	}
	p->vddio = regs[0];
	p->vddcama = regs[1];
	p->vddcamd = regs[2];
	p->vddcammot = regs[3];

	p->reset = devm_gpiod_get_optional(&client->dev, "reset",
					   GPIOD_OUT_HIGH);
	if (IS_ERR(p->reset))
		return dev_err_probe(&client->dev, PTR_ERR(p->reset),
				     "get reset gpio");
	p->powerdown = devm_gpiod_get_optional(&client->dev, "power-down",
					       GPIOD_OUT_HIGH);
	if (IS_ERR(p->powerdown))
		return dev_err_probe(&client->dev, PTR_ERR(p->powerdown),
				     "get power-down gpio");

	p->nclks = devm_clk_bulk_get_all(&client->dev, &p->clks);
	if (p->nclks < 0)
		return dev_err_probe(&client->dev, p->nclks, "get clocks");

	/* Vendor order: rails on, powerdown off, reset asserted,
	 * clocks on, reset released, settle.
	 */
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (!regs[i])
			continue;
		ret = regulator_enable(regs[i]);
		if (ret)
			return dev_err_probe(&client->dev, ret,
					     "enable regulator %d", i);
	}
	if (p->powerdown)
		gpiod_set_value_cansleep(p->powerdown, 0);
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 1);
	ret = clk_bulk_prepare_enable(p->nclks, p->clks);
	if (ret)
		goto err_power;
	usleep_range(2000, 3000);
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 0);
	usleep_range(5000, 8000);

	dev_info(&client->dev, "powered, reading ID candidate regs\n");
	for (i = 0; i < ARRAY_SIZE(regs_to_read); i++) {
		int v = sprd_probe_read8(client, regs_to_read[i]);

		dev_info(&client->dev, "reg 0x%02x = %d (0x%02x)\n",
			 regs_to_read[i], v, v < 0 ? 0 : v);
	}
	/* 16-bit candidates as commonly used by GC/IMX/OV sensors */
	{
		u8 buf[2];
		struct i2c_msg msgs[2];
		u8 reg8a = 0x00;
		u8 reg16a = 0x30;
		u8 reg16b = 0x03;

		msgs[0].addr = client->addr;
		msgs[0].flags = 0;
		msgs[0].len = 2;
		msgs[0].buf = (u8 *)&reg16a;
		msgs[1].addr = client->addr;
		msgs[1].flags = I2C_M_RD;
		msgs[1].len = 2;
		msgs[1].buf = buf;
		ret = i2c_transfer(client->adapter, msgs, 2);
		dev_info(&client->dev, "reg16 0x3000 read ret=%d val=0x%02x%02x\n",
			 ret, buf[0], buf[1]);

		msgs[0].buf = &reg16b;
		ret = i2c_transfer(client->adapter, msgs, 2);
		dev_info(&client->dev, "reg16 0x0300 read ret=%d val=0x%02x%02x\n",
			 ret, buf[0], buf[1]);

		msgs[0].len = 1;
		msgs[0].buf = &reg8a;
		msgs[1].len = 2;
		ret = i2c_transfer(client->adapter, msgs, 2);
		dev_info(&client->dev, "reg8 0x00 x2 ret=%d val=0x%02x%02x\n",
			 ret, buf[0], buf[1]);
	}

	clk_bulk_disable_unprepare(p->nclks, p->clks);
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 1);
	if (p->powerdown)
		gpiod_set_value_cansleep(p->powerdown, 1);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (regs[i])
			regulator_disable(regs[i]);
	}
	return 0;

err_power:
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 1);
	if (p->powerdown)
		gpiod_set_value_cansleep(p->powerdown, 1);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (regs[i])
			regulator_disable(regs[i]);
	}
	return ret;
}

static void sprd_probe_remove(struct i2c_client *client)
{
}

static const struct of_device_id sprd_probe_of_match[] = {
	{ .compatible = "sprd,sensor-main" },
	{ .compatible = "sprd,sensor-sub" },
	{ .compatible = "sprd,sensor-main2" },
	{ .compatible = "sprd,sensor-sub2" },
	{ .compatible = "sprd,sensor-main3" },
	{ .compatible = "sprd,sensor-sub3" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_probe_of_match);

static const struct i2c_device_id sprd_probe_id[] = {
	{ "sprd-sensor-probe", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sprd_probe_id);

static struct i2c_driver sprd_probe_driver = {
	.driver = {
		.name = "sprd-sensor-probe",
		.of_match_table = sprd_probe_of_match,
	},
	.probe = sprd_probe_probe,
	.remove = sprd_probe_remove,
	.id_table = sprd_probe_id,
};
module_i2c_driver(sprd_probe_driver);

MODULE_AUTHOR("KL4 Project");
MODULE_DESCRIPTION("Temporary Unisoc sensor ID probe helper");
MODULE_LICENSE("GPL");
