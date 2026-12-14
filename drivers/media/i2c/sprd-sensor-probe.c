// SPDX-License-Identifier: GPL-2.0-only
/*
 * Temporary probe helper for Unisoc wrapper sensor nodes
 * (sprd,sensor-main / sprd,sensor-sub). Powers the sensor through
 * the vendor DT supplies/GPIOs/clocks, then explores: both reset
 * polarities, a powered I2C bus scan for ACKing addresses, and
 * candidate model-ID registers at the wrapper address, with
 * stale-read controls. Logs everything, then powers back down.
 * Remove once the real sensor chips are identified.
 *
 * v2 (crcfix108 prep): v1 read uniform stale values (main 0x7f,
 * sub 0xff) with reset released to logical 0 only. Typical
 * RESETB pins are active-low, so logical 0 may have held the
 * chips in reset. v2 tries both final reset states plus a
 * power-down cycle, scans 0x08-0x77 for ACKs (wrapper addr in
 * stock DTBO is a bus descriptor, real chip may sit elsewhere;
 * dtbo_0 sub reg=0x5a vs dtbo_10 reg=0x20), and logs clock rates.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_domain.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

struct sprd_probe {
	struct i2c_client *client;
	struct regulator *regs[4];
	struct gpio_desc *reset;
	struct gpio_desc *powerdown;
	struct clk_bulk_data *clks;
	int nclks;
	bool clks_on;
	struct device *pd_dev;
};

static const char *const sprd_probe_supplies[] = {
	"vddio", "vddcama", "vddcamd", "vddcammot",
};

/* Repeated-start read: write reg addr (reglen bytes), read len bytes. */
static int sprd_probe_raw_read(struct i2c_adapter *adap, u8 addr,
			       const u8 *reg, int reglen,
			       u8 *buf, int len)
{
	struct i2c_msg msgs[2];
	int ret;

	msgs[0].addr = addr;
	msgs[0].flags = 0;
	msgs[0].len = reglen;
	msgs[0].buf = (u8 *)reg;
	msgs[1].addr = addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = buf;
	ret = i2c_transfer(adap, msgs, 2);
	return ret < 0 ? ret : 0;
}

static int sprd_probe_read_at(struct i2c_adapter *adap, u8 addr,
			      u16 reg, bool reg16, u8 *buf, int len)
{
	u8 r8[2];
	int reglen;

	if (reg16) {
		r8[0] = reg >> 8;
		r8[1] = reg & 0xff;
		reglen = 2;
	} else {
		r8[0] = reg & 0xff;
		reglen = 1;
	}
	return sprd_probe_raw_read(adap, addr, r8, reglen, buf, len);
}

/* ACK-probe + ID-candidate reads at one address. */
static void sprd_probe_addr(struct sprd_probe *p, u8 addr, const char *label)
{
	struct i2c_adapter *adap = p->client->adapter;
	u8 reg = 0x00, b00[2] = {0}, b00b[2] = {0}, b300a[2] = {0};
	u8 b0300[2] = {0}, b30[2] = {0};
	struct i2c_msg m;
	int ret, r00, r00b, r300a, r0300, r30;

	m.addr = addr;
	m.flags = 0;
	m.len = 1;
	m.buf = &reg;
	ret = i2c_transfer(adap, &m, 1);
	if (ret < 0)
		return; /* NAK: nothing here */

	r00 = sprd_probe_read_at(adap, addr, 0x00, false, b00, 2);
	r00b = sprd_probe_read_at(adap, addr, 0x00, false, b00b, 2);
	r300a = sprd_probe_read_at(adap, addr, 0x300a, true, b300a, 2);
	r0300 = sprd_probe_read_at(adap, addr, 0x0300, true, b0300, 2);
	r30 = sprd_probe_read_at(adap, addr, 0x30, false, b30, 2);
	dev_info(&p->client->dev,
		 "%s ACK addr=0x%02x reg00=%02x%02x/%02x%02x(reg00 ret %d/%d) reg16_300a=%02x%02x(ret %d) reg16_0300=%02x%02x(ret %d) reg30=%02x%02x(ret %d)\n",
		 label, addr, b00[0], b00[1], b00b[0], b00b[1], r00, r00b,
		 b300a[0], b300a[1], r300a, b0300[0], b0300[1], r0300,
		 b30[0], b30[1], r30);
}

/* Stale-buffer control: read at a (presumably) absent address. */
static void sprd_probe_stale_control(struct sprd_probe *p, const char *label)
{
	u8 buf[2] = {0};
	struct i2c_adapter *adap = p->client->adapter;
	int ret = sprd_probe_read_at(adap, 0x77, 0x00, false, buf, 2);

	dev_info(&p->client->dev,
		 "%s STALE-CONTROL absent-addr 0x77 ret=%d val=%02x%02x\n",
		 label, ret, buf[0], buf[1]);
}

static void sprd_probe_scan(struct sprd_probe *p, const char *label)
{
	int addr;

	dev_info(&p->client->dev, "%s powered bus scan 0x08-0x77\n", label);
	for (addr = 0x08; addr <= 0x77; addr++)
		sprd_probe_addr(p, addr, label);
}

static void sprd_probe_idreads(struct sprd_probe *p, const char *label)
{
	struct i2c_client *client = p->client;
	u8 regs_to_read[] = { 0x00, 0x01, 0x02, 0x03, 0xf0, 0xf1, 0xf2,
			      0x30, 0x31 };
	int i;

	for (i = 0; i < ARRAY_SIZE(regs_to_read); i++) {
		int v = i2c_smbus_read_byte_data(client, regs_to_read[i]);

		dev_info(&client->dev, "%s reg 0x%02x ret_val=%d (0x%02x)\n",
			 label, regs_to_read[i], v, v < 0 ? 0 : v);
	}
}

static void sprd_probe_power_down(struct sprd_probe *p)
{
	int i;

	if (p->clks_on) {
		clk_bulk_disable_unprepare(p->nclks, p->clks);
		p->clks_on = false;
	}
	if (p->pd_dev) {
		dev_pm_domain_detach(p->pd_dev, true);
		p->pd_dev = NULL;
	}
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 0);
	if (p->powerdown)
		gpiod_set_value_cansleep(p->powerdown, 1);
	for (i = 0; i < ARRAY_SIZE(p->regs); i++) {
		if (p->regs[i])
			regulator_disable(p->regs[i]);
	}
}

static int sprd_probe_probe(struct i2c_client *client)
{
	struct sprd_probe *p;
	int ret, i;

	p = devm_kzalloc(&client->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->client = client;
	i2c_set_clientdata(client, p);

	for (i = 0; i < ARRAY_SIZE(sprd_probe_supplies); i++) {
		p->regs[i] = devm_regulator_get_optional(&client->dev,
							 sprd_probe_supplies[i]);
		if (IS_ERR(p->regs[i])) {
			if (PTR_ERR(p->regs[i]) == -ENODEV)
				p->regs[i] = NULL;
			else
				return dev_err_probe(&client->dev,
						     PTR_ERR(p->regs[i]),
						     "get regulator %s",
						     sprd_probe_supplies[i]);
		}
	}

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

	p->pd_dev = dev_pm_domain_attach_by_id(&client->dev, 0);
	if (IS_ERR(p->pd_dev)) {
		if (PTR_ERR(p->pd_dev) != -ENODEV)
			dev_warn(&client->dev,
				 "pm_domain_attach ret=%ld (continuing; clock providers carry mm domain)\n",
				 PTR_ERR(p->pd_dev));
		p->pd_dev = NULL;
	} else {
		dev_info(&client->dev, "power domain attached\n");
	}

	/* Vendor order: rails on, powerdown off, reset asserted,
	 * clocks on, then reset-state passes below.
	 */
	for (i = 0; i < ARRAY_SIZE(p->regs); i++) {
		if (!p->regs[i])
			continue;
		ret = regulator_enable(p->regs[i]);
		if (ret) {
			dev_err_probe(&client->dev, ret,
				      "enable regulator %d", i);
			goto err_power;
		}
	}
	if (p->powerdown)
		gpiod_set_value_cansleep(p->powerdown, 0);
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 0);
	ret = clk_bulk_prepare_enable(p->nclks, p->clks);
	if (ret) {
		dev_err_probe(&client->dev, ret, "clk_bulk_prepare_enable");
		goto err_power;
	}
	p->clks_on = true;
	for (i = 0; i < p->nclks; i++)
		dev_info(&client->dev, "clk[%d] rate=%lu\n", i,
			 clk_get_rate(p->clks[i].clk));
	usleep_range(2000, 3000);

	/* Pass A: reset released to logical 1 (physical high;
	 * released state for active-low RESETB parts).
	 */
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 1);
	msleep(10);
	dev_info(&client->dev, "v2 passA reset=1\n");
	sprd_probe_stale_control(p, "passA");
	sprd_probe_idreads(p, "passA");
	sprd_probe_scan(p, "passA");

	/* Pass B: reset to logical 0 (v1 behaviour, kept as control).
	 */
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 0);
	msleep(10);
	dev_info(&client->dev, "v2 passB reset=0\n");
	sprd_probe_stale_control(p, "passB");
	sprd_probe_idreads(p, "passB");
	sprd_probe_scan(p, "passB");

	/* Pass C: power-down cycle, reset pulse ending released-high.
	 */
	if (p->powerdown)
		gpiod_set_value_cansleep(p->powerdown, 1);
	msleep(5);
	if (p->powerdown)
		gpiod_set_value_cansleep(p->powerdown, 0);
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 0);
	msleep(5);
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 1);
	msleep(10);
	dev_info(&client->dev, "v2 passC pd-cycle reset=1\n");
	sprd_probe_stale_control(p, "passC");
	sprd_probe_idreads(p, "passC");
	sprd_probe_scan(p, "passC");

	sprd_probe_power_down(p);
	return 0;

err_power:
	sprd_probe_power_down(p);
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
MODULE_DESCRIPTION("Temporary Unisoc sensor ID probe helper v2");
MODULE_LICENSE("GPL");
