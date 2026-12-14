// SPDX-License-Identifier: GPL-2.0-only
/*
 * Temporary probe helper for Unisoc wrapper sensor nodes
 * (sprd,sensor-main / sprd,sensor-sub). Powers the sensor through
 * the vendor DT supplies/GPIOs/clocks, reads candidate model-ID
 * registers and dumps the devices found by v2, logs everything,
 * then powers back down. Remove once the real sensor chips are
 * identified and proper drivers land.
 *
 * v2 findings (crcfix109 boot, 2026-12-14):
 * - sprd i2c driver ACK detection is unreliable: a write-probe
 *   to absent addr 0x77 returns success, so a bus scan "ACKs"
 *   everywhere. The signal is read DATA vs the per-pass stale
 *   buffer (passA 0x7e/0xff, passB/C 0x00), not the return code.
 * - Real devices (identical data across all passes/separators):
 *   main bus 0x0c reg8@0x00 = f2 30; main bus 0x50 reg8@0x00 =
 *   53 50, reg16@0x0300 = c83e; sub bus 0x23 reg16@0x300a = 8007
 *   ONLY with reset released-high (logical 1, passes A/C), absent
 *   with reset=0 (pass B) => reset released-high is correct for
 *   active-low RESETB parts. Clocks all correct rates.
 * - Wrapper addr 0x20 never responded non-uniformly: main sensor
 *   chip not yet found (powerdown polarity? wrong ID regs for
 *   its model?). pm_domain_attach_by_id returned -EEXIST (-17).
 *
 * v3: targeted register dumps at the v2 devices (16-bit and
 * 8-bit addressing + sequential read), scan-lite at classic
 * sensor addresses with ID-reg reads, and a powerdown=1 pass
 * (in case PWDN is active-low on the main sensor).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_domain.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>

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

/* Log a hex line from a byte buffer. */
static void sprd_probe_hex(struct sprd_probe *p, const char *label,
			   u8 addr, const u8 *buf, int len)
{
	char tmp[96];
	int i, off = 0;

	for (i = 0; i < len; i++)
		off += scnprintf(tmp + off, sizeof(tmp) - off, "%02x", buf[i]);
	dev_info(&p->client->dev, "%s addr=0x%02x dump=%s\n", label, addr, tmp);
}

/* Targeted dump at one found device: 8-bit regs, 16-bit regs, sequential. */
static void sprd_probe_dump(struct sprd_probe *p, u8 addr, const char *label)
{
	struct i2c_adapter *adap = p->client->adapter;
	u8 buf[32];
	int ret, i;

	/* 8-bit addressing: regs 0x00-0x0f, one byte each */
	for (i = 0; i < 16; i++) {
		ret = sprd_probe_read_at(adap, addr, i, false, buf, 1);
		dev_info(&p->client->dev, "%s addr=0x%02x reg8 0x%02x ret=%d val=0x%02x\n",
			 label, addr, i, ret, buf[0]);
	}
	/* 8-bit addressing: regs 0xf0-0xff (GC-style ID area) */
	for (i = 0xf0; i <= 0xff; i++) {
		ret = sprd_probe_read_at(adap, addr, i, false, buf, 1);
		dev_info(&p->client->dev, "%s addr=0x%02x reg8 0x%02x ret=%d val=0x%02x\n",
			 label, addr, i, ret, buf[0]);
	}
	/* 16-bit addressing: 0x3000-0x300f + 0x0000 (OV/IMX-style) */
	for (i = 0x3000; i <= 0x300f; i++) {
		ret = sprd_probe_read_at(adap, addr, i, true, buf, 2);
		dev_info(&p->client->dev, "%s addr=0x%02x reg16 0x%04x ret=%d val=%02x%02x\n",
			 label, addr, i, ret, buf[0], buf[1]);
	}
	ret = sprd_probe_read_at(adap, addr, 0x0000, true, buf, 2);
	dev_info(&p->client->dev, "%s addr=0x%02x reg16 0x0000 ret=%d val=%02x%02x\n",
		 label, addr, ret, buf[0], buf[1]);
	/* Sequential auto-inc test: reg8 0x00, read 16 bytes */
	memset(buf, 0, sizeof(buf));
	ret = sprd_probe_read_at(adap, addr, 0x00, false, buf, 16);
	dev_info(&p->client->dev, "%s addr=0x%02x seq16-from-reg8-00 ret=%d\n",
		 label, addr, ret);
	sprd_probe_hex(p, label, addr, buf, 16);
	/* Sequential from 16-bit 0x3000 */
	memset(buf, 0, sizeof(buf));
	ret = sprd_probe_read_at(adap, addr, 0x3000, true, buf, 16);
	dev_info(&p->client->dev, "%s addr=0x%02x seq16-from-reg16-3000 ret=%d\n",
		 label, addr, ret);
	sprd_probe_hex(p, label, addr, buf, 16);
}

/* Long sequential dump in 16B chunks from a start register.
 * 32B reads timed out (-110) at 0x20 on this controller and are
 * implicated in boot flakes; 16B is the v3-proven safe size.
 */
static void sprd_probe_seqdump(struct sprd_probe *p, u8 addr, u16 start,
			       bool reg16, int total, const char *label)
{
	struct i2c_adapter *adap = p->client->adapter;
	u8 buf[16];
	int off, ret;

	for (off = 0; off < total; off += 16) {
		int chunk = min(16, total - off);

		memset(buf, 0, sizeof(buf));
		ret = sprd_probe_read_at(adap, addr, start + off, reg16,
					 buf, chunk);
		dev_info(&p->client->dev,
			 "%s addr=0x%02x seqdump_start=0x%04x_off=%d ret=%d\n",
			 label, addr, start, off, ret);
		sprd_probe_hex(p, label, addr, buf, chunk);
	}
}

/* Lightweight check at a classic sensor address: 3 ID-style reads. */
static void sprd_probe_lite(struct sprd_probe *p, u8 addr, const char *label)
{
	struct i2c_adapter *adap = p->client->adapter;
	u8 b[2] = {0};
	int r1, r2, r3;

	r1 = sprd_probe_read_at(adap, addr, 0xf0, false, b, 2);
	dev_info(&p->client->dev, "%s addr=0x%02x reg8_f0=%02x%02x(ret %d)",
		 label, addr, b[0], b[1], r1);
	memset(b, 0, sizeof(b));
	r2 = sprd_probe_read_at(adap, addr, 0x300a, true, b, 2);
	dev_info(&p->client->dev, " reg16_300a=%02x%02x(ret %d)", b[0], b[1], r2);
	memset(b, 0, sizeof(b));
	r3 = sprd_probe_read_at(adap, addr, 0x00, false, b, 2);
	dev_info(&p->client->dev, " reg8_00=%02x%02x(ret %d)\n", b[0], b[1], r3);
}

static const u8 sprd_probe_lite_addrs[] = {
	0x10, 0x1a, 0x20, 0x21, 0x30, 0x31, 0x34, 0x36, 0x37, 0x3d,
	0x44, 0x5a, 0x6e,
};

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
	bool is_main;

	p = devm_kzalloc(&client->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->client = client;
	i2c_set_clientdata(client, p);
	is_main = (client->adapter->nr == 0);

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
				 "pm_domain_attach ret=%ld (continuing)\n",
				 PTR_ERR(p->pd_dev));
		p->pd_dev = NULL;
	}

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
	for (i = 0; i < ARRAY_SIZE(p->regs); i++) {
		if (p->regs[i])
			dev_info(&client->dev, "rail[%d] voltage=%d uV\n", i,
				 regulator_get_voltage(p->regs[i]));
	}
	usleep_range(2000, 3000);

	/* v6 (from /odm/etc/sensor_config.xml KL4 candidates):
	 * BACK slot0: gc13a0 / s5k3l6 / ov13b10 (EEPROM 0xa0=7bit 0x50)
	 * FRONT slot1: gc08a8 (OTP 0x24) / hi846_ff (OTP 0x46=7bit 0x23)
	 *              / ov08d10 (OTP 0xa0)
	 * Targeted ID reads with each candidate's correct regs/addrs,
	 * FIRST after a 200ms settle (v3 lite ran after dumps and its
	 * readings were FIFO-residue masked). One retry after +100ms
	 * for slow sensor startup. Minimal by design (journal 176/181).
	 */
	if (p->reset)
		gpiod_set_value_cansleep(p->reset, 1);
	msleep(200);
	{
		struct i2c_adapter *adap = client->adapter;
		u8 b[4];
		int t, r;

		for (t = 0; t < 2; t++) {
			char lbl[16];

			scnprintf(lbl, sizeof(lbl), "v6try%d", t + 1);
			if (is_main) {
				r = sprd_probe_read_at(adap, 0x36, 0x300a, true, b, 3);
				dev_info(&client->dev, "%s OV13B10? addr36 reg16_300a len3 ret=%d val=%02x%02x%02x (expect 560d42)\n", lbl, r, b[0], b[1], b[2]);
				r = sprd_probe_read_at(adap, 0x37, 0x300a, true, b, 3);
				dev_info(&client->dev, "%s OV13B10? addr37 reg16_300a len3 ret=%d val=%02x%02x%02x\n", lbl, r, b[0], b[1], b[2]);
				r = sprd_probe_read_at(adap, 0x36, 0x0000, true, b, 2);
				dev_info(&client->dev, "%s S5K? addr36 reg16_0000 len2 ret=%d val=%02x%02x\n", lbl, r, b[0], b[1]);
				r = sprd_probe_read_at(adap, 0x20, 0xf0, false, b, 2);
				dev_info(&client->dev, "%s GC? addr20 reg8_f0 len2 ret=%d val=%02x%02x\n", lbl, r, b[0], b[1]);
				r = sprd_probe_read_at(adap, 0x21, 0xf0, false, b, 2);
				dev_info(&client->dev, "%s GC? addr21 reg8_f0 len2 ret=%d val=%02x%02x\n", lbl, r, b[0], b[1]);
				r = sprd_probe_read_at(adap, 0x30, 0xf0, false, b, 2);
				dev_info(&client->dev, "%s GC? addr30 reg8_f0 len2 ret=%d val=%02x%02x\n", lbl, r, b[0], b[1]);
				r = sprd_probe_read_at(adap, 0x20, 0x00, false, b, 2);
				dev_info(&client->dev, "%s GC? addr20 reg8_00 len2 ret=%d val=%02x%02x\n", lbl, r, b[0], b[1]);
			} else {
				r = sprd_probe_read_at(adap, 0x20, 0x0f16, true, b, 2);
				dev_info(&client->dev, "%s HI846? addr20 reg16_0f16 len2 ret=%d val=%02x%02x (expect 4608)\n", lbl, r, b[0], b[1]);
				r = sprd_probe_read_at(adap, 0x20, 0x03f0, true, b, 2);
				dev_info(&client->dev, "%s GC08? addr20 reg16_03f0 len2 ret=%d val=%02x%02x\n", lbl, r, b[0], b[1]);
				r = sprd_probe_read_at(adap, 0x20, 0x00, false, b, 2);
				dev_info(&client->dev, "%s OV08D10? addr20 reg8_00 len2 ret=%d val=%02x%02x (expect 5608)\n", lbl, r, b[0], b[1]);
				r = sprd_probe_read_at(adap, 0x36, 0x300a, true, b, 3);
				dev_info(&client->dev, "%s OV? addr36 reg16_300a len3 ret=%d val=%02x%02x%02x\n", lbl, r, b[0], b[1], b[2]);
			}
			msleep(100);
		}
	}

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
MODULE_DESCRIPTION("Temporary Unisoc sensor ID probe helper v6 (KL4 candidate ID reads)");
MODULE_LICENSE("GPL");
