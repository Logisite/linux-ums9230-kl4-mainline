// SPDX-License-Identifier: GPL-2.0-only
/*
 * OCP81375 dual LED flash driver.
 *
 * The OCP81375 (Orient-Chip) is a synchronous boost flash LED driver
 * with two independent current sources. This driver exposes both
 * channels as led-class-flash devices with torch and flash modes:
 *
 *   torch: 128 levels, I = (code + 1) * 3.9mA   (3.9mA .. 499.2mA)
 *   flash: 128 levels, I = (code + 1) * 15.63mA (15.63mA .. 2A)
 *
 * Flash timeout codes (TIMING_CONFIG low nibble), measured on KL4
 * hardware: codes 0-9 step 40ms (40ms .. 400ms), codes 10-15 step
 * 200ms (600ms .. 1600ms).
 *
 * Register layout, scaling and the initialization sequence
 * (ENABLE=0, BOOST_CONFIG=0x09, TIMING_CONFIG=0x1f) follow the
 * OCP81375 datasheet (rev 1.3) and vendor (MediaTek) drivers for the
 * OCP81373/OCP81375 family. On KL4, LED1 is the rear flash LED and
 * LED2 is the front flash LED (both verified by lighting tests).
 */

#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/led-class-flash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <media/v4l2-flash-led-class.h>

#define OCP81375_REG_ENABLE	0x01
#define OCP81375_REG_IVFM	0x02
#define OCP81375_REG_FLASH_LED1	0x03
#define OCP81375_REG_FLASH_LED2	0x04
#define OCP81375_REG_TORCH_LED1	0x05
#define OCP81375_REG_TORCH_LED2	0x06
#define OCP81375_REG_BOOST_CFG	0x07
#define OCP81375_REG_TIMING_CFG	0x08
#define OCP81375_REG_TEMP	0x09
#define OCP81375_REG_FLAG1	0x0a
#define OCP81375_REG_FLAG2	0x0b
#define OCP81375_REG_DEVICE_ID	0x0c
#define OCP81375_REG_LAST_FLASH	0x0d

#define OCP81375_DEVICE_ID	0x3a
#define OCP81375_NUM_LEDS	2

/* ENABLE register bits */
#define OCP81375_ENABLE_MASK	0x0f
#define OCP81375_MODE_TORCH	0x08
#define OCP81375_MODE_FLASH	0x0c
#define OCP81375_LED_EN(ch)	BIT(ch)
#define OCP81375_TORCH_SET(ch)	(OCP81375_MODE_TORCH | OCP81375_LED_EN(ch))
#define OCP81375_FLASH_SET(ch)	(OCP81375_MODE_FLASH | OCP81375_LED_EN(ch))

#define OCP81375_BRIGHTNESS_MASK	0x7f

/* FLAG1 register bits (timeout confirmed on KL4; short bits per
 * OCP81373-family vendor drivers, LED2 bit assumed symmetric).
 */
#define OCP81375_FLAG1_TIMEOUT		BIT(0)
#define OCP81375_FLAG1_THERMAL		BIT(2)
#define OCP81375_FLAG1_SHORT(ch)	BIT(5 + (ch))

/* TIMING_CONFIG: flash timeout code in low nibble */
#define OCP81375_TIMEOUT_MASK	0x0f
#define OCP81375_TIMEOUT_MAX_CODE	15

#define OCP81375_INIT_BOOST_CFG		0x09
#define OCP81375_INIT_TIMING_CFG	0x1f

#define OCP81375_ITORCH_MINUA	3900
#define OCP81375_ITORCH_MAXUA	499200
#define OCP81375_ITORCH_STPUA	3900

#define OCP81375_IFLASH_MINUA	15630
#define OCP81375_IFLASH_MAXUA	2000000
#define OCP81375_IFLASH_STPUA	15630

#define OCP81375_FLASHTO_MINUS	40000
#define OCP81375_FLASHTO_MAXUS	1600000
#define OCP81375_FLASHTO_STPUS	40000

struct ocp81375_priv;

struct ocp81375_chip {
	struct regmap *regmap;
	struct mutex lock;
	struct ocp81375_priv *privs[OCP81375_NUM_LEDS];
};

struct ocp81375_priv {
	struct device *dev;
	struct ocp81375_chip *chip;
	int ch;
	struct led_classdev_flash flash;
	struct v4l2_flash *v4l2_flash;
};

static unsigned int ocp81375_flash_reg(int ch)
{
	return OCP81375_REG_FLASH_LED1 + ch;
}

static unsigned int ocp81375_torch_reg(int ch)
{
	return OCP81375_REG_TORCH_LED1 + ch;
}

/* Caller must hold chip->lock. */
static int ocp81375_enable_on(struct ocp81375_priv *priv, unsigned int mode)
{
	unsigned int val;
	int ret;

	ret = regmap_read(priv->chip->regmap, OCP81375_REG_ENABLE, &val);
	if (ret)
		return ret;

	val = (val & (OCP81375_LED_EN(0) | OCP81375_LED_EN(1))) |
	      mode | OCP81375_LED_EN(priv->ch);

	return regmap_update_bits(priv->chip->regmap, OCP81375_REG_ENABLE,
				  OCP81375_ENABLE_MASK, val);
}

/* Caller must hold chip->lock. */
static int ocp81375_enable_off(struct ocp81375_priv *priv)
{
	unsigned int val;
	int ret;

	ret = regmap_read(priv->chip->regmap, OCP81375_REG_ENABLE, &val);
	if (ret)
		return ret;

	val &= ~OCP81375_LED_EN(priv->ch);
	if (!(val & (OCP81375_LED_EN(0) | OCP81375_LED_EN(1))))
		val &= ~OCP81375_ENABLE_MASK;

	return regmap_update_bits(priv->chip->regmap, OCP81375_REG_ENABLE,
				  OCP81375_ENABLE_MASK, val);
}

static int ocp81375_torch_brightness_set(struct led_classdev *lcdev,
					 enum led_brightness level)
{
	struct ocp81375_priv *priv =
		container_of(lcdev, struct ocp81375_priv, flash.led_cdev);
	int ret;

	mutex_lock(&priv->chip->lock);

	if (level != LED_OFF) {
		ret = regmap_update_bits(priv->chip->regmap,
					 ocp81375_torch_reg(priv->ch),
					 OCP81375_BRIGHTNESS_MASK, level - 1);
		if (!ret)
			ret = ocp81375_enable_on(priv, OCP81375_MODE_TORCH);
	} else {
		ret = ocp81375_enable_off(priv);
	}

	mutex_unlock(&priv->chip->lock);
	return ret;
}

static enum led_brightness ocp81375_torch_brightness_get(
						struct led_classdev *lcdev)
{
	struct ocp81375_priv *priv =
		container_of(lcdev, struct ocp81375_priv, flash.led_cdev);
	struct ocp81375_chip *chip = priv->chip;
	unsigned int val;
	int ret;

	mutex_lock(&chip->lock);

	ret = regmap_read(chip->regmap, OCP81375_REG_ENABLE, &val);
	if (ret || (val & OCP81375_ENABLE_MASK) != OCP81375_TORCH_SET(priv->ch)) {
		ret = LED_OFF;
		goto unlock;
	}

	ret = regmap_read(chip->regmap, ocp81375_torch_reg(priv->ch), &val);
	if (ret) {
		ret = LED_OFF;
		goto unlock;
	}

	ret = (val & OCP81375_BRIGHTNESS_MASK) + 1;

unlock:
	mutex_unlock(&chip->lock);
	return ret;
}

static int ocp81375_flash_brightness_set(struct led_classdev_flash *fled_cdev,
					 u32 brightness)
{
	struct ocp81375_priv *priv =
		container_of(fled_cdev, struct ocp81375_priv, flash);
	struct led_flash_setting *s = &fled_cdev->brightness;
	u32 val = (brightness - s->min) / s->step;
	int ret;

	mutex_lock(&priv->chip->lock);
	ret = regmap_update_bits(priv->chip->regmap,
				 ocp81375_flash_reg(priv->ch),
				 OCP81375_BRIGHTNESS_MASK, val);
	mutex_unlock(&priv->chip->lock);

	return ret;
}

static int ocp81375_flash_strobe_set(struct led_classdev_flash *fled_cdev,
				     bool state)
{
	struct ocp81375_priv *priv =
		container_of(fled_cdev, struct ocp81375_priv, flash);
	int ret;

	mutex_lock(&priv->chip->lock);
	if (state)
		ret = ocp81375_enable_on(priv, OCP81375_MODE_FLASH);
	else
		ret = ocp81375_enable_off(priv);
	mutex_unlock(&priv->chip->lock);

	return ret;
}

static int ocp81375_flash_strobe_get(struct led_classdev_flash *fled_cdev,
				     bool *state)
{
	struct ocp81375_priv *priv =
		container_of(fled_cdev, struct ocp81375_priv, flash);
	struct ocp81375_chip *chip = priv->chip;
	unsigned int val;
	int ret;

	mutex_lock(&chip->lock);
	ret = regmap_read(chip->regmap, OCP81375_REG_ENABLE, &val);
	mutex_unlock(&chip->lock);
	if (ret)
		return ret;

	/* Mode bits are auto-cleared by the chip on flash timeout. */
	*state = (val & OCP81375_ENABLE_MASK) == OCP81375_FLASH_SET(priv->ch);
	return 0;
}

static int ocp81375_flash_timeout_set(struct led_classdev_flash *fled_cdev,
				      u32 timeout)
{
	struct ocp81375_priv *priv =
		container_of(fled_cdev, struct ocp81375_priv, flash);
	struct led_flash_setting *s = &fled_cdev->timeout;
	u32 val = (timeout - s->min) / s->step;
	int ret;

	/*
	 * The setting grid is 40ms steps, but the hardware code table
	 * is 40ms steps for codes 0-9 and 200ms steps for codes
	 * 10-15 (600ms..1600ms). Requests above the code-15 duration
	 * clamp to code 15.
	 */
	val = min(val, (u32)OCP81375_TIMEOUT_MAX_CODE);

	mutex_lock(&priv->chip->lock);
	ret = regmap_update_bits(priv->chip->regmap, OCP81375_REG_TIMING_CFG,
				 OCP81375_TIMEOUT_MASK, val);
	mutex_unlock(&priv->chip->lock);

	return ret;
}

static int ocp81375_fault_get(struct led_classdev_flash *fled_cdev, u32 *fault)
{
	struct ocp81375_priv *priv =
		container_of(fled_cdev, struct ocp81375_priv, flash);
	struct ocp81375_chip *chip = priv->chip;
	unsigned int val;
	u32 led_faults = 0;
	int ret;

	mutex_lock(&chip->lock);
	ret = regmap_read(chip->regmap, OCP81375_REG_FLAG1, &val);
	mutex_unlock(&chip->lock);
	if (ret)
		return ret;

	if (val & OCP81375_FLAG1_TIMEOUT)
		led_faults |= LED_FAULT_TIMEOUT;
	if (val & OCP81375_FLAG1_THERMAL)
		led_faults |= LED_FAULT_OVER_TEMPERATURE;
	if (val & OCP81375_FLAG1_SHORT(priv->ch))
		led_faults |= LED_FAULT_SHORT_CIRCUIT;

	*fault = led_faults;
	return 0;
}

static const struct led_flash_ops ocp81375_flash_ops = {
	.flash_brightness_set = ocp81375_flash_brightness_set,
	.strobe_set = ocp81375_flash_strobe_set,
	.strobe_get = ocp81375_flash_strobe_get,
	.timeout_set = ocp81375_flash_timeout_set,
	.fault_get = ocp81375_fault_get,
};

static const struct regmap_config ocp81375_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = OCP81375_REG_LAST_FLASH,
};

#if IS_ENABLED(CONFIG_V4L2_FLASH_LED_CLASS)
static void ocp81375_init_v4l2_config(struct ocp81375_priv *priv,
				     struct v4l2_flash_config *config)
{
	struct led_classdev_flash *flash = &priv->flash;
	struct led_classdev *lcdev = &flash->led_cdev;
	struct led_flash_setting *s;

	strscpy(config->dev_name, lcdev->dev->kobj.name,
		sizeof(config->dev_name));

	s = &config->intensity;
	s->min = OCP81375_ITORCH_MINUA;
	s->step = OCP81375_ITORCH_STPUA;
	s->max = s->val = s->min + (lcdev->max_brightness - 1) * s->step;

	config->flash_faults = LED_FAULT_OVER_TEMPERATURE |
			       LED_FAULT_SHORT_CIRCUIT |
			       LED_FAULT_TIMEOUT;
}
#else
static void ocp81375_init_v4l2_config(struct ocp81375_priv *priv,
				     struct v4l2_flash_config *config)
{
}
#endif

static void ocp81375_init_flash_properties(struct ocp81375_priv *priv,
					   struct fwnode_handle *child)
{
	struct led_classdev_flash *flash = &priv->flash;
	struct led_classdev *lcdev = &flash->led_cdev;
	struct led_flash_setting *s;
	u32 val;
	int ret;

	ret = fwnode_property_read_u32(child, "led-max-microamp", &val);
	if (ret) {
		dev_warn(priv->dev, "led-max-microamp DT property missing\n");
		val = OCP81375_ITORCH_MINUA;
	} else
		val = clamp_val(val, OCP81375_ITORCH_MINUA,
				OCP81375_ITORCH_MAXUA);

	lcdev->max_brightness =
		(val - OCP81375_ITORCH_MINUA) / OCP81375_ITORCH_STPUA + 1;
	lcdev->brightness_set_blocking = ocp81375_torch_brightness_set;
	lcdev->brightness_get = ocp81375_torch_brightness_get;
	lcdev->flags |= LED_DEV_CAP_FLASH;

	ret = fwnode_property_read_u32(child, "flash-max-microamp", &val);
	if (ret) {
		dev_warn(priv->dev, "flash-max-microamp DT property missing\n");
		val = OCP81375_IFLASH_MINUA;
	} else
		val = clamp_val(val, OCP81375_IFLASH_MINUA,
				OCP81375_IFLASH_MAXUA);

	s = &flash->brightness;
	s->min = OCP81375_IFLASH_MINUA;
	s->step = OCP81375_IFLASH_STPUA;
	s->max = s->val = val;

	ret = fwnode_property_read_u32(child, "flash-max-timeout-us", &val);
	if (ret) {
		dev_warn(priv->dev,
			 "flash-max-timeout-us DT property missing\n");
		val = OCP81375_FLASHTO_MINUS;
	} else
		val = clamp_val(val, OCP81375_FLASHTO_MINUS,
				OCP81375_FLASHTO_MAXUS);

	s = &flash->timeout;
	s->min = OCP81375_FLASHTO_MINUS;
	s->step = OCP81375_FLASHTO_STPUS;
	s->max = s->val = val;

	flash->ops = &ocp81375_flash_ops;
}

static int ocp81375_probe(struct i2c_client *client)
{
	struct ocp81375_chip *chip;
	struct fwnode_handle *child;
	unsigned int id;
	int ret;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	mutex_init(&chip->lock);

	chip->regmap = devm_regmap_init_i2c(client, &ocp81375_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(chip->regmap),
				     "Failed to allocate register map\n");

	ret = regmap_read(chip->regmap, OCP81375_REG_DEVICE_ID, &id);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to read device ID\n");
	if (id != OCP81375_DEVICE_ID)
		return dev_err_probe(&client->dev, -ENODEV,
				     "Unknown device ID 0x%02x\n", id);

	/* Vendor init sequence: outputs off, boost + timing config,
	 * then clear latched flags (also releases UVLO per datasheet).
	 */
	ret = regmap_update_bits(chip->regmap, OCP81375_REG_ENABLE,
				 OCP81375_ENABLE_MASK, 0);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to disable outputs\n");

	ret = regmap_write(chip->regmap, OCP81375_REG_BOOST_CFG,
			   OCP81375_INIT_BOOST_CFG);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to configure boost\n");

	ret = regmap_write(chip->regmap, OCP81375_REG_TIMING_CFG,
			   OCP81375_INIT_TIMING_CFG);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to configure timing\n");

	ret = regmap_read(chip->regmap, OCP81375_REG_FLAG1, &id);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to clear flags\n");

	device_for_each_child_node(&client->dev, child) {
		struct ocp81375_priv *priv;
		struct led_init_data init_data = {};
		struct v4l2_flash_config v4l2_config = {};
		u32 ch;

		ret = fwnode_property_read_u32(child, "reg", &ch);
		if (ret || ch >= OCP81375_NUM_LEDS) {
			dev_err(&client->dev, "Invalid led reg\n");
			fwnode_handle_put(child);
			return -EINVAL;
		}

		priv = devm_kzalloc(&client->dev, sizeof(*priv), GFP_KERNEL);
		if (!priv) {
			fwnode_handle_put(child);
			return -ENOMEM;
		}

		priv->dev = &client->dev;
		priv->chip = chip;
		priv->ch = ch;
		chip->privs[ch] = priv;

		ocp81375_init_flash_properties(priv, child);
		init_data.fwnode = child;
		ret = devm_led_classdev_flash_register_ext(&client->dev,
							   &priv->flash,
							   &init_data);
		if (ret) {
			fwnode_handle_put(child);
			return dev_err_probe(&client->dev, ret,
					     "Failed to register flash\n");
		}

		ocp81375_init_v4l2_config(priv, &v4l2_config);
		priv->v4l2_flash = v4l2_flash_init(&client->dev,
						   init_data.fwnode,
						   &priv->flash, NULL,
						   &v4l2_config);
		if (IS_ERR(priv->v4l2_flash)) {
			ret = PTR_ERR(priv->v4l2_flash);
			fwnode_handle_put(child);
			return dev_err_probe(&client->dev, ret,
					     "Failed to register v4l2 flash\n");
		}
	}

	i2c_set_clientdata(client, chip);
	return 0;
}

static void ocp81375_remove(struct i2c_client *client)
{
	struct ocp81375_chip *chip = i2c_get_clientdata(client);
	unsigned int ch;

	for (ch = 0; ch < OCP81375_NUM_LEDS; ch++) {
		if (chip->privs[ch])
			v4l2_flash_release(chip->privs[ch]->v4l2_flash);
	}
}

static void ocp81375_shutdown(struct i2c_client *client)
{
	struct ocp81375_chip *chip = i2c_get_clientdata(client);

	/* Make sure both LEDs are off before shutdown. */
	regmap_update_bits(chip->regmap, OCP81375_REG_ENABLE,
			   OCP81375_ENABLE_MASK, 0);
}

static const struct of_device_id ocp81375_of_match[] = {
	{ .compatible = "ocs,ocp81375" },
	{ }
};
MODULE_DEVICE_TABLE(of, ocp81375_of_match);

static struct i2c_driver ocp81375_driver = {
	.driver = {
		.name = "ocp81375",
		.of_match_table = ocp81375_of_match,
	},
	.probe = ocp81375_probe,
	.remove = ocp81375_remove,
	.shutdown = ocp81375_shutdown,
};
module_i2c_driver(ocp81375_driver);

MODULE_AUTHOR("KL4 Project");
MODULE_DESCRIPTION("OCP81375 dual LED flash driver");
MODULE_LICENSE("GPL");
