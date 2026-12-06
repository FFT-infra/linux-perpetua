// SPDX-License-Identifier: GPL-2.0-only
/*
 * Input force-feedback driver for Awinic AW8695 / AW8697 LRA haptic drivers.
 * Register definitions and continuous-mode sequences follow the Awinic AW8697
 * hardware specification.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define AW8695_REG_ID			0x00
#define AW8695_REG_SYSINTM		0x03
#define AW8695_REG_SYSCTRL		0x04
#define AW8695_REG_GO			0x05
#define AW8695_REG_DATCTRL		0x2b
#define AW8695_REG_BSTCFG		0x34
#define AW8695_REG_BSTDBG4		0x3a
#define AW8695_REG_GLB_STATE		0x46
#define AW8695_REG_CONT_CTRL		0x48
#define AW8695_REG_F_PRE_H		0x49
#define AW8695_REG_F_PRE_L		0x4a
#define AW8695_REG_TD_H			0x4b
#define AW8695_REG_TD_L			0x4c
#define AW8695_REG_TSET			0x4d
#define AW8695_REG_R_SPARE		0x5d
#define AW8695_REG_ZC_THRSH_H		0x72
#define AW8695_REG_ZC_THRSH_L		0x73
#define AW8695_REG_BEMF_NUM		0x78
#define AW8695_REG_TIME_NZC		0x7a
#define AW8695_REG_DRV_LVL		0x7b
#define AW8695_REG_DRV_LVL_OV		0x7c

#define AW8695_CHIPID			0x95
#define AW8697_CHIPID			0x97

#define AW8695_SYSINTM_UVLO_OFF		BIT(5)

#define AW8695_SYSCTRL_PLAY_MODE_MASK	GENMASK(3, 2)
#define AW8695_SYSCTRL_PLAY_MODE_CONT	(2 << 2)
#define AW8695_SYSCTRL_BST_MODE_MASK	BIT(1)
#define AW8695_SYSCTRL_BST_MODE_BYPASS	0
#define AW8695_SYSCTRL_BST_MODE_BOOST	BIT(1)
#define AW8695_SYSCTRL_WORK_MODE_MASK	BIT(0)
#define AW8695_SYSCTRL_ACTIVE		0
#define AW8695_SYSCTRL_STANDBY		BIT(0)

#define AW8695_GO_MASK			BIT(0)
#define AW8695_GO_ENABLE		BIT(0)
#define AW8695_GO_DISABLE		0

#define AW8695_DATCTRL_FC_MASK		GENMASK(7, 6)
#define AW8695_DATCTRL_FC_1000HZ	(3 << 6)
#define AW8695_DATCTRL_LPF_MASK		BIT(5)
#define AW8695_DATCTRL_LPF_ENABLE	BIT(5)

#define AW8695_BSTDBG4_BSTVOL_MASK	GENMASK(5, 1)

#define AW8695_CONT_CTRL_ZC_DETEC_EN	BIT(7)
#define AW8695_CONT_CTRL_CLOSE_PLAYBACK	BIT(3)
#define AW8695_CONT_CTRL_AUTO_BRK_EN	BIT(0)

#define AW8695_BEMF_NUM_BRK_MASK	GENMASK(3, 0)

#define AW8695_BST_MIN_UV		6000000
#define AW8695_BST_MAX_UV		10800000
#define AW8695_BST_STEP_UV		150000

struct aw8695_data {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input_dev;
	struct gpio_desc *reset_gpio;
	struct work_struct play_work;
	struct mutex lock;

	u32 f0_preset;
	u32 f0_coeff;
	u32 drv_lvl_max;
	u32 drv_lvl_ov;
	u8 bst_vol_reg;

	u16 magnitude;
	bool running;
};

static const struct regmap_config aw8695_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x7f,
	.cache_type = REGCACHE_NONE,
};

static int aw8695_hw_reset(struct aw8695_data *haptics)
{
	if (!haptics->reset_gpio)
		return 0;

	/* Assert reset (active-low physical line -> logical 1), then release */
	gpiod_set_value_cansleep(haptics->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(haptics->reset_gpio, 0);
	usleep_range(5000, 6000);
	return 0;
}

static int aw8695_wait_standby(struct aw8695_data *haptics)
{
	unsigned int val;
	int i, ret;

	for (i = 0; i < 40; i++) {
		ret = regmap_read(haptics->regmap, AW8695_REG_GLB_STATE, &val);
		if (ret)
			return ret;
		if ((val & 0x0f) == 0)
			return 0;
		usleep_range(2000, 2500);
	}
	return 0;
}

static int aw8695_stop(struct aw8695_data *haptics)
{
	int ret;

	ret = regmap_update_bits(haptics->regmap, AW8695_REG_GO,
				 AW8695_GO_MASK, AW8695_GO_DISABLE);
	if (ret)
		return ret;

	aw8695_wait_standby(haptics);

	regmap_update_bits(haptics->regmap, AW8695_REG_SYSINTM,
			   AW8695_SYSINTM_UVLO_OFF, AW8695_SYSINTM_UVLO_OFF);

	return regmap_update_bits(haptics->regmap, AW8695_REG_SYSCTRL,
				  AW8695_SYSCTRL_WORK_MODE_MASK,
				  AW8695_SYSCTRL_STANDBY);
}

static int aw8695_start_cont(struct aw8695_data *haptics, u16 magnitude)
{
	u32 f0_reg, drv_lvl;
	int ret;

	/* Scale requested 16-bit magnitude into [1..drv_lvl_max] */
	drv_lvl = DIV_ROUND_UP((u32)magnitude * haptics->drv_lvl_max, 0xffff);
	if (drv_lvl == 0)
		drv_lvl = 1;
	if (drv_lvl > 0x7f)
		drv_lvl = 0x7f;

	/* Active continuous mode with boost */
	ret = regmap_update_bits(haptics->regmap, AW8695_REG_SYSCTRL,
				 AW8695_SYSCTRL_PLAY_MODE_MASK |
				 AW8695_SYSCTRL_BST_MODE_MASK |
				 AW8695_SYSCTRL_WORK_MODE_MASK,
				 AW8695_SYSCTRL_PLAY_MODE_CONT |
				 AW8695_SYSCTRL_BST_MODE_BOOST |
				 AW8695_SYSCTRL_ACTIVE);
	if (ret)
		return ret;

	/* Boost target voltage */
	ret = regmap_update_bits(haptics->regmap, AW8695_REG_BSTDBG4,
				 AW8695_BSTDBG4_BSTVOL_MASK,
				 haptics->bst_vol_reg << 1);
	if (ret)
		return ret;

	/* Preset LRA resonant frequency */
	f0_reg = 1000000000U / (haptics->f0_preset * haptics->f0_coeff);
	regmap_write(haptics->regmap, AW8695_REG_F_PRE_H, (f0_reg >> 8) & 0xff);
	regmap_write(haptics->regmap, AW8695_REG_F_PRE_L, f0_reg & 0xff);

	/* LPF 1000 Hz */
	regmap_update_bits(haptics->regmap, AW8695_REG_DATCTRL,
			   AW8695_DATCTRL_FC_MASK | AW8695_DATCTRL_LPF_MASK,
			   AW8695_DATCTRL_FC_1000HZ | AW8695_DATCTRL_LPF_ENABLE);

	/* Continuous mode config: ZC detect, GO-controlled, close-loop, auto brake */
	regmap_write(haptics->regmap, AW8695_REG_CONT_CTRL,
		     AW8695_CONT_CTRL_ZC_DETEC_EN |
		     AW8695_CONT_CTRL_CLOSE_PLAYBACK |
		     AW8695_CONT_CTRL_AUTO_BRK_EN);

	/* Timing and zero-cross thresholds (Awinic LRA defaults) */
	regmap_write(haptics->regmap, AW8695_REG_TD_H, 0xf0);
	regmap_write(haptics->regmap, AW8695_REG_TD_L, 0x6c);
	regmap_write(haptics->regmap, AW8695_REG_TSET, 0x12);
	regmap_write(haptics->regmap, AW8695_REG_R_SPARE, 0x68);
	regmap_write(haptics->regmap, AW8695_REG_ZC_THRSH_H, 0x08);
	regmap_write(haptics->regmap, AW8695_REG_ZC_THRSH_L, 0xf8);
	regmap_update_bits(haptics->regmap, AW8695_REG_BEMF_NUM,
			   AW8695_BEMF_NUM_BRK_MASK, 3);
	regmap_write(haptics->regmap, AW8695_REG_TIME_NZC, 0x23);

	/* Drive levels */
	regmap_write(haptics->regmap, AW8695_REG_DRV_LVL, drv_lvl);
	regmap_write(haptics->regmap, AW8695_REG_DRV_LVL_OV, haptics->drv_lvl_ov);

	/* Trigger playback */
	return regmap_update_bits(haptics->regmap, AW8695_REG_GO,
				  AW8695_GO_MASK, AW8695_GO_ENABLE);
}

static void aw8695_play_work(struct work_struct *work)
{
	struct aw8695_data *haptics = container_of(work, struct aw8695_data, play_work);
	u16 mag;
	int ret;

	mutex_lock(&haptics->lock);
	mag = haptics->magnitude;
	if (mag > 0) {
		ret = aw8695_start_cont(haptics, mag);
		if (ret)
			dev_err(haptics->dev, "failed to start vibration: %d\n", ret);
		else
			haptics->running = true;
	} else if (haptics->running) {
		ret = aw8695_stop(haptics);
		if (ret)
			dev_err(haptics->dev, "failed to stop vibration: %d\n", ret);
		haptics->running = false;
	}
	mutex_unlock(&haptics->lock);
}

static int aw8695_haptics_play(struct input_dev *dev, void *data,
			       struct ff_effect *effect)
{
	struct aw8695_data *haptics = input_get_drvdata(dev);
	u16 level;

	if (effect->type != FF_RUMBLE)
		return 0;

	level = effect->u.rumble.strong_magnitude;
	if (!level)
		level = effect->u.rumble.weak_magnitude;

	haptics->magnitude = level;
	schedule_work(&haptics->play_work);
	return 0;
}

static void aw8695_close(struct input_dev *input)
{
	struct aw8695_data *haptics = input_get_drvdata(input);

	cancel_work_sync(&haptics->play_work);
	mutex_lock(&haptics->lock);
	if (haptics->running) {
		aw8695_stop(haptics);
		haptics->running = false;
	}
	mutex_unlock(&haptics->lock);
}

static int aw8695_detect(struct aw8695_data *haptics)
{
	unsigned int id = 0;
	int i, ret = -ENODEV;

	for (i = 0; i < 3; i++) {
		aw8695_hw_reset(haptics);
		ret = regmap_read(haptics->regmap, AW8695_REG_ID, &id);
		if (!ret && (id == AW8695_CHIPID || id == AW8697_CHIPID)) {
			dev_info(haptics->dev, "detected Awinic AW86%02x (id=0x%02x)\n",
				 id == AW8697_CHIPID ? 97 : 95, id);
			return 0;
		}
		usleep_range(2000, 3000);
	}

	if (ret)
		return dev_err_probe(haptics->dev, ret, "failed to read chip ID\n");

	dev_err(haptics->dev, "unexpected chip ID 0x%02x\n", id);
	return -ENODEV;
}

static int aw8695_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw8695_data *haptics;
	u32 bst_uv = 8500000;
	int ret;

	haptics = devm_kzalloc(dev, sizeof(*haptics), GFP_KERNEL);
	if (!haptics)
		return -ENOMEM;

	haptics->dev = dev;
	mutex_init(&haptics->lock);
	INIT_WORK(&haptics->play_work, aw8695_play_work);

	haptics->f0_preset = 1700;
	haptics->f0_coeff = 260;
	haptics->drv_lvl_max = 38;
	haptics->drv_lvl_ov = 50;

	device_property_read_u32(dev, "awinic,f0-preset", &haptics->f0_preset);
	device_property_read_u32(dev, "awinic,f0-coefficient", &haptics->f0_coeff);
	device_property_read_u32(dev, "awinic,drive-level", &haptics->drv_lvl_max);
	device_property_read_u32(dev, "awinic,drive-level-overdrive", &haptics->drv_lvl_ov);
	device_property_read_u32(dev, "awinic,boost-microvolt", &bst_uv);

	if (!haptics->f0_preset || !haptics->f0_coeff)
		return -EINVAL;

	bst_uv = clamp_t(u32, bst_uv, AW8695_BST_MIN_UV, AW8695_BST_MAX_UV);
	haptics->bst_vol_reg = min_t(u32, (bst_uv - AW8695_BST_MIN_UV) / AW8695_BST_STEP_UV, 0x1f);

	haptics->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(haptics->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(haptics->reset_gpio),
				     "failed to get reset gpio\n");

	haptics->regmap = devm_regmap_init_i2c(client, &aw8695_regmap_config);
	if (IS_ERR(haptics->regmap))
		return dev_err_probe(dev, PTR_ERR(haptics->regmap),
				     "failed to allocate regmap\n");

	ret = aw8695_detect(haptics);
	if (ret)
		return ret;

	/* Put chip into clean standby on probe */
	aw8695_stop(haptics);

	haptics->input_dev = devm_input_allocate_device(dev);
	if (!haptics->input_dev)
		return -ENOMEM;

	haptics->input_dev->name = "aw8695-haptics";
	haptics->input_dev->id.bustype = BUS_I2C;
	haptics->input_dev->close = aw8695_close;
	input_set_drvdata(haptics->input_dev, haptics);
	input_set_capability(haptics->input_dev, EV_FF, FF_RUMBLE);

	ret = input_ff_create_memless(haptics->input_dev, NULL, aw8695_haptics_play);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create FF device\n");

	ret = input_register_device(haptics->input_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	i2c_set_clientdata(client, haptics);
	return 0;
}

static void aw8695_remove(struct i2c_client *client)
{
	struct aw8695_data *haptics = i2c_get_clientdata(client);

	cancel_work_sync(&haptics->play_work);
	aw8695_stop(haptics);
}

static const struct of_device_id aw8695_of_id[] = {
	{ .compatible = "awinic,aw8695" },
	{ .compatible = "awinic,aw8697" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw8695_of_id);

static struct i2c_driver aw8695_driver = {
	.driver = {
		.name = "aw8695-haptics",
		.of_match_table = aw8695_of_id,
	},
	.probe = aw8695_probe,
	.remove = aw8695_remove,
};
module_i2c_driver(aw8695_driver);

MODULE_AUTHOR("phxinyang <phxinyang@users.noreply.github.com>");
MODULE_DESCRIPTION("Awinic AW8695/AW8697 LRA Haptic Driver");
MODULE_LICENSE("GPL");
