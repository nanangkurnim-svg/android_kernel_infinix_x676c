// SPDX-License-Identifier: GPL-2.0
/*
 * External 4-channel camera LDO driver (WL2864C / ET5904 / AW37004 at I2C 0x28)
 * Ported for Infinix X676C (MT6789) on Linux 6.18.32
 */
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pinctrl/consumer.h>
#include <linux/mutex.h>
#include <linux/delay.h>

#include "imgsensor_cfg_table.h"
#include "ext_ldo.h"

#define EXT_LDO_REG_DISCHARGE	0x02
#define EXT_LDO_REG_LDO1_VOUT	0x03
#define EXT_LDO_REG_LDO2_VOUT	0x04
#define EXT_LDO_REG_LDO3_VOUT	0x05
#define EXT_LDO_REG_LDO4_VOUT	0x06
#define EXT_LDO_REG_ENABLE	0x0e

#define EXT_LDO1_BIT		BIT(0) /* DVDD  (pin 6) */
#define EXT_LDO2_BIT		BIT(1) /* EXTD2 (pin 9) */
#define EXT_LDO3_BIT		BIT(2) /* AVDD  (pin 3) */
#define EXT_LDO4_BIT		BIT(3) /* EXTA2 (pin 8) */

DEFINE_MUTEX(ext_ldo_mutex);
static DEFINE_MUTEX(ext_ldo_pinctrl_lock);
static DEFINE_MUTEX(ext_ldo_i2c_lock);

static struct i2c_client *ext_ldo_i2c_client;
static struct pinctrl *ext_ldo_pinctrl;
static struct pinctrl_state *ext_ldo_hwen_high;
static struct pinctrl_state *ext_ldo_hwen_low;

static int ext_ldo_read_reg(u8 reg)
{
	int ret;

	if (!ext_ldo_i2c_client)
		return -ENODEV;
	mutex_lock(&ext_ldo_i2c_lock);
	ret = i2c_smbus_read_byte_data(ext_ldo_i2c_client, reg);
	mutex_unlock(&ext_ldo_i2c_lock);
	if (ret < 0)
		pr_err("cam_vdd_ext: failed reading reg 0x%02x (%d)\n", reg, ret);
	return ret;
}

static int ext_ldo_write_reg(u8 reg, u8 val)
{
	int ret;

	if (!ext_ldo_i2c_client)
		return -ENODEV;
	mutex_lock(&ext_ldo_i2c_lock);
	ret = i2c_smbus_write_byte_data(ext_ldo_i2c_client, reg, val);
	mutex_unlock(&ext_ldo_i2c_lock);
	if (ret < 0)
		pr_err("cam_vdd_ext: failed writing reg 0x%02x=0x%02x (%d)\n",
		       reg, val, ret);
	return ret;
}

static void ext_ldo_set_hwen(bool high)
{
	if (IS_ERR_OR_NULL(ext_ldo_pinctrl))
		return;
	mutex_lock(&ext_ldo_pinctrl_lock);
	if (high && !IS_ERR_OR_NULL(ext_ldo_hwen_high))
		pinctrl_select_state(ext_ldo_pinctrl, ext_ldo_hwen_high);
	else if (!high && !IS_ERR_OR_NULL(ext_ldo_hwen_low))
		pinctrl_select_state(ext_ldo_pinctrl, ext_ldo_hwen_low);
	mutex_unlock(&ext_ldo_pinctrl_lock);
}

int single_ldo_control(int pin, unsigned int voltage_uv)
{
	int en_val;
	u8 reg_val, vout_reg, dis_val, en_bit;

	if (!ext_ldo_i2c_client) {
		pr_err("cam_vdd_ext: i2c client not ready (pin=%d uV=%u)\n",
		       pin, voltage_uv);
		return -ENODEV;
	}

	ext_ldo_set_hwen(true);

	en_val = ext_ldo_read_reg(EXT_LDO_REG_ENABLE);
	if (en_val < 0)
		en_val = 0;

	switch (pin) {
	case IMGSENSOR_HW_PIN_AVDD:
		/* LDO3: 1.2V + code * 12.5mV */
		vout_reg = EXT_LDO_REG_LDO3_VOUT;
		reg_val = (voltage_uv > 1200000) ?
			(u8)((voltage_uv - 1200000) / 12500) : 0;
		dis_val = 0x04;
		en_bit = EXT_LDO3_BIT;
		break;
	case IMGSENSOR_HW_PIN_DVDD:
		/* LDO1: 0.6V + code * 6mV */
		vout_reg = EXT_LDO_REG_LDO1_VOUT;
		reg_val = (voltage_uv > 600000) ?
			(u8)((voltage_uv - 600000) / 6000) : 0;
		dis_val = 0x01;
		en_bit = EXT_LDO1_BIT;
		break;
#ifdef X676C_CAM
	case IMGSENSOR_HW_PIN_EXTA2:
		/* LDO4: 1.2V + code * 12.5mV */
		vout_reg = EXT_LDO_REG_LDO4_VOUT;
		reg_val = (voltage_uv > 1200000) ?
			(u8)((voltage_uv - 1200000) / 12500) : 0;
		dis_val = 0x04;
		en_bit = EXT_LDO4_BIT;
		break;
	case IMGSENSOR_HW_PIN_EXTD2:
		/* LDO2: 0.6V + code * 6mV */
		vout_reg = EXT_LDO_REG_LDO2_VOUT;
		reg_val = (voltage_uv > 600000) ?
			(u8)((voltage_uv - 600000) / 6000) : 0;
		dis_val = 0x02;
		en_bit = EXT_LDO2_BIT;
		break;
#endif
	default:
		return 0;
	}

	if (ext_ldo_write_reg(vout_reg, reg_val) < 0)
		return -EIO;
	if (ext_ldo_write_reg(EXT_LDO_REG_DISCHARGE, dis_val) < 0)
		return -EIO;
	if (ext_ldo_write_reg(EXT_LDO_REG_ENABLE, (u8)(en_val | en_bit)) < 0)
		return -EIO;

	return 0;
}

int single_ldo_disable(int pin)
{
	int en_val;
	u8 mask;

	if (!ext_ldo_i2c_client)
		return -ENODEV;

	en_val = ext_ldo_read_reg(EXT_LDO_REG_ENABLE);
	if (en_val < 0)
		return en_val;

	switch (pin) {
	case IMGSENSOR_HW_PIN_AVDD:
		mask = (u8)~EXT_LDO3_BIT;
		break;
	case IMGSENSOR_HW_PIN_DVDD:
		mask = (u8)~EXT_LDO1_BIT;
		break;
#ifdef X676C_CAM
	case IMGSENSOR_HW_PIN_EXTA2:
		mask = (u8)~EXT_LDO4_BIT;
		break;
	case IMGSENSOR_HW_PIN_EXTD2:
		mask = (u8)~EXT_LDO2_BIT;
		break;
#endif
	default:
		return 0;
	}

	en_val &= mask;
	ext_ldo_write_reg(EXT_LDO_REG_ENABLE, (u8)en_val);
	return 0;
}

static int ext_ldo_i2c_probe(struct i2c_client *client)
{
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	ext_ldo_i2c_client = client;
	pr_info("cam_vdd_ext: I2C probe ok at 0x%02x\n", client->addr);
	return 0;
}

static void ext_ldo_i2c_remove(struct i2c_client *client)
{
	if (ext_ldo_i2c_client == client)
		ext_ldo_i2c_client = NULL;
}

static const struct i2c_device_id ext_ldo_i2c_id[] = {
	{"cam_vdd_ext", 0},
	{}
};
MODULE_DEVICE_TABLE(i2c, ext_ldo_i2c_id);

static const struct of_device_id ext_ldo_i2c_of_match[] = {
	{.compatible = "mediatek,cam_vdd_ext"},
	{}
};
MODULE_DEVICE_TABLE(of, ext_ldo_i2c_of_match);

static struct i2c_driver ext_ldo_i2c_driver = {
	.driver = {
		.name = "cam_vdd_ext",
		.of_match_table = ext_ldo_i2c_of_match,
	},
	.probe = ext_ldo_i2c_probe,
	.remove = ext_ldo_i2c_remove,
	.id_table = ext_ldo_i2c_id,
};

static int ext_ldo_probe(struct platform_device *pdev)
{
	ext_ldo_pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(ext_ldo_pinctrl)) {
		pr_warn("cam_vdd_extldo: no pinctrl (%ld)\n",
			PTR_ERR(ext_ldo_pinctrl));
		ext_ldo_pinctrl = NULL;
	} else {
		ext_ldo_hwen_high = pinctrl_lookup_state(ext_ldo_pinctrl,
							 "extldo_en_high");
		if (IS_ERR(ext_ldo_hwen_high))
			ext_ldo_hwen_high = NULL;
		ext_ldo_hwen_low = pinctrl_lookup_state(ext_ldo_pinctrl,
							"extldo_en_low");
		if (IS_ERR(ext_ldo_hwen_low))
			ext_ldo_hwen_low = NULL;
	}

	if (i2c_add_driver(&ext_ldo_i2c_driver)) {
		pr_err("cam_vdd_ext: failed to register i2c driver\n");
		return -ENODEV;
	}
	pr_info("cam_vdd_extldo: platform probe ok\n");
	return 0;
}

static void ext_ldo_remove(struct platform_device *pdev)
{
	i2c_del_driver(&ext_ldo_i2c_driver);
}

static const struct of_device_id ext_ldo_of_match[] = {
	{.compatible = "mediatek,cam_vdd_extldo"},
	{}
};
MODULE_DEVICE_TABLE(of, ext_ldo_of_match);

static struct platform_driver ext_ldo_platform_driver = {
	.probe = ext_ldo_probe,
	.remove = ext_ldo_remove,
	.driver = {
		.name = "cam_vdd_extldo",
		.of_match_table = ext_ldo_of_match,
	},
};

int ext_ldo_init(void)
{
	int ret = platform_driver_register(&ext_ldo_platform_driver);
	if (ret)
		pr_err("cam_vdd_extldo: failed to register platform driver (%d)\n", ret);
	return ret;
}

void ext_ldo_exit(void)
{
	platform_driver_unregister(&ext_ldo_platform_driver);
}
