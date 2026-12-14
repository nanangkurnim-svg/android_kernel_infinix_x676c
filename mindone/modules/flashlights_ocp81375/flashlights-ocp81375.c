// SPDX-License-Identifier: GPL-2.0
/*
 * OCP81375 / AW36515 dual-LED I2C flashlight driver for Infinix X676C (MT6789)
 * Ported to Linux 6.18.32 with exact stock X676C current/level tables.
 */
#define pr_fmt(fmt) KBUILD_MODNAME ": %s: " fmt, __func__

#include <linux/types.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/hrtimer.h>
#include <mindone/compat-hrtimer.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/of.h>
#include <linux/list.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/pinctrl/consumer.h>

#include "flashlight-core.h"
#include "flashlight-dt.h"

#define OCP81375_DTNAME		"mediatek,flashlights_ocp81375"
#define OCP81375_DTNAME_I2C	"mediatek,strobe_main"
#define OCP81375_NAME		"flashlights-ocp81375"

/* OCP81375 / AW36515 registers */
#define OCP81375_REG_ENABLE		0x01
#define OCP81375_REG_IVFM		0x02
#define OCP81375_REG_FLASH_LEVEL_LED1	0x03
#define OCP81375_REG_FLASH_LEVEL_LED2	0x04
#define OCP81375_REG_TORCH_LEVEL_LED1	0x05
#define OCP81375_REG_TORCH_LEVEL_LED2	0x06
#define OCP81375_REG_BOOST_CONFIG	0x07
#define OCP81375_REG_TIMING_CONFIG	0x08
#define OCP81375_REG_TEMP		0x09
#define OCP81375_REG_FLAG1		0x0A
#define OCP81375_REG_FLAG2		0x0B
#define OCP81375_REG_DEVICE_ID		0x0C

#define OCP81375_ENABLE_LED1		0x01
#define OCP81375_ENABLE_LED2		0x02
#define OCP81375_ENABLE_LED1_TORCH	0x09
#define OCP81375_ENABLE_LED2_TORCH	0x0A
#define OCP81375_ENABLE_LED1_FLASH	0x0D
#define OCP81375_ENABLE_LED2_FLASH	0x0E
#define OCP81375_DISABLE		0x00

#define OCP81375_PINCTRL_PIN_HWEN	0
#define OCP81375_PINCTRL_PINSTATE_LOW	0
#define OCP81375_PINCTRL_PINSTATE_HIGH	1
#define OCP81375_PINCTRL_STATE_HWEN_HIGH "ocp81375hwen_high"
#define OCP81375_PINCTRL_STATE_HWEN_LOW  "ocp81375hwen_low"

#define OCP81375_CHANNEL_NUM		2
#define OCP81375_CHANNEL_CH1		0
#define OCP81375_CHANNEL_CH2		1

#define OCP81375_LEVEL_NUM		30
#define OCP81375_LEVEL_TORCH		7
#define OCP81375_LEVEL_NUM_SUB		2
#define OCP81375_LEVEL_TORCH_SUB	1
#define OCP81375_HW_TIMEOUT		400 /* ms */

static DEFINE_MUTEX(ocp81375_mutex);
static struct pinctrl *ocp81375_pinctrl;
static struct pinctrl_state *ocp81375_hwen_high;
static struct pinctrl_state *ocp81375_hwen_low;

static struct i2c_client *ocp81375_i2c_client;
static struct work_struct ocp81375_work_ch1;
static struct work_struct ocp81375_work_ch2;
static struct hrtimer ocp81375_timer_ch1;
static struct hrtimer ocp81375_timer_ch2;
static unsigned int ocp81375_timeout_ms[OCP81375_CHANNEL_NUM];

static int ocp81375_level_ch1 = -1;
static int ocp81375_level_ch2 = -1;
static unsigned char ocp81375_reg_enable;
static int ocp81375_decouple_mode;
static int use_count;

/* V1816: LED1 is the two-level front light, LED2 is the rear light. */
static const int ocp81375_current[OCP81375_LEVEL_NUM] = {
	32,   97,   162,  227,  292,  357,  422,  487,  552,  617,
	682,  747,  812,  877,  942,  1007, 1072, 1137, 1202, 1267,
	1332, 1397, 1462, 1527, 1592, 1657, 1722, 1787, 1852, 1917
};

static const unsigned char ocp81375_torch_level[OCP81375_LEVEL_NUM] = {
	7, 23, 40, 57, 73, 90, 107, 0, 0, 0,
	0, 0,  0,  0,  0,  0,  0,   0, 0, 0,
	0, 0,  0,  0,  0,  0,  0,   0, 0, 0
};

static const unsigned char ocp81375_flash_level[OCP81375_LEVEL_NUM] = {
	1,   5,   9,   13,  17,  21,  25,  30,  34,  38,
	42,  46,  50,  55,  59,  63,  67,  71,  75,  80,
	84,  88,  92,  96,  100, 105, 109, 113, 117, 121
};

static const int ocp81375_current_sub[OCP81375_LEVEL_NUM_SUB] = {
	200, 600
};

static const unsigned char ocp81375_torch_level_sub[OCP81375_LEVEL_NUM_SUB] = {
	50, 63
};

static const unsigned char ocp81375_flash_level_sub[OCP81375_LEVEL_NUM_SUB] = {
	12, 37
};

struct ocp81375_platform_data {
	int channel_num;
	struct flashlight_device_id *dev_id;
};

struct ocp81375_chip_data {
	struct i2c_client *client;
	struct mutex lock;
};

static int ocp81375_pinctrl_init(struct platform_device *pdev)
{
	int ret = 0;

	ocp81375_pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(ocp81375_pinctrl)) {
		pr_err("Failed to get flashlight pinctrl.\n");
		ocp81375_pinctrl = NULL;
		return -ENODEV;
	}

	ocp81375_hwen_high = pinctrl_lookup_state(ocp81375_pinctrl,
						  OCP81375_PINCTRL_STATE_HWEN_HIGH);
	if (IS_ERR(ocp81375_hwen_high)) {
		pr_err("Failed to init (%s)\n", OCP81375_PINCTRL_STATE_HWEN_HIGH);
		ocp81375_hwen_high = NULL;
		ret = -ENODEV;
	}

	ocp81375_hwen_low = pinctrl_lookup_state(ocp81375_pinctrl,
						 OCP81375_PINCTRL_STATE_HWEN_LOW);
	if (IS_ERR(ocp81375_hwen_low)) {
		pr_err("Failed to init (%s)\n", OCP81375_PINCTRL_STATE_HWEN_LOW);
		ocp81375_hwen_low = NULL;
		ret = -ENODEV;
	}

	return ret;
}

static int ocp81375_pinctrl_set(int pin, int state)
{
	int ret = 0;

	if (IS_ERR_OR_NULL(ocp81375_pinctrl)) {
		pr_err("pinctrl is not available\n");
		return -1;
	}

	if (pin == OCP81375_PINCTRL_PIN_HWEN) {
		if (state == OCP81375_PINCTRL_PINSTATE_LOW &&
		    !IS_ERR_OR_NULL(ocp81375_hwen_low))
			ret = pinctrl_select_state(ocp81375_pinctrl,
						   ocp81375_hwen_low);
		else if (state == OCP81375_PINCTRL_PINSTATE_HIGH &&
			 !IS_ERR_OR_NULL(ocp81375_hwen_high))
			ret = pinctrl_select_state(ocp81375_pinctrl,
						   ocp81375_hwen_high);
		else
			pr_err("set err, pin(%d) state(%d)\n", pin, state);
	}
	return ret;
}

static int ocp81375_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	int ret;
	struct ocp81375_chip_data *chip;

	if (!client)
		return -ENODEV;
	chip = i2c_get_clientdata(client);
	mutex_lock(&chip->lock);
	ret = i2c_smbus_write_byte_data(client, reg, val);
	mutex_unlock(&chip->lock);
	if (ret < 0)
		pr_err("failed writing at 0x%02x (%d)\n", reg, ret);
	return ret;
}

static int ocp81375_is_torch(int channel, int level)
{
	if (channel == OCP81375_CHANNEL_CH1)
		return level < OCP81375_LEVEL_TORCH_SUB;
	return level < OCP81375_LEVEL_TORCH;
}

static int ocp81375_verify_level(int channel, int level)
{
	int max_lvl = (channel == OCP81375_CHANNEL_CH1) ?
		      OCP81375_LEVEL_NUM_SUB : OCP81375_LEVEL_NUM;

	if (level < 0)
		return 0;
	if (level >= max_lvl)
		return max_lvl - 1;
	return level;
}

static int ocp81375_set_level(int channel, int level)
{
	int ret = 0;

	if (!ocp81375_i2c_client)
		return -ENODEV;

	level = ocp81375_verify_level(channel, level);
	if (channel == OCP81375_CHANNEL_CH1) {
		ocp81375_level_ch1 = level;
		if (ocp81375_is_torch(channel, level))
			ret = ocp81375_write_reg(ocp81375_i2c_client,
						 OCP81375_REG_TORCH_LEVEL_LED1,
						 ocp81375_torch_level_sub[level]);
		else
			ret = ocp81375_write_reg(ocp81375_i2c_client,
						 OCP81375_REG_FLASH_LEVEL_LED1,
						 ocp81375_flash_level_sub[level]);
	} else if (channel == OCP81375_CHANNEL_CH2) {
		ocp81375_level_ch2 = level;
		if (ocp81375_is_torch(channel, level))
			ret = ocp81375_write_reg(ocp81375_i2c_client,
						 OCP81375_REG_TORCH_LEVEL_LED2,
						 ocp81375_torch_level[level]);
		else
			ret = ocp81375_write_reg(ocp81375_i2c_client,
						 OCP81375_REG_FLASH_LEVEL_LED2,
						 ocp81375_flash_level[level]);
	} else {
		pr_err("Error channel (%d)\n", channel);
		return -EINVAL;
	}

	return ret;
}

static int ocp81375_enable(int channel)
{
	if (!ocp81375_i2c_client)
		return -ENODEV;

	if (channel == OCP81375_CHANNEL_CH1) {
		if (ocp81375_is_torch(channel, ocp81375_level_ch1))
			ocp81375_reg_enable |= OCP81375_ENABLE_LED1_TORCH;
		else
			ocp81375_reg_enable |= OCP81375_ENABLE_LED1_FLASH;
	} else if (channel == OCP81375_CHANNEL_CH2) {
		if (ocp81375_is_torch(channel, ocp81375_level_ch2))
			ocp81375_reg_enable |= OCP81375_ENABLE_LED2_TORCH;
		else
			ocp81375_reg_enable |= OCP81375_ENABLE_LED2_FLASH;
	} else {
		pr_err("Error channel (%d)\n", channel);
		return -EINVAL;
	}

	return ocp81375_write_reg(ocp81375_i2c_client, OCP81375_REG_ENABLE,
				  ocp81375_reg_enable);
}

static int ocp81375_disable(int channel)
{
	if (!ocp81375_i2c_client)
		return -ENODEV;

	if (channel == OCP81375_CHANNEL_CH1)
		ocp81375_reg_enable &= ~OCP81375_ENABLE_LED1;
	else if (channel == OCP81375_CHANNEL_CH2)
		ocp81375_reg_enable &= ~OCP81375_ENABLE_LED2;
	else
		return -EINVAL;

	if (!(ocp81375_reg_enable & (OCP81375_ENABLE_LED1 | OCP81375_ENABLE_LED2)))
		ocp81375_reg_enable = OCP81375_DISABLE;

	return ocp81375_write_reg(ocp81375_i2c_client, OCP81375_REG_ENABLE,
				  ocp81375_reg_enable);
}

static int ocp81375_init(void)
{
	int ret;

	ocp81375_pinctrl_set(OCP81375_PINCTRL_PIN_HWEN,
			     OCP81375_PINCTRL_PINSTATE_HIGH);
	msleep(2);
	ocp81375_reg_enable = OCP81375_DISABLE;
	ret = ocp81375_write_reg(ocp81375_i2c_client, OCP81375_REG_ENABLE,
				 ocp81375_reg_enable);
	if (ret < 0)
		return ret;
	/* Torch ramp + 400ms flash timeout */
	ocp81375_write_reg(ocp81375_i2c_client, OCP81375_REG_TIMING_CONFIG, 0x1A);
	return 0;
}

static int ocp81375_uninit(void)
{
	ocp81375_disable(OCP81375_CHANNEL_CH1);
	ocp81375_disable(OCP81375_CHANNEL_CH2);
	ocp81375_pinctrl_set(OCP81375_PINCTRL_PIN_HWEN,
			     OCP81375_PINCTRL_PINSTATE_LOW);
	return 0;
}

static void ocp81375_work_disable_ch1(struct work_struct *data)
{
	ocp81375_disable(OCP81375_CHANNEL_CH1);
}

static void ocp81375_work_disable_ch2(struct work_struct *data)
{
	ocp81375_disable(OCP81375_CHANNEL_CH2);
}

static enum hrtimer_restart ocp81375_timer_func_ch1(struct hrtimer *timer)
{
	schedule_work(&ocp81375_work_ch1);
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart ocp81375_timer_func_ch2(struct hrtimer *timer)
{
	schedule_work(&ocp81375_work_ch2);
	return HRTIMER_NORESTART;
}

static int ocp81375_ioctl(unsigned int cmd, unsigned long arg)
{
	struct flashlight_dev_arg *fl_arg = (struct flashlight_dev_arg *)arg;
	int channel = fl_arg->channel;
	ktime_t ktime;
	unsigned int s, ns;

	if (channel < 0 || channel >= OCP81375_CHANNEL_NUM) {
		pr_err("Failed with error channel (%d)\n", channel);
		return -EINVAL;
	}

	switch (cmd) {
	case FLASH_IOC_SET_TIME_OUT_TIME_MS:
		ocp81375_timeout_ms[channel] = fl_arg->arg;
		break;

	case FLASH_IOC_SET_DUTY:
		ocp81375_set_level(channel, fl_arg->arg);
		break;

	case FLASH_IOC_SET_ONOFF:
		if (fl_arg->arg == 1) {
			if (ocp81375_timeout_ms[channel]) {
				s = ocp81375_timeout_ms[channel] / 1000;
				ns = (ocp81375_timeout_ms[channel] % 1000) * 1000000;
				ktime = ktime_set(s, ns);
				if (channel == OCP81375_CHANNEL_CH1)
					hrtimer_start(&ocp81375_timer_ch1, ktime,
						      HRTIMER_MODE_REL);
				else
					hrtimer_start(&ocp81375_timer_ch2, ktime,
						      HRTIMER_MODE_REL);
			}
			ocp81375_enable(channel);
		} else {
			ocp81375_disable(channel);
			if (channel == OCP81375_CHANNEL_CH1)
				hrtimer_cancel(&ocp81375_timer_ch1);
			else
				hrtimer_cancel(&ocp81375_timer_ch2);
		}
		break;

	case FLASH_IOC_GET_DUTY_NUMBER:
		fl_arg->arg = (channel == OCP81375_CHANNEL_CH1) ?
			      OCP81375_LEVEL_NUM_SUB : OCP81375_LEVEL_NUM;
		break;

	case FLASH_IOC_GET_MAX_TORCH_DUTY:
		fl_arg->arg = (channel == OCP81375_CHANNEL_CH1) ?
			      (OCP81375_LEVEL_TORCH_SUB - 1) :
			      (OCP81375_LEVEL_TORCH - 1);
		break;

	case FLASH_IOC_GET_DUTY_CURRENT:
		fl_arg->arg = ocp81375_verify_level(channel, fl_arg->arg);
		fl_arg->arg = (channel == OCP81375_CHANNEL_CH1) ?
			      ocp81375_current_sub[fl_arg->arg] :
			      ocp81375_current[fl_arg->arg];
		break;

	case FLASH_IOC_GET_HW_TIMEOUT:
		fl_arg->arg = OCP81375_HW_TIMEOUT;
		break;

	default:
		pr_debug("No such command and arg(%d): (%d, %d)\n",
			 channel, _IOC_NR(cmd), (int)fl_arg->arg);
		return -ENOTTY;
	}

	return 0;
}

static int ocp81375_open(void)
{
	return 0;
}

static int ocp81375_release(void)
{
	return 0;
}

static int ocp81375_set_driver(int set)
{
	int ret = 0;

	mutex_lock(&ocp81375_mutex);
	if (set) {
		if (!use_count)
			ret = ocp81375_init();
		use_count++;
	} else {
		use_count--;
		if (use_count <= 0) {
			use_count = 0;
			ret = ocp81375_uninit();
		}
	}
	mutex_unlock(&ocp81375_mutex);
	return ret;
}

static ssize_t ocp81375_strobe_store(struct flashlight_arg arg)
{
	ocp81375_set_driver(1);
	ocp81375_set_level(arg.channel, arg.level);
	ocp81375_timeout_ms[arg.channel] = 0;
	ocp81375_enable(arg.channel);
	msleep(arg.dur);
	ocp81375_disable(arg.channel);
	ocp81375_set_driver(0);
	return 0;
}

static struct flashlight_operations ocp81375_ops = {
	ocp81375_open,
	ocp81375_release,
	ocp81375_ioctl,
	ocp81375_strobe_store,
	ocp81375_set_driver
};

static int ocp81375_i2c_probe(struct i2c_client *client)
{
	struct ocp81375_chip_data *chip;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		pr_err("Failed to check i2c functionality.\n");
		return -ENODEV;
	}

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->client = client;
	mutex_init(&chip->lock);
	i2c_set_clientdata(client, chip);
	ocp81375_i2c_client = client;

	INIT_WORK(&ocp81375_work_ch1, ocp81375_work_disable_ch1);
	INIT_WORK(&ocp81375_work_ch2, ocp81375_work_disable_ch2);
	mindone_hrtimer_setup(&ocp81375_timer_ch1, ocp81375_timer_func_ch1,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	mindone_hrtimer_setup(&ocp81375_timer_ch2, ocp81375_timer_func_ch2,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	ocp81375_timeout_ms[OCP81375_CHANNEL_CH1] = 100;
	ocp81375_timeout_ms[OCP81375_CHANNEL_CH2] = 100;

	pr_info("I2C probe done at 0x%02x.\n", client->addr);
	return 0;
}

static void ocp81375_i2c_remove(struct i2c_client *client)
{
	hrtimer_cancel(&ocp81375_timer_ch1);
	hrtimer_cancel(&ocp81375_timer_ch2);
	flush_work(&ocp81375_work_ch1);
	flush_work(&ocp81375_work_ch2);
	if (ocp81375_i2c_client == client)
		ocp81375_i2c_client = NULL;
}

static const struct i2c_device_id ocp81375_i2c_id[] = {
	{OCP81375_NAME, 0},
	{}
};
MODULE_DEVICE_TABLE(i2c, ocp81375_i2c_id);

static const struct of_device_id ocp81375_i2c_of_match[] = {
	{.compatible = OCP81375_DTNAME_I2C},
	{}
};
MODULE_DEVICE_TABLE(of, ocp81375_i2c_of_match);

static struct i2c_driver ocp81375_i2c_driver = {
	.driver = {
		.name = OCP81375_NAME,
		.of_match_table = ocp81375_i2c_of_match,
	},
	.probe = ocp81375_i2c_probe,
	.remove = ocp81375_i2c_remove,
	.id_table = ocp81375_i2c_id,
};

static int ocp81375_parse_dt(struct device *dev,
			     struct ocp81375_platform_data *pdata)
{
	struct device_node *np = dev->of_node;
	struct device_node *cnp;
	u32 decouple = 1;
	int i = 0;

	if (!np)
		return -ENODEV;

	if (of_property_read_u32(np, "decouple", &decouple))
		decouple = 1;
	ocp81375_decouple_mode = decouple;

	pdata->channel_num = of_get_child_count(np);
	if (!pdata->channel_num) {
		/* Default dual-channel mapping matching the V1816 flashlight_id table */
		pdata->channel_num = OCP81375_CHANNEL_NUM;
		pdata->dev_id = devm_kzalloc(dev,
			pdata->channel_num * sizeof(*pdata->dev_id), GFP_KERNEL);
		if (!pdata->dev_id)
			return -ENOMEM;

		pdata->dev_id[0].type = 0;
		pdata->dev_id[0].ct = 0;
		pdata->dev_id[0].part = 0;
		pdata->dev_id[0].channel = OCP81375_CHANNEL_CH2;
		pdata->dev_id[0].decouple = decouple;
		strscpy(pdata->dev_id[0].name, OCP81375_NAME, FLASHLIGHT_NAME_SIZE);

		pdata->dev_id[1].type = 1;
		pdata->dev_id[1].ct = 0;
		pdata->dev_id[1].part = 0;
		pdata->dev_id[1].channel = OCP81375_CHANNEL_CH1;
		pdata->dev_id[1].decouple = decouple;
		strscpy(pdata->dev_id[1].name, OCP81375_NAME, FLASHLIGHT_NAME_SIZE);
		return 0;
	}

	pdata->dev_id = devm_kzalloc(dev,
		pdata->channel_num * sizeof(*pdata->dev_id), GFP_KERNEL);
	if (!pdata->dev_id)
		return -ENOMEM;

	for_each_child_of_node(np, cnp) {
		of_property_read_u32(cnp, "type", &pdata->dev_id[i].type);
		of_property_read_u32(cnp, "ct", &pdata->dev_id[i].ct);
		of_property_read_u32(cnp, "part", &pdata->dev_id[i].part);
		of_property_read_u32(cnp, "channel", &pdata->dev_id[i].channel);
		pdata->dev_id[i].decouple = decouple;
		strscpy(pdata->dev_id[i].name, OCP81375_NAME, FLASHLIGHT_NAME_SIZE);
		i++;
	}

	return 0;
}

static int ocp81375_probe(struct platform_device *pdev)
{
	struct ocp81375_platform_data *pdata;
	int err, i;

	ocp81375_pinctrl_init(pdev);

	pdata = devm_kzalloc(&pdev->dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	err = ocp81375_parse_dt(&pdev->dev, pdata);
	if (err)
		return err;

	dev_set_drvdata(&pdev->dev, pdata);

	if (i2c_add_driver(&ocp81375_i2c_driver)) {
		pr_err("Failed to add i2c driver\n");
		return -ENODEV;
	}

	for (i = 0; i < pdata->channel_num; i++) {
		if (flashlight_dev_register_by_device_id(&pdata->dev_id[i],
							 &ocp81375_ops)) {
			pr_err("Failed to register flashlight ch %d\n", i);
			err = -EFAULT;
			goto err_unreg;
		}
	}

	pr_info("Probe done (%d channels).\n", pdata->channel_num);
	return 0;

err_unreg:
	while (--i >= 0)
		flashlight_dev_unregister_by_device_id(&pdata->dev_id[i]);
	i2c_del_driver(&ocp81375_i2c_driver);
	return err;
}

static void ocp81375_remove(struct platform_device *pdev)
{
	struct ocp81375_platform_data *pdata = dev_get_drvdata(&pdev->dev);
	int i;

	if (pdata) {
		for (i = 0; i < pdata->channel_num; i++)
			flashlight_dev_unregister_by_device_id(&pdata->dev_id[i]);
	}
	i2c_del_driver(&ocp81375_i2c_driver);
}

static const struct of_device_id ocp81375_of_match[] = {
	{.compatible = OCP81375_DTNAME},
	{}
};
MODULE_DEVICE_TABLE(of, ocp81375_of_match);

static struct platform_driver ocp81375_platform_driver = {
	.probe = ocp81375_probe,
	.remove = ocp81375_remove,
	.driver = {
		.name = OCP81375_NAME,
		.of_match_table = ocp81375_of_match,
	},
};

static int __init flashlight_ocp81375_init(void)
{
	return platform_driver_register(&ocp81375_platform_driver);
}

static void __exit flashlight_ocp81375_exit(void)
{
	platform_driver_unregister(&ocp81375_platform_driver);
}

module_init(flashlight_ocp81375_init);
module_exit(flashlight_ocp81375_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Infinix X676C Port");
MODULE_DESCRIPTION("OCP81375 / AW36515 Dual-LED Flash Driver");
