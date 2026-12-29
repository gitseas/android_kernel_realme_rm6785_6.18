// SPDX-License-Identifier: GPL-2.0
/*
 * WL2864C 7-channel camera LDO driver for Realme RM6785 (ported from 4.19).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>

#include "camera_ldo.h"

static struct i2c_client *camera_ldo_i2c_client;
static struct pinctrl *camera_ldo_pctrl;

static const char *const camera_ldo_state_name[CAMERA_LDO_GPIO_STATE_MAX] = {
	"camera_ldo_gpio_enp0",
	"camera_ldo_gpio_enp1",
};

void camera_ldo_set_en_ldo(CAMERA_LDO_SELECT ldonum, unsigned int en)
{
	s32 ret;
	unsigned int value;

	if (!camera_ldo_i2c_client || ldonum >= CAMERA_LDO_MAX) {
		pr_err("[camera_ldo] invalid client or ldonum=%d\n", ldonum);
		return;
	}

	ret = i2c_smbus_read_byte_data(camera_ldo_i2c_client, CAMERA_LDO_LDO_EN_ADDR);
	if (ret < 0) {
		pr_err("[camera_ldo] read EN failed: %d\n", ret);
		return;
	}

	value = en ? (ret | BIT(ldonum)) : (ret & ~BIT(ldonum));
	i2c_smbus_write_byte_data(camera_ldo_i2c_client, CAMERA_LDO_LDO_EN_ADDR, value);
	pr_debug("[camera_ldo] en ldo=%d en=%u: %#x -> %#x\n", ldonum, en, ret, value);
}
EXPORT_SYMBOL_GPL(camera_ldo_set_en_ldo);

/*
 * LDO1/LDO2: Vout = 0.6 V + val * 0.0125 V
 * LDO3..LDO7: Vout = 1.2 V + val * 0.0125 V
 */
void camera_ldo_set_ldo_value(CAMERA_LDO_SELECT ldonum, unsigned int value)
{
	unsigned int ldo_out;
	unsigned char regaddr;

	if (!camera_ldo_i2c_client || ldonum >= CAMERA_LDO_MAX) {
		pr_err("[camera_ldo] invalid client or ldonum=%d\n", ldonum);
		return;
	}

	switch (ldonum) {
	case CAMERA_LDO_DVDD1:
	case CAMERA_LDO_DVDD2:
		if (value < 600) {
			pr_err("[camera_ldo] invalid DVDD mV=%u\n", value);
			return;
		}
		ldo_out = (value - 600) * 80 / 1000;
		break;
	case CAMERA_LDO_AVDD1:
	case CAMERA_LDO_AVDD2:
	case CAMERA_LDO_VDDAF:
	case CAMERA_LDO_VDDOIS:
	case CAMERA_LDO_VDDIO:
		if (value < 1200) {
			pr_err("[camera_ldo] invalid LDO mV=%u\n", value);
			return;
		}
		ldo_out = (value - 1200) * 80 / 1000;
		break;
	default:
		return;
	}

	regaddr = ldonum + CAMERA_LDO_LDO1_OUT_ADDR;
	i2c_smbus_write_byte_data(camera_ldo_i2c_client, regaddr, ldo_out);
	pr_debug("[camera_ldo] ldo=%d mV=%u reg=%#x val=%#x\n",
		 ldonum, value, regaddr, ldo_out);
}
EXPORT_SYMBOL_GPL(camera_ldo_set_ldo_value);

static int camera_ldo_set_state(const char *name)
{
	struct pinctrl_state *state;

	if (!camera_ldo_pctrl)
		return -ENODEV;

	state = pinctrl_lookup_state(camera_ldo_pctrl, name);
	if (IS_ERR(state)) {
		pr_err("[camera_ldo] pinctrl state '%s' failed: %ld\n",
		       name, PTR_ERR(state));
		return PTR_ERR(state);
	}

	return pinctrl_select_state(camera_ldo_pctrl, state);
}

void camera_ldo_gpio_select_state(CAMERA_LDO_GPIO_STATE s)
{
	if ((unsigned int)s >= CAMERA_LDO_GPIO_STATE_MAX)
		return;
	camera_ldo_set_state(camera_ldo_state_name[s]);
}
EXPORT_SYMBOL_GPL(camera_ldo_gpio_select_state);

static int camera_ldo_dts_probe(struct platform_device *pdev)
{
	struct pinctrl *pctrl;

	pctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(pctrl)) {
		dev_err(&pdev->dev, "cannot get camera_ldo pinctrl: %ld\n",
			PTR_ERR(pctrl));
		return PTR_ERR(pctrl);
	}

	camera_ldo_pctrl = pctrl;
	dev_info(&pdev->dev, "camera_ldo pinctrl ready\n");
	return 0;
}

static void camera_ldo_dts_remove(struct platform_device *pdev)
{
	camera_ldo_pctrl = NULL;
}

static int camera_ldo_i2c_probe(struct i2c_client *client)
{
	s32 rev;

	camera_ldo_i2c_client = client;
	camera_ldo_gpio_select_state(CAMERA_LDO_GPIO_STATE_ENP0);
	rev = i2c_smbus_read_byte_data(client, CAMERA_LDO_CHIP_REV_ADDR);
	dev_info(&client->dev, "WL2864C camera_ldo probed addr=%#x rev=%d\n",
		 client->addr, rev);
	return 0;
}

static void camera_ldo_i2c_remove(struct i2c_client *client)
{
	camera_ldo_i2c_client = NULL;
}

static const struct of_device_id gpio_of_match[] = {
	{ .compatible = "mediatek,gpio_camera_ldo" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpio_of_match);

static const struct of_device_id i2c_of_match[] = {
	{ .compatible = "mediatek,i2c_camera_ldo" },
	{ }
};
MODULE_DEVICE_TABLE(of, i2c_of_match);

static const struct i2c_device_id camera_ldo_i2c_id[] = {
	{ "camera_ldo_I2C", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, camera_ldo_i2c_id);

static struct platform_driver camera_ldo_platform_driver = {
	.probe = camera_ldo_dts_probe,
	.remove = camera_ldo_dts_remove,
	.driver = {
		.name = "camera_ldo_DTS",
		.of_match_table = gpio_of_match,
	},
};

static struct i2c_driver camera_ldo_i2c_driver = {
	.id_table = camera_ldo_i2c_id,
	.probe = camera_ldo_i2c_probe,
	.remove = camera_ldo_i2c_remove,
	.driver = {
		.name = "camera_ldo_I2C",
		.of_match_table = i2c_of_match,
	},
};

static int __init camera_ldo_init(void)
{
	int ret;

	ret = platform_driver_register(&camera_ldo_platform_driver);
	if (ret)
		return ret;

	ret = i2c_add_driver(&camera_ldo_i2c_driver);
	if (ret) {
		platform_driver_unregister(&camera_ldo_platform_driver);
		return ret;
	}

	return 0;
}

static void __exit camera_ldo_exit(void)
{
	i2c_del_driver(&camera_ldo_i2c_driver);
	platform_driver_unregister(&camera_ldo_platform_driver);
}

module_init(camera_ldo_init);
module_exit(camera_ldo_exit);

MODULE_AUTHOR("AmyGuo <guohuiqing@huaqin.com>");
MODULE_DESCRIPTION("WL2864C MTK External Camera LDO Driver");
MODULE_LICENSE("GPL");
