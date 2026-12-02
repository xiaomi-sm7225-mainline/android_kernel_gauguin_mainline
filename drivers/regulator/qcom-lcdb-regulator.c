// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm LCDB (LCD bias) on/off control, as found in the PM6150L.
 *
 * The LCDB provides the positive (boost + LDO) and negative (NCP) panel
 * bias. This driver only switches the module on and off as one supply;
 * the output voltages are left as the bootloader programmed them.
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define LCDB_INT_RT_STS			0x10
#define  LCDB_INT_RT_STS_VREG_OK	BIT(0)
#define LCDB_ENABLE_CTL1		0x46
#define  LCDB_ENABLE_CTL1_MODULE_EN	BIT(7)

/* Covers the soft start of the boost, LDO and NCP stages */
#define LCDB_VREG_OK_POLL_US		500
#define LCDB_VREG_OK_TIMEOUT_US		20000

struct qcom_lcdb {
	struct regulator_desc desc;
	u32 base;
};

static int qcom_lcdb_enable(struct regulator_dev *rdev)
{
	struct qcom_lcdb *lcdb = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret;

	ret = regulator_enable_regmap(rdev);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(rdev_get_regmap(rdev),
				       lcdb->base + LCDB_INT_RT_STS, val,
				       val & LCDB_INT_RT_STS_VREG_OK,
				       LCDB_VREG_OK_POLL_US,
				       LCDB_VREG_OK_TIMEOUT_US);
	if (ret)
		dev_err(rdev_get_dev(rdev), "output not ready: %d\n", ret);

	return ret;
}

static const struct regulator_ops qcom_lcdb_ops = {
	.enable = qcom_lcdb_enable,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static int qcom_lcdb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = {};
	struct regulator_dev *rdev;
	struct qcom_lcdb *lcdb;
	struct regmap *regmap;
	int ret;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	lcdb = devm_kzalloc(dev, sizeof(*lcdb), GFP_KERNEL);
	if (!lcdb)
		return -ENOMEM;

	ret = device_property_read_u32(dev, "reg", &lcdb->base);
	if (ret)
		return dev_err_probe(dev, ret, "no base address\n");

	lcdb->desc.name = "lcdb";
	lcdb->desc.of_match = NULL;
	lcdb->desc.type = REGULATOR_VOLTAGE;
	lcdb->desc.owner = THIS_MODULE;
	lcdb->desc.ops = &qcom_lcdb_ops;
	lcdb->desc.enable_reg = lcdb->base + LCDB_ENABLE_CTL1;
	lcdb->desc.enable_mask = LCDB_ENABLE_CTL1_MODULE_EN;

	config.dev = dev;
	config.regmap = regmap;
	config.driver_data = lcdb;
	config.of_node = dev->of_node;
	config.init_data = of_get_regulator_init_data(dev, dev->of_node,
						      &lcdb->desc);
	if (!config.init_data)
		return -ENOMEM;

	rdev = devm_regulator_register(dev, &lcdb->desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register regulator\n");

	return 0;
}

static const struct of_device_id qcom_lcdb_of_match[] = {
	{ .compatible = "qcom,pm6150l-lcdb" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_lcdb_of_match);

static struct platform_driver qcom_lcdb_driver = {
	.driver = {
		.name = "qcom-lcdb-regulator",
		.of_match_table = qcom_lcdb_of_match,
	},
	.probe = qcom_lcdb_probe,
};
module_platform_driver(qcom_lcdb_driver);

MODULE_DESCRIPTION("Qualcomm LCDB (LCD bias) regulator driver");
MODULE_LICENSE("GPL");
