// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW8624 LRA haptics driver
 *
 * Plays FF_RUMBLE effects in the chip's closed-loop continuous (CONT) mode,
 * which tracks the resonance of the actuator and needs no waveform data.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/regmap.h>

#define AW8624_ID_REG			0x00
#define AW8624_CHIP_ID			0x24
#define AW8624_SOFT_RESET		0xaa

#define AW8624_SYSST_REG		0x01
#define AW8624_SYSINT_REG		0x02
#define AW8624_SYSINTM_REG		0x03
#define AW8624_SYSINT_OV		BIT(6)
#define AW8624_SYSINT_UVLO		BIT(5)
#define AW8624_SYSINT_OCD		BIT(2)
#define AW8624_SYSINT_OT		BIT(1)

#define AW8624_SYSCTRL_REG		0x04
#define AW8624_SYSCTRL_RAMINIT		BIT(5)
#define AW8624_SYSCTRL_PLAY_MODE	GENMASK(3, 2)
#define AW8624_SYSCTRL_PLAY_MODE_RAM	0
#define AW8624_SYSCTRL_PLAY_MODE_CONT	2
#define AW8624_SYSCTRL_STANDBY		BIT(0)

#define AW8624_GO_REG			0x05
#define AW8624_GO			BIT(0)

#define AW8624_DATCTRL_REG		0x2b
#define AW8624_DATCTRL_FC		GENMASK(7, 6)
#define AW8624_DATCTRL_LPF		BIT(5)

#define AW8624_PWMPRC_REG		0x2d
#define AW8624_PWMPRC_EN		BIT(7)

#define AW8624_PWMDBG_REG		0x2e
#define AW8624_PWMDBG_PWM_MODE		GENMASK(6, 5)
#define AW8624_PWMDBG_PWM_24K		2

#define AW8624_WAVECTRL_REG		0x31
#define AW8624_WAVECTRL_NUM_OV_DRIVER	GENMASK(7, 4)

#define AW8624_SW_BRAKE_REG		0x39
#define AW8624_PRLVL_REG		0x3e
#define AW8624_PRLVL_EN			BIT(7)

#define AW8624_GLB_STATE_REG		0x47
#define AW8624_GLB_STATE_MASK		GENMASK(3, 0)
#define AW8624_GLB_STATE_STANDBY	0

#define AW8624_CONT_CTRL_REG		0x48
#define AW8624_CONT_CTRL_ZC_DETEC	BIT(7)
#define AW8624_CONT_CTRL_EN_CLOSE	BIT(3)
#define AW8624_CONT_CTRL_AUTO_BRK	BIT(0)

#define AW8624_F_PRE_H_REG		0x49
#define AW8624_F_PRE_L_REG		0x4a
#define AW8624_TD_H_REG			0x4b
#define AW8624_TD_L_REG			0x4c
#define AW8624_TSET_REG			0x4d
#define AW8624_THRS_BRA_END_REG		0x4f

#define AW8624_DETCTRL_REG		0x5f
#define AW8624_DETCTRL_PROTECT_NO_ACTION BIT(5)

#define AW8624_ADCTEST_REG		0x66
#define AW8624_ADCTEST_VBAT_HW_COMP	BIT(6)

#define AW8624_ZC_THRSH_H_REG		0x72
#define AW8624_ZC_THRSH_L_REG		0x73
#define AW8624_BEMF_VTHH_H_REG		0x74
#define AW8624_BEMF_VTHH_L_REG		0x75
#define AW8624_BEMF_VTHL_H_REG		0x76
#define AW8624_BEMF_VTHL_L_REG		0x77
#define AW8624_BEMF_NUM_REG		0x78
#define AW8624_BEMF_NUM_BRK		GENMASK(3, 0)
#define AW8624_TIME_NZC_REG		0x7a
#define AW8624_DRV_LVL_REG		0x7b
#define AW8624_DRV_LVL_OV_REG		0x7c
#define AW8624_MAX_REG			0x7f

/*
 * Actuator parameters. These are the values of the Xiaomi Mi 10T Lite 5G
 * (205 Hz LRA); they would have to become DT properties for other boards.
 */
#define AW8624_F0_DECIHZ		2050
#define AW8624_F0_COEFF			260
#define AW8624_CONT_TD			0xf06c
#define AW8624_CONT_ZC_THR		0x08f8
#define AW8624_CONT_NUM_BRK		3
#define AW8624_CONT_DRV_LVL		106
#define AW8624_CONT_DRV_LVL_OV		155
#define AW8624_TSET			0x11
#define AW8624_SW_BRAKE			0x2c
#define AW8624_BEMF_VTHH		0x0008
#define AW8624_BEMF_VTHL		0x03f8
/* 35 * 171 us = 5.985 ms without zero crossing */
#define AW8624_TIME_NZC			0x23

struct aw8624 {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct work_struct play_work;
	bool running;
};

static const struct regmap_config aw8624_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW8624_MAX_REG,
	.cache_type = REGCACHE_NONE,
};

static int aw8624_wait_standby(struct aw8624 *aw)
{
	unsigned int val;

	return regmap_read_poll_timeout(aw->regmap, AW8624_GLB_STATE_REG, val,
					FIELD_GET(AW8624_GLB_STATE_MASK, val) ==
						AW8624_GLB_STATE_STANDBY,
					1000, 100 * 1000);
}

static int aw8624_stop(struct aw8624 *aw)
{
	int err;

	err = regmap_clear_bits(aw->regmap, AW8624_GO_REG, AW8624_GO);
	if (err)
		return err;

	/* The chip brakes the actuator before it returns to standby */
	err = aw8624_wait_standby(aw);
	if (err)
		dev_warn(aw->dev, "did not reach standby: %d\n", err);

	return regmap_set_bits(aw->regmap, AW8624_SYSCTRL_REG,
			       AW8624_SYSCTRL_STANDBY);
}

static int aw8624_play_cont(struct aw8624 *aw)
{
	unsigned int f_pre = 1000000000 / (AW8624_F0_DECIHZ * AW8624_F0_COEFF);
	unsigned int val;
	int err;

	err = aw8624_stop(aw);
	if (err)
		return err;

	err = regmap_update_bits(aw->regmap, AW8624_SYSCTRL_REG,
				 AW8624_SYSCTRL_PLAY_MODE | AW8624_SYSCTRL_STANDBY,
				 FIELD_PREP(AW8624_SYSCTRL_PLAY_MODE,
					    AW8624_SYSCTRL_PLAY_MODE_CONT));
	if (err)
		return err;

	/* Clear stale interrupt status */
	err = regmap_read(aw->regmap, AW8624_SYSINT_REG, &val);
	if (err)
		return err;

	err = regmap_write(aw->regmap, AW8624_F_PRE_H_REG, f_pre >> 8);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_F_PRE_L_REG, f_pre & 0xff);
	if (!err)
		err = regmap_set_bits(aw->regmap, AW8624_DATCTRL_REG,
				      AW8624_DATCTRL_FC | AW8624_DATCTRL_LPF);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_CONT_CTRL_REG,
				   AW8624_CONT_CTRL_ZC_DETEC |
				   AW8624_CONT_CTRL_EN_CLOSE |
				   AW8624_CONT_CTRL_AUTO_BRK);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_TD_H_REG, AW8624_CONT_TD >> 8);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_TD_L_REG, AW8624_CONT_TD & 0xff);
	if (!err)
		err = regmap_update_bits(aw->regmap, AW8624_BEMF_NUM_REG,
					 AW8624_BEMF_NUM_BRK,
					 FIELD_PREP(AW8624_BEMF_NUM_BRK,
						    AW8624_CONT_NUM_BRK));
	if (!err)
		err = regmap_write(aw->regmap, AW8624_TIME_NZC_REG, AW8624_TIME_NZC);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_DRV_LVL_REG, AW8624_CONT_DRV_LVL);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_DRV_LVL_OV_REG,
				   AW8624_CONT_DRV_LVL_OV);
	if (err)
		return err;

	return regmap_set_bits(aw->regmap, AW8624_GO_REG, AW8624_GO);
}

static void aw8624_play_work(struct work_struct *work)
{
	struct aw8624 *aw = container_of(work, struct aw8624, play_work);
	int err;

	if (aw->running)
		err = aw8624_play_cont(aw);
	else
		err = aw8624_stop(aw);

	if (err)
		dev_err(aw->dev, "failed to %s playback: %d\n",
			aw->running ? "start" : "stop", err);
}

static int aw8624_play_effect(struct input_dev *input, void *data,
			      struct ff_effect *effect)
{
	struct aw8624 *aw = input_get_drvdata(input);
	bool running = effect->u.rumble.strong_magnitude ||
		       effect->u.rumble.weak_magnitude;

	/* The drive level is fixed; only start and stop */
	if (aw->running == running)
		return 0;

	aw->running = running;
	schedule_work(&aw->play_work);

	return 0;
}

static void aw8624_close(struct input_dev *input)
{
	struct aw8624 *aw = input_get_drvdata(input);

	cancel_work_sync(&aw->play_work);
	aw->running = false;
	aw8624_stop(aw);
}

static irqreturn_t aw8624_irq(int irq, void *data)
{
	struct aw8624 *aw = data;
	unsigned int status;
	int err;

	err = regmap_read(aw->regmap, AW8624_SYSINT_REG, &status);
	if (err)
		return IRQ_NONE;

	if (status & AW8624_SYSINT_OV)
		dev_err(aw->dev, "over voltage\n");
	if (status & AW8624_SYSINT_UVLO)
		dev_err(aw->dev, "under voltage lockout\n");
	if (status & AW8624_SYSINT_OCD)
		dev_err(aw->dev, "over current\n");
	if (status & AW8624_SYSINT_OT)
		dev_err(aw->dev, "over temperature\n");

	return IRQ_HANDLED;
}

static int aw8624_hw_init(struct aw8624 *aw)
{
	struct regmap *map = aw->regmap;
	unsigned int val;
	int err;

	err = regmap_write(map, AW8624_ID_REG, AW8624_SOFT_RESET);
	if (err)
		return err;
	usleep_range(1000, 2000);

	err = regmap_set_bits(map, AW8624_SYSCTRL_REG, AW8624_SYSCTRL_STANDBY);
	if (!err)
		err = regmap_update_bits(map, AW8624_PWMDBG_REG,
					 AW8624_PWMDBG_PWM_MODE,
					 FIELD_PREP(AW8624_PWMDBG_PWM_MODE,
						    AW8624_PWMDBG_PWM_24K));
	/*
	 * As the vendor driver: the protection events are reported through the
	 * interrupt, but do not shut the output down.
	 */
	if (!err)
		err = regmap_set_bits(map, AW8624_DETCTRL_REG,
				      AW8624_DETCTRL_PROTECT_NO_ACTION);
	if (!err)
		err = regmap_clear_bits(map, AW8624_PWMPRC_REG, AW8624_PWMPRC_EN);
	if (!err)
		err = regmap_clear_bits(map, AW8624_PRLVL_REG, AW8624_PRLVL_EN);
	if (!err)
		err = regmap_set_bits(map, AW8624_ADCTEST_REG,
				      AW8624_ADCTEST_VBAT_HW_COMP);
	if (!err)
		err = regmap_write(map, AW8624_SW_BRAKE_REG, AW8624_SW_BRAKE);
	if (!err)
		err = regmap_write(map, AW8624_THRS_BRA_END_REG, 0);
	if (!err)
		err = regmap_clear_bits(map, AW8624_WAVECTRL_REG,
					AW8624_WAVECTRL_NUM_OV_DRIVER);
	if (!err)
		err = regmap_write(map, AW8624_ZC_THRSH_H_REG,
				   AW8624_CONT_ZC_THR >> 8);
	if (!err)
		err = regmap_write(map, AW8624_ZC_THRSH_L_REG,
				   AW8624_CONT_ZC_THR & 0xff);
	if (!err)
		err = regmap_write(map, AW8624_TSET_REG, AW8624_TSET);
	if (!err)
		err = regmap_write(map, AW8624_BEMF_VTHH_H_REG, AW8624_BEMF_VTHH >> 8);
	if (!err)
		err = regmap_write(map, AW8624_BEMF_VTHH_L_REG, AW8624_BEMF_VTHH & 0xff);
	if (!err)
		err = regmap_write(map, AW8624_BEMF_VTHL_H_REG, AW8624_BEMF_VTHL >> 8);
	if (!err)
		err = regmap_write(map, AW8624_BEMF_VTHL_L_REG, AW8624_BEMF_VTHL & 0xff);
	if (err)
		return err;

	/* Clear the interrupt status, then unmask the protection interrupts */
	err = regmap_read(map, AW8624_SYSINT_REG, &val);
	if (err)
		return err;

	return regmap_clear_bits(map, AW8624_SYSINTM_REG,
				 AW8624_SYSINT_UVLO | AW8624_SYSINT_OCD |
				 AW8624_SYSINT_OT);
}

static int aw8624_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw8624 *aw;
	unsigned int id;
	int err;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->dev = dev;
	INIT_WORK(&aw->play_work, aw8624_play_work);

	aw->regmap = devm_regmap_init_i2c(client, &aw8624_regmap_config);
	if (IS_ERR(aw->regmap))
		return dev_err_probe(dev, PTR_ERR(aw->regmap),
				     "failed to allocate register map\n");

	/* Hold the chip in reset, then release it */
	aw->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(aw->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(aw->reset_gpio),
				     "failed to get the reset GPIO\n");
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(aw->reset_gpio, 0);
	usleep_range(5000, 6000);

	err = regmap_read(aw->regmap, AW8624_ID_REG, &id);
	if (err)
		return dev_err_probe(dev, err, "failed to read the chip ID\n");
	if (id != AW8624_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected chip ID 0x%02x\n", id);

	err = aw8624_hw_init(aw);
	if (err)
		return dev_err_probe(dev, err, "failed to initialize the chip\n");

	if (client->irq) {
		err = devm_request_threaded_irq(dev, client->irq, NULL, aw8624_irq,
						IRQF_ONESHOT, "aw8624", aw);
		if (err)
			return dev_err_probe(dev, err, "failed to request the IRQ\n");
	}

	aw->input = devm_input_allocate_device(dev);
	if (!aw->input)
		return -ENOMEM;

	aw->input->name = "aw8624_haptics";
	aw->input->close = aw8624_close;
	input_set_drvdata(aw->input, aw);
	input_set_capability(aw->input, EV_FF, FF_RUMBLE);

	err = input_ff_create_memless(aw->input, NULL, aw8624_play_effect);
	if (err)
		return dev_err_probe(dev, err, "failed to create the FF device\n");

	err = input_register_device(aw->input);
	if (err)
		return dev_err_probe(dev, err, "failed to register the input device\n");

	return 0;
}

static const struct of_device_id aw8624_of_match[] = {
	{ .compatible = "awinic,aw8624" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw8624_of_match);

static struct i2c_driver aw8624_driver = {
	.driver = {
		.name = "aw8624",
		.of_match_table = aw8624_of_match,
	},
	.probe = aw8624_probe,
};
module_i2c_driver(aw8624_driver);

MODULE_DESCRIPTION("Awinic AW8624 LRA haptics driver");
MODULE_LICENSE("GPL");
