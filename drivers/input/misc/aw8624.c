// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW8624 LRA haptics driver
 *
 * Plays FF_RUMBLE effects in the chip's closed-loop continuous (CONT) mode,
 * which tracks the resonance of the actuator and needs no waveform data.
 *
 * Short effects (clicks, ticks) are FF_PERIODIC effects with an FF_CUSTOM
 * waveform: custom_data[0] is the index of a waveform in the chip's SRAM,
 * loaded from the board's waveform firmware on first use, and the magnitude
 * sets the playback gain.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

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

#define AW8624_WAVSEQ1_REG		0x07
#define AW8624_WAVSEQ2_REG		0x08
#define AW8624_WAVLOOP1_REG		0x0f
#define AW8624_WAVLOOP1_SEQ1		GENMASK(7, 4)

#define AW8624_BASE_ADDRH_REG		0x21
#define AW8624_BASE_ADDRL_REG		0x22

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
#define AW8624_DATDBG_REG		0x3b
#define AW8624_PRLVL_REG		0x3e
#define AW8624_PRLVL_EN			BIT(7)

#define AW8624_RAMADDRH_REG		0x40
#define AW8624_RAMADDRL_REG		0x41
#define AW8624_RAMDATA_REG		0x42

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

/*
 * Waveform firmware: big-endian 16-bit sum of all following bytes, big-endian
 * 16-bit SRAM base address, then the SRAM image written from that address: a
 * version byte followed by a table of big-endian {start, end} sample
 * addresses, one entry per waveform, and the 8-bit signed samples.
 */
#define AW8624_FW_NAME			"aw8624_haptic.bin"
#define AW8624_FW_HDR_LEN		4
#define AW8624_MAX_WAVES		127
/* RAM playback runs at 24 kHz */
#define AW8624_RAM_RATE_HZ		24000
/* Time allowed for the brake after a RAM waveform */
#define AW8624_RAM_BRAKE_MS		30
/* Unity playback gain */
#define AW8624_GAIN_MAX			0x80

#define AW8624_FF_EFFECTS		16

struct aw8624_effect {
	unsigned int wave;	/* 0: CONT mode rumble */
	unsigned int gain;	/* 0: silent */
	unsigned int length_ms;	/* 0: until stopped */
};

struct aw8624 {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct work_struct play_work;
	struct delayed_work stop_work;
	struct mutex lock;	/* serialises playback and the SRAM load */

	struct aw8624_effect effects[AW8624_FF_EFFECTS];
	int play_id;		/* effect to play, -1: stop; under the input event_lock */

	bool fw_loaded;
	unsigned int num_waves;
	u16 wave_len[AW8624_MAX_WAVES + 1];	/* in samples, by index */
};

static bool aw8624_noinc_reg(struct device *dev, unsigned int reg)
{
	return reg == AW8624_RAMDATA_REG;
}

static const struct regmap_config aw8624_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW8624_MAX_REG,
	.writeable_noinc_reg = aw8624_noinc_reg,
	.readable_noinc_reg = aw8624_noinc_reg,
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

static int aw8624_play_ram(struct aw8624 *aw, unsigned int wave,
			   unsigned int gain)
{
	unsigned int val;
	int err;

	err = aw8624_stop(aw);
	if (err)
		return err;

	err = regmap_update_bits(aw->regmap, AW8624_SYSCTRL_REG,
				 AW8624_SYSCTRL_PLAY_MODE | AW8624_SYSCTRL_STANDBY,
				 FIELD_PREP(AW8624_SYSCTRL_PLAY_MODE,
					    AW8624_SYSCTRL_PLAY_MODE_RAM));
	if (err)
		return err;

	err = regmap_read(aw->regmap, AW8624_SYSINT_REG, &val);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_WAVSEQ1_REG, wave);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_WAVSEQ2_REG, 0);
	if (!err)
		err = regmap_clear_bits(aw->regmap, AW8624_WAVLOOP1_REG,
					AW8624_WAVLOOP1_SEQ1);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_DATDBG_REG, gain);
	if (err)
		return err;

	return regmap_set_bits(aw->regmap, AW8624_GO_REG, AW8624_GO);
}

static int aw8624_parse_waves(struct aw8624 *aw, const u8 *ram, size_t len,
			      unsigned int base)
{
	unsigned int first, start, end, i, n;

	/* The table ends where the first waveform starts */
	if (len < 5)
		return -EINVAL;
	first = get_unaligned_be16(ram + 1);
	if (first < base + 5 || first >= base + len)
		return -EINVAL;
	n = (first - base - 1) / 4;
	if (n > AW8624_MAX_WAVES)
		return -EINVAL;

	for (i = 0; i < n; i++) {
		start = get_unaligned_be16(ram + 1 + 4 * i);
		end = get_unaligned_be16(ram + 3 + 4 * i);
		if (start < first || end < start || end >= base + len)
			return -EINVAL;
		aw->wave_len[i + 1] = end - start + 1;
	}
	aw->num_waves = n;

	return 0;
}

static int aw8624_load_fw(struct aw8624 *aw)
{
	const struct firmware *fw;
	unsigned int base;
	size_t len, i;
	u16 sum = 0;
	u8 *buf;
	int err, ret;

	if (aw->fw_loaded)
		return 0;

	err = request_firmware(&fw, AW8624_FW_NAME, aw->dev);
	if (err)
		return err;

	err = -EINVAL;
	if (fw->size <= AW8624_FW_HDR_LEN) {
		dev_err(aw->dev, "%s is too short\n", AW8624_FW_NAME);
		goto out;
	}
	for (i = 2; i < fw->size; i++)
		sum += fw->data[i];
	if (sum != get_unaligned_be16(fw->data)) {
		dev_err(aw->dev, "%s: bad checksum\n", AW8624_FW_NAME);
		goto out;
	}

	base = get_unaligned_be16(fw->data + 2);
	len = fw->size - AW8624_FW_HDR_LEN;
	err = aw8624_parse_waves(aw, fw->data + AW8624_FW_HDR_LEN, len, base);
	if (err) {
		dev_err(aw->dev, "%s: bad waveform table\n", AW8624_FW_NAME);
		goto out;
	}

	buf = kmalloc(len, GFP_KERNEL);
	if (!buf) {
		err = -ENOMEM;
		goto out;
	}

	err = aw8624_stop(aw);
	if (!err)
		err = regmap_set_bits(aw->regmap, AW8624_SYSCTRL_REG,
				      AW8624_SYSCTRL_RAMINIT);
	if (err)
		goto out_free;

	err = regmap_write(aw->regmap, AW8624_BASE_ADDRH_REG, base >> 8);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_BASE_ADDRL_REG, base & 0xff);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_RAMADDRH_REG, base >> 8);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_RAMADDRL_REG, base & 0xff);
	/* The SRAM address increments with each data byte */
	if (!err)
		err = regmap_noinc_write(aw->regmap, AW8624_RAMDATA_REG,
					 fw->data + AW8624_FW_HDR_LEN, len);

	/* Read the image back to make sure it is complete */
	if (!err)
		err = regmap_write(aw->regmap, AW8624_RAMADDRH_REG, base >> 8);
	if (!err)
		err = regmap_write(aw->regmap, AW8624_RAMADDRL_REG, base & 0xff);
	if (!err)
		err = regmap_noinc_read(aw->regmap, AW8624_RAMDATA_REG, buf, len);
	if (!err && memcmp(buf, fw->data + AW8624_FW_HDR_LEN, len)) {
		dev_err(aw->dev, "SRAM verification failed\n");
		err = -EIO;
	}

	ret = regmap_clear_bits(aw->regmap, AW8624_SYSCTRL_REG,
				AW8624_SYSCTRL_RAMINIT);
	if (!err)
		err = ret;
	if (!err) {
		aw->fw_loaded = true;
		dev_info(aw->dev, "loaded %u waveforms (%zu bytes at 0x%04x)\n",
			 aw->num_waves, len, base);
	}

out_free:
	kfree(buf);
out:
	release_firmware(fw);
	return err;
}

static void aw8624_play_work(struct work_struct *work)
{
	struct aw8624 *aw = container_of(work, struct aw8624, play_work);
	struct aw8624_effect effect = { };
	struct input_dev *input = aw->input;
	int err, id;

	spin_lock_irq(&input->event_lock);
	id = aw->play_id;
	spin_unlock_irq(&input->event_lock);

	guard(mutex)(&aw->lock);

	cancel_delayed_work(&aw->stop_work);

	if (id >= 0)
		effect = aw->effects[id];
	if (!effect.gain) {
		err = aw8624_stop(aw);
		goto out;
	}

	if (effect.wave)
		err = aw8624_play_ram(aw, effect.wave, effect.gain);
	else
		err = aw8624_play_cont(aw);
	if (!err && effect.length_ms)
		schedule_delayed_work(&aw->stop_work,
				      msecs_to_jiffies(effect.length_ms));

out:
	if (err)
		dev_err(aw->dev, "failed to %s playback: %d\n",
			id < 0 ? "stop" : "start", err);
}

static void aw8624_stop_work(struct work_struct *work)
{
	struct aw8624 *aw = container_of(to_delayed_work(work), struct aw8624,
					 stop_work);
	int err;

	guard(mutex)(&aw->lock);

	err = aw8624_stop(aw);
	if (err)
		dev_err(aw->dev, "failed to stop playback: %d\n", err);
}

static int aw8624_upload(struct input_dev *input, struct ff_effect *effect,
			 struct ff_effect *old)
{
	struct aw8624 *aw = input_get_drvdata(input);
	struct aw8624_effect e = { .length_ms = effect->replay.length };
	s16 wave;
	int err;

	switch (effect->type) {
	case FF_RUMBLE:
		/* The drive level is fixed */
		e.gain = effect->u.rumble.strong_magnitude ||
			 effect->u.rumble.weak_magnitude;
		break;

	case FF_PERIODIC:
		if (effect->u.periodic.waveform != FF_CUSTOM ||
		    effect->u.periodic.custom_len < 1)
			return -EINVAL;
		if (copy_from_user(&wave, effect->u.periodic.custom_data,
				   sizeof(wave)))
			return -EFAULT;

		scoped_guard(mutex, &aw->lock) {
			err = aw8624_load_fw(aw);
			if (err) {
				dev_err(aw->dev, "failed to load %s: %d\n",
					AW8624_FW_NAME, err);
				return err;
			}
			if (wave < 1 || wave > aw->num_waves ||
			    aw->wave_len[wave] <= 1)
				return -EINVAL;
			if (!e.length_ms)
				e.length_ms = DIV_ROUND_UP(aw->wave_len[wave] * 1000,
							   AW8624_RAM_RATE_HZ) +
					      AW8624_RAM_BRAKE_MS;
		}

		e.wave = wave;
		e.gain = DIV_ROUND_CLOSEST(abs(effect->u.periodic.magnitude) *
					   AW8624_GAIN_MAX, 0x7fff);
		break;

	default:
		return -EINVAL;
	}

	guard(mutex)(&aw->lock);
	aw->effects[effect->id] = e;

	return 0;
}

static int aw8624_playback(struct input_dev *input, int effect_id, int value)
{
	struct aw8624 *aw = input_get_drvdata(input);

	/* Called with the input event_lock held */
	aw->play_id = value ? effect_id : -1;
	schedule_work(&aw->play_work);

	return 0;
}

static void aw8624_close(struct input_dev *input)
{
	struct aw8624 *aw = input_get_drvdata(input);

	cancel_work_sync(&aw->play_work);
	cancel_delayed_work_sync(&aw->stop_work);

	guard(mutex)(&aw->lock);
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
	aw->play_id = -1;
	INIT_WORK(&aw->play_work, aw8624_play_work);
	INIT_DELAYED_WORK(&aw->stop_work, aw8624_stop_work);
	err = devm_mutex_init(dev, &aw->lock);
	if (err)
		return err;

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
	input_set_capability(aw->input, EV_FF, FF_PERIODIC);
	input_set_capability(aw->input, EV_FF, FF_CUSTOM);

	err = input_ff_create(aw->input, AW8624_FF_EFFECTS);
	if (err)
		return dev_err_probe(dev, err, "failed to create the FF device\n");

	aw->input->ff->upload = aw8624_upload;
	aw->input->ff->playback = aw8624_playback;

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
