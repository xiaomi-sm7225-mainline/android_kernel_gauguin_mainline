// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2025, Marc Lainez <marc.lainez@gmail.com>
 * Copyright (c) 2026, Val Packett <val@packett.cool>
 *
 * Qualcomm QGauge (QG) fuel gauge driver (PMI632, PM6150, ...).
 *
 * The QG hardware block provides battery voltage and current measurement
 * via FIFO-based sampling, open circuit voltage (OCV) measurement during
 * sleep states, and coulomb counting through V/I accumulators.
 *
 * This driver exposes battery state via the power_supply subsystem.
 * SOC is computed in-kernel using OCV-to-capacity lookup tables from
 * the monitored-battery simple-battery node.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/devm-helpers.h>
#include <linux/errno.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/timekeeping.h>

/* Peripheral type register */
#define QG_PERPH_TYPE			0x04
#define QG_PERPH_TYPE_VALUE		0x0D

/* Peripheral subtype register: current ADC range */
#define QG_PERPH_SUBTYPE		0x05
#define QG_PERPH_SUBTYPE_IBAT_10A	0x04

/* Status registers */
#define QG_STATUS1			0x08
#define  QG_STATUS1_BATT_PRESENT	BIT(0)

#define QG_STATUS2			0x09
#define  QG_STATUS2_GOOD_OCV		BIT(1)

#define QG_STATUS3			0x0A
#define  QG_STATUS3_FIFO_RT_COUNT	GENMASK(3, 0)

/* Data control */
#define QG_DATA_CTL1			0x41
#define  QG_DATA_CTL1_MASTER_HOLD	BIT(0)

#define QG_DATA_CTL2			0x42
#define  QG_DATA_CTL2_BURST_AVG_HOLD	BIT(0)

/* S2 (normal) measurement: each FIFO entry averages 2^(n+1) samples */
#define QG_S2_NORMAL_MEAS_CTL2		0x51
#define  QG_S2_NUM_OF_ACCUM		GENMASK(2, 0)

/* OCV data registers (16-bit little-endian) */
#define QG_S7_PON_OCV_V		0x70
#define QG_S3_GOOD_OCV_V		0x74

/* S2 (normal-mode) running-average data registers */
#define QG_S2_NORMAL_AVG_V		0x80
#define QG_S2_NORMAL_AVG_I		0x82

/* Running accumulator of the FIFO entry being built (24-bit sums) */
#define QG_I_ACCUM_RT			0x8B
#define QG_ACCUM_CNT_RT			0x8E

/* FIFO data registers */
#define QG_V_FIFO0			0x90
#define QG_I_FIFO0			0xA0

/* Last ADC data registers */
#define QG_LAST_ADC_V			0xC0
#define QG_LAST_ADC_I			0xC2
#define QG_LAST_BURST_AVG_I		0xC6

/* Sentinel value indicating FIFO entry is not yet written */
#define QG_FIFO_RESET_VAL		0x8000

/* Maximum hardware FIFO depth */
#define QG_MAX_FIFO_LENGTH		8

/* SDAM (shared direct access memory) offsets */
#define QG_SDAM_VALID_OFFSET		0x46	/* 1-byte validity marker */
#define QG_SDAM_LEARNED_CAPACITY_OFFSET	0x68	/* 2-byte, mAh */

#define QG_OCV_STALE_SECS		180

/* Charge counting between OCV measurements: battery current sample period */
#define QG_CC_PERIOD_MS			5000

/*
 * End of charge: report 100 % until unplugged or until the capacity has
 * dropped this much (top-up charges keep it), then step down one percent
 * per QG_FULL_RAMP_MS until the estimate is reached again.
 */
#define QG_FULL_HOLD_DROP		5
#define QG_FULL_RAMP_MS			(2 * 60 * MSEC_PER_SEC)

struct qcom_qg {
	struct device *dev;
	struct regmap *regmap;
	unsigned int base;

	struct power_supply *psy;
	struct power_supply_battery_info *batt_info;

	struct iio_channel *batt_therm;
	struct nvmem_device *sdam;

	struct mutex lock; /* protects the FIFO/burst hold register sequences */
	int fifo_done_irq;

	/* Current ADC resolution: depends on the range (5 A or 10 A) */
	unsigned int ibat_lsb_na;

	/* Cached measurements (updated from IRQs and on-demand reads) */
	unsigned int vbat_uv;
	int ibat_ua;
	unsigned int ocv_uv;
	time64_t ocv_time;
	bool batt_present;

	/*
	 * Charge counting: the OCV is only measured when the battery current
	 * stays very low (sleep), so between measurements the capacity is
	 * the one at the last OCV plus the charge counted since.
	 */
	struct mutex cc_lock; /* protects the charge counting state */
	struct delayed_work cc_work;
	int anchor_cap;		/* capacity at the last OCV, -1: not computed */
	s64 cc_uah;		/* charge into the battery since the last OCV */
	ktime_t cc_last;

	/* End of charge, also under cc_lock */
	bool full;		/* the charger has terminated: report 100 % */
	int full_raw;		/* the estimated capacity when it did */
	bool ramp;		/* stepping down from 100 % to the estimate */
	ktime_t ramp_start;
};

static inline unsigned int qg_raw_to_uv(u16 raw)
{
	return div_u64(194637ULL * raw, 1000);
}

static inline int qg_raw_to_ua(struct qcom_qg *qg, s16 raw)
{
	/*
	 * Hardware convention: positive = discharge, negative = charge.
	 * Power supply class convention (ABI): positive = charge.
	 */
	return -div_s64((s64)qg->ibat_lsb_na * raw, 1000);
}

static int qg_read16(struct qcom_qg *qg, unsigned int reg, u16 *val)
{
	int ret;
	__le16 raw;

	ret = regmap_bulk_read(qg->regmap, qg->base + reg, &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = le16_to_cpu(raw);
	return 0;
}

static int qg_master_hold(struct qcom_qg *qg, bool hold)
{
	int ret;

	/* Clear first (required for 0->1 transition to latch) */
	ret = regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL1,
				 QG_DATA_CTL1_MASTER_HOLD, 0);
	if (ret)
		return ret;

	if (hold)
		ret = regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL1,
					 QG_DATA_CTL1_MASTER_HOLD,
					 QG_DATA_CTL1_MASTER_HOLD);

	return ret;
}

static int qg_read_battery_present(struct qcom_qg *qg, bool *present)
{
	unsigned int val;
	int ret;

	ret = regmap_read(qg->regmap, qg->base + QG_STATUS1, &val);
	if (ret)
		return ret;

	*present = !!(val & QG_STATUS1_BATT_PRESENT);
	return 0;
}

static int qg_read_vbat(struct qcom_qg *qg, unsigned int *vbat_uv)
{
	u16 raw;
	int ret;

	ret = qg_read16(qg, QG_LAST_ADC_V, &raw);
	if (ret)
		return ret;

	*vbat_uv = qg_raw_to_uv(raw);
	return 0;
}

static int qg_read_ibat(struct qcom_qg *qg, int *ibat_ua)
{
	u16 raw;
	int ret;

	guard(mutex)(&qg->lock);

	/* Hold the burst average register to get a coherent reading */
	ret = regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL2,
				 QG_DATA_CTL2_BURST_AVG_HOLD,
				 QG_DATA_CTL2_BURST_AVG_HOLD);
	if (ret)
		return ret;

	ret = qg_read16(qg, QG_LAST_BURST_AVG_I, &raw);

	/* Always release the hold, even if the read failed */
	regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL2,
			   QG_DATA_CTL2_BURST_AVG_HOLD, 0);

	if (ret)
		return ret;

	*ibat_ua = qg_raw_to_ua(qg, (s16)raw);
	return 0;
}

static int qg_read_ocv(struct qcom_qg *qg, unsigned int reg,
		       unsigned int *ocv_uv)
{
	u16 raw;
	int ret;

	ret = qg_read16(qg, reg, &raw);
	if (ret)
		return ret;

	*ocv_uv = qg_raw_to_uv(raw);
	return 0;
}

static int qg_read_temperature(struct qcom_qg *qg, int *temp_decidegc)
{
	int ret, val;

	lockdep_assert_not_held(&qg->lock);

	if (!qg->batt_therm)
		return -ENODEV;

	ret = iio_read_channel_processed(qg->batt_therm, &val);
	if (ret < 0)
		return ret;

	/* SPMI ADC5 bat_therm channel returns millidegrees */
	*temp_decidegc = DIV_ROUND_CLOSEST(val, 100);

	return 0;
}

static bool qg_ocv_valid(struct qcom_qg *qg)
{
	return qg->ocv_uv &&
	       ktime_get_seconds() - qg->ocv_time <= QG_OCV_STALE_SECS;
}

static int qg_read_fifo_vbat(struct qcom_qg *qg)
{
	unsigned int count_reg;
	unsigned int fifo_count;
	u64 vbat_sum = 0;
	unsigned int valid = 0;
	u16 raw;
	int ret, i;

	guard(mutex)(&qg->lock);

	ret = qg_master_hold(qg, true);
	if (ret)
		return ret;

	ret = regmap_read(qg->regmap, qg->base + QG_STATUS3, &count_reg);
	if (ret)
		goto release;

	fifo_count = FIELD_GET(QG_STATUS3_FIFO_RT_COUNT, count_reg);
	fifo_count = min_t(unsigned int, fifo_count, QG_MAX_FIFO_LENGTH);

	for (i = 0; i < fifo_count; i++) {
		ret = qg_read16(qg, QG_V_FIFO0 + i * 2, &raw);
		if (ret)
			goto release;

		if (raw == QG_FIFO_RESET_VAL)
			continue;

		vbat_sum += qg_raw_to_uv(raw);
		valid++;
	}

	if (valid)
		qg->vbat_uv = div_u64(vbat_sum, valid);

release:
	qg_master_hold(qg, false);
	return ret;
}

/* Restart the FIFO and the accumulator: they then hold new samples only */
static int qg_fifo_restart(struct qcom_qg *qg)
{
	int ret;

	guard(mutex)(&qg->lock);

	ret = qg_master_hold(qg, true);
	if (ret)
		return ret;

	return qg_master_hold(qg, false);
}

/*
 * Average battery current over the samples taken since the FIFO was last
 * restarted. The QG keeps sampling while the SoC is suspended, so this is
 * the current drawn while asleep. Restarts the FIFO.
 */
static int qg_read_fifo_ibat(struct qcom_qg *qg, int *ibat_ua,
			     unsigned int *nsamples)
{
	unsigned int count_reg, ctl2, acc_cnt, fifo_count, per_entry;
	s64 sum = 0;
	u8 acc[3];
	u16 raw;
	int ret, i;

	guard(mutex)(&qg->lock);

	ret = qg_master_hold(qg, true);
	if (ret)
		return ret;

	ret = regmap_read(qg->regmap, qg->base + QG_STATUS3, &count_reg);
	if (ret)
		goto release;

	ret = regmap_read(qg->regmap, qg->base + QG_S2_NORMAL_MEAS_CTL2, &ctl2);
	if (ret)
		goto release;

	ret = regmap_read(qg->regmap, qg->base + QG_ACCUM_CNT_RT, &acc_cnt);
	if (ret)
		goto release;

	ret = regmap_bulk_read(qg->regmap, qg->base + QG_I_ACCUM_RT, acc,
			       sizeof(acc));
	if (ret)
		goto release;

	per_entry = 2 << FIELD_GET(QG_S2_NUM_OF_ACCUM, ctl2);
	fifo_count = min_t(unsigned int,
			   FIELD_GET(QG_STATUS3_FIFO_RT_COUNT, count_reg),
			   QG_MAX_FIFO_LENGTH);

	*nsamples = 0;
	for (i = 0; i < fifo_count; i++) {
		ret = qg_read16(qg, QG_I_FIFO0 + i * 2, &raw);
		if (ret)
			goto release;

		if (raw == QG_FIFO_RESET_VAL)
			continue;

		sum += (s64)(s16)raw * per_entry;
		*nsamples += per_entry;
	}

	if (acc_cnt) {
		sum += sign_extend32(acc[0] | acc[1] << 8 | acc[2] << 16, 23);
		*nsamples += acc_cnt;
	}

	if (*nsamples)
		*ibat_ua = qg_raw_to_ua(qg, div_s64(sum, *nsamples));
	else
		ret = -ENODATA;

release:
	qg_master_hold(qg, false);
	return ret;
}

/* A new OCV was measured: restart charge counting from it */
static void qg_cc_reanchor(struct qcom_qg *qg)
{
	guard(mutex)(&qg->cc_lock);
	qg->anchor_cap = -1;
	qg->cc_uah = 0;
	qg->cc_last = ktime_get_boottime();
}

static void qg_update_full(struct qcom_qg *qg, struct power_supply *psy);

static void qg_cc_work(struct work_struct *work)
{
	struct qcom_qg *qg = container_of(work, struct qcom_qg, cc_work.work);
	ktime_t now;
	int ibat_ua;

	if (qg->batt_present && !qg_read_ibat(qg, &ibat_ua)) {
		scoped_guard(mutex, &qg->cc_lock) {
			now = ktime_get_boottime();
			qg->cc_uah += div_s64((s64)ibat_ua *
					      ktime_ms_delta(now, qg->cc_last),
					      MSEC_PER_SEC * 3600);
			qg->cc_last = now;
		}
	}

	qg_update_full(qg, qg->psy);

	schedule_delayed_work(&qg->cc_work, msecs_to_jiffies(QG_CC_PERIOD_MS));
}

static int qg_update_ocv(struct qcom_qg *qg)
{
	unsigned int status2;
	unsigned int ocv_uv;
	int ret;

	lockdep_assert_held(&qg->lock);

	ret = regmap_read(qg->regmap, qg->base + QG_STATUS2, &status2);
	if (ret)
		return ret;

	/* Clear the sticky register by writing back */
	regmap_write(qg->regmap, qg->base + QG_STATUS2, 0);

	if (!(status2 & QG_STATUS2_GOOD_OCV))
		return 0;

	ret = qg_read_ocv(qg, QG_S3_GOOD_OCV_V, &ocv_uv);
	if (ret)
		return ret;

	qg->ocv_uv = ocv_uv;
	qg->ocv_time = ktime_get_seconds();
	qg_cc_reanchor(qg);

	return 0;
}

/* Capacity at the last OCV, in percent */
static int qg_get_ocv_capacity(struct qcom_qg *qg, int *capacity)
{
	int temp_decidegc;
	int cap, ret;

	if (!qg->batt_info)
		return -ENODATA;

	/*
	 * Without OCV, it's impossible to calculate state-of-charge.
	 * Well, you could try, but you'd get *massive* load swings.
	 */
	if (!qg->ocv_uv)
		return -ENODATA;

	ret = qg_read_temperature(qg, &temp_decidegc);
	if (ret)
		temp_decidegc = 250; /* default 25.0 degC */

	/* The OCV tables are indexed in degrees Celsius */
	cap = power_supply_batinfo_ocv2cap(qg->batt_info, qg->ocv_uv,
					   DIV_ROUND_CLOSEST(temp_decidegc, 10));
	if (cap < 0)
		return cap;

	*capacity = clamp(cap, 0, 100);

	return 0;
}

/* Charge in the battery: at the last OCV plus counted since, in uAh */
static int qg_get_charge_now(struct qcom_qg *qg, int *charge_uah)
{
	int full, ret;

	if (!qg->batt_info || qg->batt_info->charge_full_design_uah <= 0)
		return -ENODATA;
	full = qg->batt_info->charge_full_design_uah;

	guard(mutex)(&qg->cc_lock);

	if (qg->anchor_cap < 0) {
		ret = qg_get_ocv_capacity(qg, &qg->anchor_cap);
		if (ret) {
			qg->anchor_cap = -1;
			return ret;
		}
	}

	*charge_uah = clamp_t(s64, div_s64((s64)qg->anchor_cap * full, 100) +
			      qg->cc_uah, 0, full);
	return 0;
}

static int qg_get_raw_capacity(struct qcom_qg *qg, int *capacity)
{
	int charge_uah, ret;

	ret = qg_get_charge_now(qg, &charge_uah);
	if (ret)
		return ret;

	*capacity = clamp(DIV_ROUND_CLOSEST(charge_uah * 100LL /* % */,
					    qg->batt_info->charge_full_design_uah),
			  0, 100);
	return 0;
}

/*
 * The battery is full when the charger terminates, but the estimate from
 * the OCV tables and charge counting is a few percent short at that point
 * (more so with a higher termination current). Report 100 % then, and
 * come back down to the estimate gradually instead of jumping.
 */
static int qg_get_capacity(struct qcom_qg *qg, int *capacity)
{
	int raw, ramp, ret;

	ret = qg_get_raw_capacity(qg, &raw);
	if (ret)
		return ret;

	guard(mutex)(&qg->cc_lock);

	if (qg->full) {
		*capacity = 100;
		return 0;
	}

	if (qg->ramp) {
		ramp = 100 - div_s64(ktime_ms_delta(ktime_get_boottime(),
						    qg->ramp_start),
				     QG_FULL_RAMP_MS);
		if (ramp > raw) {
			*capacity = ramp;
			return 0;
		}
		qg->ramp = false;
	}

	*capacity = raw;
	return 0;
}

static void qg_update_full(struct qcom_qg *qg, struct power_supply *psy)
{
	union power_supply_propval val;
	bool online, done, changed = false;
	int raw;

	if (!qg->batt_present || qg_get_raw_capacity(qg, &raw))
		return;

	online = power_supply_am_i_supplied(psy) > 0;
	done = online &&
	       !power_supply_get_property_from_supplier(psy,
							POWER_SUPPLY_PROP_STATUS,
							&val) &&
	       val.intval == POWER_SUPPLY_STATUS_FULL;

	scoped_guard(mutex, &qg->cc_lock) {
		if (done && !qg->full) {
			qg->full = true;
			qg->full_raw = raw;
			changed = true;
		} else if (qg->full &&
			   (!online || raw <= qg->full_raw - QG_FULL_HOLD_DROP)) {
			qg->full = false;
			qg->ramp = true;
			qg->ramp_start = ktime_get_boottime();
			changed = true;
		}
	}

	if (changed) {
		dev_info(qg->dev, "end of charge %s at %d %%\n",
			done ? "reached" : "left", raw);
		power_supply_changed(psy);
	}
}

static void qg_external_power_changed(struct power_supply *psy)
{
	qg_update_full(power_supply_get_drvdata(psy), psy);
}

static int qg_get_charge_full(struct qcom_qg *qg, int *charge_uah)
{
	u8 valid;
	__le16 raw;
	int ret;

	if (!qg->sdam)
		return -ENODATA;

	ret = nvmem_device_read(qg->sdam, QG_SDAM_VALID_OFFSET, 1, &valid);
	if (ret < 0)
		return ret;
	if (ret != 1 || !valid)
		return -ENODATA;

	ret = nvmem_device_read(qg->sdam, QG_SDAM_LEARNED_CAPACITY_OFFSET,
				sizeof(raw), &raw);
	if (ret < 0)
		return ret;
	if (ret != sizeof(raw))
		return -EIO;

	/* 0 mAh means no full-charge learning cycle has completed yet */
	if (!le16_to_cpu(raw))
		return -ENODATA;

	*charge_uah = le16_to_cpu(raw) * 1000;

	return 0;
}

static int qg_get_health(struct qcom_qg *qg, int *health)
{
	struct power_supply_battery_info *info = qg->batt_info;
	int temp_decidegc;
	int ret;

	if (!qg->batt_present) {
		*health = POWER_SUPPLY_HEALTH_UNKNOWN;
		return 0;
	}

	if (info) {
		ret = qg_read_temperature(qg, &temp_decidegc);

		/* No thermistor is not a health fault */
		if (ret && ret != -ENODEV)
			return ret;

		if (!ret) {
			/*
			 * The limits are in degrees Celsius; unset ones are
			 * INT_MIN/INT_MAX and never match.
			 */
			int temp = DIV_ROUND_CLOSEST(temp_decidegc, 10);

			if (temp >= info->temp_alert_max) {
				*health = POWER_SUPPLY_HEALTH_HOT;
				return 0;
			}
			if (temp <= info->temp_alert_min) {
				*health = POWER_SUPPLY_HEALTH_COLD;
				return 0;
			}
			if (temp >= info->temp_max) {
				*health = POWER_SUPPLY_HEALTH_WARM;
				return 0;
			}
			if (temp <= info->temp_min) {
				*health = POWER_SUPPLY_HEALTH_COOL;
				return 0;
			}
		}
	}

	*health = POWER_SUPPLY_HEALTH_GOOD;

	/* Unset design voltages are -EINVAL */
	if (info && qg->vbat_uv) {
		if (info->voltage_min_design_uv > 0 &&
		    qg->vbat_uv < info->voltage_min_design_uv)
			*health = POWER_SUPPLY_HEALTH_DEAD;
		else if (info->voltage_max_design_uv > 0 &&
			 qg->vbat_uv > info->voltage_max_design_uv)
			*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	}

	return 0;
}

static irqreturn_t qg_fifo_done_irq(int irq, void *data)
{
	struct qcom_qg *qg = data;
	int ret;

	ret = qg_read_fifo_vbat(qg);
	if (ret)
		dev_warn_once(qg->dev, "Failed to read FIFO: %d\n", ret);

	power_supply_changed(qg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t qg_good_ocv_irq(int irq, void *data)
{
	struct qcom_qg *qg = data;

	scoped_guard(mutex, &qg->lock)
		qg_update_ocv(qg);

	power_supply_changed(qg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t qg_batt_missing_irq(int irq, void *data)
{
	struct qcom_qg *qg = data;
	bool present;

	if (!qg_read_battery_present(qg, &present))
		qg->batt_present = present;

	power_supply_changed(qg->psy);

	return IRQ_HANDLED;
}

static int qg_get_property(struct power_supply *psy,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	struct qcom_qg *qg = power_supply_get_drvdata(psy);
	int ret;

	/*
	 * Not locking the mutex as we can't hold locks across the
	 * temperature ADC read. No writes here, should be fine.
	 */

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = qg->batt_present;
		return 0;

	case POWER_SUPPLY_PROP_STATUS:
		if (!qg->batt_present) {
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			return 0;
		}
		ret = power_supply_am_i_supplied(psy);
		if (ret < 0 && ret != -ENODEV)
			return ret;
		if (ret <= 0) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
		/*
		 * Being supplied does not mean charging: the charger may be
		 * done, limited below the system load or disabled. Use the
		 * battery state to tell.
		 */
		{
			int capacity, ibat_ua;

			if (!qg_get_capacity(qg, &capacity) && capacity >= 100)
				val->intval = POWER_SUPPLY_STATUS_FULL;
			else if (!qg_read_ibat(qg, &ibat_ua) && ibat_ua > 0)
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
			else
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}
		return 0;

	case POWER_SUPPLY_PROP_HEALTH:
		return qg_get_health(qg, &val->intval);

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!qg->batt_present)
			return -ENODATA;
		/* Refresh from last ADC register */
		ret = qg_read_vbat(qg, &qg->vbat_uv);
		if (ret)
			return ret;
		val->intval = qg->vbat_uv;
		return 0;

	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!qg->batt_present)
			return -ENODATA;
		ret = qg_read_ibat(qg, &qg->ibat_ua);
		if (ret)
			return ret;
		val->intval = qg->ibat_ua;
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		if (!qg->batt_present)
			return -ENODATA;
		if (!qg_ocv_valid(qg))
			return -ENODATA;
		val->intval = qg->ocv_uv;
		return 0;

	case POWER_SUPPLY_PROP_CAPACITY:
		if (!qg->batt_present)
			return -ENODATA;
		return qg_get_capacity(qg, &val->intval);

	case POWER_SUPPLY_PROP_TEMP:
		if (!qg->batt_present)
			return -ENODATA;
		return qg_read_temperature(qg, &val->intval);

	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		if (!qg->batt_info || qg->batt_info->voltage_max_design_uv < 0)
			return -ENODATA;
		val->intval = qg->batt_info->voltage_max_design_uv;
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		if (!qg->batt_info || qg->batt_info->voltage_min_design_uv < 0)
			return -ENODATA;
		val->intval = qg->batt_info->voltage_min_design_uv;
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!qg->batt_info ||
		    qg->batt_info->charge_full_design_uah < 0)
			return -ENODATA;
		val->intval = qg->batt_info->charge_full_design_uah;
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_FULL:
		return qg_get_charge_full(qg, &val->intval);

	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		if (!qg->batt_present)
			return -ENODATA;
		return qg_get_charge_now(qg, &val->intval);

	case POWER_SUPPLY_PROP_VOLTAGE_AVG: {
		u16 raw;

		if (!qg->batt_present)
			return -ENODATA;
		ret = qg_read16(qg, QG_S2_NORMAL_AVG_V, &raw);
		if (ret)
			return ret;
		/* Not written yet (e.g. right after boot) */
		if (raw == QG_FIFO_RESET_VAL)
			return -ENODATA;
		val->intval = qg_raw_to_uv(raw);
		return 0;
	}

	case POWER_SUPPLY_PROP_CURRENT_AVG: {
		u16 raw;

		if (!qg->batt_present)
			return -ENODATA;
		ret = qg_read16(qg, QG_S2_NORMAL_AVG_I, &raw);
		if (ret)
			return ret;
		if (raw == QG_FIFO_RESET_VAL)
			return -ENODATA;
		val->intval = qg_raw_to_ua(qg, (s16)raw);
		return 0;
	}

	default:
		return -EINVAL;
	}
}

static enum power_supply_property qg_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_TEMP,
};

static const struct power_supply_desc qg_psy_desc = {
	.name = "qcom-qg",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = qg_properties,
	.num_properties = ARRAY_SIZE(qg_properties),
	.get_property = qg_get_property,
	.external_power_changed = qg_external_power_changed,
};

static int qg_get_optional_irq(struct qcom_qg *qg, struct platform_device *pdev,
			       const char *name, irq_handler_t handler)
{
	int irq, ret;

	irq = platform_get_irq_byname_optional(pdev, name);
	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(qg->dev, irq, NULL, handler,
					IRQF_ONESHOT, name, qg);
	if (ret)
		return dev_err_probe(qg->dev, ret,
				     "Failed to request %s IRQ", name);

	return irq;
}

static int qcom_qg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_qg *qg;
	struct power_supply_config psy_cfg = {};
	unsigned int perph_type, perph_subtype;
	int ret;

	qg = devm_kzalloc(dev, sizeof(*qg), GFP_KERNEL);
	if (!qg)
		return -ENOMEM;

	qg->dev = dev;
	mutex_init(&qg->lock);
	mutex_init(&qg->cc_lock);
	qg->anchor_cap = -1;

	qg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!qg->regmap)
		return dev_err_probe(dev, -ENODEV,
				     "Failed to get parent regmap");

	ret = device_property_read_u32(dev, "reg", &qg->base);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read reg property");

	ret = regmap_read(qg->regmap, qg->base + QG_PERPH_TYPE, &perph_type);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read peripheral type");

	if (perph_type != QG_PERPH_TYPE_VALUE)
		return dev_err_probe(dev, -ENODEV,
				     "Unexpected peripheral type: 0x%02x",
				     perph_type);

	ret = regmap_read(qg->regmap, qg->base + QG_PERPH_SUBTYPE, &perph_subtype);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read peripheral subtype");

	/* 10 A range (e.g. PM7250B): twice the step of the 5 A one */
	qg->ibat_lsb_na = perph_subtype == QG_PERPH_SUBTYPE_IBAT_10A ?
			  305176 : 152588;

	ret = qg_read_battery_present(qg, &qg->batt_present);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read battery presence");

	ret = qg_read_ocv(qg, QG_S7_PON_OCV_V, &qg->ocv_uv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read PON OCV");

	qg->ocv_time = ktime_get_seconds();
	qg->cc_last = ktime_get_boottime();

	ret = qg_read_vbat(qg, &qg->vbat_uv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read battery voltage");

	qg->batt_therm = devm_iio_channel_get(dev, "batt-therm");
	if (IS_ERR(qg->batt_therm)) {
		ret = PTR_ERR(qg->batt_therm);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_dbg(dev, "No batt-therm IIO channel: %d\n", ret);
		qg->batt_therm = NULL;
	}

	qg->sdam = devm_nvmem_device_get(dev, NULL);
	if (IS_ERR(qg->sdam)) {
		ret = PTR_ERR(qg->sdam);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_dbg(dev, "No SDAM nvmem device: %d\n", ret);
		qg->sdam = NULL;
	}

	psy_cfg.drv_data = qg;
	psy_cfg.fwnode = dev_fwnode(dev);

	qg->psy = devm_power_supply_register(dev, &qg_psy_desc, &psy_cfg);
	if (IS_ERR(qg->psy))
		return dev_err_probe(dev, PTR_ERR(qg->psy),
				     "Failed to register power supply");

	/* Allocated on the power supply device, freed together with it */
	ret = power_supply_get_battery_info(qg->psy, &qg->batt_info);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get battery info");

	ret = qg_get_optional_irq(qg, pdev, "fifo-done", qg_fifo_done_irq);
	if (ret < 0 && ret != -ENXIO)
		return ret;
	qg->fifo_done_irq = max(ret, 0);

	ret = qg_get_optional_irq(qg, pdev, "good-ocv", qg_good_ocv_irq);
	if (ret < 0 && ret != -ENXIO)
		return ret;

	ret = qg_get_optional_irq(qg, pdev, "batt-missing",
				  qg_batt_missing_irq);
	if (ret < 0 && ret != -ENXIO)
		return ret;

	platform_set_drvdata(pdev, qg);

	ret = devm_delayed_work_autocancel(dev, &qg->cc_work, qg_cc_work);
	if (ret)
		return ret;
	schedule_delayed_work(&qg->cc_work, msecs_to_jiffies(QG_CC_PERIOD_MS));

	dev_dbg(dev, "QG: batt=%s OCV=%u uV VBAT=%u uV\n",
		qg->batt_present ? "present" : "absent",
		qg->ocv_uv, qg->vbat_uv);

	return 0;
}

static int qcom_qg_suspend(struct device *dev)
{
	struct qcom_qg *qg = dev_get_drvdata(dev);

	/*
	 * The QG hardware FSM will automatically transition to sleep
	 * states (S3) and measure OCV. Nothing special is needed here
	 * beyond ensuring we pick up the new OCV on resume.
	 */
	dev_dbg(qg->dev, "Suspending, last OCV=%u uV\n", qg->ocv_uv);

	/*
	 * Count up to now and stop: the awake current must not be applied
	 * to the time asleep. The sleep current is taken from the samples
	 * the QG collects while suspended, so restart the FIFO here and keep
	 * the FIFO-done handler from restarting it before resume reads it.
	 */
	cancel_delayed_work_sync(&qg->cc_work);
	qg_cc_work(&qg->cc_work.work);
	cancel_delayed_work_sync(&qg->cc_work);

	if (qg->fifo_done_irq)
		disable_irq(qg->fifo_done_irq);

	if (qg_fifo_restart(qg))
		dev_warn(qg->dev, "Failed to restart the FIFO\n");

	return 0;
}

static int qcom_qg_resume(struct device *dev)
{
	struct qcom_qg *qg = dev_get_drvdata(dev);
	unsigned int nsamples = 0;
	int ibat_ua = 0, ret;
	s64 slept_ms;

	/* Add the charge drawn while asleep */
	ret = qg_read_fifo_ibat(qg, &ibat_ua, &nsamples);

	if (qg->fifo_done_irq)
		enable_irq(qg->fifo_done_irq);

	scoped_guard(mutex, &qg->cc_lock) {
		ktime_t now = ktime_get_boottime();

		slept_ms = ktime_ms_delta(now, qg->cc_last);
		if (!ret && qg->batt_present)
			qg->cc_uah += div_s64((s64)ibat_ua * slept_ms,
					      MSEC_PER_SEC * 3600);
		qg->cc_last = now;
	}

	dev_dbg(qg->dev, "Slept %lld ms, %u samples, ibat %d uA (%d)\n",
		slept_ms, nsamples, ibat_ua, ret);

	/*
	 * After resume, the hardware may have measured a good OCV during
	 * the sleep state. Check for it and update our cached value.
	 * Also refresh the battery voltage.
	 */
	scoped_guard(mutex, &qg->lock)
		qg_update_ocv(qg);

	qg_read_vbat(qg, &qg->vbat_uv);

	schedule_delayed_work(&qg->cc_work, msecs_to_jiffies(QG_CC_PERIOD_MS));

	dev_dbg(qg->dev, "Resumed, OCV=%u uV VBAT=%u uV\n",
		qg->ocv_uv, qg->vbat_uv);

	power_supply_changed(qg->psy);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(qcom_qg_pm_ops,
				qcom_qg_suspend, qcom_qg_resume);

static const struct of_device_id qcom_qg_of_match[] = {
	{ .compatible = "qcom,pm6150-qg" },
	{ .compatible = "qcom,pm7250b-qg" },
	{ .compatible = "qcom,pmi632-qg" },
	{}
};
MODULE_DEVICE_TABLE(of, qcom_qg_of_match);

static struct platform_driver qcom_qg_driver = {
	.driver = {
		.name = "qcom-qg",
		.of_match_table = qcom_qg_of_match,
		.pm = pm_sleep_ptr(&qcom_qg_pm_ops),
	},
	.probe = qcom_qg_probe,
};
module_platform_driver(qcom_qg_driver);

MODULE_DESCRIPTION("Qualcomm QGauge fuel gauge driver");
MODULE_AUTHOR("Marc Lainez <marc.lainez@gmail.com>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
