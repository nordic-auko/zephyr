/*
 * Copyright (c) 2025 Nordic Semiconductor ASA
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <zephyr/drivers/charger.h>
#include <zephyr/drivers/mfd/npm13xx.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/linear_range.h>

LOG_MODULE_REGISTER(npm13xx_charger, CONFIG_CHARGER_LOG_LEVEL);

/* nPM13xx base addresses */
#define CHGR_BASE 0x03U
#define VBUS_BASE 0x02U

/* nPM13xx charger register offsets */
#define CHGR_OFFSET_ERR_CLR     0x00U
#define CHGR_OFFSET_EN_SET      0x04U
#define CHGR_OFFSET_EN_CLR      0x05U
#define CHGR_OFFSET_DIS_SET     0x06U
#define CHGR_OFFSET_ISET        0x08U
#define CHGR_OFFSET_ISET_DISCHG 0x0AU
#define CHGR_OFFSET_VTERM       0x0CU
#define CHGR_OFFSET_VTERM_R     0x0DU
#define CHGR_OFFSET_TRICKLE_SEL 0x0EU
#define CHGR_OFFSET_ITERM_SEL   0x0FU
#define CHGR_OFFSET_NTC_TEMPS   0x10U
#define CHGR_OFFSET_DIE_TEMPS   0x18U
#define CHGR_OFFSET_CHG_STAT    0x34U
#define CHGR_OFFSET_ERR_REASON  0x36U
#define CHGR_OFFSET_VBATLOW_EN  0x50U

/* CHGRSTATUS register bits - Ref: PS v1.2 Section 6.2.5 */
#define CHGR_STATUS_CHARGEENABLED_Msk   BIT(0)
#define CHGR_STATUS_SUPPLEMENT_Msk      BIT(1)
#define CHGR_STATUS_TRICKLECHARGE_Msk   BIT(2)
#define CHGR_STATUS_CCCHARGE_Msk        BIT(3)
#define CHGR_STATUS_CVCHARGE_Msk        BIT(4)
#define CHGR_STATUS_BATTERYRECHARGE_Msk BIT(5)
#define CHGR_STATUS_CHARGEDONE_Msk      BIT(6)
#define CHGR_STATUS_DIETERMERROR_Msk    BIT(7)

/* CHGRERRREASON register bits - Ref: PS v1.2 */
#define CHGR_ERR_NTCCOLD_Msk  BIT(0)
#define CHGR_ERR_NTCCOOL_Msk  BIT(1)
#define CHGR_ERR_NTCWARM_Msk  BIT(2)
#define CHGR_ERR_NTCHOT_Msk   BIT(3)
#define CHGR_ERR_VTERM_Msk    BIT(4)
#define CHGR_ERR_RECHARGE_Msk BIT(5)
#define CHGR_ERR_VBATLOW_Msk  BIT(6)
#define CHGR_ERR_THERMAL_Msk  BIT(7)

/* nPM13xx VBUS register offsets */
#define VBUS_OFFSET_ILIMUPDATE  0x00U
#define VBUS_OFFSET_ILIM        0x01U
#define VBUS_OFFSET_ILIMSTARTUP 0x02U
#define VBUS_OFFSET_STATUS      0x07U

/* VBUS status masks */
#define VBUS_STATUS_PRESENT_Msk 0x01U

/* NTC temp register masks */
#define NTCTEMP_MSB_SHIFT 2U
#define NTCTEMP_LSB_MASK  0x03U

/* Die temp register masks */
#define DIETEMP_MSB_SHIFT 2U
#define DIETEMP_LSB_MASK  0x03U

/* Dietemp calculation constants - Ref: PS v1.2 Section 7.1.4 */
#define DIETEMP_OFFSET_MDEGC 394670
#define DIETEMP_FACTOR_MUL   3963000
#define DIETEMP_FACTOR_DIV   5000

/* nPM1300 charge current is split across two registers (MSB + LSB) */
#define ISET_NPM1300_LSB_SHIFT 1U

/* Allowed values for nPM1300 discharge limit register (in half-mA units) */
static const uint16_t npm1300_discharge_limits[] = {84U, 415U};

/* Per-chip linear ranges for termination voltage */
#define NPM1300_CHARGER_VOLT_RANGES \
	{LINEAR_RANGE_INIT(3500000, 50000, 0U, 3U), LINEAR_RANGE_INIT(4000000, 50000, 4U, 13U)}
#define NPM1304_CHARGER_VOLT_RANGES \
	{LINEAR_RANGE_INIT(3600000, 50000, 0U, 1U), LINEAR_RANGE_INIT(4000000, 50000, 2U, 15U)}

/* Per-chip linear ranges for charge current */
#define NPM1300_CHARGER_CURRENT_RANGE LINEAR_RANGE_INIT(32000, 2000, 16U, 400U)
#define NPM1304_CHARGER_CURRENT_RANGE LINEAR_RANGE_INIT(4000, 500, 8U, 200U)

/* Linear range for VBUS input current limit */
static const struct linear_range vbus_current_range = LINEAR_RANGE_INIT(100000, 100000, 1U, 15U);

struct npm13xx_charger_config {
	const struct device *mfd;
	const struct linear_range term_volt_ranges[2U];
	const struct linear_range current_range;
	int32_t term_microvolt;
	int32_t term_warm_microvolt;
	int32_t current_microamp;
	int32_t vbus_limit_microamp;
	int32_t temp_thresholds[4U];
	int32_t dietemp_thresholds[2U];
	uint32_t thermistor_ohms;
	uint16_t thermistor_beta;
	uint8_t dischg_limit_idx;
	uint8_t trickle_sel;
	uint8_t iterm_sel;
	bool charging_enable;
	bool vbatlow_charge_enable;
	bool disable_recharge;
};

static uint32_t calc_ntc_res(const struct npm13xx_charger_config *const config,
			     int32_t temp_mdegc)
{
	/* Ref: PS v1.2 Section 7.1.4: NTC resistance at a given temperature */
	float inv_t0 = 1.f / 298.15f;
	float temp_k = (float)temp_mdegc / 1000.f + 273.15f;
	float inv_temp_k = 1.f / temp_k;

	return (uint32_t)((float)config->thermistor_ohms *
			  expf((float)config->thermistor_beta * (inv_temp_k - inv_t0)));
}

static int set_ntc_thresholds(const struct npm13xx_charger_config *const config)
{
	for (uint8_t idx = 0U; idx < 4U; idx++) {
		if (config->temp_thresholds[idx] < INT32_MAX) {
			uint32_t res = calc_ntc_res(config, config->temp_thresholds[idx]);

			/* Ref: Datasheet Figure 14: Battery temperature ADC code */
			uint16_t code = (uint16_t)((1024U * res) / (res + config->thermistor_ohms));

			int ret = mfd_npm13xx_reg_write_burst(
				config->mfd, CHGR_BASE,
				CHGR_OFFSET_NTC_TEMPS + (idx * 2U),
				(uint8_t[]){code >> NTCTEMP_MSB_SHIFT, code & NTCTEMP_LSB_MASK},
				2U);

			if (ret != 0) {
				return ret;
			}
		}
	}

	return 0;
}

static int set_dietemp_thresholds(const struct npm13xx_charger_config *const config)
{
	for (uint8_t idx = 0U; idx < 2U; idx++) {
		if (config->dietemp_thresholds[idx] < INT32_MAX) {
			/* Ref: Datasheet section 6.2.6: Charger thermal regulation */
			int32_t numerator =
				(DIETEMP_OFFSET_MDEGC - config->dietemp_thresholds[idx]) *
				DIETEMP_FACTOR_DIV;
			uint16_t code = (uint16_t)DIV_ROUND_CLOSEST(numerator, DIETEMP_FACTOR_MUL);

			int ret = mfd_npm13xx_reg_write_burst(
				config->mfd, CHGR_BASE,
				CHGR_OFFSET_DIE_TEMPS + (idx * 2U),
				(uint8_t[]){code >> DIETEMP_MSB_SHIFT, code & DIETEMP_LSB_MASK},
				2U);

			if (ret != 0) {
				return ret;
			}
		}
	}

	return 0;
}

static int npm13xx_charger_enable(const struct device *dev, const bool enable)
{
	const struct npm13xx_charger_config *config = dev->config;
	int ret;

	if (enable) {
		ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_ERR_CLR, 1U);
		if (ret != 0) {
			return ret;
		}
		return mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_EN_SET, 1U);
	}

	return mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_EN_CLR, 1U);
}

static int npm13xx_charger_get_prop(const struct device *dev, const charger_prop_t prop,
				    union charger_propval *val)
{
	const struct npm13xx_charger_config *config = dev->config;
	uint8_t reg;
	uint16_t idx;
	int ret;

	switch (prop) {
	case CHARGER_PROP_ONLINE:
		ret = mfd_npm13xx_reg_read(config->mfd, VBUS_BASE, VBUS_OFFSET_STATUS, &reg);
		if (ret != 0) {
			return ret;
		}
		val->online = (reg & VBUS_STATUS_PRESENT_Msk) ? CHARGER_ONLINE_FIXED
							       : CHARGER_ONLINE_OFFLINE;
		return 0;

	case CHARGER_PROP_STATUS:
		ret = mfd_npm13xx_reg_read(config->mfd, CHGR_BASE, CHGR_OFFSET_CHG_STAT, &reg);
		if (ret != 0) {
			return ret;
		}

		if (reg & CHGR_STATUS_CHARGEDONE_Msk) {
			val->status = CHARGER_STATUS_FULL;
		} else if (reg & (CHGR_STATUS_TRICKLECHARGE_Msk | CHGR_STATUS_CCCHARGE_Msk |
				  CHGR_STATUS_CVCHARGE_Msk)) {
			val->status = CHARGER_STATUS_CHARGING;
		} else if (!(reg & CHGR_STATUS_CHARGEENABLED_Msk)) {
			val->status = CHARGER_STATUS_DISCHARGING;
		} else {
			val->status = CHARGER_STATUS_NOT_CHARGING;
		}
		return 0;

	case CHARGER_PROP_CHARGE_TYPE:
		ret = mfd_npm13xx_reg_read(config->mfd, CHGR_BASE, CHGR_OFFSET_CHG_STAT, &reg);
		if (ret != 0) {
			return ret;
		}

		if (reg & CHGR_STATUS_TRICKLECHARGE_Msk) {
			val->charge_type = CHARGER_CHARGE_TYPE_TRICKLE;
		} else if (reg & (CHGR_STATUS_CCCHARGE_Msk | CHGR_STATUS_CVCHARGE_Msk)) {
			val->charge_type = CHARGER_CHARGE_TYPE_FAST;
		} else {
			val->charge_type = CHARGER_CHARGE_TYPE_NONE;
		}
		return 0;

	case CHARGER_PROP_HEALTH:
		ret = mfd_npm13xx_reg_read(config->mfd, CHGR_BASE, CHGR_OFFSET_CHG_STAT, &reg);
		if (ret != 0) {
			return ret;
		}

		if (reg & CHGR_STATUS_DIETERMERROR_Msk) {
			val->health = CHARGER_HEALTH_OVERHEAT;
			return 0;
		}

		ret = mfd_npm13xx_reg_read(config->mfd, CHGR_BASE, CHGR_OFFSET_ERR_REASON, &reg);
		if (ret != 0) {
			return ret;
		}

		if (reg & CHGR_ERR_THERMAL_Msk) {
			val->health = CHARGER_HEALTH_OVERHEAT;
		} else if (reg & CHGR_ERR_NTCCOLD_Msk) {
			val->health = CHARGER_HEALTH_COLD;
		} else if (reg & CHGR_ERR_NTCHOT_Msk) {
			val->health = CHARGER_HEALTH_HOT;
		} else if (reg & CHGR_ERR_NTCCOOL_Msk) {
			val->health = CHARGER_HEALTH_COOL;
		} else if (reg & CHGR_ERR_NTCWARM_Msk) {
			val->health = CHARGER_HEALTH_WARM;
		} else if (reg != 0U) {
			val->health = CHARGER_HEALTH_UNSPEC_FAILURE;
		} else {
			val->health = CHARGER_HEALTH_GOOD;
		}
		return 0;

	case CHARGER_PROP_CONSTANT_CHARGE_CURRENT_UA:
		if (config->dischg_limit_idx == UINT8_MAX) {
			/* nPM1304: single-byte current register */
			ret = mfd_npm13xx_reg_read(config->mfd, CHGR_BASE, CHGR_OFFSET_ISET, &reg);
			if (ret != 0) {
				return ret;
			}
			return linear_range_get_value(&config->current_range, reg,
						      &val->const_charge_current_ua);
		} else {
			/* nPM1300: current split across MSB and LSB registers */
			uint8_t regs[2U];

			ret = mfd_npm13xx_reg_read_burst(config->mfd, CHGR_BASE,
							 CHGR_OFFSET_ISET, regs, sizeof(regs));
			if (ret != 0) {
				return ret;
			}
			idx = (uint16_t)(regs[0] << ISET_NPM1300_LSB_SHIFT) | (regs[1] & 1U);
			return linear_range_get_value(&config->current_range, idx,
						      &val->const_charge_current_ua);
		}

	case CHARGER_PROP_CONSTANT_CHARGE_VOLTAGE_UV:
		ret = mfd_npm13xx_reg_read(config->mfd, CHGR_BASE, CHGR_OFFSET_VTERM, &reg);
		if (ret != 0) {
			return ret;
		}
		return linear_range_group_get_value(config->term_volt_ranges,
						    ARRAY_SIZE(config->term_volt_ranges), reg,
						    &val->const_charge_voltage_uv);

	case CHARGER_PROP_INPUT_REGULATION_CURRENT_UA:
		ret = mfd_npm13xx_reg_read(config->mfd, VBUS_BASE, VBUS_OFFSET_ILIM, &reg);
		if (ret != 0) {
			return ret;
		}
		return linear_range_get_value(&vbus_current_range, reg,
					      &val->input_current_regulation_current_ua);

	default:
		LOG_ERR("Unsupported property %u", prop);
		return -ENOTSUP;
	}
}

static int npm13xx_charger_set_prop(const struct device *dev, const charger_prop_t prop,
				    const union charger_propval *val)
{
	const struct npm13xx_charger_config *config = dev->config;
	uint16_t idx;
	int ret;

	switch (prop) {
	case CHARGER_PROP_CONSTANT_CHARGE_CURRENT_UA:
		ret = linear_range_get_win_index(
			&config->current_range,
			val->const_charge_current_ua - config->current_range.step + 1,
			val->const_charge_current_ua, &idx);
		if (ret == -EINVAL) {
			LOG_ERR("Charge current (%d uA) out of range",
				val->const_charge_current_ua);
			return ret;
		}

		if (config->dischg_limit_idx == UINT8_MAX) {
			/* nPM1304: single-byte current register */
			return mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_ISET,
						     (uint8_t)idx);
		}

		/* nPM1300: current split across MSB and LSB registers */
		return mfd_npm13xx_reg_write_burst(
			config->mfd, CHGR_BASE, CHGR_OFFSET_ISET,
			(uint8_t[]){(uint8_t)(idx / 2U), (uint8_t)(idx & 1U)}, 2U);

	case CHARGER_PROP_CONSTANT_CHARGE_VOLTAGE_UV:
		ret = linear_range_group_get_win_index(
			config->term_volt_ranges, ARRAY_SIZE(config->term_volt_ranges),
			val->const_charge_voltage_uv, val->const_charge_voltage_uv, &idx);
		if (ret == -EINVAL) {
			LOG_ERR("Termination voltage (%d uV) out of range",
				val->const_charge_voltage_uv);
			return ret;
		}
		return mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_VTERM,
					     (uint8_t)idx);

	case CHARGER_PROP_INPUT_REGULATION_CURRENT_UA:
		ret = linear_range_get_win_index(&vbus_current_range,
						 val->input_current_regulation_current_ua,
						 val->input_current_regulation_current_ua, &idx);
		if (ret == -EINVAL) {
			LOG_ERR("VBUS current limit (%d uA) out of range",
				val->input_current_regulation_current_ua);
			return ret;
		}

		ret = mfd_npm13xx_reg_write(config->mfd, VBUS_BASE, VBUS_OFFSET_ILIM,
					    (uint8_t)idx);
		if (ret != 0) {
			return ret;
		}
		/* Switch to new current limit; resets automatically on USB removal */
		return mfd_npm13xx_reg_write(config->mfd, VBUS_BASE, VBUS_OFFSET_ILIMUPDATE, 1U);

	default:
		LOG_ERR("Unsupported property %u", prop);
		return -ENOTSUP;
	}
}

static int npm13xx_charger_init(const struct device *dev)
{
	const struct npm13xx_charger_config *const config = dev->config;
	uint16_t idx;
	uint8_t byte;
	int ret;

	if (!device_is_ready(config->mfd)) {
		LOG_ERR("MFD device not ready");
		return -ENODEV;
	}

	/* Configure NTC temperature thresholds for JEITA charging */
	ret = set_ntc_thresholds(config);
	if (ret != 0) {
		LOG_ERR("Failed to configure NTC thresholds");
		return ret;
	}

	/* Configure die temperature halt/resume thresholds */
	ret = set_dietemp_thresholds(config);
	if (ret != 0) {
		LOG_ERR("Failed to configure die temperature thresholds");
		return ret;
	}

	/* Configure termination voltage */
	ret = linear_range_group_get_win_index(config->term_volt_ranges,
					       ARRAY_SIZE(config->term_volt_ranges),
					       config->term_microvolt, config->term_microvolt, &idx);
	if (ret == -EINVAL) {
		LOG_ERR("Termination voltage (%d uV) out of range", config->term_microvolt);
		return ret;
	}
	ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_VTERM, (uint8_t)idx);
	if (ret != 0) {
		return ret;
	}

	/* Configure warm termination voltage (falls back to term_microvolt if equal) */
	ret = linear_range_group_get_win_index(config->term_volt_ranges,
					       ARRAY_SIZE(config->term_volt_ranges),
					       config->term_warm_microvolt,
					       config->term_warm_microvolt, &idx);
	if (ret == -EINVAL) {
		LOG_ERR("Warm termination voltage (%d uV) out of range",
			config->term_warm_microvolt);
		return ret;
	}
	ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_VTERM_R, (uint8_t)idx);
	if (ret != 0) {
		return ret;
	}

	/* Configure charge current, allow rounding down to closest step */
	ret = linear_range_get_win_index(&config->current_range,
					 config->current_microamp - config->current_range.step + 1,
					 config->current_microamp, &idx);
	if (ret == -EINVAL) {
		LOG_ERR("Charge current (%d uA) out of range", config->current_microamp);
		return ret;
	}

	if (config->dischg_limit_idx == UINT8_MAX) {
		/* nPM1304: single-byte charge current register, no discharge limit */
		ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_ISET,
					    (uint8_t)idx);
	} else {
		/* nPM1300: charge current split across MSB and LSB */
		ret = mfd_npm13xx_reg_write_burst(
			config->mfd, CHGR_BASE, CHGR_OFFSET_ISET,
			(uint8_t[]){(uint8_t)(idx / 2U), (uint8_t)(idx & 1U)}, 2U);
		if (ret != 0) {
			return ret;
		}

		/* nPM1300: configure discharge current limit */
		ret = mfd_npm13xx_reg_write_burst(
			config->mfd, CHGR_BASE, CHGR_OFFSET_ISET_DISCHG,
			(uint8_t[]){
				(uint8_t)(npm1300_discharge_limits[config->dischg_limit_idx] / 2U),
				(uint8_t)(npm1300_discharge_limits[config->dischg_limit_idx] & 1U),
			},
			2U);
	}
	if (ret != 0) {
		return ret;
	}

	/* Configure VBUS startup current limit */
	ret = linear_range_get_win_index(&vbus_current_range, config->vbus_limit_microamp,
					 config->vbus_limit_microamp, &idx);
	if (ret == -EINVAL) {
		LOG_ERR("VBUS limit (%d uA) out of range", config->vbus_limit_microamp);
		return ret;
	}
	ret = mfd_npm13xx_reg_write(config->mfd, VBUS_BASE, VBUS_OFFSET_ILIMSTARTUP,
				    (uint8_t)idx);
	if (ret != 0) {
		return ret;
	}

	/* Configure trickle voltage threshold */
	ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_TRICKLE_SEL,
				    config->trickle_sel);
	if (ret != 0) {
		return ret;
	}

	/* Configure termination current percentage */
	ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_ITERM_SEL,
				    config->iterm_sel);
	if (ret != 0) {
		return ret;
	}

	/* Set disable flags: automatic recharge and NTC monitoring */
	byte = 0U;
	if (config->disable_recharge) {
		WRITE_BIT(byte, 0U, true);
	}
	if (config->thermistor_ohms == 0U) {
		WRITE_BIT(byte, 1U, true);
	}
	ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_DIS_SET, byte);
	if (ret != 0) {
		return ret;
	}

	/* Enable charging at low battery voltage if requested */
	if (config->vbatlow_charge_enable) {
		ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_VBATLOW_EN, 1U);
		if (ret != 0) {
			return ret;
		}
	}

	/* Enable charging if requested (must be last) */
	if (config->charging_enable) {
		ret = mfd_npm13xx_reg_write(config->mfd, CHGR_BASE, CHGR_OFFSET_EN_SET, 1U);
		if (ret != 0) {
			return ret;
		}
	}

	return 0;
}

static DEVICE_API(charger, npm13xx_charger_driver_api) = {
	.get_property = npm13xx_charger_get_prop,
	.set_property = npm13xx_charger_set_prop,
	.charge_enable = npm13xx_charger_enable,
};

#define NPM13XX_CHARGER_DEFINE(partno, n)                                                           \
	static const struct npm13xx_charger_config charger_##partno##_config_##n = {               \
		.mfd = DEVICE_DT_GET(DT_INST_PARENT(n)),                                           \
		.term_volt_ranges = partno##_CHARGER_VOLT_RANGES,                                  \
		.current_range = partno##_CHARGER_CURRENT_RANGE,                                   \
		.term_microvolt = DT_INST_PROP(n, term_microvolt),                                 \
		.term_warm_microvolt =                                                             \
			DT_INST_PROP_OR(n, term_warm_microvolt, DT_INST_PROP(n, term_microvolt)), \
		.current_microamp = DT_INST_PROP(n, current_microamp),                             \
		.dischg_limit_idx = partno##_DISCHG_LIMIT_IDX(n),                                 \
		.vbus_limit_microamp = DT_INST_PROP(n, vbus_limit_microamp),                       \
		.thermistor_ohms = DT_PROP(DT_INST_PARENT(n), thermistor_ohms),                    \
		.thermistor_beta = DT_PROP_OR(DT_INST_PARENT(n), thermistor_beta, 0),              \
		.trickle_sel = DT_INST_ENUM_IDX(n, trickle_microvolt),                             \
		.iterm_sel = DT_INST_ENUM_IDX(n, term_current_percent),                            \
		.charging_enable = DT_INST_PROP(n, charging_enable),                               \
		.vbatlow_charge_enable = DT_INST_PROP(n, vbatlow_charge_enable),                   \
		.disable_recharge = DT_INST_PROP(n, disable_recharge),                             \
		.dietemp_thresholds = {                                                            \
			DT_INST_PROP_OR(n, dietemp_stop_millidegrees, INT32_MAX),                  \
			DT_INST_PROP_OR(n, dietemp_resume_millidegrees, INT32_MAX),                \
		},                                                                                 \
		.temp_thresholds = {                                                               \
			DT_INST_PROP_OR(n, thermistor_cold_millidegrees, INT32_MAX),               \
			DT_INST_PROP_OR(n, thermistor_cool_millidegrees, INT32_MAX),               \
			DT_INST_PROP_OR(n, thermistor_warm_millidegrees, INT32_MAX),               \
			DT_INST_PROP_OR(n, thermistor_hot_millidegrees, INT32_MAX),                \
		},                                                                                 \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, npm13xx_charger_init, NULL, NULL,                                 \
			      &charger_##partno##_config_##n, POST_KERNEL,                         \
			      CONFIG_CHARGER_INIT_PRIORITY, &npm13xx_charger_driver_api);

#define NPM1300_DISCHG_LIMIT_IDX(n) DT_ENUM_IDX(DT_INST_PARENT(n), dischg_limit_microamp)
#define NPM1304_DISCHG_LIMIT_IDX(n) UINT8_MAX

#define DT_DRV_COMPAT nordic_npm1300_charger
#define NPM1300_CHARGER_INIT(n) NPM13XX_CHARGER_DEFINE(NPM1300, n)
DT_INST_FOREACH_STATUS_OKAY(NPM1300_CHARGER_INIT)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT nordic_npm1304_charger
#define NPM1304_CHARGER_INIT(n) NPM13XX_CHARGER_DEFINE(NPM1304, n)
DT_INST_FOREACH_STATUS_OKAY(NPM1304_CHARGER_INIT)
