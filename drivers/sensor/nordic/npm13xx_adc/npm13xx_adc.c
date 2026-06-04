/*
 * Copyright (c) 2023 Nordic Semiconductor ASA
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/mfd/npm13xx.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/linear_range.h>

struct npm13xx_adc_config {
	const struct device *mfd;
	const struct linear_range current_range;
	const int32_t full_scale_discharge_factors[2U];
	int32_t dischg_limit_microamp;
	uint32_t thermistor_ohms;
	uint16_t thermistor_beta;
	uint8_t thermistor_idx;
	bool iset_two_byte;
};

struct npm13xx_adc_data {
	int32_t current_microamp;
	uint16_t voltage;
	uint16_t current;
	uint16_t temp;
	uint16_t dietemp;
	uint8_t ibat_stat;
};

/* nPM13xx ADC base address */
#define ADC_BASE 0x05U

/* nPM13xx ADC register offsets */
#define ADC_OFFSET_TASK_VBAT 0x00U
#define ADC_OFFSET_TASK_TEMP 0x01U
#define ADC_OFFSET_TASK_DIE  0x02U
#define ADC_OFFSET_NTCR_SEL  0x0AU
#define ADC_OFFSET_TASK_AUTO 0x0CU
#define ADC_OFFSET_RESULTS   0x10U
#define ADC_OFFSET_IBAT_EN   0x24U

/* nPM13xx charger base address and ISET register offset */
#define CHGR_BASE        0x03U
#define CHGR_OFFSET_ISET 0x08U

/* nPM1300 charge current register: 9-bit value split across two bytes */
#define ISET_NPM1300_LSB_SHIFT 1U

/* Ibat status values from ADC IBATSTAT register */
#define IBAT_STAT_DISCHARGE      0x04U
#define IBAT_STAT_CHARGE_TRICKLE 0x0CU
#define IBAT_STAT_CHARGE_COOL    0x0DU
#define IBAT_STAT_CHARGE_NORMAL  0x0FU

struct adc_results_t {
	uint8_t ibat_stat;
	uint8_t msb_vbat;
	uint8_t msb_ntc;
	uint8_t msb_die;
	uint8_t msb_vsys;
	uint8_t lsb_a;
	uint8_t reserved1;
	uint8_t reserved2;
	uint8_t msb_ibat;
	uint8_t msb_vbus;
	uint8_t lsb_b;
} __packed;

/* ADC result masks */
#define ADC_MSB_SHIFT      2U
#define ADC_LSB_MASK       0x03U
#define ADC_LSB_VBAT_SHIFT 0U
#define ADC_LSB_NTC_SHIFT  2U
#define ADC_LSB_DIE_SHIFT  4U
#define ADC_LSB_IBAT_SHIFT 4U

/* dietemp masks */
#define DIETEMP_MSB_SHIFT 2U
#define DIETEMP_LSB_MASK  0x03U

/* Dietemp calculation constants - Ref: PS v1.2 Section 7.1.4 */
#define DIETEMP_OFFSET_MDEGC 394670
#define DIETEMP_FACTOR_MUL   3963000
#define DIETEMP_FACTOR_DIV   5000

/* ADC conversion time per measurement in microseconds */
#define ADC_CONV_TIME_US 250U

/* Full-scale factors for calculating charge/discharge current */
#define NPM1300_FULL_SCALE_DISCHARGE_FACTORS {112, 100}
#define NPM1304_FULL_SCALE_DISCHARGE_FACTORS {415, 400}
static const int32_t full_scale_charge_factors[] = {125, 100};

/* Per-chip linear ranges for charge current register decoding */
#define NPM1300_CURRENT_RANGE LINEAR_RANGE_INIT(32000, 2000, 16U, 400U)
#define NPM1304_CURRENT_RANGE LINEAR_RANGE_INIT(4000, 500, 8U, 200U)

static void calc_temp(const struct npm13xx_adc_config *const config, uint16_t code,
		      struct sensor_value *valp)
{
	/* Ref: PS v1.2 Section 7.1.4: Battery temperature (Kelvin) */
	float log_result = logf((1024.f / (float)code) - 1);
	float inv_temp_k = (1.f / 298.15f) - (log_result / (float)config->thermistor_beta);

	float temp = (1.f / inv_temp_k) - 273.15f;

	(void)sensor_value_from_float(valp, temp);
}

static void calc_dietemp(const struct npm13xx_adc_config *const config, uint16_t code,
			 struct sensor_value *valp)
{
	/* Ref: PS v1.2 Section 7.1.4: Die temperature (Celsius) */
	int32_t temp =
		DIETEMP_OFFSET_MDEGC - (((int32_t)code * DIETEMP_FACTOR_MUL) / DIETEMP_FACTOR_DIV);

	(void)sensor_value_from_milli(valp, temp);
}

static uint16_t adc_get_res(uint8_t msb, uint8_t lsb, uint16_t lsb_shift)
{
	return ((uint16_t)msb << ADC_MSB_SHIFT) | ((lsb >> lsb_shift) & ADC_LSB_MASK);
}

static void calc_current(const struct npm13xx_adc_config *const config,
			 struct npm13xx_adc_data *const data, struct sensor_value *valp)
{
	int32_t full_scale_ua;
	int32_t current_ua;

	switch (data->ibat_stat) {
	case IBAT_STAT_DISCHARGE:
	/* nPM1300: Largest discharge limit is 1A. Multiplying it by 112 will not overflow.
	 *     112 * -1_000_000 > INT32_MIN
	 *         -112_000_000 > -2_147_483_648
	 * nPM1304: Discharge limit is 125mA. Multiplying it by 415 will not overflow.
	 *       415 * -125_000 > INT32_MIN
	 *          -51_875_000 > -2_147_483_648
	 */
		full_scale_ua = -config->dischg_limit_microamp *
				config->full_scale_discharge_factors[0] /
				config->full_scale_discharge_factors[1];
		break;
	case IBAT_STAT_CHARGE_TRICKLE:
	/* Fallthrough */
	case IBAT_STAT_CHARGE_COOL:
	/* Fallthrough */
	case IBAT_STAT_CHARGE_NORMAL:
	/* nPM1300: Largest charge limit is 800mA. Multiplying it by 125 will not overflow.
	 *     125 * 800_000 < INT32_MAX
	 *       100_000_000 < 2_147_483_647
	 * nPM1304: Largest charge limit is even lower - no overflow.
	 */
		full_scale_ua = data->current_microamp * full_scale_charge_factors[0] /
				full_scale_charge_factors[1];
		break;
	default:
		full_scale_ua = 0;
		break;
	}

	/* Largest possible value for data->current is 1023 (10-bit ADC)
	 * Limits for full_scale_ua are -1_120_000 and 1_000_000
	 *    1023 * -1_120_000 > INT32_MIN
	 *       -1_145_760_000 > -2_147_483_648
	 *     1023 * 1_000_000 < INT32_MAX
	 *        1_023_000_000 < 2_147_483_647
	 */
	__ASSERT_NO_MSG(data->current <= 1023);
	__ASSERT_NO_MSG(full_scale_ua <= 1000000);
	__ASSERT_NO_MSG(full_scale_ua >= -1120000);

	current_ua = (data->current * full_scale_ua) / 1023;

	(void)sensor_value_from_micro(valp, current_ua);
}

int npm13xx_adc_channel_get(const struct device *dev, enum sensor_channel chan,
				struct sensor_value *valp)
{
	const struct npm13xx_adc_config *const config = dev->config;
	struct npm13xx_adc_data *const data = dev->data;

	switch ((uint32_t)chan) {
	case SENSOR_CHAN_GAUGE_VOLTAGE:
		(void)sensor_value_from_milli(valp, (int32_t)data->voltage * 5000 / 1024);
		break;
	case SENSOR_CHAN_GAUGE_TEMP:
		if (config->thermistor_idx == 0) {
			return -ENOTSUP;
		}
		calc_temp(config, data->temp, valp);
		break;
	case SENSOR_CHAN_GAUGE_AVG_CURRENT:
		calc_current(config, data, valp);
		break;
	case SENSOR_CHAN_DIE_TEMP:
		calc_dietemp(config, data->dietemp, valp);
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

int npm13xx_adc_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	const struct npm13xx_adc_config *const config = dev->config;
	struct npm13xx_adc_data *data = dev->data;
	struct adc_results_t results;
	int ret;
	k_timepoint_t conv_done;

	/* Trigger current+voltage, NTC and die temp measurements (four in total) */
	ret = mfd_npm13xx_reg_write_burst(config->mfd, ADC_BASE, ADC_OFFSET_TASK_VBAT,
					  (uint8_t []){1U, 1U, 1U}, 3U);
	if (ret != 0) {
		return ret;
	}

	/* Set timepoint for conversion completion (4 measurements) */
	conv_done = sys_timepoint_calc(K_USEC(ADC_CONV_TIME_US * 4));
	k_sleep(sys_timepoint_timeout(conv_done));

	/* Read ADC results */
	ret = mfd_npm13xx_reg_read_burst(config->mfd, ADC_BASE, ADC_OFFSET_RESULTS, &results,
					 sizeof(results));
	if (ret != 0) {
		return ret;
	}

	data->voltage = adc_get_res(results.msb_vbat, results.lsb_a, ADC_LSB_VBAT_SHIFT);
	data->temp = adc_get_res(results.msb_ntc, results.lsb_a, ADC_LSB_NTC_SHIFT);
	data->dietemp = adc_get_res(results.msb_die, results.lsb_a, ADC_LSB_DIE_SHIFT);
	data->current = adc_get_res(results.msb_ibat, results.lsb_b, ADC_LSB_IBAT_SHIFT);
	data->ibat_stat = results.ibat_stat;

	switch (data->ibat_stat) {
	case IBAT_STAT_CHARGE_TRICKLE:
	case IBAT_STAT_CHARGE_COOL:
	case IBAT_STAT_CHARGE_NORMAL:
		/* Read charge current setting from hardware to scale ADC measurement */
		if (config->iset_two_byte) {
			uint8_t regs[2U];

			ret = mfd_npm13xx_reg_read_burst(config->mfd, CHGR_BASE,
							 CHGR_OFFSET_ISET, regs,
							 sizeof(regs));
			if (ret != 0) {
				return ret;
			}
			uint16_t idx = ((uint16_t)regs[0] << ISET_NPM1300_LSB_SHIFT) |
				       (regs[1] & 1U);

			(void)linear_range_get_value(&config->current_range, idx,
						     &data->current_microamp);
		} else {
			uint8_t reg;

			ret = mfd_npm13xx_reg_read(config->mfd, CHGR_BASE,
						   CHGR_OFFSET_ISET, &reg);
			if (ret != 0) {
				return ret;
			}
			(void)linear_range_get_value(&config->current_range, reg,
						     &data->current_microamp);
		}
		break;
	default:
		data->current_microamp = 0;
		break;
	}

	return 0;
}

static int npm13xx_adc_init(const struct device *dev)
{
	const struct npm13xx_adc_config *const config = dev->config;
	int ret;

	if (!device_is_ready(config->mfd)) {
		return -ENODEV;
	}

	/* Select NTC resistor type for ADC temperature measurement */
	ret = mfd_npm13xx_reg_write(config->mfd, ADC_BASE, ADC_OFFSET_NTCR_SEL,
				    config->thermistor_idx);
	if (ret != 0) {
		return ret;
	}

	/* Enable current measurement */
	ret = mfd_npm13xx_reg_write(config->mfd, ADC_BASE, ADC_OFFSET_IBAT_EN, 1U);
	if (ret != 0) {
		return ret;
	}

	/* Enable automatic temperature measurements during charging */
	return mfd_npm13xx_reg_write(config->mfd, ADC_BASE, ADC_OFFSET_TASK_AUTO, 1U);
}

static DEVICE_API(sensor, npm13xx_adc_battery_driver_api) = {
	.sample_fetch = npm13xx_adc_sample_fetch,
	.channel_get = npm13xx_adc_channel_get,
};

#define NPM13XX_ADC_INIT(partno, n)                                                            \
	static struct npm13xx_adc_data adc_##partno##_data##n;                             \
                                                                                                   \
	static const struct npm13xx_adc_config adc_##partno##_config##n = {                \
		.mfd = DEVICE_DT_GET(DT_INST_PARENT(n)),                                           \
		.current_range = partno##_CURRENT_RANGE,                                           \
		.full_scale_discharge_factors = partno##_FULL_SCALE_DISCHARGE_FACTORS,             \
		.dischg_limit_microamp = DT_PROP(DT_INST_PARENT(n), dischg_limit_microamp),        \
		.thermistor_ohms = DT_PROP(DT_INST_PARENT(n), thermistor_ohms),                    \
		.thermistor_idx = DT_ENUM_IDX(DT_INST_PARENT(n), thermistor_ohms),                 \
		.thermistor_beta = DT_PROP_OR(DT_INST_PARENT(n), thermistor_beta, 0),              \
		.iset_two_byte = partno##_ISET_TWO_BYTE,                                           \
	};                                                                                         \
                                                                                                   \
	SENSOR_DEVICE_DT_INST_DEFINE(n, npm13xx_adc_init, NULL, &adc_##partno##_data##n,  \
				     &adc_##partno##_config##n, POST_KERNEL,                   \
				     CONFIG_SENSOR_INIT_PRIORITY,                                  \
				     &npm13xx_adc_battery_driver_api);

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT           nordic_npm1300_adc
#define NPM1300_ISET_TWO_BYTE   true
#define NPM1300_ADC_INIT(n)     NPM13XX_ADC_INIT(NPM1300, n)
DT_INST_FOREACH_STATUS_OKAY(NPM1300_ADC_INIT)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT           nordic_npm1304_adc
#define NPM1304_ISET_TWO_BYTE   false
#define NPM1304_ADC_INIT(n)     NPM13XX_ADC_INIT(NPM1304, n)
DT_INST_FOREACH_STATUS_OKAY(NPM1304_ADC_INIT)
