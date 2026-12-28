/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/bmp581.h>

#include <errno.h>
#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(amphix_bmp581, LOG_LEVEL_INF);

/*
 * Operating range of the BMP581. The data registers contain 130.6 kPa before
 * the first measurement. If the sensor is disconnected, they read as 0 or 262 kPa.
 */
#define BARO_MIN_PA 30000.0f
#define BARO_MAX_PA 125000.0f

static const struct device *const baro_dev = DEVICE_DT_GET_ONE(bosch_bmp581);

static struct amphix_bmp581_sample latest_sample;
static bool latest_sample_valid;
static K_MUTEX_DEFINE(latest_sample_mutex);

int amphix_bmp581_init(void)
{
	int ret = device_init(baro_dev);

	/* Already initialized at boot, without zephyr,deferred-init */
	return (ret == -EALREADY) ? 0 : ret;
}

int amphix_bmp581_update(void)
{
	struct amphix_bmp581_sample sample;
	struct sensor_value pressure; /* kPa */
	struct sensor_value temperature;
	int ret;

	ret = sensor_sample_fetch(baro_dev);
	if (ret < 0) {
		return ret;
	}

	ret = sensor_channel_get(baro_dev, SENSOR_CHAN_PRESS, &pressure);
	if (ret < 0) {
		return ret;
	}

	ret = sensor_channel_get(baro_dev, SENSOR_CHAN_AMBIENT_TEMP, &temperature);
	if (ret < 0) {
		return ret;
	}

	sample.timestamp_ms = k_uptime_get();
	sample.pressure_pa = (float)(pressure.val1 * 1000) + (float)pressure.val2 / 1000.0f;
	sample.temperature_c = sensor_value_to_float(&temperature);

	if (!IN_RANGE(sample.pressure_pa, BARO_MIN_PA, BARO_MAX_PA)) {
		return -ERANGE;
	}

	k_mutex_lock(&latest_sample_mutex, K_FOREVER);
	latest_sample = sample;
	latest_sample_valid = true;
	k_mutex_unlock(&latest_sample_mutex);

	return 0;
}

int amphix_bmp581_get_latest(struct amphix_bmp581_sample *sample)
{
	int ret = -ENODATA;

	k_mutex_lock(&latest_sample_mutex, K_FOREVER);
	if (latest_sample_valid) {
		*sample = latest_sample;
		ret = 0;
	}
	k_mutex_unlock(&latest_sample_mutex);

	return ret;
}
