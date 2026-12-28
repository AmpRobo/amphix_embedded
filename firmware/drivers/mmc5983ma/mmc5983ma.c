/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/mmc5983ma.h>

#include <errno.h>
#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(amphix_mmc5983ma, LOG_LEVEL_INF);

static const struct device *const mag_dev = DEVICE_DT_GET_ONE(memsic_mmc5983ma);

static struct amphix_mmc5983ma_sample latest_sample;
static bool latest_sample_valid;
static K_MUTEX_DEFINE(latest_sample_mutex);

int amphix_mmc5983ma_init(void)
{
	int ret = device_init(mag_dev);

	/* Already initialized at boot, without zephyr,deferred-init */
	return (ret == -EALREADY) ? 0 : ret;
}

int amphix_mmc5983ma_update(void)
{
	struct amphix_mmc5983ma_sample sample;
	struct sensor_value field[3];
	int ret;

	ret = sensor_sample_fetch(mag_dev);
	if (ret < 0) {
		return ret;
	}

	ret = sensor_channel_get(mag_dev, SENSOR_CHAN_MAGN_XYZ, field);
	if (ret < 0) {
		return ret;
	}

	sample.timestamp_ms = k_uptime_get();
	for (int i = 0; i < ARRAY_SIZE(field); i++) {
		sample.field_gauss[i] = sensor_value_to_float(&field[i]);
	}

	k_mutex_lock(&latest_sample_mutex, K_FOREVER);
	latest_sample = sample;
	latest_sample_valid = true;
	k_mutex_unlock(&latest_sample_mutex);

	return 0;
}

int amphix_mmc5983ma_get_latest(struct amphix_mmc5983ma_sample *sample)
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
