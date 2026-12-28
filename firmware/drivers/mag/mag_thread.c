/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/mag.h>
#include <amphix/mag_thread.h>

#include <errno.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(amphix_mag, LOG_LEVEL_INF);

#define MAG_THREAD_STACK_SIZE 2048
/* Below the motor control threads (CONFIG_AMPHIX_BLDC_THREAD_PRIORITY, 7) */
#define MAG_THREAD_PRIO       8
#define MAG_PERIOD            K_MSEC(CONFIG_AMPHIX_MAG_PERIOD_MS)
#define MAG_INIT_ATTEMPTS     3
#define MAG_INIT_RETRY_DELAY  K_MSEC(100)

static K_THREAD_STACK_DEFINE(mag_thread_stack, MAG_THREAD_STACK_SIZE);
static struct k_thread mag_thread_data;
static bool mag_thread_initialized;
static bool mag_thread_started;

static K_TIMER_DEFINE(mag_timer, NULL, NULL);

static int mag_init_with_retry(void)
{
	int ret;

	for (int attempt = 1;; attempt++) {
		ret = amphix_mag_init();
		if (ret == 0 || attempt == MAG_INIT_ATTEMPTS) {
			return ret;
		}
		k_sleep(MAG_INIT_RETRY_DELAY);
	}
}

static void mag_log_latest(void)
{
	static int64_t last_log_ms;
	struct amphix_mag_sample sample;

	if (CONFIG_AMPHIX_MAG_LOG_INTERVAL_MS == 0 || amphix_mag_get_latest(&sample) < 0 ||
	    sample.timestamp_ms - last_log_ms < CONFIG_AMPHIX_MAG_LOG_INTERVAL_MS) {
		return;
	}
	last_log_ms = sample.timestamp_ms;

	LOG_INF("mag [mG]: X=%8.1f  Y=%8.1f  Z=%8.1f", (double)(sample.field_gauss[0] * 1000.0f),
		(double)(sample.field_gauss[1] * 1000.0f),
		(double)(sample.field_gauss[2] * 1000.0f));
}

static void mag_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int last_ret = 0;
	int ret;

	k_sleep(K_MSEC(CONFIG_AMPHIX_MAG_STARTUP_DELAY_MS));

	ret = mag_init_with_retry();
	if (ret < 0) {
		LOG_ERR("Magnetometer init failed: %d, thread stopped", ret);
		return;
	}
	LOG_INF("Magnetometer ready, period: %d ms", CONFIG_AMPHIX_MAG_PERIOD_MS);

	k_timer_start(&mag_timer, MAG_PERIOD, MAG_PERIOD);

	for (;;) {
		k_timer_status_sync(&mag_timer);

		ret = amphix_mag_update();
		/* Only log changes, not every failed read */
		if (ret != last_ret) {
			if (ret < 0) {
				LOG_ERR("Magnetometer read failed: %d", ret);
			} else {
				LOG_INF("Magnetometer read ok again");
			}
			last_ret = ret;
		}
		if (ret == 0) {
			mag_log_latest();
		}
	}
}

int amphix_mag_thread_init(void)
{
	if (mag_thread_initialized) {
		LOG_WRN("Magnetometer thread already initialised");
		return -EALREADY;
	}

	k_thread_create(&mag_thread_data, mag_thread_stack, K_THREAD_STACK_SIZEOF(mag_thread_stack),
			mag_thread_entry, NULL, NULL, NULL, MAG_THREAD_PRIO, 0, K_FOREVER);
	k_thread_name_set(&mag_thread_data, "mag_thread");
	mag_thread_initialized = true;
	return 0;
}

int amphix_mag_thread_start(void)
{
	if (!mag_thread_initialized) {
		LOG_ERR("Magnetometer thread not initialised");
		return -EINVAL;
	}

	if (mag_thread_started) {
		LOG_WRN("Magnetometer thread already started");
		return -EALREADY;
	}

	mag_thread_started = true;
	k_thread_start(&mag_thread_data);
	return 0;
}
