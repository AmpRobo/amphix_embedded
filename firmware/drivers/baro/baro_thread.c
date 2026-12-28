/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/baro.h>
#include <amphix/baro_thread.h>

#include <errno.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(amphix_baro, LOG_LEVEL_INF);

#define BARO_THREAD_STACK_SIZE 2048
/* Below the motor control threads (CONFIG_AMPHIX_BLDC_THREAD_PRIORITY, 7) */
#define BARO_THREAD_PRIO       8
#define BARO_PERIOD            K_MSEC(CONFIG_AMPHIX_BARO_PERIOD_MS)
#define BARO_INIT_ATTEMPTS     3
#define BARO_INIT_RETRY_DELAY  K_MSEC(100)

static K_THREAD_STACK_DEFINE(baro_thread_stack, BARO_THREAD_STACK_SIZE);
static struct k_thread baro_thread_data;
static bool baro_thread_initialized;
static bool baro_thread_started;

static K_TIMER_DEFINE(baro_timer, NULL, NULL);

static int baro_init_with_retry(void)
{
	int ret;

	for (int attempt = 1;; attempt++) {
		ret = amphix_baro_init();
		if (ret == 0 || attempt == BARO_INIT_ATTEMPTS) {
			return ret;
		}
		k_sleep(BARO_INIT_RETRY_DELAY);
	}
}

static void baro_log_latest(void)
{
	static int64_t last_log_ms;
	struct amphix_baro_sample sample;

	if (CONFIG_AMPHIX_BARO_LOG_INTERVAL_MS == 0 || amphix_baro_get_latest(&sample) < 0 ||
	    sample.timestamp_ms - last_log_ms < CONFIG_AMPHIX_BARO_LOG_INTERVAL_MS) {
		return;
	}
	last_log_ms = sample.timestamp_ms;

	LOG_INF("baro: %.1f Pa, %.2f C", (double)sample.pressure_pa,
		(double)sample.temperature_c);
}

static void baro_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int last_ret = 0;
	int ret;

	k_sleep(K_MSEC(CONFIG_AMPHIX_BARO_STARTUP_DELAY_MS));

	ret = baro_init_with_retry();
	if (ret < 0) {
		LOG_ERR("Barometer init failed: %d, thread stopped", ret);
		return;
	}
	LOG_INF("Barometer ready, period: %d ms", CONFIG_AMPHIX_BARO_PERIOD_MS);

	k_timer_start(&baro_timer, BARO_PERIOD, BARO_PERIOD);

	for (;;) {
		k_timer_status_sync(&baro_timer);

		ret = amphix_baro_update();
		/* Only log changes, not every failed read */
		if (ret != last_ret) {
			if (ret < 0) {
				LOG_ERR("Barometer read failed: %d", ret);
			} else {
				LOG_INF("Barometer read ok again");
			}
			last_ret = ret;
		}
		if (ret == 0) {
			baro_log_latest();
		}
	}
}

int amphix_baro_thread_init(void)
{
	if (baro_thread_initialized) {
		LOG_WRN("Barometer thread already initialised");
		return -EALREADY;
	}

	k_thread_create(&baro_thread_data, baro_thread_stack, K_THREAD_STACK_SIZEOF(baro_thread_stack),
			baro_thread_entry, NULL, NULL, NULL, BARO_THREAD_PRIO, 0, K_FOREVER);
	k_thread_name_set(&baro_thread_data, "baro_thread");
	baro_thread_initialized = true;
	return 0;
}

int amphix_baro_thread_start(void)
{
	if (!baro_thread_initialized) {
		LOG_ERR("Barometer thread not initialised");
		return -EINVAL;
	}

	if (baro_thread_started) {
		LOG_WRN("Barometer thread already started");
		return -EALREADY;
	}

	baro_thread_started = true;
	k_thread_start(&baro_thread_data);
	return 0;
}
