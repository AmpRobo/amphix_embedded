/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/bmp581.h>
#include <amphix/bmp581_thread.h>

#include <errno.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(amphix_bmp581, LOG_LEVEL_INF);

#define BMP581_THREAD_STACK_SIZE 2048
/* Below the motor control threads (CONFIG_AMPHIX_BLDC_THREAD_PRIORITY, 7) */
#define BMP581_THREAD_PRIO       8
#define BMP581_PERIOD            K_MSEC(CONFIG_AMPHIX_BMP581_PERIOD_MS)
#define BMP581_INIT_ATTEMPTS     3
#define BMP581_INIT_RETRY_DELAY  K_MSEC(100)

static K_THREAD_STACK_DEFINE(bmp581_thread_stack, BMP581_THREAD_STACK_SIZE);
static struct k_thread bmp581_thread_data;
static bool bmp581_thread_initialized;
static bool bmp581_thread_started;

static K_TIMER_DEFINE(bmp581_timer, NULL, NULL);

static int bmp581_init_with_retry(void)
{
	int ret;

	for (int attempt = 1;; attempt++) {
		ret = amphix_bmp581_init();
		if (ret == 0 || attempt == BMP581_INIT_ATTEMPTS) {
			return ret;
		}
		k_sleep(BMP581_INIT_RETRY_DELAY);
	}
}

static void bmp581_log_latest(void)
{
	static int64_t last_log_ms;
	struct amphix_bmp581_sample sample;

	if (CONFIG_AMPHIX_BMP581_LOG_INTERVAL_MS == 0 ||
	    amphix_bmp581_get_latest(&sample) < 0 ||
	    sample.timestamp_ms - last_log_ms < CONFIG_AMPHIX_BMP581_LOG_INTERVAL_MS) {
		return;
	}
	last_log_ms = sample.timestamp_ms;

	LOG_INF("baro: %.1f Pa, %.2f C", (double)sample.pressure_pa,
		(double)sample.temperature_c);
}

static void bmp581_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int last_ret = 0;
	int ret;

	k_sleep(K_MSEC(CONFIG_AMPHIX_BMP581_STARTUP_DELAY_MS));

	ret = bmp581_init_with_retry();
	if (ret < 0) {
		LOG_ERR("Barometer init failed: %d, thread stopped", ret);
		return;
	}
	LOG_INF("Barometer ready, period: %d ms", CONFIG_AMPHIX_BMP581_PERIOD_MS);

	k_timer_start(&bmp581_timer, BMP581_PERIOD, BMP581_PERIOD);

	for (;;) {
		k_timer_status_sync(&bmp581_timer);

		ret = amphix_bmp581_update();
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
			bmp581_log_latest();
		}
	}
}

int amphix_bmp581_thread_init(void)
{
	if (bmp581_thread_initialized) {
		LOG_WRN("Barometer thread already initialised");
		return -EALREADY;
	}

	k_thread_create(&bmp581_thread_data, bmp581_thread_stack,
			K_THREAD_STACK_SIZEOF(bmp581_thread_stack),
			bmp581_thread_entry, NULL, NULL, NULL,
			BMP581_THREAD_PRIO, 0, K_FOREVER);
	k_thread_name_set(&bmp581_thread_data, "bmp581_thread");
	bmp581_thread_initialized = true;
	return 0;
}

int amphix_bmp581_thread_start(void)
{
	if (!bmp581_thread_initialized) {
		LOG_ERR("Barometer thread not initialised");
		return -EINVAL;
	}

	if (bmp581_thread_started) {
		LOG_WRN("Barometer thread already started");
		return -EALREADY;
	}

	bmp581_thread_started = true;
	k_thread_start(&bmp581_thread_data);
	return 0;
}
