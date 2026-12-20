/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * ASR SDM screw controller application (STM32H743VIT6).
 *
 * System LEDs (board devicetree aliases):
 *   led0 (PE0): heartbeat, toggles every SCREW_CONTROLLER_HEARTBEAT_MS
 *   led1 (PE3): steady on once the application is running
 */

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(screw_controller, LOG_LEVEL_INF);

#define SCREW_CONTROLLER_HEARTBEAT_MS 500U

static const struct gpio_dt_spec heartbeat_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec run_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);

static int sys_led_init(const struct gpio_dt_spec *led, gpio_flags_t flags)
{
	int ret;

	if (!gpio_is_ready_dt(led)) {
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(led, flags);
	if (ret < 0) {
		return ret;
	}

	return 0;
}

int main(void)
{
	bool heartbeat_ok;
	int ret;

	LOG_INF("==========================================");
	LOG_INF("Screw controller application");
	LOG_INF("Board: %s, CPU: %u Hz", CONFIG_BOARD,
		(unsigned int)CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC);
	LOG_INF("==========================================");

	ret = sys_led_init(&heartbeat_led, GPIO_OUTPUT_INACTIVE);
	heartbeat_ok = (ret == 0);
	if (!heartbeat_ok) {
		LOG_WRN("Heartbeat LED (led0) init failed: %d", ret);
	}

	ret = sys_led_init(&run_led, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) {
		LOG_WRN("Run LED (led1) init failed: %d", ret);
	}

	while (true) {
		k_sleep(K_MSEC(SCREW_CONTROLLER_HEARTBEAT_MS));
		if (heartbeat_ok) {
			gpio_pin_toggle_dt(&heartbeat_led);
		}
	}

	return 0;
}
