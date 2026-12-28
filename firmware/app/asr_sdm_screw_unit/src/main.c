/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * The application delegates LED, IMU, Dynamixel servo, and UART communication
 * activity to the AmphiX helper modules. Dynamixel bring-up and command handling
 * live in the dynamixel module (see amphix/dynamixel.h and
 * amphix/dynamixel_thread.h); main only wires the comm callbacks used by the
 * UART0 protocol path.
 */

#include <amphix/comm_thread.h>
#include <amphix/cpu_monitor_thread.h>
#include <amphix/dynamixel.h>
#include <amphix/dynamixel_thread.h>
#include <amphix/icm45686.h>
#include <amphix/icm45686_thread.h>
#include <amphix/led_thread.h>
#include <amphix/robot_base.h>

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(unit_system, LOG_LEVEL_INF);

#define UNIT_SYSTEM_THREAD_START_DELAY_MS 10U

unit_status_t unit_status;
K_MUTEX_DEFINE(unit_status_mutex);

static int handle_imu_read(uint8_t buf[AMPHIX_COMM_MSG_SIZE])
{
	ARG_UNUSED(buf);
	return -ENOTSUP;
}

static const struct amphix_comm_callbacks comm_callbacks = {
	.on_dynamixel_torque = amphix_dynamixel_app_handle_torque,
	.on_dynamixel_goal_position = amphix_dynamixel_app_handle_goal_position,
	.on_imu_read = handle_imu_read,
};

static void unit_system_log_banner(void)
{
	LOG_INF("==========================================");
	LOG_INF("Unit system application");
	LOG_INF("==========================================");
}

static bool unit_system_init_modules(void)
{
	int ret;
	bool comm_ready = false;

	ret = amphix_led_thread_init();
	if (ret < 0) {
		LOG_WRN("LED thread init failed: %d (continuing without LED)", ret);
	}

	ret = amphix_cpu_monitor_thread_init();
	if (ret < 0) {
		LOG_WRN("CPU monitor thread init failed: %d (continuing without CPU monitor)", ret);
	}

	amphix_comm_register_callbacks(&comm_callbacks);
	ret = amphix_comm_thread_init();
	if (ret < 0) {
		LOG_WRN("Comm thread init failed: %d (continuing without comm)", ret);
	} else {
		comm_ready = true;
	}

	ret = amphix_dynamixel_thread_init();
	if (ret < 0) {
		LOG_WRN("Dynamixel thread init failed: %d (continuing without Dynamixel)", ret);
	}

	ret = amphix_icm45686_thread_init();
	if (ret < 0) {
		LOG_WRN("IMU thread init failed: %d (continuing without IMU)", ret);
	}

	return comm_ready;
}

static void unit_system_start_modules(bool comm_ready)
{
	amphix_led_thread_start();
	amphix_cpu_monitor_thread_start();
	if (comm_ready) {
		amphix_comm_thread_start();
	}
	amphix_dynamixel_thread_start();
	amphix_icm45686_thread_start();
}

int main(void)
{
	bool comm_ready;

	unit_system_log_banner();
	comm_ready = unit_system_init_modules();

	LOG_INF("all modules initialised, starting threads");
	k_sleep(K_MSEC(UNIT_SYSTEM_THREAD_START_DELAY_MS));

	unit_system_start_modules(comm_ready);

	LOG_INF("all background threads started");
	return 0;
}
