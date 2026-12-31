/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * ASR SDM screw controller application (STM32H743VIT6).
 *
 * Starts the barometer and magnetometer threads (firmware/drivers/bmp581 and
 * mmc5983ma) and the BLDC motor controller (firmware/drivers/bldc), and logs the
 * motor state.
 *
 * All functions of the board are controlled with one CAN protocol, see
 * firmware/lib/can_protocol. It calls the drivers, they do not know about it.
 *
 * The motor is commanded over CAN or with the functions in amphix/bldc.h, after motor
 * control was enabled over CAN, with the shell command "bldc enable" on the USB
 * console or with bldc_enable(). It is disabled after a reset.
 *
 * The two ICM-45686 IMUs (firmware/drivers/icm45686) are sampled by one thread, which
 * writes the samples and the attitude of each to unit_status. Motor control does not
 * depend on them.
 *
 * The Dynamixel servos on RS-485 (firmware/drivers/dynamixel) are set up by their own
 * thread, which does not switch on the torque. They are commanded over CAN, with the
 * functions in amphix/dynamixel.h, or for tests with the shell command "dxl" on the USB
 * console.
 *
 * The external flash (firmware/lib/storage) holds the configuration files of the
 * modules and the log. If it does not work, the motor cannot be enabled.
 *
 * System LEDs, driven by the BLDC module:
 *   led0 (PE0): dim when idle, bright while the motor is driven
 *   led1 (PE3): blinks the BLDC fault code, off without a fault
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <amphix/bldc.h>
#include <amphix/bmp581_thread.h>
#include <amphix/can_protocol.h>
#include <amphix/dynamixel_thread.h>
#include <amphix/icm45686_thread.h>
#include <amphix/mmc5983ma_thread.h>
#include <amphix/robot_base.h>
#include <amphix/storage.h>

LOG_MODULE_REGISTER(screw_controller, LOG_LEVEL_INF);

#define SCREW_CONTROLLER_POLL_MS 100

unit_status_t unit_status;
K_MUTEX_DEFINE(unit_status_mutex);

static void log_fault_change(const struct bldc_status *status, int *last_fault)
{
	if (status->fault == *last_fault) {
		return;
	}
	*last_fault = status->fault;

	if (status->fault == 0) {
		LOG_INF("Fault cleared");
	} else {
		LOG_ERR("%s, supply %d mV", bldc_fault_name(status->fault),
			(int)(status->input_voltage * 1000.0f));
	}
}

static void start_imu(void)
{
	int ret;

	ret = amphix_icm45686_thread_init();
	if (ret == 0) {
		ret = amphix_icm45686_thread_start();
	}
	if (ret < 0) {
		LOG_WRN("IMU thread did not start: %d (continuing without IMU)", ret);
	}
}

static void start_baro(void)
{
	int ret;

	ret = amphix_bmp581_thread_init();
	if (ret == 0) {
		ret = amphix_bmp581_thread_start();
	}
	if (ret < 0) {
		LOG_WRN("Barometer thread did not start: %d (continuing without it)", ret);
	}
}

static void start_mag(void)
{
	int ret;

	ret = amphix_mmc5983ma_thread_init();
	if (ret == 0) {
		ret = amphix_mmc5983ma_thread_start();
	}
	if (ret < 0) {
		LOG_WRN("Magnetometer thread did not start: %d (continuing without it)", ret);
	}
}

static void start_dynamixel(void)
{
	int ret;

	ret = amphix_dynamixel_thread_init();
	if (ret == 0) {
		ret = amphix_dynamixel_thread_start();
	}
	if (ret < 0) {
		LOG_WRN("Dynamixel thread did not start: %d (continuing without servos)", ret);
	}
}

static void start_can_protocol(void)
{
	const int ret = amphix_can_protocol_init();

	if (ret < 0) {
		LOG_ERR("CAN protocol did not start: %d (continuing without CAN)", ret);
	}
}

int main(void)
{
	struct bldc_status status;
	int last_fault = 0;
	int ret;

	LOG_INF("==========================================");
	LOG_INF("Screw controller application");
	LOG_INF("Board: %s, CPU: %u Hz", CONFIG_BOARD,
		(unsigned int)CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC);
	LOG_INF("==========================================");

	if (!IS_ENABLED(CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE)) {
		LOG_WRN("Gate driver locked (CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE=n)");
	}

	/*
	 * Before bldc_init(), which can block for 20 s. The storage starts first, CAN
	 * and the motor controller wait for it to read their configuration.
	 */
	(void)amphix_storage_start();
	start_imu();
	start_baro();
	start_mag();
	start_dynamixel();
	/* The sensors and the servos can be used while the motor controller starts */
	start_can_protocol();

	ret = bldc_init();
	if (ret < 0) {
		LOG_ERR("Motor controller did not start: %d", ret);
		return 0;
	}

	while (true) {
		if (bldc_get_status(&status) == 0) {
			log_fault_change(&status, &last_fault);
		}
		k_sleep(K_MSEC(SCREW_CONTROLLER_POLL_MS));
	}

	return 0;
}
