/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * IMU modules of the CAN protocol, one for each ICM-45686.
 */

#include "can_module.h"

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/dt-bindings/sensor/icm45686.h>

#include <amphix/icm45686.h>

#define SCALE_ACCEL       200.0f  /* m/s2, up to 163 m/s2 */
#define SCALE_GYRO        3000.0f /* rad/s, up to 10.9 rad/s */
#define SCALE_QUATERNION  30000.0f
#define SCALE_ANGLE       100.0f  /* deg */
#define SCALE_TEMPERATURE 100.0f  /* deg C */

/* The full scale has to fit in an int16. Smaller devicetree values are larger ranges. */
#define CHECK_RANGE(node)                                                                          \
	BUILD_ASSERT(DT_PROP(node, accel_fs) >= ICM45686_DT_ACCEL_FS_16 &&                         \
			     DT_PROP(node, gyro_fs) >= ICM45686_DT_GYRO_FS_500,                    \
		     "The IMU range is too large for SCALE_ACCEL or SCALE_GYRO")

/* Three values and their age */
static void send_vector(uint8_t report, const float value[3], float scale, uint16_t age)
{
	uint8_t buf[8];

	for (int i = 0; i < 3; i++) {
		can_put_scaled16(&buf[2 * i], value[i], scale);
	}
	sys_put_be16(age, &buf[6]);

	(void)can_module_send(report, buf, sizeof(buf));
}

/* first is the number of report 0 of the module */
static void send_reports(enum amphix_icm45686_id id, uint8_t first, uint8_t reports)
{
	struct amphix_icm45686_sample imu = {0};
	struct amphix_ahrs_sample ahrs = {0};
	uint16_t imu_age = CAN_AGE_NO_DATA;
	uint16_t ahrs_age = CAN_AGE_NO_DATA;
	float accel[3];
	float gyro[3];
	uint8_t buf[8];

	/* All reports of one request are from the same sample */
	if (amphix_icm45686_get_latest(id, &imu) == 0) {
		imu_age = can_age_ms(imu.timestamp_ms);
	}
	/* The attitude is calculated right after the sample was read */
	if (amphix_ahrs_get_latest(id, &ahrs) == 0) {
		ahrs_age = imu_age;
	}

	for (int i = 0; i < 3; i++) {
		accel[i] = sensor_value_to_float(&imu.accel[i]);
		gyro[i] = sensor_value_to_float(&imu.gyro[i]);
	}

	if ((reports & BIT(0)) != 0U) {
		send_vector(first + 0U, accel, SCALE_ACCEL, imu_age);
	}
	if ((reports & BIT(1)) != 0U) {
		send_vector(first + 1U, gyro, SCALE_GYRO, imu_age);
	}
	if ((reports & BIT(2)) != 0U) {
		for (int i = 0; i < 4; i++) {
			can_put_scaled16(&buf[2 * i], ahrs.quaternion[i], SCALE_QUATERNION);
		}
		(void)can_module_send(first + 2U, buf, 8);
	}
	if ((reports & BIT(3)) != 0U) {
		send_vector(first + 3U, ahrs.euler_deg, SCALE_ANGLE, ahrs_age);
	}
	if ((reports & BIT(4)) != 0U) {
		can_put_scaled16(&buf[0], sensor_value_to_float(&imu.temp), SCALE_TEMPERATURE);
		sys_put_be16(imu_age, &buf[2]);
		(void)can_module_send(first + 4U, buf, 4);
	}
	if ((reports & BIT(5)) != 0U) {
		send_vector(first + 5U, ahrs.linear_accel, SCALE_ACCEL, ahrs_age);
	}
}

/* The commands of both modules have the same order */
static int execute_command(enum amphix_icm45686_id id, uint8_t n)
{
	switch (CAN_CMD(CAN_MODULE_IMU, n)) {
	case CAN_CMD_IMU_RESET_ATTITUDE:
		/* Only waits for the calculation of one sample */
		return amphix_ahrs_reset(id);
	default:
		return -ENOSYS;
	}
}

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(icm45686))

CHECK_RANGE(DT_NODELABEL(icm45686));

static int imu_command(uint8_t n, const uint8_t *data, uint8_t len)
{
	ARG_UNUSED(data);
	ARG_UNUSED(len);

	return execute_command(AMPHIX_ICM45686_IMU, n);
}

static void imu_report(uint8_t reports)
{
	send_reports(AMPHIX_ICM45686_IMU, CAN_REPORT(CAN_MODULE_IMU, 0), reports);
}

CAN_MODULE_DEFINE(imu_module) = {
	.name = "imu",
	.number = CAN_MODULE_IMU,
	.command = imu_command,
	.report = imu_report,
};

#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(icm45686_2))

CHECK_RANGE(DT_NODELABEL(icm45686_2));

static int imu2_command(uint8_t n, const uint8_t *data, uint8_t len)
{
	ARG_UNUSED(data);
	ARG_UNUSED(len);

	return execute_command(AMPHIX_ICM45686_IMU2, n);
}

static void imu2_report(uint8_t reports)
{
	send_reports(AMPHIX_ICM45686_IMU2, CAN_REPORT(CAN_MODULE_IMU2, 0), reports);
}

CAN_MODULE_DEFINE(imu2_module) = {
	.name = "imu2",
	.number = CAN_MODULE_IMU2,
	.command = imu2_command,
	.report = imu2_report,
};

#endif
