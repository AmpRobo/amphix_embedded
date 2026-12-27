/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The board has no IMU: all readings are zero. */

#ifndef IMU_IMU_H_
#define IMU_IMU_H_

#include <string.h>

static inline void imu_get_rpy(float *rpy)
{
	memset(rpy, 0, 3 * sizeof(float));
}

static inline void imu_get_accel(float *accel)
{
	memset(accel, 0, 3 * sizeof(float));
}

static inline void imu_get_gyro(float *gyro)
{
	memset(gyro, 0, 3 * sizeof(float));
}

static inline void imu_get_mag(float *mag)
{
	memset(mag, 0, 3 * sizeof(float));
}

static inline void imu_get_quaternions(float *q)
{
	memset(q, 0, 4 * sizeof(float));
	q[0] = 1.0f;
}

static inline void imu_get_calibration(float yaw, float *imu_cal)
{
	(void)yaw;
	memset(imu_cal, 0, 9 * sizeof(float));
}

#endif /* IMU_IMU_H_ */
