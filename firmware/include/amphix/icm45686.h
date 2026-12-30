/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * IMU and AHRS helper APIs for the project sensor stack.
 *
 * Up to two ICM-45686 are supported. Each one has its own sample cache and its
 * own AHRS state, the functions select it with an enum amphix_icm45686_id.
 */

#ifndef AMPHIX_ICM45686_H_
#define AMPHIX_ICM45686_H_

#include <stdbool.h>
#include <zephyr/drivers/sensor.h>

#ifdef __cplusplus
extern "C" {
#endif

/** IMU ids. Each id belongs to a fixed devicetree node label. */
enum amphix_icm45686_id {
    AMPHIX_ICM45686_IMU = 0, /**< Node label icm45686 */
    AMPHIX_ICM45686_IMU2,    /**< Node label icm45686_2 */
    AMPHIX_ICM45686_COUNT,
};

struct amphix_icm45686_sample {
    int64_t timestamp_ms; /**< k_uptime_get() when the sample was read */
    struct sensor_value accel[3];
    struct sensor_value gyro[3];
    struct sensor_value temp;
};

/**
 * Get the name of an IMU for log messages.
 * @param id  IMU id.
 * @return "IMU" or "IMU2", "?" for an invalid id.
 */
const char *amphix_icm45686_name(enum amphix_icm45686_id id);

/**
 * Check that an IMU is present and was started.
 * @param id  IMU id.
 * @return 0 on success, -ENOENT without an enabled devicetree node, -ENODEV if
 *         the sensor did not start.
 */
int amphix_icm45686_init(enum amphix_icm45686_id id);

/**
 * Fetch and read a single IMU sample.
 * @param id  IMU id.
 * @param sample Output sample storage; must not be NULL.
 * @return 0 on success, negative errno on failure.
 */
int amphix_icm45686_read(enum amphix_icm45686_id id, struct amphix_icm45686_sample *sample);

/**
 * Fetch a sample, cache it, and write float data to unit_status.
 * @param id  IMU id.
 * @return 0 on success, negative errno on failure.
 */
int amphix_icm45686_update(enum amphix_icm45686_id id);

/**
 * Get the latest cached IMU sample.
 * @param id  IMU id.
 * @param sample  Output storage; must not be NULL.
 * @return 0 on success, -ENODATA if no sample has been captured yet.
 */
int amphix_icm45686_get_latest(enum amphix_icm45686_id id, struct amphix_icm45686_sample *sample);

struct amphix_ahrs_sample {
    float quaternion[4];   /**< w, x, y, z. Z of the earth frame points down */
    float euler_deg[3];    /**< Roll, pitch, yaw */
    float gravity[3];      /**< m/s2, points down */
    float linear_accel[3]; /**< m/s2 without gravity, in the frame of the sensor */
    float earth_accel[3];  /**< m/s2 without gravity, in the earth frame */
    bool initialising;
    bool angular_rate_recovery;
    bool acceleration_recovery;
    bool magnetic_recovery;
};

/* The attitude of each IMU is estimated separately, in the frame of that sensor. */
int amphix_ahrs_init(enum amphix_icm45686_id id);
/**
 * Estimate the attitude again, beginning with yaw 0. There is no attitude until the
 * next sample, and it takes about 3 s to converge.
 * @param id  IMU id.
 * @return 0 on success, -EAGAIN before amphix_ahrs_init().
 */
int amphix_ahrs_reset(enum amphix_icm45686_id id);
int amphix_ahrs_update_from_imu(enum amphix_icm45686_id id, const float accel_mps2[3], const float gyro_rads[3],
                                float dt_s);
int amphix_ahrs_get_latest(enum amphix_icm45686_id id, struct amphix_ahrs_sample *sample);
bool amphix_ahrs_is_ready(enum amphix_icm45686_id id);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_ICM45686_H_ */
