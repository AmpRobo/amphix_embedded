/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Magnetometer (MEMSIC MMC5983MA).
 */

#ifndef AMPHIX_MMC5983MA_H_
#define AMPHIX_MMC5983MA_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct amphix_mmc5983ma_sample {
	int64_t timestamp_ms; /* k_uptime_get() after the measurement */
	/*
	 * X, Y and Z in gauss, along the axes in the datasheet of the sensor.
	 * These axes are LEFT-handed: negate one of them and rotate the vector
	 * to the axes of the IMU before it is used for sensor fusion.
	 */
	float field_gauss[3];
};

/**
 * Initialize the sensor. Can be called again after a failure.
 * @return 0 on success, negative errno on failure.
 */
int amphix_mmc5983ma_init(void);

/**
 * Measure and store the sample. Blocks for about 20 ms, only call it from one
 * thread. With CONFIG_AMPHIX_MMC5983MA_THREAD the thread calls it.
 * @return 0 on success, -ERANGE if the field exceeds +-8 G or the sensor does
 *         not answer, another negative errno on failure.
 */
int amphix_mmc5983ma_update(void);

/**
 * Get the latest sample. An old timestamp means that the sensor has failed.
 * @param sample Output storage; must not be NULL.
 * @return 0 on success, -ENODATA if there is no sample yet.
 */
int amphix_mmc5983ma_get_latest(struct amphix_mmc5983ma_sample *sample);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_MMC5983MA_H_ */
