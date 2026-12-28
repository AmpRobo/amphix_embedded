/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Barometer (Bosch BMP581).
 */

#ifndef AMPHIX_BMP581_H_
#define AMPHIX_BMP581_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct amphix_bmp581_sample {
	int64_t timestamp_ms; /* k_uptime_get() when the sample was read */
	float pressure_pa;
	float temperature_c;
};

/**
 * Initialize the sensor. Can be called again after a failure.
 * @return 0 on success, negative errno on failure.
 */
int amphix_bmp581_init(void);

/**
 * Read and store the last measurement of the sensor. Only call it from one
 * thread. With CONFIG_AMPHIX_BMP581_THREAD the thread calls it.
 * @return 0 on success, -ERANGE if the pressure is outside of the operating
 *         range of the sensor (30 to 125 kPa), it has not measured yet or does
 *         not answer, another negative errno on failure.
 */
int amphix_bmp581_update(void);

/**
 * Get the latest sample. An old timestamp means that the sensor has failed.
 * @param sample Output storage; must not be NULL.
 * @return 0 on success, -ENODATA if there is no sample yet.
 */
int amphix_bmp581_get_latest(struct amphix_bmp581_sample *sample);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_BMP581_H_ */
