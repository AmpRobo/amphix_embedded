/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Background thread that periodically reads and caches the samples of all IMUs.
 */

#ifndef AMPHIX_ICM45686_THREAD_H_
#define AMPHIX_ICM45686_THREAD_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Create the IMU thread (not started until amphix_icm45686_thread_start).
 * Hardware init runs in the thread entry after k_thread_start.
 *
 * @return 0 on success, -EALREADY when already initialised.
 */
int amphix_icm45686_thread_init(void);

/**
 * Start the IMU thread (k_thread_start; must call amphix_icm45686_thread_init first).
 *
 * @return 0 on success, -EINVAL if not initialised.
 */
int amphix_icm45686_thread_start(void);

int amphix_ahrs_thread_init(void);
int amphix_ahrs_thread_start(void);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_ICM45686_THREAD_H_ */
