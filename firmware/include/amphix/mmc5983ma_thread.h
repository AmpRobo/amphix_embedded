/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Background thread that periodically reads the magnetometer.
 */

#ifndef AMPHIX_MMC5983MA_THREAD_H_
#define AMPHIX_MMC5983MA_THREAD_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Create the thread (not started until amphix_mmc5983ma_thread_start). The sensor is
 * initialized in the thread.
 *
 * @return 0 on success, -EALREADY when already initialised.
 */
int amphix_mmc5983ma_thread_init(void);

/**
 * Start the thread.
 *
 * @return 0 on success, -EINVAL if not initialised, -EALREADY if already started.
 */
int amphix_mmc5983ma_thread_start(void);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_MMC5983MA_THREAD_H_ */
