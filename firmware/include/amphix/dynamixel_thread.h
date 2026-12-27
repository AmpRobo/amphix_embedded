/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Background thread that performs the Dynamixel bring-up sequence
 * (amphix_dynamixel_app_init) without blocking main().
 */

#ifndef AMPHIX_DYNAMIXEL_THREAD_H_
#define AMPHIX_DYNAMIXEL_THREAD_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Create the Dynamixel bring-up thread in suspended state. The actual servo
 * bring-up runs in the thread entry after amphix_dynamixel_thread_start.
 *
 * @return 0 on success, -EALREADY when already initialised.
 */
int amphix_dynamixel_thread_init(void);

/**
 * Start the Dynamixel bring-up thread. Must be called after
 * amphix_dynamixel_thread_init.
 *
 * @return 0 on success, -EINVAL if not initialised, -EALREADY if started.
 */
int amphix_dynamixel_thread_start(void);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_DYNAMIXEL_THREAD_H_ */
