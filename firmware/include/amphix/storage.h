/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Storage on the external flash: configuration files of the modules and the log.
 *
 * Both file systems can also be used with the functions in zephyr/fs/fs.h.
 */

#ifndef AMPHIX_STORAGE_H_
#define AMPHIX_STORAGE_H_

#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Longest name of a configuration file. */
#define AMPHIX_STORAGE_NAME_MAX 32

/**
 * Start the storage thread. It sets up the flash and mounts the file systems,
 * which are formatted at the first start. Then it writes the log to the flash.
 *
 * @return 0 on success, -EALREADY if already started.
 */
int amphix_storage_start(void);

/**
 * Wait until the configuration files can be used.
 *
 * @return 0 if they can be used, -EAGAIN after the timeout, -EIO if the flash or
 *         the file system has failed.
 */
int amphix_storage_wait_ready(k_timeout_t timeout);

/*
 * The functions below access the flash. They can block for several 100 ms, for
 * example while the log is written, and without a limit if the flash fails during
 * an erase. Do not call them from interrupts or from threads with real-time
 * requirements. They need about 1.8 KB of stack. If the configuration files cannot
 * be used, they return the errors of amphix_storage_wait_ready().
 */

/**
 * Read the configuration of a module.
 *
 * @param name Name of the file, for example "imu".
 * @param version Version of the data layout. Increase it when the layout changes.
 * @param data Output storage. Only changed on success, so it can be filled with
 *             the default values before the call.
 * @param len Size of the data.
 * @return 0 on success, -ENOENT if there is no such file, -ENOTSUP if the file has
 *         another version or size, -EBADMSG if it is damaged or not written by
 *         amphix_storage_config_save(), another negative errno on failure.
 */
int amphix_storage_config_load(const char *name, uint16_t version, void *data, size_t len);

/**
 * Store the configuration of a module. If this fails or the power is lost, the
 * file keeps its previous content.
 *
 * @return 0 on success, negative errno on failure.
 */
int amphix_storage_config_save(const char *name, uint16_t version, const void *data, size_t len);

/**
 * Delete the configuration of a module.
 *
 * @return 0 on success, -ENOENT if there is no such file, another negative errno on
 *         failure.
 */
int amphix_storage_config_delete(const char *name);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_STORAGE_H_ */
