/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef AMPHIX_STORAGE_INTERNAL_H_
#define AMPHIX_STORAGE_INTERNAL_H_

#include <stdint.h>

#include <zephyr/devicetree.h>

#define STORAGE_CONFIG_FS  DT_NODELABEL(storage_config_fs)
#define STORAGE_LOG_FS     DT_NODELABEL(storage_log_fs)
#define STORAGE_CONFIG_DIR DT_PROP(STORAGE_CONFIG_FS, mount_point)
#define STORAGE_LOG_DIR    DT_PROP(STORAGE_LOG_FS, mount_point)

/**
 * Format the configuration file system, after it could not be mounted.
 * @return 0 on success, -EBUSY if it is mounted, -EAGAIN if the storage thread has
 *         not finished its setup, another negative errno on failure.
 */
int storage_format_config(void);

/** @return 0 if the log file system is mounted, negative errno if not. */
int storage_log_fs_status(void);

/** Write the log to the flash. Only returns if that fails. */
void storage_log_run(void);

struct storage_log_status {
	int error;             /* 0, or why the log is not written anymore */
	uint32_t file;         /* Number of the current file, 0 without one */
	uint32_t lost_bytes;   /* Did not fit into the buffer */
};

void storage_log_get_status(struct storage_log_status *status);

#endif /* AMPHIX_STORAGE_INTERNAL_H_ */
