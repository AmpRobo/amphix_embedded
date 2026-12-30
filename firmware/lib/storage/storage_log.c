/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Log backend for the external flash. The log thread only copies the messages to a
 * buffer, the storage thread writes them to the files.
 *
 * The file system backend of Zephyr is not used: it writes in the log thread, which
 * also serves the console, and it repeats a failed write forever.
 */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/fs/fs.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_backend_std.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/logging/log_output.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/util.h>

#include "storage_internal.h"

LOG_MODULE_DECLARE(amphix_storage, LOG_LEVEL_INF);

#define LOG_FILE_SIZE     (CONFIG_AMPHIX_STORAGE_LOG_FILE_SIZE_KB * 1024)
#define LOG_FILE_SUFFIX   ".log"
#define LOG_POLL_INTERVAL K_MSEC(500)

/* LittleFS needs some free blocks to work */
BUILD_ASSERT((uint64_t)LOG_FILE_SIZE * CONFIG_AMPHIX_STORAGE_LOG_FILES <=
		     (uint64_t)DT_REG_SIZE(DT_PHANDLE(STORAGE_LOG_FS, partition)) * 9 / 10,
	     "The log files do not fit into the log partition");

/* Written by the log thread, read by the storage thread */
RING_BUF_DECLARE(log_ring, CONFIG_AMPHIX_STORAGE_LOG_BUFFER_SIZE);
static atomic_t lost_bytes;
static atomic_t sync_requested;
static K_SEM_DEFINE(wake_sem, 0, 1);

/* Only used by the storage thread. The files are numbered from 1. */
static struct fs_file_t log_file;
static size_t log_file_size;
static uint32_t oldest_file;
static uint32_t newest_file;
static uint32_t current_file;
static int log_error;

static int log_to_ring(uint8_t *data, size_t length, void *ctx)
{
	uint32_t stored = ring_buf_put(&log_ring, data, length);

	ARG_UNUSED(ctx);

	atomic_add(&lost_bytes, length - stored);
	if (ring_buf_space_get(&log_ring) < CONFIG_AMPHIX_STORAGE_LOG_BUFFER_SIZE / 2) {
		k_sem_give(&wake_sem);
	}

	return length;
}

static uint8_t log_output_buf[128];
LOG_OUTPUT_DEFINE(log_output_storage, log_to_ring, log_output_buf, sizeof(log_output_buf));

static void storage_backend_process(const struct log_backend *const backend,
				    union log_msg_generic *msg)
{
	uint32_t flags = (log_backend_std_get_flags() & ~LOG_OUTPUT_FLAG_COLORS) |
			 LOG_OUTPUT_FLAG_CRLF_LFONLY;

	ARG_UNUSED(backend);

	log_output_msg_process(&log_output_storage, &msg->log, flags);

	if (log_msg_get_level(&msg->log) == LOG_LEVEL_ERR) {
		atomic_set(&sync_requested, 1);
		k_sem_give(&wake_sem);
	}
}

static void storage_backend_dropped(const struct log_backend *const backend, uint32_t cnt)
{
	ARG_UNUSED(backend);

	log_output_dropped_process(&log_output_storage, cnt);
}

/* The flash cannot be written after a crash */
static void storage_backend_panic(const struct log_backend *const backend)
{
	log_backend_deactivate(backend);
}

static const struct log_backend_api log_backend_storage_api = {
	.process = storage_backend_process,
	.dropped = storage_backend_dropped,
	.panic = storage_backend_panic,
};

/* Active from the start, so that the messages before the mount are also stored */
LOG_BACKEND_DEFINE(log_backend_storage, log_backend_storage_api, true);

static void log_path(char *path, size_t size, uint32_t number)
{
	snprintf(path, size, "%s/%08u" LOG_FILE_SUFFIX, STORAGE_LOG_DIR, (unsigned int)number);
}

/* Returns 0 for other files */
static uint32_t log_file_number(const struct fs_dirent *entry)
{
	unsigned long number;
	char *end;

	if (entry->type != FS_DIR_ENTRY_FILE) {
		return 0;
	}
	number = strtoul(entry->name, &end, 10);

	return (strcmp(end, LOG_FILE_SUFFIX) == 0) ? number : 0;
}

static int find_log_files(void)
{
	static struct fs_dirent entry;
	struct fs_dir_t dir;
	int ret;

	fs_dir_t_init(&dir);
	ret = fs_opendir(&dir, STORAGE_LOG_DIR);
	if (ret < 0) {
		return ret;
	}

	oldest_file = 0;
	newest_file = 0;
	while (true) {
		uint32_t number;

		ret = fs_readdir(&dir, &entry);
		if (ret < 0 || entry.name[0] == '\0') {
			break;
		}
		number = log_file_number(&entry);
		if (number == 0) {
			continue;
		}
		if (oldest_file == 0 || number < oldest_file) {
			oldest_file = number;
		}
		newest_file = MAX(newest_file, number);
	}
	(void)fs_closedir(&dir);

	if (oldest_file == 0) {
		oldest_file = 1;
	}

	return ret;
}

/* The oldest files are deleted first, to have the space for the new one */
static int open_next_file(void)
{
	char path[sizeof(STORAGE_LOG_DIR) + 24];
	int ret;

	for (; newest_file + 1 - oldest_file >= CONFIG_AMPHIX_STORAGE_LOG_FILES; oldest_file++) {
		log_path(path, sizeof(path), oldest_file);
		ret = fs_unlink(path);
		if (ret < 0 && ret != -ENOENT) {
			return ret;
		}
	}

	log_path(path, sizeof(path), newest_file + 1);
	fs_file_t_init(&log_file);
	ret = fs_open(&log_file, path, FS_O_CREATE | FS_O_WRITE);
	if (ret < 0) {
		return ret;
	}
	newest_file++;
	current_file = newest_file;
	log_file_size = 0;

	return 0;
}

static int write_file(const uint8_t *data, size_t len)
{
	ssize_t ret;

	if (len == 0) {
		return 0;
	}

	ret = fs_write(&log_file, data, len);
	if (ret < 0) {
		return ret;
	}
	log_file_size += len;

	return ((size_t)ret == len) ? 0 : -ENOSPC;
}

static int write_log(const uint8_t *data, size_t len)
{
	int ret;

	if (log_file_size >= LOG_FILE_SIZE) {
		/* Start the next file with a complete line */
		const uint8_t *newline = memchr(data, '\n', len);

		if (newline != NULL) {
			size_t rest_of_line = newline + 1 - data;

			ret = write_file(data, rest_of_line);
			if (ret < 0) {
				return ret;
			}
			ret = fs_close(&log_file);
			if (ret < 0) {
				return ret;
			}
			ret = open_next_file();
			if (ret < 0) {
				return ret;
			}
			data += rest_of_line;
			len -= rest_of_line;
		}
	}

	return write_file(data, len);
}

static int write_log_loop(void)
{
	static uint8_t chunk[256];
	int64_t last_sync_ms = k_uptime_get();
	bool unsaved = false;
	int ret;

	while (true) {
		bool sync_now;
		uint32_t len;

		(void)k_sem_take(&wake_sem, LOG_POLL_INTERVAL);
		/* Before the messages are read, to not miss a request */
		sync_now = atomic_clear(&sync_requested) != 0;

		while ((len = ring_buf_get(&log_ring, chunk, sizeof(chunk))) > 0) {
			ret = write_log(chunk, len);
			if (ret < 0) {
				return ret;
			}
			unsaved = true;
		}

		if (unsaved && (sync_now || k_uptime_get() - last_sync_ms >=
						    CONFIG_AMPHIX_STORAGE_LOG_SYNC_INTERVAL_MS)) {
			ret = fs_sync(&log_file);
			if (ret < 0) {
				return ret;
			}
			last_sync_ms = k_uptime_get();
			unsaved = false;
		}
	}
}

void storage_log_run(void)
{
	int ret;

	ret = find_log_files();
	if (ret == 0) {
		ret = open_next_file();
	}
	if (ret == 0) {
		LOG_INF("Log file: %s/%08u" LOG_FILE_SUFFIX, STORAGE_LOG_DIR,
			(unsigned int)current_file);
		ret = write_log_loop();
		(void)fs_close(&log_file);
	}

	log_error = ret;
	log_backend_disable(&log_backend_storage);
	LOG_ERR("Writing the log to %s failed: %d, stopped", STORAGE_LOG_DIR, ret);
}

void storage_log_get_status(struct storage_log_status *status)
{
	status->error = log_error;
	status->file = current_file;
	status->lost_bytes = atomic_get(&lost_bytes);
}
