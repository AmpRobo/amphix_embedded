/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Configuration files. Each has a header, followed by the data of the module.
 */

#include <amphix/storage.h>

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/fs/fs.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

#include "storage_internal.h"

#define CONFIG_FILE_MAGIC 0x47464341U /* "ACFG" */

struct config_header {
	uint32_t magic;
	uint16_t version;
	uint16_t reserved;
	uint32_t len;
	uint32_t crc; /* CRC-32 of the data */
};

static int config_path(char *path, size_t size, const char *name)
{
	size_t len = strlen(name);

	if (len == 0 || len > AMPHIX_STORAGE_NAME_MAX || strchr(name, '/') != NULL) {
		return -EINVAL;
	}
	snprintf(path, size, "%s/%s", STORAGE_CONFIG_DIR, name);

	return amphix_storage_wait_ready(K_NO_WAIT);
}

/*
 * Returns the size or a negative errno. fs_open() and fs_unlink() log an error for a
 * missing file, fs_stat() does not.
 */
static int file_size(const char *path)
{
	struct fs_dirent entry;
	int ret = fs_stat(path, &entry);

	return (ret < 0) ? ret : (int)entry.size;
}

static int read_exact(struct fs_file_t *file, void *data, size_t len)
{
	ssize_t ret = fs_read(file, data, len);

	if (ret < 0) {
		return ret;
	}

	return ((size_t)ret == len) ? 0 : -EBADMSG;
}

/* Checks the file before the data of the caller is changed */
static int load_file(struct fs_file_t *file, uint16_t version, void *data, size_t len)
{
	struct config_header header;
	uint8_t chunk[64];
	uint32_t crc = 0;
	int ret;

	ret = read_exact(file, &header, sizeof(header));
	if (ret < 0) {
		return ret;
	}
	if (header.magic != CONFIG_FILE_MAGIC) {
		return -EBADMSG;
	}
	if (header.version != version || header.len != len) {
		return -ENOTSUP;
	}

	for (size_t left = len; left > 0;) {
		size_t n = MIN(left, sizeof(chunk));

		ret = read_exact(file, chunk, n);
		if (ret < 0) {
			return ret;
		}
		crc = crc32_ieee_update(crc, chunk, n);
		left -= n;
	}
	if (crc != header.crc) {
		return -EBADMSG;
	}

	ret = fs_seek(file, sizeof(header), FS_SEEK_SET);
	if (ret < 0) {
		return ret;
	}

	return read_exact(file, data, len);
}

int amphix_storage_config_load(const char *name, uint16_t version, void *data, size_t len)
{
	char path[sizeof(STORAGE_CONFIG_DIR) + 1 + AMPHIX_STORAGE_NAME_MAX];
	struct fs_file_t file;
	int ret;

	ret = config_path(path, sizeof(path), name);
	if (ret < 0) {
		return ret;
	}

	ret = file_size(path);
	if (ret < 0) {
		return ret;
	}
	if (ret == 0) {
		/* The power was lost while the file was stored for the first time */
		return -ENOENT;
	}

	fs_file_t_init(&file);
	ret = fs_open(&file, path, FS_O_READ);
	if (ret < 0) {
		return ret;
	}
	ret = load_file(&file, version, data, len);
	(void)fs_close(&file);

	return ret;
}

int amphix_storage_config_save(const char *name, uint16_t version, const void *data, size_t len)
{
	const struct config_header header = {
		.magic = CONFIG_FILE_MAGIC,
		.version = version,
		.len = len,
		.crc = crc32_ieee(data, len),
	};
	char path[sizeof(STORAGE_CONFIG_DIR) + 1 + AMPHIX_STORAGE_NAME_MAX];
	struct fs_file_t file;
	ssize_t written;
	int ret;

	ret = config_path(path, sizeof(path), name);
	if (ret < 0) {
		return ret;
	}

	/*
	 * LittleFS replaces the previous content when the file is closed, and only
	 * if there was no error before.
	 */
	fs_file_t_init(&file);
	ret = fs_open(&file, path, FS_O_CREATE | FS_O_WRITE | FS_O_TRUNC);
	if (ret < 0) {
		return ret;
	}
	written = fs_write(&file, &header, sizeof(header));
	if (written >= 0) {
		written = fs_write(&file, data, len);
	}
	ret = fs_close(&file);

	return (written < 0) ? (int)written : ret;
}

int amphix_storage_config_delete(const char *name)
{
	char path[sizeof(STORAGE_CONFIG_DIR) + 1 + AMPHIX_STORAGE_NAME_MAX];
	int ret;

	ret = config_path(path, sizeof(path), name);
	if (ret == 0) {
		ret = file_size(path);
	}
	if (ret < 0) {
		return ret;
	}

	return fs_unlink(path);
}
