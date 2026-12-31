/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/storage.h>

#include <errno.h>
#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/fs/fs.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/util.h>

#include "storage_internal.h"

LOG_MODULE_REGISTER(amphix_storage, LOG_LEVEL_INF);

#define CONFIG_PARTITION_NODE DT_PHANDLE(STORAGE_CONFIG_FS, partition)
#define FLASH_NODE            DT_MTD_FROM_PARTITION(CONFIG_PARTITION_NODE)

#define FLASH_CMD_READ_STATUS 0x05
#define FLASH_BLOCK_SIZE      4096

/* LittleFS uses the page size of the flash driver as its block size */
BUILD_ASSERT(CONFIG_SPI_NOR_FLASH_LAYOUT_PAGE_SIZE == FLASH_BLOCK_SIZE);

#define EVENT_CONFIG_READY BIT(0)
#define EVENT_SETUP_FAILED BIT(1)

FS_FSTAB_DECLARE_ENTRY(STORAGE_CONFIG_FS);
FS_FSTAB_DECLARE_ENTRY(STORAGE_LOG_FS);

static struct fs_mount_t *const config_mount = &FS_FSTAB_ENTRY(STORAGE_CONFIG_FS);
static struct fs_mount_t *const log_mount = &FS_FSTAB_ENTRY(STORAGE_LOG_FS);
static const struct device *const flash_dev = DEVICE_DT_GET(FLASH_NODE);
static const struct spi_dt_spec flash_spi = SPI_DT_SPEC_GET(FLASH_NODE, SPI_WORD_SET(8));

static K_THREAD_STACK_DEFINE(storage_stack, CONFIG_AMPHIX_STORAGE_THREAD_STACK_SIZE);
static struct k_thread storage_thread;
static atomic_t storage_started;
static K_EVENT_DEFINE(storage_events);
static int log_fs_status = -EAGAIN;

/*
 * The flash driver waits without a timeout while the flash is busy. Without an
 * answer from the flash the status reads as 0xff, which means busy.
 */
static int flash_check_answer(void)
{
	uint8_t command[2] = {FLASH_CMD_READ_STATUS};
	uint8_t answer[2];
	const struct spi_buf tx_buf = {.buf = command, .len = sizeof(command)};
	const struct spi_buf rx_buf = {.buf = answer, .len = sizeof(answer)};
	const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
	const struct spi_buf_set rx = {.buffers = &rx_buf, .count = 1};
	int ret;

	if (!spi_is_ready_dt(&flash_spi)) {
		return -ENODEV;
	}

	ret = spi_transceive_dt(&flash_spi, &tx, &rx);
	if (ret < 0) {
		return ret;
	}

	return (answer[1] == 0xff) ? -ENODEV : 0;
}

static int flash_setup(void)
{
	int ret = flash_check_answer();

	if (ret == 0) {
		ret = device_init(flash_dev);
	}

	return (ret == -EALREADY) ? 0 : ret;
}

static bool flash_is_blank(off_t offset)
{
	uint8_t data[64];

	if (flash_read(flash_dev, offset, data, sizeof(data)) < 0) {
		return false;
	}
	for (size_t i = 0; i < sizeof(data); i++) {
		if (data[i] != 0xff) {
			return false;
		}
	}

	return true;
}

/*
 * LittleFS has its superblock in blocks 0 and 1, and has written both when the
 * formatting is complete. Later at most one of them is blank, if the power was
 * lost during an update, and the other one can be mounted.
 */
static bool config_never_formatted(void)
{
	const off_t start = PARTITION_NODE_OFFSET(CONFIG_PARTITION_NODE);

	return flash_is_blank(start) || flash_is_blank(start + FLASH_BLOCK_SIZE);
}

static int mount_config(bool format)
{
	if (format) {
		/* fs_mount() formats the partition if it cannot mount it */
		config_mount->flags &= ~FS_MOUNT_FLAG_NO_FORMAT;
	}

	return fs_mount(config_mount);
}

int storage_format_config(void)
{
	int ret;

	if (k_event_test(&storage_events, EVENT_CONFIG_READY) != 0) {
		return -EBUSY;
	}
	if (k_event_test(&storage_events, EVENT_SETUP_FAILED) == 0) {
		return -EAGAIN;
	}
	if (!device_is_ready(flash_dev)) {
		return -ENODEV;
	}

	ret = mount_config(true);
	if (ret == 0) {
		k_event_set(&storage_events, EVENT_CONFIG_READY);
	}

	return ret;
}

int storage_log_fs_status(void)
{
	return log_fs_status;
}

int amphix_storage_wait_ready(k_timeout_t timeout)
{
	uint32_t events = k_event_wait(&storage_events, EVENT_CONFIG_READY | EVENT_SETUP_FAILED,
				       false, timeout);

	if (events == 0) {
		return -EAGAIN;
	}

	return ((events & EVENT_CONFIG_READY) != 0) ? 0 : -EIO;
}

static void storage_thread_entry(void *p1, void *p2, void *p3)
{
	int ret;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	ret = flash_setup();
	if (ret < 0) {
		LOG_ERR("External flash does not work: %d", ret);
		log_fs_status = ret;
		k_event_set(&storage_events, EVENT_SETUP_FAILED);
		return;
	}

	ret = mount_config(config_never_formatted());
	if (ret < 0) {
		LOG_ERR("%s cannot be mounted: %d, \"storage format\" deletes its content",
			STORAGE_CONFIG_DIR, ret);
	}
	k_event_set(&storage_events, (ret < 0) ? EVENT_SETUP_FAILED : EVENT_CONFIG_READY);

	log_fs_status = fs_mount(log_mount);
	if (log_fs_status < 0) {
		LOG_ERR("%s cannot be mounted: %d", STORAGE_LOG_DIR, log_fs_status);
		return;
	}

	if (IS_ENABLED(CONFIG_AMPHIX_STORAGE_LOG)) {
		storage_log_run();
	}
}

int amphix_storage_start(void)
{
	if (!atomic_cas(&storage_started, 0, 1)) {
		return -EALREADY;
	}

	k_thread_create(&storage_thread, storage_stack, K_THREAD_STACK_SIZEOF(storage_stack),
			storage_thread_entry, NULL, NULL, NULL,
			K_PRIO_PREEMPT(CONFIG_AMPHIX_STORAGE_THREAD_PRIORITY), 0, K_NO_WAIT);
	k_thread_name_set(&storage_thread, "storage");

	return 0;
}
