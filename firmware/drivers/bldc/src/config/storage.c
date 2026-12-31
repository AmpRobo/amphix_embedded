/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Configuration storage. Replaces the EEPROM emulation in conf_general.c.
 *
 * The configurations are files on the external flash, see amphix/storage.h. Older
 * firmware stored them in the internal flash, from there the motor configuration is
 * copied once.
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/zms.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>

#include <amphix/storage.h>

#include "app.h"
#include "conf_general.h"
#include "conf_defaults.h"
#include "mc_interface.h"
#include "terminal.h"
#include "timeout.h"
#include "bldc_port.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

#define FILE_MCCONF     "bldc-motor"
#define FILE_APPCONF    "amphix-app"
#define FILE_BACKUP     "bldc-backup"
#define FILE_IMPORTED   "bldc-imported"
#define FILE_VAR_HW     "bldc-hw-%03d"
#define FILE_VAR_CUSTOM "bldc-custom-%03d"

/* Increase it when the layout of a stored structure changes and its size does not */
#define FILE_VERSION 1U

/* The external flash is formatted at the first start */
#define STORAGE_TIMEOUT K_SECONDS(5)

/* Used by older firmware */
#define ZMS_PARTITION bldc_storage_partition
#define ZMS_ID_MCCONF 1U

volatile backup_data g_backup;

static int m_init_error;
/* The default configuration is used, because the stored one cannot be read */
static volatile bool m_mcconf_unreadable;
/* The user wants to replace the unreadable file */
static volatile bool m_mcconf_replace;

static int mount_internal_flash(struct zms_fs *zms)
{
	struct flash_pages_info page;
	int ret;

	zms->flash_device = PARTITION_DEVICE(ZMS_PARTITION);
	zms->offset = PARTITION_OFFSET(ZMS_PARTITION);
	zms->mount_flags = ZMS_MOUNT_FLAG_NO_FORMAT;

	if (!device_is_ready(zms->flash_device)) {
		return -ENODEV;
	}

	ret = flash_get_page_info_by_offs(zms->flash_device, zms->offset, &page);
	if (ret < 0) {
		return ret;
	}

	zms->sector_size = page.size;
	zms->sector_count = PARTITION_SIZE(ZMS_PARTITION) / page.size;

	return zms_mount(zms);
}

/* Returns 0 also if there is nothing to copy */
static int copy_from_internal_flash(void)
{
	static struct zms_fs zms;
	static mc_configuration mcconf;
	ssize_t len;
	int ret;

	if (amphix_storage_config_load(FILE_MCCONF, FILE_VERSION, &mcconf, sizeof(mcconf)) !=
	    -ENOENT) {
		/* Newer than the internal flash */
		return 0;
	}

	ret = mount_internal_flash(&zms);
	if (ret < 0) {
		LOG_INF("No motor configuration in the internal flash (%d)", ret);
		return 0;
	}

	/* zms_read() does not report that an entry is longer */
	len = zms_get_data_length(&zms, ZMS_ID_MCCONF);
	if (len <= 0) {
		return 0;
	}
	if (len != (ssize_t)sizeof(mcconf)) {
		LOG_WRN("The motor configuration in the internal flash has another layout, "
			"not copied. Run the motor detection again");
		return 0;
	}
	if (zms_read(&zms, ZMS_ID_MCCONF, &mcconf, sizeof(mcconf)) != len) {
		return -EIO;
	}

	ret = amphix_storage_config_save(FILE_MCCONF, FILE_VERSION, &mcconf, sizeof(mcconf));
	if (ret == 0) {
		LOG_INF("Motor configuration copied from the internal flash");
	}

	return ret;
}

/*
 * The internal flash keeps its content, so the older firmware still works. The file
 * FILE_IMPORTED prevents that a configuration deleted later comes back from there.
 */
static int import_internal_flash(void)
{
	uint8_t unused = 0U;
	int ret;

	ret = amphix_storage_config_load(FILE_IMPORTED, FILE_VERSION, &unused, sizeof(unused));
	if ((ret == 0) || (ret == -EBADMSG) || (ret == -ENOTSUP)) {
		/* The file exists, its content does not matter */
		return 0;
	}
	if (ret != -ENOENT) {
		return ret;
	}

	ret = copy_from_internal_flash();
	if (ret < 0) {
		/* Repeated at the next start */
		return ret;
	}

	return amphix_storage_config_save(FILE_IMPORTED, FILE_VERSION, &unused, sizeof(unused));
}

int bldc_storage_init(void)
{
	m_init_error = amphix_storage_wait_ready(STORAGE_TIMEOUT);
	if (m_init_error == 0) {
		m_init_error = import_internal_flash();
	}

	return m_init_error;
}

const char *bldc_storage_problem(void)
{
	if (m_init_error < 0) {
		return "The external flash does not work. Check \"storage status\", then restart";
	}
	if (m_mcconf_unreadable) {
		return "The motor configuration cannot be read. Restart, or replace it with the "
		       "defaults with \"bldc motor_conf_reset\"";
	}

	return NULL;
}

void bldc_storage_replace_mcconf(void)
{
	m_mcconf_replace = true;
}

/* Returns 0, or a negative errno and leaves the data unchanged */
static int load(const char *file, void *data, size_t len)
{
	int ret = amphix_storage_config_load(file, FILE_VERSION, data, len);

	if ((ret < 0) && (ret != -ENOENT)) {
		LOG_ERR("Reading %s failed: %d", file, ret);
	}

	return ret;
}

static bool store(const char *file, const void *data, size_t len)
{
	int ret;

	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();

	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		return false;
	}

	/* Takes up to several 100 ms, with the scheduler enabled */
	timeout_configure_IWDT_slowest();
	ret = amphix_storage_config_save(file, FILE_VERSION, data, len);
	timeout_configure_IWDT();
	mc_interface_ignore_input_both(100);

	if (ret < 0) {
		LOG_ERR("Writing %s failed: %d", file, ret);
	}

	return ret == 0;
}

static bool load_var(const char *file_format, int address, eeprom_var *v)
{
	char file[AMPHIX_STORAGE_NAME_MAX + 1];

	snprintf(file, sizeof(file), file_format, address);

	return load(file, v, sizeof(*v)) == 0;
}

static bool store_var(const char *file_format, int address, const eeprom_var *v)
{
	char file[AMPHIX_STORAGE_NAME_MAX + 1];

	snprintf(file, sizeof(file), file_format, address);

	return store(file, v, sizeof(*v));
}

void conf_general_init(void)
{
	backup_data backup;

	if ((load(FILE_BACKUP, &backup, sizeof(backup)) < 0) ||
	    (backup.odometer_init_flag != BACKUP_VAR_INIT_CODE)) {
		memset(&backup, 0, sizeof(backup));
	}

	backup.odometer_init_flag = BACKUP_VAR_INIT_CODE;
	backup.runtime_init_flag = BACKUP_VAR_INIT_CODE;
	backup.hw_config_init_flag = BACKUP_VAR_INIT_CODE;
	backup.enc_corr_init_flag = BACKUP_VAR_INIT_CODE;

	g_backup = backup;
}

bool conf_general_store_backup_data(void)
{
	const backup_data backup = g_backup;

	return store(FILE_BACKUP, &backup, sizeof(backup));
}

bool conf_general_read_eeprom_var_hw(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_HW)) {
		return false;
	}
	return load_var(FILE_VAR_HW, address, v);
}

bool conf_general_read_eeprom_var_custom(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_CUSTOM)) {
		return false;
	}
	return load_var(FILE_VAR_CUSTOM, address, v);
}

bool conf_general_store_eeprom_var_hw(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_HW)) {
		return false;
	}
	return store_var(FILE_VAR_HW, address, v);
}

bool conf_general_store_eeprom_var_custom(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_CUSTOM)) {
		return false;
	}
	return store_var(FILE_VAR_CUSTOM, address, v);
}

static void report_corruption(mc_fault_code code)
{
	fault_data f = {0};

	f.fault = code;
	terminal_add_fault_data(&f);
}

void conf_general_read_app_configuration(app_configuration *conf)
{
	const int ret = load(FILE_APPCONF, conf, sizeof(*conf));

	if ((ret == 0) && (conf->crc == app_calc_crc(conf))) {
		return;
	}
	if ((ret == 0) || (ret == -EBADMSG)) {
		report_corruption(FAULT_CODE_FLASH_CORRUPTION_APP_CFG);
	}

	memset(conf, 0, sizeof(*conf));
	conf_defaults_set_appconf(conf);
}

bool conf_general_store_app_configuration(app_configuration *conf)
{
	conf->crc = app_calc_crc(conf);

	return store(FILE_APPCONF, conf, sizeof(*conf));
}

void conf_general_read_mc_configuration(mc_configuration *conf, bool is_motor_2)
{
	const int ret = load(FILE_MCCONF, conf, sizeof(*conf));

	ARG_UNUSED(is_motor_2);

	if ((ret == 0) && (conf->crc == mc_interface_calc_crc(conf, false))) {
		/* The six-step and DC modes of mcpwm.c are not available */
		conf->motor_type = MOTOR_TYPE_FOC;
		return;
	}
	if ((ret == 0) || (ret == -EBADMSG)) {
		report_corruption(FAULT_CODE_FLASH_CORRUPTION_MC_CFG);
	}
	/* Without a file the defaults are right, the motor was not set up yet */
	m_mcconf_unreadable = (ret != -ENOENT);

	memset(conf, 0, sizeof(*conf));
	conf_defaults_set_mcconf(conf);
}

bool conf_general_store_mc_configuration(mc_configuration *conf, bool is_motor_2)
{
	ARG_UNUSED(is_motor_2);

	/*
	 * The configuration in use has the default values then. A command that only
	 * changes a limit must not make them permanent and unlock the motor.
	 */
	if (m_mcconf_unreadable && !m_mcconf_replace) {
		LOG_ERR("%s not stored, it could not be read before", FILE_MCCONF);
		return false;
	}

	conf->crc = mc_interface_calc_crc(conf, false);
	if (!store(FILE_MCCONF, conf, sizeof(*conf))) {
		return false;
	}
	m_mcconf_unreadable = false;

	return true;
}
