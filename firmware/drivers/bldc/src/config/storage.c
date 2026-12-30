/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Configuration storage. Replaces the EEPROM emulation in conf_general.c.
 *
 * The configurations are files on the external flash, see amphix/storage.h. Older
 * firmware stored them in the internal flash, from there they are copied once.
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/zms.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include <amphix/storage.h>

#include "app.h"
#include "conf_general.h"
#include "conf_defaults.h"
#include "mc_interface.h"
#include "terminal.h"
#include "timeout.h"
#include "bldc_port.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

#define FILE_IMPORTED   "bldc-imported"
#define FILE_VAR_HW     "bldc-hw-%03d"
#define FILE_VAR_CUSTOM "bldc-custom-%03d"

/* Increase it when the layout of a stored structure changes and its size does not */
#define FILE_VERSION 1U

/* The external flash is formatted at the first start */
#define STORAGE_TIMEOUT K_SECONDS(5)

volatile backup_data g_backup;

/* Used by older firmware */
#define ZMS_PARTITION bldc_storage_partition

enum conf_file {
	CONF_MOTOR,
	CONF_APP,
	CONF_BACKUP,
};

static const struct {
	const char *name;
	size_t len;
	uint32_t zms_id; /* Of older firmware */
} m_conf_files[] = {
	[CONF_MOTOR] = {"bldc-motor", sizeof(mc_configuration), 1U},
	[CONF_APP] = {"amphix-app", sizeof(app_configuration), 2U},
	[CONF_BACKUP] = {"bldc-backup", sizeof(backup_data), 3U},
};

/*
 * Bit masks of enum conf_file. The motor cannot be enabled while a file is
 * unreadable, because the default configuration is used instead of it. Such a file is
 * also protected: a command that changes a single value must not replace it with the
 * default configuration.
 */
static atomic_t m_unreadable;
static atomic_t m_protected;
static int m_init_error;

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

/*
 * The internal flash keeps its content, so the older firmware still works. The file
 * FILE_IMPORTED prevents that a configuration deleted later comes back from there.
 */
static int import_internal_flash(void)
{
	static struct zms_fs zms;
	static union {
		mc_configuration mcconf;
		app_configuration appconf;
		backup_data backup;
	} data;
	uint8_t imported = 0U;
	int ret;

	ret = amphix_storage_config_load(FILE_IMPORTED, FILE_VERSION, &imported,
					 sizeof(imported));
	if ((ret == 0) || (ret == -EBADMSG) || (ret == -ENOTSUP)) {
		/* The content does not matter */
		return 0;
	}
	if (ret != -ENOENT) {
		return ret;
	}

	ret = mount_internal_flash(&zms);
	if (ret < 0) {
		LOG_INF("No configuration in the internal flash (%d)", ret);
	}

	for (size_t i = 0; (ret == 0) && (i < ARRAY_SIZE(m_conf_files)); i++) {
		const char *const name = m_conf_files[i].name;
		const size_t len = m_conf_files[i].len;

		if (amphix_storage_config_load(name, FILE_VERSION, &data, len) != -ENOENT) {
			/* Newer than the internal flash */
			continue;
		}
		if (zms_read(&zms, m_conf_files[i].zms_id, &data, len) != (ssize_t)len) {
			/* Not stored, or by a firmware with another layout */
			continue;
		}

		ret = amphix_storage_config_save(name, FILE_VERSION, &data, len);
		if (ret < 0) {
			/* Repeated at the next start */
			return ret;
		}
		imported++;
		LOG_INF("Copied %s from the internal flash", name);
	}

	return amphix_storage_config_save(FILE_IMPORTED, FILE_VERSION, &imported,
					  sizeof(imported));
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
	const atomic_val_t unreadable = atomic_get(&m_unreadable);

	if (m_init_error < 0) {
		return "The external flash does not work. Check \"storage status\", then restart";
	}
	if ((unreadable & BIT(CONF_MOTOR)) != 0) {
		return "The motor configuration cannot be read. Restart, or replace it with the "
		       "defaults with \"bldc motor_conf_reset\"";
	}
	if (unreadable != 0) {
		return "The CAN and application configuration cannot be read. Restart, or replace "
		       "it with the defaults with \"amphix can_id <id>\"";
	}

	return NULL;
}

void bldc_storage_allow_replace_motor(void)
{
	(void)atomic_and(&m_protected, ~BIT(CONF_MOTOR));
}

void bldc_storage_allow_replace_app(void)
{
	(void)atomic_and(&m_protected, ~(BIT(CONF_APP) | BIT(CONF_BACKUP)));
}

/* Returns 0, or a negative errno and leaves the data unchanged */
static int load(const char *name, void *data, size_t len)
{
	int ret = amphix_storage_config_load(name, FILE_VERSION, data, len);

	if ((ret < 0) && (ret != -ENOENT)) {
		LOG_ERR("Reading %s failed: %d", name, ret);
	}

	return ret;
}

static void set_unreadable(enum conf_file file)
{
	(void)atomic_or(&m_unreadable, BIT(file));
	(void)atomic_or(&m_protected, BIT(file));
}

/* A missing file is normal, the default configuration is right then */
static int load_conf(enum conf_file file, void *data)
{
	int ret = load(m_conf_files[file].name, data, m_conf_files[file].len);

	if ((ret < 0) && (ret != -ENOENT)) {
		set_unreadable(file);
	}

	return ret;
}

static bool store(const char *name, const void *data, size_t len)
{
	int ret;

	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();

	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		return false;
	}

	/* Takes up to several 100 ms, with the scheduler enabled */
	timeout_configure_IWDT_slowest();
	ret = amphix_storage_config_save(name, FILE_VERSION, data, len);
	timeout_configure_IWDT();
	mc_interface_ignore_input_both(100);

	if (ret < 0) {
		LOG_ERR("Writing %s failed: %d", name, ret);
	}

	return ret == 0;
}

static bool store_conf(enum conf_file file, const void *data)
{
	const char *const name = m_conf_files[file].name;

	if ((atomic_get(&m_protected) & BIT(file)) != 0) {
		LOG_ERR("%s not stored, it could not be read before", name);
		return false;
	}
	if (!store(name, data, m_conf_files[file].len)) {
		return false;
	}
	(void)atomic_and(&m_unreadable, ~BIT(file));

	return true;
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

	if ((load_conf(CONF_BACKUP, &backup) < 0) ||
	    (backup.can_init_flag != BACKUP_VAR_INIT_CODE)) {
		memset(&backup, 0, sizeof(backup));
		backup.can_baud = APPCONF_CAN_BAUD_RATE;
		backup.can_id = HW_DEFAULT_ID;
	}

	backup.odometer_init_flag = BACKUP_VAR_INIT_CODE;
	backup.runtime_init_flag = BACKUP_VAR_INIT_CODE;
	backup.hw_config_init_flag = BACKUP_VAR_INIT_CODE;
	backup.enc_corr_init_flag = BACKUP_VAR_INIT_CODE;
	backup.can_init_flag = BACKUP_VAR_INIT_CODE;

	g_backup = backup;
}

bool conf_general_store_backup_data(void)
{
	const backup_data backup = g_backup;

	return store_conf(CONF_BACKUP, &backup);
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
	int ret = load_conf(CONF_APP, conf);

	if ((ret == 0) && (conf->crc != app_calc_crc(conf))) {
		set_unreadable(CONF_APP);
		ret = -EBADMSG;
	}
	if (ret == 0) {
		return;
	}
	if (ret == -EBADMSG) {
		report_corruption(FAULT_CODE_FLASH_CORRUPTION_APP_CFG);
	}

	memset(conf, 0, sizeof(*conf));
	conf_defaults_set_appconf(conf);
	conf->can_baud_rate = g_backup.can_baud;
	conf->controller_id = g_backup.can_id;
}

bool conf_general_store_app_configuration(app_configuration *conf)
{
	bool ok;

	conf->crc = app_calc_crc(conf);
	ok = store_conf(CONF_APP, conf);

	g_backup.can_id = conf->controller_id;
	g_backup.can_baud = conf->can_baud_rate;

	return conf_general_store_backup_data() && ok;
}

void conf_general_read_mc_configuration(mc_configuration *conf, bool is_motor_2)
{
	int ret = load_conf(CONF_MOTOR, conf);

	ARG_UNUSED(is_motor_2);

	if ((ret == 0) && (conf->crc != mc_interface_calc_crc(conf, false))) {
		set_unreadable(CONF_MOTOR);
		ret = -EBADMSG;
	}
	if (ret == 0) {
		/* The six-step and DC modes of mcpwm.c are not available */
		conf->motor_type = MOTOR_TYPE_FOC;
		return;
	}
	if (ret == -EBADMSG) {
		report_corruption(FAULT_CODE_FLASH_CORRUPTION_MC_CFG);
	}

	memset(conf, 0, sizeof(*conf));
	conf_defaults_set_mcconf(conf);
}

bool conf_general_store_mc_configuration(mc_configuration *conf, bool is_motor_2)
{
	ARG_UNUSED(is_motor_2);

	conf->crc = mc_interface_calc_crc(conf, false);

	return store_conf(CONF_MOTOR, conf);
}
