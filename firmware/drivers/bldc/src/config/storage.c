/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Configuration storage. Replaces the EEPROM emulation in conf_general.c.
 *
 * The configurations are stored as ZMS entries in the bldc_storage partition,
 * which is in flash bank 2. NVS cannot be used: it is limited to sectors of
 * 64 KB, and those of the STM32H743 have 128 KB. The firmware runs from bank 1, so the CPU is not
 * stalled while the flash is written or erased. The motor is still released
 * first.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/zms.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>

#include "app.h"
#include "conf_general.h"
#include "conf_defaults.h"
#include "mc_interface.h"
#include "terminal.h"
#include "timeout.h"
#include "bldc_port.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

#define BLDC_STORAGE_PARTITION bldc_storage_partition

/* ZMS entry IDs */
#define ZMS_ID_BLDC_MCCONF      1U
#define ZMS_ID_BLDC_APPCONF     2U
#define ZMS_ID_BLDC_BACKUP      3U
#define ZMS_ID_BLDC_VAR_HW      0x100U
#define ZMS_ID_BLDC_VAR_CUSTOM  0x200U

volatile backup_data g_backup;

static struct zms_fs m_zms;
static bool m_mounted;

int bldc_storage_init(void)
{
	struct flash_pages_info page;
	int ret;

	m_zms.flash_device = PARTITION_DEVICE(BLDC_STORAGE_PARTITION);
	m_zms.offset = PARTITION_OFFSET(BLDC_STORAGE_PARTITION);

	if (!device_is_ready(m_zms.flash_device)) {
		return -ENODEV;
	}

	ret = flash_get_page_info_by_offs(m_zms.flash_device, m_zms.offset, &page);
	if (ret < 0) {
		return ret;
	}

	m_zms.sector_size = page.size;
	m_zms.sector_count = PARTITION_SIZE(BLDC_STORAGE_PARTITION) / page.size;

	/*
	 * Erases the partition if its content is not valid. The default
	 * configuration is used then.
	 */
	ret = zms_mount_force(&m_zms);
	m_mounted = (ret == 0);

	return ret;
}

static bool load(uint16_t id, void *data, size_t len)
{
	return m_mounted && (zms_read(&m_zms, id, data, len) == (ssize_t)len);
}

static bool write_entry(uint16_t id, const void *data, size_t len)
{
	ssize_t ret;

	if (!m_mounted) {
		return false;
	}

	/* zms_write() returns 0 when the stored data is already the same */
	ret = zms_write(&m_zms, id, data, len);
	if ((ret != (ssize_t)len) && (ret != 0)) {
		LOG_ERR("Writing entry %u failed: %d", id, (int)ret);
		return false;
	}

	return true;
}

static bool store(uint16_t id, const void *data, size_t len)
{
	bool ok;

	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();

	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		return false;
	}

	/* A sector erase takes up to 4 s, and it runs with the scheduler enabled */
	timeout_configure_IWDT_slowest();
	ok = write_entry(id, data, len);
	timeout_configure_IWDT();
	mc_interface_ignore_input_both(100);

	return ok;
}

void conf_general_init(void)
{
	backup_data backup;

	if (!load(ZMS_ID_BLDC_BACKUP, &backup, sizeof(backup)) ||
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

	return store(ZMS_ID_BLDC_BACKUP, &backup, sizeof(backup));
}

bool conf_general_read_eeprom_var_hw(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_HW)) {
		return false;
	}
	return load(ZMS_ID_BLDC_VAR_HW + address, v, sizeof(*v));
}

bool conf_general_read_eeprom_var_custom(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_CUSTOM)) {
		return false;
	}
	return load(ZMS_ID_BLDC_VAR_CUSTOM + address, v, sizeof(*v));
}

bool conf_general_store_eeprom_var_hw(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_HW)) {
		return false;
	}
	return store(ZMS_ID_BLDC_VAR_HW + address, v, sizeof(*v));
}

bool conf_general_store_eeprom_var_custom(eeprom_var *v, int address)
{
	if ((address < 0) || (address >= EEPROM_VARS_CUSTOM)) {
		return false;
	}
	return store(ZMS_ID_BLDC_VAR_CUSTOM + address, v, sizeof(*v));
}

static void report_corruption(mc_fault_code code)
{
	fault_data f = {0};

	f.fault = code;
	terminal_add_fault_data(&f);
}

void conf_general_read_app_configuration(app_configuration *conf)
{
	if (load(ZMS_ID_BLDC_APPCONF, conf, sizeof(*conf))) {
		if (conf->crc == app_calc_crc(conf)) {
			return;
		}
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
	ok = store(ZMS_ID_BLDC_APPCONF, conf, sizeof(*conf));

	g_backup.can_id = conf->controller_id;
	g_backup.can_baud = conf->can_baud_rate;

	return conf_general_store_backup_data() && ok;
}

void conf_general_read_mc_configuration(mc_configuration *conf, bool is_motor_2)
{
	ARG_UNUSED(is_motor_2);

	if (load(ZMS_ID_BLDC_MCCONF, conf, sizeof(*conf))) {
		if (conf->crc == mc_interface_calc_crc(conf, false)) {
			/* The six-step and DC modes of mcpwm.c are not available */
			conf->motor_type = MOTOR_TYPE_FOC;
			return;
		}
		report_corruption(FAULT_CODE_FLASH_CORRUPTION_MC_CFG);
	}

	memset(conf, 0, sizeof(*conf));
	conf_defaults_set_mcconf(conf);
}

bool conf_general_store_mc_configuration(mc_configuration *conf, bool is_motor_2)
{
	ARG_UNUSED(is_motor_2);

	conf->crc = mc_interface_calc_crc(conf, false);

	return store(ZMS_ID_BLDC_MCCONF, conf, sizeof(*conf));
}
