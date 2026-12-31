/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Startup sequence, LED and periodic threads, crash handling. Based on main.c. */

#include <math.h>
#include <string.h>

#include <zephyr/fatal.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "app.h"
#include "amphix/bldc.h"
#include "terminal.h"
#include "conf_general.h"
#include "crc.h"
#include "events.h"
#include "hw.h"
#include "ledpwm.h"
#include "main.h"
#include "mc_interface.h"
#include "mcpwm_foc.h"
#include "mempools.h"
#include "motor_hold.h"
#include "timeout.h"
#include "timer.h"
#include "utils_math.h"
#include "bldc_port.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

#ifdef FOC_PROFILE_EN
foc_profile g_foc_profile;
#endif

/* Survives a reset, see CRASH_INFO_MAGIC */
CrashInfo crash_info __noinit;

static THD_WORKING_AREA(m_led_wa, 256);
static volatile bool m_init_done;

static void crash_info_init(void)
{
	const uint32_t rsr = RCC->RSR;
	uint32_t flags = 0U;

	RCC->RSR |= RCC_RSR_RMVF;

	/* The BLDC code expects the bits of the F4 RCC_CSR register */
	flags |= ((rsr & RCC_RSR_BORRSTF) != 0U) ? RCC_CSR_BORRSTF : 0U;
	flags |= ((rsr & RCC_RSR_PINRSTF) != 0U) ? RCC_CSR_PADRSTF : 0U;
	flags |= ((rsr & RCC_RSR_PORRSTF) != 0U) ? RCC_CSR_PORRSTF : 0U;
	flags |= ((rsr & RCC_RSR_SFTRSTF) != 0U) ? RCC_CSR_SFTRSTF : 0U;
	flags |= ((rsr & RCC_RSR_IWDG1RSTF) != 0U) ? RCC_CSR_WDGRSTF : 0U;
	flags |= ((rsr & RCC_RSR_WWDG1RSTF) != 0U) ? RCC_CSR_WWDGRSTF : 0U;
	flags |= ((rsr & RCC_RSR_LPWRRSTF) != 0U) ? RCC_CSR_LPWRRSTF : 0U;

	if (crash_info.magic != CRASH_INFO_MAGIC) {
		memset(&crash_info, 0, sizeof(crash_info));
		crash_info.magic = CRASH_INFO_MAGIC;
	}
	crash_info.boot_count++;
	crash_info.reset_flags = flags;

	if (((crash_info.type != CRASH_NONE) &&
	     (crash_info.crash_boot + 1U == crash_info.boot_count)) ||
	    ((flags & (RCC_CSR_WDGRSTF | RCC_CSR_WWDGRSTF)) != 0U)) {
		crash_info.crash_streak++;
	} else {
		crash_info.crash_streak = 0U;
	}
}

static FUNC_NORETURN void store_and_reset(CrashType type)
{
	bldc_hw_motor_off();
	crash_info.type = type;
	crash_info.crash_boot = crash_info.boot_count;
	/* Write the data cache back, so that crash_info survives the reset */
	SCB_CleanDCache();
	NVIC_SystemReset();
	CODE_UNREACHABLE;
}

void main_system_halt(const char *reason)
{
	crash_info.halt_reason = reason;
	store_and_reset(CRASH_HALT);
}

/* Overrides the weak Zephyr handler: motor off, save the registers, reset */
void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	ARG_UNUSED(reason);

	bldc_hw_motor_off();

	if (esf != NULL) {
		crash_info.registers.r0 = esf->basic.r0;
		crash_info.registers.r1 = esf->basic.r1;
		crash_info.registers.r2 = esf->basic.r2;
		crash_info.registers.r3 = esf->basic.r3;
		crash_info.registers.r12 = esf->basic.r12;
		crash_info.registers.lr = esf->basic.lr;
		crash_info.registers.pc = esf->basic.pc;
		crash_info.registers.psr = esf->basic.xpsr;
	}
	crash_info.registers.cfsr = SCB->CFSR;
	crash_info.registers.hfsr = SCB->HFSR;
	crash_info.registers.mmfar = SCB->MMFAR;
	crash_info.registers.bfar = SCB->BFAR;
	crash_info.registers.afsr = SCB->AFSR;
	crash_info.registers.shcsr = SCB->SHCSR;

	store_and_reset(CRASH_REGISTERS);
}

bool main_init_done(void)
{
	return m_init_done;
}

static THD_FUNCTION(led_thread, arg)
{
	ARG_UNUSED(arg);
	chRegSetThreadName("Main LED");

	for (;;) {
		const mc_fault_code fault = mc_interface_get_fault();

		ledpwm_set_intensity(LED_GREEN,
				     (mc_interface_get_state() == MC_STATE_RUNNING) ? 1.0f : 0.2f);

		if (fault != FAULT_CODE_NONE) {
			/* The number of blinks is the fault code */
			for (int i = 0; i < (int)fault; i++) {
				ledpwm_set_intensity(LED_RED, 1.0f);
				chThdSleepMilliseconds(250);
				ledpwm_set_intensity(LED_RED, 0.0f);
				chThdSleepMilliseconds(250);
			}
			chThdSleepMilliseconds(500);
		} else {
			ledpwm_set_intensity(LED_RED, 0.0f);
		}

		chThdSleepMilliseconds(10);
	}
}

int bldc_init(void)
{
	app_configuration *appconf;
	int ret;

	if (m_init_done) {
		return -EALREADY;
	}

	crash_info_init();
	if (timeout_had_IWDG_reset()) {
		LOG_WRN("Restarted by the watchdog");
	}

	events_init();
	timer_init();

	ret = bldc_hw_init();
	if (ret < 0) {
		LOG_ERR("Hardware setup failed: %d", ret);
		return ret;
	}

	ret = bldc_storage_init();
	if (ret < 0) {
		/* Measurements and the shell work with the default configuration */
		LOG_ERR("Configuration storage is not available: %d", ret);
	}
	conf_general_init();

	ledpwm_init();
	mc_interface_init(false);

	appconf = mempools_alloc_appconf();
	conf_general_read_app_configuration(appconf);

	app_set_configuration(appconf);

	(void)chThdCreateStatic(m_led_wa, sizeof(m_led_wa), NORMALPRIO, led_thread, NULL);

	timeout_init();
	timeout_configure(appconf->timeout_msec, appconf->timeout_brake_current,
			  appconf->kill_sw_mode);

	motor_hold_init();
	bldc_shell_init();

	m_init_done = true;

	LOG_INF("BLDC %d.%02d ready, current range %d A", FW_VERSION_MAJOR, FW_VERSION_MINOR,
		(int)(BLDC_CURRENT_FULL_SCALE + 0.5f));
	if (bldc_storage_problem() != NULL) {
		LOG_ERR("Motor control is locked. %s", bldc_storage_problem());
	} else {
		LOG_INF("Motor control is disabled, enable it with \"bldc enable\" or bldc_enable()");
	}

	mempools_free_appconf(appconf);

	return 0;
}

int bldc_enable(void)
{
	if (!m_init_done) {
		return -EAGAIN;
	}
	if (bldc_hw_gate_driver_locked()) {
		return -EPERM;
	}
	if (bldc_storage_problem() != NULL) {
		return -EIO;
	}
	return mc_interface_enable() ? 0 : -EBUSY;
}

int bldc_disable(void)
{
	if (!m_init_done) {
		return -EAGAIN;
	}
	mc_interface_disable();
	(void)motor_hold_stop();
	return 0;
}

/* Returns 0 if a motor command with this value can be executed */
static int check_command(float value)
{
	if (!m_init_done) {
		return -EAGAIN;
	}
	if (!isfinite(value)) {
		return -EINVAL;
	}
	if (!mc_interface_is_enabled()) {
		return -EPERM;
	}
	if (motor_hold_active() || mc_interface_is_measuring()) {
		return -EBUSY;
	}
	/* mc_interface would ignore the command, after a fault and while storing */
	if (mc_interface_try_input() != 0) {
		timeout_reset();
		return -EBUSY;
	}
	return 0;
}

int bldc_set_current(float current)
{
	const int ret = check_command(current);

	if (ret == 0) {
		timeout_reset();
		mc_interface_set_current(current);
	}
	return ret;
}

int bldc_set_brake_current(float current)
{
	const int ret = check_command(current);

	if (ret == 0) {
		timeout_reset();
		mc_interface_set_brake_current(current);
	}
	return ret;
}

int bldc_set_handbrake(float current)
{
	const int ret = check_command(current);

	if (ret == 0) {
		timeout_reset();
		mc_interface_set_handbrake(current);
	}
	return ret;
}

int bldc_set_duty(float duty)
{
	int ret = check_command(duty);

	if ((ret == 0) && (fabsf(duty) > 1.0f)) {
		ret = -EINVAL;
	}
	if (ret == 0) {
		timeout_reset();
		mc_interface_set_duty(duty);
	}
	return ret;
}

int bldc_set_erpm(float erpm)
{
	const int ret = check_command(erpm);

	if (ret == 0) {
		timeout_reset();
		mc_interface_set_pid_speed(erpm);
	}
	return ret;
}

int bldc_release(void)
{
	if (!m_init_done) {
		return -EAGAIN;
	}
	(void)motor_hold_stop();
	mc_interface_release_motor();
	return 0;
}

int bldc_get_status(struct bldc_status *status)
{
	if (status == NULL) {
		return -EINVAL;
	}
	if (!m_init_done) {
		return -EAGAIN;
	}

	status->erpm = mc_interface_get_rpm();
	status->duty = mc_interface_get_duty_cycle_now();
	status->motor_current = mc_interface_get_tot_current_filtered();
	status->input_current = mc_interface_get_tot_current_in_filtered();
	status->input_voltage = mc_interface_get_input_voltage_filtered();
	status->fet_temperature = mc_interface_temp_fet_filtered();
	status->tachometer = mc_interface_get_tachometer_value(false);
	status->amp_hours = mc_interface_get_amp_hours(false);
	status->amp_hours_charged = mc_interface_get_amp_hours_charged(false);
	status->watt_hours = mc_interface_get_watt_hours(false);
	status->watt_hours_charged = mc_interface_get_watt_hours_charged(false);
	status->fault = (int)mc_interface_get_fault();
	status->last_fault = (int)terminal_get_last_fault();
	status->fault_count = terminal_get_fault_count();
	status->enabled = mc_interface_is_enabled();
	status->running = (mc_interface_get_state() == MC_STATE_RUNNING);

	return 0;
}

const char *bldc_fault_name(int fault)
{
	return mc_interface_fault_to_string((mc_fault_code)fault);
}

/* Returns 0 if the motor configuration can be changed or stored */
static int check_config(void)
{
	if (!m_init_done) {
		return -EAGAIN;
	}
	return mc_interface_is_measuring() ? -EBUSY : 0;
}

/* Takes effect immediately, bldc_store_config() makes it permanent */
static void apply_config(mc_configuration *mcconf)
{
	conf_general_apply_hw_limits(mcconf);
	mc_interface_set_configuration(mcconf);
}

int bldc_set_current_limits(float min, float max)
{
	mc_configuration *mcconf;
	const int ret = check_config();

	if (ret < 0) {
		return ret;
	}
	if (!isfinite(min) || !isfinite(max) || (min > 0.0f) || (max < 0.0f)) {
		return -EINVAL;
	}

	mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();
	mcconf->l_current_min = min;
	mcconf->l_current_max = max;
	apply_config(mcconf);
	mempools_free_mcconf(mcconf);
	return 0;
}

int bldc_set_input_current_limits(float min, float max)
{
	mc_configuration *mcconf;
	const int ret = check_config();

	if (ret < 0) {
		return ret;
	}
	if (!isfinite(min) || !isfinite(max) || (min > 0.0f) || (max < 0.0f)) {
		return -EINVAL;
	}

	mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();
	mcconf->l_in_current_min = min;
	mcconf->l_in_current_max = max;
	apply_config(mcconf);
	mempools_free_mcconf(mcconf);
	return 0;
}

int bldc_set_openloop_erpm(float openloop, float sensorless)
{
	mc_configuration *mcconf;
	const int ret = check_config();

	if (ret < 0) {
		return ret;
	}
	if (!isfinite(openloop) || !isfinite(sensorless) || (openloop < 0.0f) ||
	    (sensorless < 0.0f)) {
		return -EINVAL;
	}

	mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();
	mcconf->foc_openloop_rpm = openloop;
	mcconf->foc_sl_erpm = sensorless;
	apply_config(mcconf);
	mempools_free_mcconf(mcconf);
	return 0;
}

int bldc_set_battery_cut(float start, float end)
{
	mc_configuration *mcconf;
	const int ret = check_config();

	if (ret < 0) {
		return ret;
	}
	if (!isfinite(start) || !isfinite(end) || (end < 0.0f) || (start < end)) {
		return -EINVAL;
	}

	mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();
	mcconf->l_battery_cut_start = start;
	mcconf->l_battery_cut_end = end;
	apply_config(mcconf);
	mempools_free_mcconf(mcconf);
	return 0;
}

int bldc_store_config(void)
{
	mc_configuration *mcconf;
	bool ok;
	const int ret = check_config();

	if (ret < 0) {
		return ret;
	}

	mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();
	ok = conf_general_store_mc_configuration(mcconf, false);
	mempools_free_mcconf(mcconf);
	return ok ? 0 : -EIO;
}

int bldc_detect(float max_power_loss)
{
	int result = BLDC_DETECT_ABORTED;

	BUILD_ASSERT(BLDC_DETECT_ABORTED == FAULT_CODE_USER_STOP - 100);

	/* Two detections at the same time would drive the motor against each other */
	if (m_init_done && !mc_interface_is_measuring() && mc_interface_measure_begin()) {
		result = conf_general_detect_apply_all_foc(max_power_loss, true);
		mc_interface_measure_end();
	}
	return result;
}
