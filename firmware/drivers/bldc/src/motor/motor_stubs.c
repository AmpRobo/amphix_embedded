/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Interfaces of the parts of the motor control that are not available: the
 * six-step BLDC and DC modes of mcpwm.c and the encoder drivers. The motor type
 * is forced to FOC, so the mcpwm functions are never used for control.
 */

#include <zephyr/sys/util.h>

#include "encoder/encoder.h"
#include "mcpwm.h"

volatile float mcpwm_detect_currents[6];
volatile float mcpwm_detect_voltages[6];
volatile float mcpwm_detect_currents_diff[6];
volatile int mcpwm_vzero;

#define STUB_VOID(name, arg)                                                                       \
	void name(arg x)                                                                           \
	{                                                                                          \
		ARG_UNUSED(x);                                                                     \
	}
#define STUB_VOID0(name)                                                                           \
	void name(void)                                                                            \
	{                                                                                          \
	}
#define STUB_FLOAT(name)                                                                           \
	float name(void)                                                                           \
	{                                                                                          \
		return 0.0f;                                                                       \
	}

STUB_VOID(mcpwm_init, volatile mc_configuration *)
STUB_VOID(mcpwm_set_configuration, volatile mc_configuration *)
STUB_VOID(mcpwm_init_hall_table, int8_t *)
STUB_VOID(mcpwm_set_duty, float)
STUB_VOID(mcpwm_set_duty_noramp, float)
STUB_VOID(mcpwm_set_pid_speed, float)
STUB_VOID(mcpwm_set_pid_pos, float)
STUB_VOID(mcpwm_set_current, float)
STUB_VOID(mcpwm_set_brake_current, float)
STUB_VOID(mcpwm_set_comm_mode, mc_comm_mode)
STUB_VOID(mcpwm_switch_comm_mode, mc_comm_mode)

STUB_VOID0(mcpwm_deinit)
STUB_VOID0(mcpwm_release_motor)
STUB_VOID0(mcpwm_brake_now)
STUB_VOID0(mcpwm_stop_pwm)
STUB_VOID0(mcpwm_set_detect)
STUB_VOID0(mcpwm_reset_hall_detect_table)
STUB_VOID0(mcpwm_adc_inj_int_handler)

STUB_FLOAT(mcpwm_get_duty_cycle_set)
STUB_FLOAT(mcpwm_get_duty_cycle_now)
STUB_FLOAT(mcpwm_get_switching_frequency_now)
STUB_FLOAT(mcpwm_get_rpm)
STUB_FLOAT(mcpwm_get_kv)
STUB_FLOAT(mcpwm_get_kv_filtered)
STUB_FLOAT(mcpwm_get_tot_current)
STUB_FLOAT(mcpwm_get_tot_current_filtered)
STUB_FLOAT(mcpwm_get_tot_current_directional)
STUB_FLOAT(mcpwm_get_tot_current_directional_filtered)
STUB_FLOAT(mcpwm_get_tot_current_in)
STUB_FLOAT(mcpwm_get_tot_current_in_filtered)
STUB_FLOAT(mcpwm_get_detect_pos)
STUB_FLOAT(mcpwm_read_reset_avg_cycle_integrator)
STUB_FLOAT(mcpwm_get_last_adc_isr_duration)
STUB_FLOAT(mcpwm_get_last_inj_adc_isr_duration)

bool mcpwm_init_done(void)
{
	return false;
}

bool mcpwm_is_dccal_done(void)
{
	return true;
}

mc_state mcpwm_get_state(void)
{
	return MC_STATE_OFF;
}

mc_comm_mode mcpwm_get_comm_mode(void)
{
	return COMM_MODE_INTEGRATE;
}

mc_rpm_dep_struct mcpwm_get_rpm_dep(void)
{
	return (mc_rpm_dep_struct){0};
}

int mcpwm_get_comm_step(void)
{
	return 0;
}

int mcpwm_set_tachometer_value(int steps)
{
	ARG_UNUSED(steps);
	return 0;
}

int mcpwm_get_tachometer_value(bool reset)
{
	ARG_UNUSED(reset);
	return 0;
}

int mcpwm_get_tachometer_abs_value(bool reset)
{
	ARG_UNUSED(reset);
	return 0;
}

int mcpwm_get_hall_detect_result(int8_t *table)
{
	ARG_UNUSED(table);
	return -1;
}

int mcpwm_read_hall_phase(void)
{
	return -1;
}

/* Encoder */

bool encoder_init(volatile mc_configuration *conf)
{
	ARG_UNUSED(conf);
	return true;
}

void encoder_update_config(volatile mc_configuration *conf)
{
	ARG_UNUSED(conf);
}

void encoder_deinit(void)
{
}

float encoder_read_deg(void)
{
	return 0.0f;
}

float encoder_read_deg_multiturn(void)
{
	return 0.0f;
}

void encoder_set_deg(float deg)
{
	ARG_UNUSED(deg);
}

encoder_type_t encoder_is_configured(void)
{
	return ENCODER_TYPE_NONE;
}

/* True without an encoder: false limits the speed to open loop */
bool encoder_index_found(void)
{
	return true;
}

void encoder_check_faults(volatile mc_configuration *m_conf, bool is_second_motor)
{
	ARG_UNUSED(m_conf);
	ARG_UNUSED(is_second_motor);
}
