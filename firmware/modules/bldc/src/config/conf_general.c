/*
	Copyright 2016 - 2021 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#pragma GCC optimize ("Os")

#include "conf_general.h"
#include "ch.h"
#include "mcpwm.h"
#include "mcpwm_foc.h"
#include "mc_interface.h"
#include "utils_math.h"
#include "utils_sys.h"
#include "stm32f4xx_conf.h"
#include "timeout.h"
#include "encoder/encoder.h"
#include "comm_can.h"
#include "app.h"
#include "conf_defaults.h"
#include "mempools.h"
#include "worker.h"
#include "crc.h"
#include "terminal.h"

#include <string.h>
#include <math.h>


inline static float hw_lim_upper(float l, float h) {(void)l; return h;}

static void set_battery_cut(float start, float end, bool store) {
	mc_configuration *mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();

	if (mcconf->l_battery_cut_start != start || mcconf->l_battery_cut_end != end) {
		mcconf->l_battery_cut_start = start;
		mcconf->l_battery_cut_end = end;

		if (store) {
			conf_general_store_mc_configuration(mcconf,
					mc_interface_get_motor_thread() == 2);
		}

		mc_interface_set_configuration(mcconf);
	}

	mempools_free_mcconf(mcconf);
}

void conf_general_set_battery_cut(float start, float end, bool store) {
#ifdef HW_HAS_DUAL_MOTORS
	// Both motors of this controller run from the same battery
	int motor_last = mc_interface_get_motor_thread();
	mc_interface_select_motor_thread(1);
	set_battery_cut(start, end, store);
	mc_interface_select_motor_thread(2);
	set_battery_cut(start, end, store);
	mc_interface_select_motor_thread(motor_last);
#else
	set_battery_cut(start, end, store);
#endif
}

/**
 * Keep a configuration within the HW_LIM values of the hardware header.
 */
void conf_general_apply_hw_limits(mc_configuration *mcconf) {
	utils_truncate_number(&mcconf->l_current_max_scale, 0.0, 1.0);
	utils_truncate_number(&mcconf->l_current_min_scale, 0.0, 1.0);
	utils_truncate_number(&mcconf->l_erpm_start, 0.0, 1.0);
	utils_truncate_number(&mcconf->foc_overmod_factor, 1.0, 1.5);

	float ctrl_loop_freq = 0.0;

#if FOC_CONTROL_LOOP_FREQ_DIVIDER < 2 // When skipping cycles you are on your own!
	// This limit should always be active, as starving the threads never
	// makes sense.
#ifdef HW_LIM_FOC_CTRL_LOOP_FREQ
    if (mcconf->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7) {
    	//control loop executes twice per pwm cycle when sampling in v0 and v7
		utils_truncate_number(&mcconf->foc_f_zv, HW_LIM_FOC_CTRL_LOOP_FREQ);
		ctrl_loop_freq = mcconf->foc_f_zv;
    } else {
#ifdef HW_HAS_DUAL_MOTORS
    	utils_truncate_number(&mcconf->foc_f_zv, HW_LIM_FOC_CTRL_LOOP_FREQ);
    	ctrl_loop_freq = mcconf->foc_f_zv;
#else
		utils_truncate_number(&mcconf->foc_f_zv, HW_LIM_FOC_CTRL_LOOP_FREQ * 2.0);
		ctrl_loop_freq = mcconf->foc_f_zv / 2.0;
#endif
    }
#endif
#endif

    if (ctrl_loop_freq >= (hw_lim_upper(HW_LIM_FOC_CTRL_LOOP_FREQ) * 0.9)) {
    	utils_truncate_number_int(&mcconf->m_hall_extra_samples, 0, 2);
    } else if (ctrl_loop_freq >= (hw_lim_upper(HW_LIM_FOC_CTRL_LOOP_FREQ) * 0.7)) {
    	utils_truncate_number_int(&mcconf->m_hall_extra_samples, 0, 4);
    } else {
    	utils_truncate_number_int(&mcconf->m_hall_extra_samples, 0, 10);
    }

    utils_truncate_number_abs(&mcconf->foc_sl_erpm_start, mcconf->foc_sl_erpm * 0.9);

#ifndef DISABLE_HW_LIMITS

    // TODO: Maybe truncate values that get close to numerical instabilities when set
    // close to each other, such as
    //
    // conf->l_temp_motor_start, conf->l_temp_motor_end
    // and
    // conf->l_temp_fet_start, conf->l_temp_fet_end
    //
    // A division by 0 is avoided in the code, but getting close can still make things
    // oscillate. At the moment we leave the responsibility of setting sane values
    // to the user.

#if !MCCONF_L_SLOW_ABS_OVERCURRENT
    mcconf->l_slow_abs_current = false;
#endif

#ifdef HW_LIM_CURRENT
	utils_truncate_number(&mcconf->l_current_max, HW_LIM_CURRENT);
	utils_truncate_number(&mcconf->l_current_min, HW_LIM_CURRENT);
	utils_truncate_number(&mcconf->foc_hfi_amb_current, HW_LIM_CURRENT);
#endif
#ifdef HW_LIM_CURRENT_IN
	utils_truncate_number(&mcconf->l_in_current_max, HW_LIM_CURRENT_IN);
	utils_truncate_number(&mcconf->l_in_current_min, HW_LIM_CURRENT_IN);
#endif
#ifdef HW_LIM_CURRENT_ABS
	utils_truncate_number(&mcconf->l_abs_current_max, HW_LIM_CURRENT_ABS);
#endif
#ifdef HW_LIM_VIN
	utils_truncate_number(&mcconf->l_max_vin, HW_LIM_VIN);
	utils_truncate_number(&mcconf->l_min_vin, HW_LIM_VIN);
#endif
#ifdef HW_LIM_ERPM
	utils_truncate_number(&mcconf->l_max_erpm, HW_LIM_ERPM);
	utils_truncate_number(&mcconf->l_min_erpm, HW_LIM_ERPM);
#endif
#ifdef HW_LIM_DUTY_MIN
	utils_truncate_number(&mcconf->l_min_duty, HW_LIM_DUTY_MIN);
#endif
#ifdef HW_LIM_DUTY_MAX
	utils_truncate_number(&mcconf->l_max_duty, HW_LIM_DUTY_MAX);
#endif
#ifdef HW_LIM_TEMP_FET
	utils_truncate_number(&mcconf->l_temp_fet_start, HW_LIM_TEMP_FET);
	utils_truncate_number(&mcconf->l_temp_fet_end, HW_LIM_TEMP_FET);
#endif
#ifdef HW_FOC_CURRENT_FILTER_LIM
	utils_truncate_number(&mcconf->foc_current_filter_const, HW_FOC_CURRENT_FILTER_LIM);
#endif
#endif
}

__attribute__((section(".text2"))) uint8_t conf_general_calculate_deadtime(float deadtime_ns, float core_clock_freq) {
	uint8_t DTG = 0;
	float timebase = 1.0 / (core_clock_freq / 1000000.0) * 1000.0;

	if (deadtime_ns <= (timebase * 127.0)) {
		DTG = deadtime_ns / timebase;
	} else {
		if (deadtime_ns <= ((63.0 + 64.0) * 2.0 * timebase)) {
			DTG = deadtime_ns / (2.0 * timebase) - 64.0;
			DTG |= 0x80;
		} else {
			if (deadtime_ns <= ((31.0 + 32.0) * 8.0 * timebase)) {
				DTG = deadtime_ns / (8.0 * timebase) - 32.0;
				DTG |= 0xC0;
			} else {
				if (deadtime_ns <= ((31.0 + 32) * 16 * timebase)) {
					DTG = deadtime_ns / (16.0 * timebase) - 32.0;
					DTG |= 0xE0;
				} else {
					// Deadtime requested is longer than max achievable. Set deadtime at
					// longest possible value
					DTG = 0xFF;
					assert_param(1); //catch this
				}
			}
		}
	}

	return DTG;
}

/**
 * Try to measure the motor flux linkage using open loop FOC control.
 *
 * @param current
 * The Q-axis current to spin up the motor.
 *
 * @param duty
 * Duty cycle % to measure at
 *
 * @param erpm_per_sec
 * Acceleration rate
 *
 * @param res
 * The motor phase resistance.
 *
 * @param ind
 * The motor phase inductance.
 *
 * @param linkage
 * The calculated flux linkage.
 *
 * @param linkage_undriven
 * Flux linkage measured while the motor was undriven.
 *
 * @param undriven_samples
 * Number of flux linkage samples while the motor was undriven.
 *
 * @param result
 * True for success, false for anything else
 *
 * @return
 * Fault code
 */
__attribute__((section(".text2"))) int conf_general_measure_flux_linkage_openloop(float current, float duty,
		float erpm_per_sec, float res, float ind, float *linkage,
		float *linkage_undriven, float *undriven_samples, bool *result,
		float *enc_offset, float *enc_ratio, bool *enc_inverted) {

	*result = false;
	int fault = FAULT_CODE_NONE;

	if (enc_offset) {
		*enc_offset = -1;
	}
	if (enc_ratio) {
		*enc_ratio = -1;
	}
	if (enc_inverted) {
		*enc_inverted = false;
	}

	// Allow using old values when only measuring the flux linkage undriven
	if (fabsf(current) <= mc_interface_get_configuration()->cc_min_current) {
		if (res <= 0.0) {
			res = mc_interface_get_configuration()->foc_motor_r;
		}
		if (ind <= 0.0) {
			ind = mc_interface_get_configuration()->foc_motor_l;
		}
	}

	// Don't let impossible values through.
	if (res <= 0.0 || ind <= 0.0) {
		return fault;
	}
	// Calculate kp and ki from supplied resistance and inductance, default to 1000us time constant.
	float tc = 1500;
	float bw = 1.0 / (tc * 1e-6);
	float kp = ind * bw;
	float ki = res * bw;

	mc_configuration *mcconf = mempools_alloc_mcconf();
	mc_configuration *mcconf_old = mempools_alloc_mcconf();

	*mcconf = *mc_interface_get_configuration();
	*mcconf_old = *mcconf;

	if (duty > (mcconf->l_max_duty * 0.9)) {
		duty = mcconf->l_max_duty * 0.9;
	}

	mcconf->motor_type = MOTOR_TYPE_FOC;
	mcconf->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	mcconf->foc_current_kp = kp;
	mcconf->foc_current_ki = ki;
	mcconf->foc_cc_decoupling = FOC_CC_DECOUPLING_DISABLED;
	mcconf->m_encoder_sincos_filter_constant = 1.0;
	mc_interface_set_configuration(mcconf);

	// Wait maximum 5s for fault code to disappear
	for (int i = 0;i < 500;i++) {
		if (mc_interface_get_fault() == FAULT_CODE_NONE) {
			break;
		}
		chThdSleepMilliseconds(10);
	}

	fault = mc_interface_get_fault();
	if (fault != FAULT_CODE_NONE) {
		mc_interface_set_configuration(mcconf_old);
		mempools_free_mcconf(mcconf);
		mempools_free_mcconf(mcconf_old);
		return fault;
	}

	// Wait one second for things to get ready after
	// the fault disapears.
	chThdSleepMilliseconds(1000);

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	mc_interface_lock();

	int cnt = 0;
	float rpm_now = 0;

	if (fabsf(current) > mcconf->cc_min_current) {
		// Start by locking the motor
		for (int i = 0;i < 200;i++) {
			mc_interface_lock_override_once();
			mc_interface_set_openloop_current((float)i * current / 200.0, rpm_now);
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE) {
				timeout_configure(tout, tout_c, tout_ksw);
				mc_interface_unlock();
				mc_interface_release_motor();
				mc_interface_wait_for_motor_release(1.0);
				mc_interface_set_configuration(mcconf_old);
				mempools_free_mcconf(mcconf);
				mempools_free_mcconf(mcconf_old);
				return fault;
			}
			chThdSleepMilliseconds(1);
		}

		float duty_still = 0;
		float samples = 0;
		for (int i = 0;i < 1000;i++) {
			duty_still += fabsf(mc_interface_get_duty_cycle_now());
			samples += 1.0;
			chThdSleepMilliseconds(1);
		}

		fault = mc_interface_get_fault();
		if (fault != FAULT_CODE_NONE) {
			timeout_configure(tout, tout_c, tout_ksw);
			mc_interface_unlock();
			mc_interface_release_motor();
			mc_interface_wait_for_motor_release(1.0);
			mc_interface_set_configuration(mcconf_old);
			mempools_free_mcconf(mcconf);
			mempools_free_mcconf(mcconf_old);
			return fault;
		}

		duty_still /= samples;
		float duty_max = 0.0;
		const int max_time = 15000;

		while (fabsf(mc_interface_get_duty_cycle_now()) < duty) {
			rpm_now += erpm_per_sec / 1000.0;
			mc_interface_lock_override_once();
			mc_interface_set_openloop_current(current, mcconf->m_invert_direction ? -rpm_now : rpm_now);

			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE) {
				timeout_configure(tout, tout_c, tout_ksw);
				mc_interface_unlock();
				mc_interface_release_motor();
				mc_interface_wait_for_motor_release(1.0);
				mc_interface_set_configuration(mcconf_old);
				mempools_free_mcconf(mcconf);
				mempools_free_mcconf(mcconf_old);
				return fault;
			}


			chThdSleepMilliseconds(1);
			cnt++;

			float duty_now = fabsf(mc_interface_get_duty_cycle_now());

			if (duty_now > duty_max) {
				duty_max = duty_now;
			}

			if (cnt >= max_time) {
				*linkage = -1.0;
				break;
			}

			if (cnt > 4000 && duty_now < (duty_max * 0.7)) {
				cnt = max_time;
				*linkage = -2.0;
				break;
			}

			if (cnt > 4000 && duty < duty_still * 1.1) {
				cnt = max_time;
				*linkage = -3.0;
				break;
			}

			if (rpm_now >= 12000) {
				break;
			}
		}

		chThdSleepMilliseconds(1000);

		if (cnt < max_time) {
			float vq_avg = 0.0;
			float vd_avg = 0.0;
			float iq_avg = 0.0;
			float id_avg = 0.0;
			float samples2 = 0.0;

			for (int i = 0;i < 10000;i++) {
				vq_avg += mcpwm_foc_get_vq();
				vd_avg += mcpwm_foc_get_vd();
				iq_avg += mcpwm_foc_get_iq();
				id_avg += mcpwm_foc_get_id();
				samples2 += 1.0;
				chThdSleep(1);

				fault = mc_interface_get_fault();
				if (fault != FAULT_CODE_NONE) {
					break;
				}
			}

			vq_avg /= samples2;
			vd_avg /= samples2;
			iq_avg /= samples2;
			id_avg /= samples2;

			float rad_s = RPM2RADPS_f(rpm_now);
			float v_mag = NORM2_f(vq_avg, vd_avg);
			float i_mag = NORM2_f(iq_avg, id_avg);
			*linkage = (v_mag - res * i_mag) / rad_s - i_mag * ind;

			mcconf->foc_motor_r = res;
			mcconf->foc_motor_l = ind;
			mcconf->foc_motor_flux_linkage = *linkage;
			mcconf->foc_observer_gain = 0.5e3 / SQ(*linkage);
			mc_interface_set_configuration(mcconf);

			// Give the observer time to settle
			chThdSleepMilliseconds(500);

			// Turn off the FETs
			mcpwm_foc_stop_pwm(mc_interface_get_motor_thread() == 2);

			// Clear any lingering current set points
			mcpwm_foc_set_current(0.0);

			// Let the H-bridges settle
			chThdSleepMilliseconds(5);
		}
	} else {
		*linkage = 0.0;
	}

	float enc_diff_sin = 0.0;
	float enc_diff_cos = 0.0;
	float enc_val_last = encoder_read_deg();
	float phase_val_last = mcpwm_foc_get_phase_observer();
	float enc_ratio_sum = 0.0;
	float enc_samples = 0.0;
	float enc_travel = 0.0;
	bool enc_res_set = false;

	float linkage_sum = 0.0;
	float linkage_samples = 0.0;
	if (fault == FAULT_CODE_NONE) {
		for (int i = 0;i < 2000;i++) {
			float rad_s_now = RPM2RADPS_f(mcpwm_foc_get_rpm_faster());
			if (fabsf(mcpwm_foc_get_duty_cycle_now()) < 0.02) {
				break;
			}

			linkage_sum += mcpwm_foc_get_vq() / rad_s_now;

			float phase_bemf = mcpwm_foc_get_phase_bemf();
//			float phase_bemf = mcpwm_foc_get_phase_observer();

			// Optionally use magnitude
			//              linkage_sum += sqrtf(SQ(mcpwm_foc_get_vq()) + SQ(mcpwm_foc_get_vd())) / rad_s_now;

			// Optionally use magnitude of observer state
			//              float x1, x2;
			//              mcpwm_foc_get_observer_state(&x1, &x2);
			//              linkage_sum += sqrtf(SQ(x1) + SQ(x2));

			float diff_encoder = utils_angle_difference(encoder_read_deg(), enc_val_last);

			if (fabsf(diff_encoder) >= 5.0) {
				float diff_observer = utils_angle_difference(phase_bemf, phase_val_last);

				enc_val_last = encoder_read_deg();
				phase_val_last = phase_bemf;

				enc_ratio_sum += diff_observer / diff_encoder;
				enc_samples += 1.0;
				enc_travel += fabsf(diff_encoder);
			}

			const float travel_for_ratio = 40.0;

			if (enc_travel >= travel_for_ratio) {
				float ratio = roundf(SIGN(enc_ratio_sum) * enc_ratio_sum / enc_samples);
				bool inverted = enc_ratio_sum < 0.0;

				float phase_tmp = encoder_read_deg();
				if (inverted) {
					phase_tmp = 360.0 - phase_tmp;
				}
				phase_tmp *= ratio;

				float s, c;
				sincosf(DEG2RAD_f(utils_angle_difference(phase_tmp, phase_bemf)), &s, &c);
				enc_diff_sin += s;
				enc_diff_cos += c;

				if (enc_travel >= (360.0 + travel_for_ratio) && !enc_res_set) {
					if (enc_offset) {
						*enc_offset = RAD2DEG_f(atan2f(enc_diff_sin, enc_diff_cos));
						utils_norm_angle(enc_offset);
					}
					if (enc_ratio) {
						*enc_ratio = ratio;
					}
					if (enc_inverted) {
						*enc_inverted = inverted;
					}

					enc_res_set = true;
				}
			}

			linkage_samples += 1.0;
			chThdSleep(1);

			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE) {
				break;
			}
		}

		*undriven_samples = linkage_samples;

		if (linkage_samples > 0) {
			*linkage_undriven = linkage_sum / linkage_samples;
			*result = true;
		} else {
			*linkage_undriven = 0.0;
		}

		if (*linkage > 0.0) {
			*result = true;
		}
	}

	// Some functions use 0 to detect a failure
	if (fault != FAULT_CODE_NONE) {
		*linkage_undriven = 0.0;
		*linkage = 0.0;
	}

	timeout_configure(tout, tout_c, tout_ksw);
	mc_interface_unlock();
	mc_interface_release_motor();
	mc_interface_wait_for_motor_release(1.0);
	mc_interface_set_configuration(mcconf_old);
	mempools_free_mcconf(mcconf);
	mempools_free_mcconf(mcconf_old);
	return fault;
}

/**
 * Automatically detect sensors and apply settings in FOC mode.
 *
 * @param current
 * Current to use for detection.
 *
 * @param store_mcconf_on_success
 * Store motor configuration in emulated EEPROM if the detection succeeds.
 *
 * @result
 * 2: AS5147 detected successfully
 * 1: Hall sensors detected successfully
 * 0: No sensors detected and sensorless mode applied successfully
 * -1: Detection failed
 *
 * @return
 * The fault code
 */
__attribute__((section(".text2"))) int conf_general_autodetect_apply_sensors_foc(float current,
											  bool store_mcconf_on_success, int *result) {
	*result = -1;
	int fault = FAULT_CODE_NONE;
	mc_configuration *mcconf = mempools_alloc_mcconf();
	mc_configuration *mcconf_old = mempools_alloc_mcconf();

	*mcconf = *mc_interface_get_configuration();
	*mcconf_old = *mcconf;

	mcconf->motor_type = MOTOR_TYPE_FOC;
	mcconf->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	mcconf->foc_current_kp = 0.0005;
	mcconf->foc_current_ki = 1.0;
	mc_interface_set_configuration(mcconf);

	// Wait maximum 5s for fault code to disappear
	for (int i = 0;i < 500;i++) {
		if (mc_interface_get_fault() == FAULT_CODE_NONE) {
			break;
		}
		chThdSleepMilliseconds(10);
	}
	fault = mc_interface_get_fault();
	if (fault != FAULT_CODE_NONE) {
		mc_interface_set_configuration(mcconf_old);
		mempools_free_mcconf(mcconf);
		mempools_free_mcconf(mcconf_old);
		return fault;
	}

	// Wait one second for things to get ready after
	// the fault disappears.
	chThdSleepMilliseconds(1000);

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	mc_interface_lock();

	// Hall sensors
	mcconf->m_sensor_port_mode = SENSOR_PORT_MODE_HALL;
	mc_interface_set_configuration(mcconf);

	uint8_t hall_table[8];
	bool res;
	fault = mcpwm_foc_hall_detect(current, hall_table, &res);
	if (fault != FAULT_CODE_NONE) {
		timeout_configure(tout, tout_c, tout_ksw);
		mc_interface_unlock();
		mc_interface_release_motor();
		mc_interface_wait_for_motor_release(1.0);
		mc_interface_set_configuration(mcconf_old);
		mempools_free_mcconf(mcconf);
		mempools_free_mcconf(mcconf_old);
		return fault;
	}
	// Lock again, as hall detection will undo the lock
	mc_interface_lock();

	if (res) {
		mcconf_old->m_sensor_port_mode = SENSOR_PORT_MODE_HALL;
		mcconf_old->foc_sensor_mode = FOC_SENSOR_MODE_HALL;
		for (int i = 0;i < 8;i++) {
			mcconf_old->foc_hall_table[i] = hall_table[i];
		}

		*result = 1;
	}

	// AS5047 encoder
#ifndef HW_HAS_DUAL_MOTORS
	if (!res) {
		mcconf->m_sensor_port_mode = SENSOR_PORT_MODE_AS5047_SPI;
		mc_interface_set_configuration(mcconf);

		for (int i = 0;i < 1000;i++) {
			mc_interface_lock_override_once();
			mc_interface_set_openloop_phase((float)i * current / 1000.0, 0.0);
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE) {
				timeout_configure(tout, tout_c, tout_ksw);
				mc_interface_unlock();
				mc_interface_release_motor();
				mc_interface_wait_for_motor_release(1.0);
				mc_interface_set_configuration(mcconf_old);
				mempools_free_mcconf(mcconf);
				mempools_free_mcconf(mcconf_old);
				return fault;
			}
			chThdSleepMilliseconds(1);
		}

		float phase_start = encoder_read_deg();
		float phase_mid = 0.0;
		float phase_end = 0.0;

		for (int i = 0;i < 180.0;i++) {
			mc_interface_lock_override_once();
			mc_interface_set_openloop_phase(current, i);
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE) {
				timeout_configure(tout, tout_c, tout_ksw);
				mc_interface_unlock();
				mc_interface_release_motor();
				mc_interface_wait_for_motor_release(1.0);
				mc_interface_set_configuration(mcconf_old);
				mempools_free_mcconf(mcconf);
				mempools_free_mcconf(mcconf_old);
				return fault;
			}

			chThdSleepMilliseconds(5);

			if (i == 90) {
				phase_mid = encoder_read_deg();
			}
		}

		phase_end = encoder_read_deg();
		float diff = fabsf(utils_angle_difference(phase_start, phase_end));
		float diff_mid = fabsf(utils_angle_difference(phase_mid, phase_end));

		if (diff > 2.0 && (diff_mid - diff / 2.0) < (diff / 4)) {
			float offset, ratio;
			bool inverted;
			mcpwm_foc_encoder_detect(current, false, &offset, &ratio, &inverted);
			mcconf_old->m_sensor_port_mode = SENSOR_PORT_MODE_AS5047_SPI;
			mcconf_old->foc_sensor_mode = FOC_SENSOR_MODE_ENCODER;
			mcconf_old->foc_encoder_offset = offset;
			mcconf_old->foc_encoder_ratio = ratio;
			mcconf_old->foc_encoder_inverted = inverted;

			res = true;
			*result = 2;
		}
	}
#endif

	// Sensorless
	if (!res) {
		mcconf_old->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
		*result = 0;
		res = true;
	}

	timeout_configure(tout, tout_c, tout_ksw);
	mc_interface_unlock();
	mc_interface_release_motor();
	mc_interface_wait_for_motor_release(1.0);
	mc_interface_set_configuration(mcconf_old);

	// On success store the mc configuration.
	if (res) {
		if (store_mcconf_on_success) {
			conf_general_store_mc_configuration(mcconf_old,
												mc_interface_get_motor_thread() == 2);
		}
	}

	mempools_free_mcconf(mcconf);
	mempools_free_mcconf(mcconf_old);

	return fault;
}

__attribute__((section(".text2"))) void conf_general_calc_apply_foc_cc_kp_ki_gain(mc_configuration *mcconf, float tc) {
	float r = mcconf->foc_motor_r;
	float l = mcconf->foc_motor_l;
	float lambda = mcconf->foc_motor_flux_linkage;

	float bw = 1.0 / (tc * 1e-6);
	float kp = l * bw;
	float ki = r * bw;
	float gain = 1.0e-3 / SQ(lambda);
	//	float gain = (0.00001 / r) / SQ(lambda); // Old method

	mcconf->foc_current_kp = kp;
	mcconf->foc_current_ki = ki;
	mcconf->foc_observer_gain = gain * 1e6;
}

__attribute__((section(".text2"))) static int measure_r_l_imax(float current_min, float current_max,
							float max_power_loss, float *r, float *l, float *ld_lq_diff, float *i_max) {
	float current_start = current_max / 50;
	if (current_start < (current_min * 1.1)) {
		current_start = current_min * 1.1;
	}

	int fault = FAULT_CODE_NONE;

	mc_configuration *mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();

	const float res_old = mcconf->foc_motor_r;

	float i_last = 0.0;
	for (float i = current_start;i < current_max;i *= 1.5) {
		float res_tmp = 0.0;
		fault = mcpwm_foc_measure_resistance(i, 5, false, &res_tmp);
		i_last = i;

		if (fault != FAULT_CODE_NONE) {
			mempools_free_mcconf(mcconf);
			return fault;
		}

		if ((i * i * res_tmp * 1.5) >= (max_power_loss / 5.0)) {
			break;
		}
	}

	fault = mcpwm_foc_measure_resistance(i_last, 100, true, r);
	if (fault != FAULT_CODE_NONE) {
		mempools_free_mcconf(mcconf);
		return fault;
	}

	mcconf->foc_motor_r = *r;
	mc_interface_set_configuration(mcconf);

	fault = mcpwm_foc_measure_inductance_current(i_last, 100, 0, ld_lq_diff, l);

	*l *= 1e-6;
	*ld_lq_diff *= 1e-6;
	*i_max = sqrtf(max_power_loss / *r / 1.5);
	utils_truncate_number(i_max, HW_LIM_CURRENT);

	mcconf->foc_motor_r = res_old;
	mc_interface_set_configuration(mcconf);
	mempools_free_mcconf(mcconf);

	return fault;
}

static bool wait_fault(int timeout_ms) {
	int motor_last = mc_interface_get_motor_thread();

	for (int i = 0;i < (timeout_ms / 10);i++) {
		mc_interface_select_motor_thread(1);
		mc_fault_code fault1 = mc_interface_get_fault();
		mc_interface_select_motor_thread(2);
		mc_fault_code fault2 = mc_interface_get_fault();

		if (fault1 == FAULT_CODE_NONE && fault2 == FAULT_CODE_NONE) {
			break;
		}

		chThdSleepMilliseconds(10);
	}

	mc_interface_select_motor_thread(1);
	mc_fault_code fault1 = mc_interface_get_fault();
	mc_interface_select_motor_thread(2);
	mc_fault_code fault2 = mc_interface_get_fault();

	mc_interface_select_motor_thread(motor_last);

	return fault1 == FAULT_CODE_NONE && fault2 == FAULT_CODE_NONE;
}

static bool wait_motor_stop(int timeout_ms) {
	int motor_last = mc_interface_get_motor_thread();

	for (int i = 0;i < (timeout_ms / 10);i++) {
		mc_interface_select_motor_thread(1);
		float rpm1 = mc_interface_get_rpm();
		mc_interface_select_motor_thread(2);
		float rpm2 = mc_interface_get_rpm();

		if (fabsf(rpm1) < 100.0 && fabsf(rpm2) < 100.0) {
			break;
		}
		chThdSleepMilliseconds(10);
	}

	mc_interface_select_motor_thread(1);
	float rpm1 = mc_interface_get_rpm();
	mc_interface_select_motor_thread(2);
	float rpm2 = mc_interface_get_rpm();

	mc_interface_select_motor_thread(motor_last);

	return fabsf(rpm1) < 100.0 && fabsf(rpm2) < 100.0;
}

#ifdef HW_HAS_DUAL_MOTORS
typedef struct {
	float current_min;
	float current_max;
	float max_power_loss;
	float r;
	float l;
	float ld_lq_diff;
	float i_max;
	int fault;
	int motor;
} measure_r_l_imax_arg_t;

static void measure_r_l_imax_task(void *arg) {
	measure_r_l_imax_arg_t *args = (measure_r_l_imax_arg_t*)arg;
	mc_interface_select_motor_thread(args->motor);
	args->fault = measure_r_l_imax(
				args->current_min,
				args->current_max,
				args->max_power_loss,
				&args->r, &args->l, &args->ld_lq_diff, &args->i_max);
}

typedef struct {
	float current;
	float duty;
	float erpm_per_sec;
	float res;
	float ind;
	float linkage;
	int fault;
	bool result;
	int motor;
} measure_flux_linkage_arg_t;

static void measure_flux_linkage_task(void *arg) {
	measure_flux_linkage_arg_t *args = (measure_flux_linkage_arg_t*)arg;
	mc_interface_select_motor_thread(args->motor);

	float linkage, linkage_undriven, undriven_samples;

	args->fault = conf_general_measure_flux_linkage_openloop(
				args->current,
				args->duty,
				args->erpm_per_sec,
				args->res,
				args->ind,
				&linkage,
				&linkage_undriven,
				&undriven_samples,
				&args->result,
				0, 0, 0);

	if (undriven_samples > 60) {
		args->linkage = linkage_undriven;
	} else {
		args->linkage = linkage;
	}

	if (args->linkage <= 0.0) {
		args->result = false;
	}
}

typedef struct {
	float current;
	bool store_mcconf_on_success;
	int fault;
	int res;
	int motor;
} detect_sensors_arg_t;

static void detect_sensors_task(void *arg) {
	detect_sensors_arg_t *args = (detect_sensors_arg_t*)arg;
	mc_interface_select_motor_thread(args->motor);



	args->fault = conf_general_autodetect_apply_sensors_foc(
				args->current,
				args->store_mcconf_on_success,
				&args->res);
}
#endif

/**
 * Detect and apply all parameters, current limits and sensors. This is done for
 * both motors on dual controllers.
 *
 * @param max_power_loss
 * The maximum power loss to derive current limits, as well as detection currents, from.
 *
 * @param store_mcconf_on_success
 * Store motor configuration in emulated EEPROM if the detection succeeds.
 *
 * @return
 * >=0: Success, see conf_general_autodetect_apply_sensors_foc codes
 * -10: Flux linkage detection failed
 *  -x: see conf_general_autodetect_apply_sensors_foc faults
 *  -100 + fault: Fault code that occured during detection see "mc_fault_code"
 */
int conf_general_detect_apply_all_foc(float max_power_loss,
									  bool store_mcconf_on_success) {
	int result = -1;

	int faultM1 = FAULT_CODE_NONE;
	int faultM2 = FAULT_CODE_NONE;

	// Measure DC offsets
	// Needs to be done before getting the motor configuration
	if(mcpwm_foc_dc_cal(false) == -1) {
		return mc_interface_get_fault() - 100; // Offset fault by -100
	}

	int motor_last = mc_interface_get_motor_thread();
	mc_interface_select_motor_thread(1);

	mc_configuration *mcconf = mempools_alloc_mcconf();
	mc_configuration *mcconf_old = mempools_alloc_mcconf();

	*mcconf = *mc_interface_get_configuration();
	*mcconf_old = *mcconf;

#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_select_motor_thread(2);
	mc_configuration *mcconf_second = mempools_alloc_mcconf();
	mc_configuration *mcconf_old_second = mempools_alloc_mcconf();
	*mcconf_second = *mc_interface_get_configuration();
	*mcconf_old_second = *mcconf_second;
	mc_interface_select_motor_thread(1);
#endif

	mcconf->motor_type = MOTOR_TYPE_FOC;
	mcconf->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	mcconf->foc_f_zv = 10000.0; // Lower f_zv => less dead-time distortion
	mcconf->foc_current_kp = 0.0005;
	mcconf->foc_current_ki = 1.0;
	mcconf->l_current_max = MCCONF_L_CURRENT_MAX;
	mcconf->l_current_min = MCCONF_L_CURRENT_MIN;
	mcconf->l_abs_current_max = MCCONF_L_MAX_ABS_CURRENT;			
	mcconf->l_current_max_scale = MCCONF_L_CURRENT_MAX_SCALE;
	mcconf->l_current_min_scale = MCCONF_L_CURRENT_MIN_SCALE;
	mcconf->l_watt_max = MCCONF_L_WATT_MAX;
	mcconf->l_watt_min = MCCONF_L_WATT_MIN;
	mcconf->l_max_erpm = MCCONF_L_RPM_MAX;
	mcconf->l_min_erpm = MCCONF_L_RPM_MIN;
	mc_interface_set_configuration(mcconf);

#ifdef HW_HAS_DUAL_MOTORS
	mcconf_second->motor_type = MOTOR_TYPE_FOC;
	mcconf_second->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	mcconf_second->foc_f_zv = 10000.0; // Lower f_zv => less dead-time distortion
	mcconf_second->foc_current_kp = 0.0005;
	mcconf_second->foc_current_ki = 1.0;
	mcconf_second->l_current_max = MCCONF_L_CURRENT_MAX;
	mcconf_second->l_current_min = MCCONF_L_CURRENT_MIN;
	mcconf_second->l_abs_current_max = MCCONF_L_MAX_ABS_CURRENT;
	mcconf_second->l_current_max_scale = MCCONF_L_CURRENT_MAX_SCALE;
	mcconf_second->l_current_min_scale = MCCONF_L_CURRENT_MIN_SCALE;
	mcconf_second->l_watt_max = MCCONF_L_WATT_MAX;
	mcconf_second->l_watt_min = MCCONF_L_WATT_MIN;
	mcconf_second->l_max_erpm = MCCONF_L_RPM_MAX;
	mcconf_second->l_min_erpm = MCCONF_L_RPM_MIN;

	mc_interface_select_motor_thread(2);
	mc_interface_set_configuration(mcconf_second);
	mc_interface_select_motor_thread(1);
#endif

	// Wait maximum 5s for fault code to disappear
	if (!wait_fault(5000)) {
		mc_interface_set_configuration(mcconf_old);
		mempools_free_mcconf(mcconf);
		mempools_free_mcconf(mcconf_old);
#ifdef HW_HAS_DUAL_MOTORS
		mc_interface_select_motor_thread(2);
		mc_interface_set_configuration(mcconf_old_second);
		mc_interface_select_motor_thread(1);
		mempools_free_mcconf(mcconf_second);
		mempools_free_mcconf(mcconf_old_second);
#endif
		mc_interface_select_motor_thread(motor_last);
		return mc_interface_get_fault() - 100; // Offset fault by -100
	}

	// Wait one second for things to get ready after
	// the fault disappears.
	chThdSleepMilliseconds(1000);

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	mc_interface_lock();

#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_select_motor_thread(2);
	mc_interface_lock();
	mc_interface_select_motor_thread(1);
#endif

#ifdef HW_HAS_DUAL_MOTORS
	measure_r_l_imax_arg_t r_l_imax_args;
	r_l_imax_args.current_min = mcconf->cc_min_current;
	r_l_imax_args.current_max = mcconf->l_current_max;
	r_l_imax_args.max_power_loss = max_power_loss;
	r_l_imax_args.motor = 2;
	worker_execute(measure_r_l_imax_task, &r_l_imax_args);
#endif

	float r = 0.0;
	float l = 0.0;
	float ld_lq_diff;
	float i_max = 0.0;
	faultM1 = measure_r_l_imax(mcconf->cc_min_current,
							   mcconf->l_current_max, max_power_loss, &r, &l, &ld_lq_diff, &i_max);

#ifdef HW_HAS_DUAL_MOTORS
	worker_wait();
	faultM2 = r_l_imax_args.fault;
#endif

	if (faultM1 != FAULT_CODE_NONE || faultM2 != FAULT_CODE_NONE) {
		timeout_configure(tout, tout_c, tout_ksw);
		mc_interface_unlock();
		mc_interface_release_motor();
		mc_interface_wait_for_motor_release(1.0);
		mc_interface_set_configuration(mcconf_old);
		mempools_free_mcconf(mcconf);
		mempools_free_mcconf(mcconf_old);
#ifdef HW_HAS_DUAL_MOTORS
		mc_interface_select_motor_thread(2);
		mc_interface_set_configuration(mcconf_old_second);
		mc_interface_select_motor_thread(1);
		mempools_free_mcconf(mcconf_second);
		mempools_free_mcconf(mcconf_old_second);
#endif
		mc_interface_select_motor_thread(motor_last);
		if(faultM1 != FAULT_CODE_NONE) {
			return faultM1 - 100; // Offset fault codes by -100 to leave room for extra fault codes to be added later.
		} else {
			return faultM2 - 100;
		}
	}

	// Increase switching frequency for flux linkage measurement
	// as dead-time distortion has less effect at higher modulation.
	// Having a smooth rotation is more important.
#ifdef HW_HAS_DUAL_MOTORS
	mcconf->foc_f_zv = 25000.0;
#else
	if (mcconf->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7) {
		mcconf->foc_f_zv = 25000.0;
	} else {
		mcconf->foc_f_zv = 40000.0;
	}
#endif
	mc_interface_set_configuration(mcconf);

#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_select_motor_thread(2);
	mcconf_second->foc_f_zv = 25000.0; // TODO: Is 40khz here actually OK?
	mc_interface_set_configuration(mcconf_second);
	mc_interface_select_motor_thread(1);
#endif

#ifdef HW_HAS_DUAL_MOTORS
	measure_flux_linkage_arg_t linkage_args;
	linkage_args.current = r_l_imax_args.i_max / 2.5;
	linkage_args.duty = 0.3;
	linkage_args.erpm_per_sec = 1800;
	linkage_args.res = r_l_imax_args.r;
	linkage_args.ind = r_l_imax_args.l;
	linkage_args.motor = 2;
	worker_execute(measure_flux_linkage_task, &linkage_args);
#endif

	float lambda = 0.0;
	float lambda_undriven = 0.0;
	float lambda_undriven_samples = 0.0;
	bool res;
	float enc_offset = 0.0, enc_ratio = 0.0;
	bool enc_inverted = 0.0;
	faultM1 = conf_general_measure_flux_linkage_openloop(i_max / 2.5, 0.3, 1800, r, l,
														 &lambda, &lambda_undriven, &lambda_undriven_samples, &res,
														 &enc_offset, &enc_ratio, &enc_inverted);

	if (lambda_undriven_samples > 60) {
		lambda = lambda_undriven;
	}

	if (lambda <= 0.0) {
		res = false;
	}

#ifdef HW_HAS_DUAL_MOTORS
	worker_wait();
	faultM2 = linkage_args.fault;
	bool res_linkage_m2 = linkage_args.result;
#else
	bool res_linkage_m2 = true;
#endif

	if (faultM1 != FAULT_CODE_NONE || faultM2 != FAULT_CODE_NONE) {
		timeout_configure(tout, tout_c, tout_ksw);
		mc_interface_unlock();
		mc_interface_release_motor();
		mc_interface_wait_for_motor_release(1.0);
		mc_interface_set_configuration(mcconf_old);
		mempools_free_mcconf(mcconf);
		mempools_free_mcconf(mcconf_old);
#ifdef HW_HAS_DUAL_MOTORS
		mc_interface_select_motor_thread(2);
		mc_interface_set_configuration(mcconf_old_second);
		mc_interface_select_motor_thread(1);
		mempools_free_mcconf(mcconf_second);
		mempools_free_mcconf(mcconf_old_second);
#endif
		mc_interface_select_motor_thread(motor_last);
		if(faultM1 != FAULT_CODE_NONE) {
			return faultM1 - 100; // Offset fault codes by -100 to leave room for extra fault codes to be added later.
		} else {
			return faultM2 - 100;
		}
	}

	if (res && res_linkage_m2) {
		mcconf_old->l_current_max = i_max;
		mcconf_old->l_current_min = -i_max;
#ifndef HW_NO_ABS_MAX_CALC
		float abs_max = i_max * 1.5;
		utils_truncate_number(&abs_max, HW_LIM_CURRENT_ABS);
		mcconf_old->l_abs_current_max = abs_max;
#endif
		mcconf_old->motor_type = MOTOR_TYPE_FOC;
		mcconf_old->foc_motor_r = r;
		mcconf_old->foc_motor_l = l;
		mcconf_old->foc_motor_ld_lq_diff = ld_lq_diff;
		mcconf_old->foc_motor_flux_linkage = lambda;

		if (enc_offset >= 0.0 && enc_ratio >= 0.0) {
			mcconf_old->foc_encoder_offset = enc_offset;
			mcconf_old->foc_encoder_ratio = enc_ratio;
			mcconf_old->foc_encoder_inverted = enc_inverted;
		}

		if (mc_interface_temp_motor_filtered() > -10) {
			mcconf_old->foc_temp_comp_base_temp = mc_interface_temp_motor_filtered();
			mcconf_old->foc_temp_comp = true;
		}

		conf_general_calc_apply_foc_cc_kp_ki_gain(mcconf_old, 1000);
		mc_interface_set_configuration(mcconf_old);

#ifdef HW_HAS_DUAL_MOTORS
		mcconf_old_second->l_current_max = r_l_imax_args.i_max;
		mcconf_old_second->l_current_min = -r_l_imax_args.i_max;
#ifndef HW_NO_ABS_MAX_CALC
		abs_max = r_l_imax_args.i_max * 1.5;
		utils_truncate_number(&abs_max, HW_LIM_CURRENT_ABS);
		mcconf_old_second->l_abs_current_max = abs_max;
#endif
		mcconf_old_second->motor_type = MOTOR_TYPE_FOC;
		mcconf_old_second->foc_motor_r = r_l_imax_args.r;
		mcconf_old_second->foc_motor_l = r_l_imax_args.l;
		mcconf_old_second->foc_motor_ld_lq_diff = r_l_imax_args.ld_lq_diff;
		mcconf_old_second->foc_motor_flux_linkage = linkage_args.linkage;
		conf_general_calc_apply_foc_cc_kp_ki_gain(mcconf_old_second, 1000);
		mc_interface_select_motor_thread(2);

		if (mc_interface_temp_motor_filtered() > -10) {
			mcconf_old_second->foc_temp_comp_base_temp = mc_interface_temp_motor_filtered();
			mcconf_old_second->foc_temp_comp = true;
		}

		mc_interface_set_configuration(mcconf_old_second);
		mc_interface_select_motor_thread(1);
#endif

		wait_motor_stop(10000);

#ifdef HW_HAS_DUAL_MOTORS
		detect_sensors_arg_t sensors_args;
		sensors_args.current = r_l_imax_args.i_max / 3.0;
		sensors_args.store_mcconf_on_success = store_mcconf_on_success;
		sensors_args.motor = 2;
		worker_execute(detect_sensors_task, &sensors_args);
#endif

		// This will also store the settings
		faultM1 = conf_general_autodetect_apply_sensors_foc(i_max / 3.0,
															store_mcconf_on_success, &result);

#ifdef HW_HAS_DUAL_MOTORS
		worker_wait();
		int res_sensors_m2 = sensors_args.res;
		faultM2 = sensors_args.fault;
#else
		int res_sensors_m2 = 0;
#endif

		if (res_sensors_m2 < 0) {
			result = res_sensors_m2;
		}

		if (faultM1 != FAULT_CODE_NONE || faultM2 != FAULT_CODE_NONE) {
			timeout_configure(tout, tout_c, tout_ksw);
			mc_interface_unlock();
			mc_interface_release_motor();
			mc_interface_wait_for_motor_release(1.0);
			mc_interface_set_configuration(mcconf_old);
			mempools_free_mcconf(mcconf);
			mempools_free_mcconf(mcconf_old);
#ifdef HW_HAS_DUAL_MOTORS
			mc_interface_select_motor_thread(2);
			mc_interface_set_configuration(mcconf_old_second);
			mc_interface_select_motor_thread(1);
			mempools_free_mcconf(mcconf_second);
			mempools_free_mcconf(mcconf_old_second);
#endif
			mc_interface_select_motor_thread(motor_last);
			if(faultM1 != FAULT_CODE_NONE) {
				return faultM1 - 100; // Offset fault codes by -100 to leave room for extra fault codes to be added later.
			} else {
				return faultM2 - 100;
			}
		}
	} else {
		result = -10;
	}

	timeout_configure(tout, tout_c, tout_ksw);
	mc_interface_lock_override_once();
	mc_interface_release_motor();
	mc_interface_wait_for_motor_release(1.0);
	mc_interface_unlock();

	if (result < 0) {
		mc_interface_set_configuration(mcconf_old);
	}

#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_select_motor_thread(2);
	if (result < 0) {
		mc_interface_set_configuration(mcconf_old_second);
	}
	mc_interface_select_motor_thread(1);
#endif

	mempools_free_mcconf(mcconf);
	mempools_free_mcconf(mcconf_old);
#ifdef HW_HAS_DUAL_MOTORS
	mempools_free_mcconf(mcconf_second);
	mempools_free_mcconf(mcconf_old_second);
#endif

	mc_interface_select_motor_thread(motor_last);

	return result;
}

/**
 * Same as conf_general_detect_apply_all_foc, but also start detection on controllers found on the CAN-bus.
 *
 * @param detect_can
 * Run detection on controllers found on the CAN-bus as well. Setting this to false makes
 * this function behave like conf_general_detect_apply_all_foc, with the convenience
 * of also applying the settings.
 *
 * @param max_power_loss
 * The maximum power loss to derive current limits, as well as detection currents, from.
 *
 * @param min_current_in
 * Minimum input current (negative value). 0 means leave it unchanged.
 *
 * @param max_current_in
 * MAximum input current. 0 means leave it unchanged.
 *
 * @param openloop_rpm
 * FOC openloop ERPM in sensorless mode. 0 means leave it unchanged.
 *
 * @param sl_erpm
 * FOC ERPM above which sensorless should be used in sensored modes. 0 means leave it unchanged.
 *
 * @return
 * Same as conf_general_detect_apply_all_foc, and
 * -50: CAN detection timed out
 * -51: CAN detection failed
 */
int conf_general_detect_apply_all_foc_can(bool detect_can, float max_power_loss,
										  float min_current_in, float max_current_in,
										  float openloop_rpm, float sl_erpm) {

	int motor_last = mc_interface_get_motor_thread();
	mc_interface_select_motor_thread(1);

	app_configuration *appconf = mempools_alloc_appconf();
	*appconf = *app_get_configuration();
	mc_configuration *mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();

	uint8_t id_new = appconf->controller_id;

	if (fabsf(min_current_in) > 0.001) {
		mcconf->l_in_current_min = min_current_in;
	} else {
		mcconf->l_in_current_min = MCCONF_L_IN_CURRENT_MIN;
	}

	if (fabsf(max_current_in) > 0.001) {
		mcconf->l_in_current_max = max_current_in;
	} else {
		mcconf->l_in_current_max = MCCONF_L_IN_CURRENT_MAX;
	}

	if (fabsf(openloop_rpm) > 0.001) {
		mcconf->foc_openloop_rpm = openloop_rpm;
	} else {
		mcconf->foc_openloop_rpm = MCCONF_FOC_OPENLOOP_RPM;
	}

	if (fabsf(sl_erpm) > 0.001) {
		mcconf->foc_sl_erpm = sl_erpm;
	} else {
		mcconf->foc_sl_erpm = MCCONF_FOC_SL_ERPM;
	}

	mc_interface_set_configuration(mcconf);
#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_select_motor_thread(2);
	mc_configuration *mcconf_second = mempools_alloc_mcconf();
	*mcconf_second = *mc_interface_get_configuration();

	mcconf_second->l_in_current_min = mcconf->l_in_current_min;
	mcconf_second->l_in_current_max = mcconf->l_in_current_max;
	mcconf_second->foc_openloop_rpm = mcconf->foc_openloop_rpm;
	mcconf_second->foc_sl_erpm = mcconf->foc_sl_erpm;

	mc_interface_set_configuration(mcconf_second);
	mc_interface_select_motor_thread(1);
	mempools_free_mcconf(mcconf_second);
#endif

	int can_devs = 0;
	comm_can_detect_all_foc_res_clear();

	if (detect_can) {
		for (int i = 0;i < 255;i++) {
#ifdef HW_HAS_DUAL_MOTORS
			if (i == utils_second_motor_id()) {
				continue;
			}
#endif
			HW_TYPE hw_type;
			if (comm_can_ping(i, &hw_type)) {
				if (hw_type != HW_TYPE_BLDC) {
					continue;
				}

				comm_can_conf_current_limits_in(i, false, mcconf->l_in_current_min, mcconf->l_in_current_max);
				comm_can_conf_foc_erpms(i, false, mcconf->foc_openloop_rpm, mcconf->foc_sl_erpm);
				comm_can_detect_apply_all_foc(i, max_power_loss);
				can_devs++;

				// If some other controller has the same ID, change the local one.
				if (i == id_new) {
					// Add 2 in case this was a dual controller
					id_new++;
					if (id_new == 255) {
						id_new = 0;
					}
					id_new++;
					if (id_new == 255) {
						id_new = 0;
					}
				}
			}
		}
	}

	int res = conf_general_detect_apply_all_foc(max_power_loss, false);

	// Wait for all controllers on the CAN-bus to finish detection
	int timeout = true;
	for (int i = 0;i < 18000;i++) {
		if (comm_can_detect_all_foc_res_size() >= can_devs) {
			timeout = false;
			break;
		}
		chThdSleepMilliseconds(10);
	}

	if (timeout) {
		res = -50;
	} else {
		for (int i = 0;i < can_devs;i++) {
			if (comm_can_detect_all_foc_res(i) < 0) {
				res = -51;
			}
		}
	}

	// Store the settings
	if (res >= 0) {
		if (appconf->controller_id != id_new) {
			appconf->controller_id = id_new;
			conf_general_store_app_configuration(appconf);
			app_set_configuration(appconf);
		}

		*mcconf = *mc_interface_get_configuration();
		conf_general_store_mc_configuration(mcconf, mc_interface_get_motor_thread() == 2);
#ifdef HW_HAS_DUAL_MOTORS
		mc_interface_select_motor_thread(2);
		*mcconf = *mc_interface_get_configuration();
		conf_general_store_mc_configuration(mcconf, mc_interface_get_motor_thread() == 2);
		mc_interface_select_motor_thread(1);
		*mcconf = *mc_interface_get_configuration();
#endif
	}

	mempools_free_mcconf(mcconf);
	mempools_free_appconf(appconf);

	mc_interface_select_motor_thread(motor_last);

	return res;
}
