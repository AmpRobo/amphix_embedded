/*
	Copyright 2016 - 2022 Benjamin Vedder	benjamin@vedder.se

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

#include "ch.h"
#include "hal.h"
#include "terminal.h"
#include "mcpwm.h"
#include "mcpwm_foc.h"
#include "mc_interface.h"
#include "hw.h"
#include "comm_can.h"
#include "utils_math.h"
#include "utils_sys.h"
#include "timeout.h"
#include "encoder/encoder.h"
#include "conf_defaults.h"
#include "app.h"
#include "mempools.h"
#include "motor_hold.h"
#include "crc.h"
#include "main.h"
#include "bldc_port.h"

#include <errno.h>
#include <string.h>
#include <ctype.h>
#include <stdio.h>
#include <math.h>

// Settings
#ifndef FAULT_VEC_LEN
#define FAULT_VEC_LEN						25
#endif // FAULT_VEC_LEN

#ifndef CALLBACK_LEN
#define CALLBACK_LEN						40
#endif // CALLBACK_LEN

// Private types
typedef struct _terminal_callback_struct {
	const char *command;
	const char *help;
	const char *arg_names;
	void(*cbf)(int argc, const char **argv);
} terminal_callback_struct;

// Private variables
static volatile fault_data fault_vec[FAULT_VEC_LEN];
static volatile int fault_vec_write = 0;
static terminal_callback_struct callbacks[CALLBACK_LEN];
static int callback_write = 0;

static void crash_diag(void) {
	// Reference manual (RM0090) names for the RCC_CSR reset source flags
	uint32_t f = crash_info.reset_flags;
	terminal_printf("Boot number: %u", crash_info.boot_count);
	terminal_printf("Uptime: %u s", (uint32_t)(chVTGetSystemTimeX() / CH_CFG_ST_FREQUENCY));
	terminal_printf("Reset flags:%s%s%s%s%s%s%s",
			(f & RCC_CSR_BORRSTF) ? " BOR" : "", (f & RCC_CSR_PADRSTF) ? " PIN" : "",
			(f & RCC_CSR_PORRSTF) ? " POR" : "", (f & RCC_CSR_SFTRSTF) ? " SFT" : "",
			(f & RCC_CSR_WDGRSTF) ? " IWDG" : "", (f & RCC_CSR_WWDGRSTF) ? " WWDG" : "",
			(f & RCC_CSR_LPWRRSTF) ? " LPWR" : "");

	if (crash_info.pvd_dips > 0) {
		terminal_printf("Supply dips <2.9V: %u, last at uptime %u s",
				crash_info.pvd_dips, crash_info.pvd_last_uptime);
	}

	if (crash_info.boot_count > 1 && (crash_info.reset_flags & RCC_CSR_PORRSTF)) {
		// A POR normally means a power loss long enough to decay SRAM and wipe the
		// struct (resetting the boot count). Surviving contents mean the supply only
		// dipped below the POR threshold briefly.
		terminal_printf("POR with RAM intact: brief supply dip");
	}

	if (crash_info.crash_streak > 0) {
		terminal_printf("Consecutive crashed boots: %u", crash_info.crash_streak);
	}

	if (crash_info.type == CRASH_NONE) {
		return;
	}

	const char *crash_type = crash_info.type == CRASH_HALT ? "halt" : "crash";
	uint32_t boots_ago = crash_info.boot_count - crash_info.crash_boot;
	if (boots_ago == 1) {
		terminal_printf("Previous boot %sed.", crash_type);
	} else {
		terminal_printf("Stale %s from %u boots ago.", crash_type, boots_ago);
	}

	if (crash_info.type == CRASH_HALT) {
		// The reason points to a string literal in flash. After partial SRAM decay it
		// can be garbage even with the crash_info magic intact, and dereferencing an
		// unmapped address hardfaults, so only print it if it points into flash.
		uint32_t addr = (uint32_t)crash_info.halt_reason;
		if (addr >= FLASH_BASE && addr < FLASH_BASE + 1024 * 1024) {
			terminal_printf("Reason: %s", crash_info.halt_reason);
		} else {
			terminal_printf("Bad reason ptr: %08x", addr);
		}
	}

	if (crash_info.type == CRASH_REGISTERS) {
		static const char reg_names[14][6] = {"r0", "r1", "r2", "r3", "r12", "lr", "pc",
				"psr", "cfsr", "hfsr", "mmfar", "bfar", "afsr", "shcsr"};
		_Static_assert(sizeof(CrashRegisters) == sizeof(reg_names) / sizeof(reg_names[0]) * 4,
				"reg_names must match CrashRegisters");
		const uint32_t *regs = (const uint32_t *)&crash_info.registers;

		terminal_printf("Registers:");
		for (unsigned i = 0; i < sizeof(reg_names) / sizeof(reg_names[0]); i++) {
			terminal_printf("%s: %08x", reg_names[i], regs[i]);
		}
	}
}

static void store_can_settings(int id, int status_mask) {
	app_configuration *appconf = mempools_alloc_appconf();
	*appconf = *app_get_configuration();
	appconf->controller_id = id;
	appconf->can_status_msgs_r1 = status_mask;

	if (conf_general_store_app_configuration(appconf)) {
		app_set_configuration(appconf);
		terminal_printf("Stored. CAN ID: %d, status messages: %d", id, status_mask);
	} else {
		terminal_printf("Could not store the CAN settings");
	}

	mempools_free_appconf(appconf);
}

static void print_disabled(void) {
	terminal_printf("Motor control is disabled, use \"bldc enable\" first");
}

static void hold_motor(int argc, char **argv) {
	const float current_max = mc_interface_get_configuration()->l_current_max;
	float current = fminf(MOTOR_HOLD_CURRENT_DEFAULT, current_max);

	if (argc > 2 || (argc == 2 && sscanf(argv[1], "%f", &current) != 1) ||
			!(current >= MOTOR_HOLD_CURRENT_MIN && current <= current_max)) {
		terminal_printf("Invalid argument. The current has to be %.2f to %.2f A.",
				(double)MOTOR_HOLD_CURRENT_MIN, (double)current_max);
		return;
	}

	switch (motor_hold_start(current)) {
	case 0:
		terminal_printf("Motor held with %.2f A, \"bldc stop\" releases it", (double)current);
		break;
	case -EPERM:
		print_disabled();
		break;
	case -EBUSY:
		terminal_printf("Not held, the motor does not accept commands now: %s",
				mc_interface_fault_to_string(mc_interface_get_fault()));
		break;
	case -ETIMEDOUT:
		terminal_printf("Not held, the motor is still turning. It was released.");
		break;
	default:
		terminal_printf("Not held, the motor was switched off: %s",
				mc_interface_fault_to_string(mc_interface_get_fault()));
		break;
	}
}

static bool is_in_list(const char *command, const char *const *list, size_t len) {
	for (size_t i = 0;i < len;i++) {
		if (strcmp(command, list[i]) == 0) {
			return true;
		}
	}

	return false;
}

// Commands that neither use the motor nor write to the flash
static bool allowed_while_held(const char *command) {
	static const char *const list[] = {
		"hold", "status", "fault", "faults", "volt", "foc_state", "hw_status",
		"threads", "uptime", "help"
	};

	return is_in_list(command, list, sizeof(list) / sizeof(list[0]));
}

// "hold" is not in this list, motor_hold_start checks by itself
static bool drives_motor(const char *command) {
	static const char *const list[] = {
		"foc_encoder_detect", "measure_res", "measure_ind", "measure_res_ind",
		"measure_linkage_foc", "measure_linkage_openloop", "foc_openloop",
		"foc_openloop_duty", "foc_sensors_detect_apply", "rotor_lock_openloop",
		"foc_detect_apply_all", "foc_detect_apply_all_can", "hall_analyze",
		"foc_dc_cal"
	};

	return is_in_list(command, list, sizeof(list) / sizeof(list[0]));
}

static void run_command(int argc, char **argv);

void terminal_process_string(char *str) {
	enum { kMaxArgs = 64 };
	int argc = 0;
	char *argv[kMaxArgs];

	char *p2 = strtok(str, " ");
	while (p2 && argc < kMaxArgs) {
		argv[argc++] = p2;
		p2 = strtok(0, " ");
	}

	if (argc == 0) {
		terminal_printf("No command received\n");
		return;
	}

	// force command argument to be lowercase
	for(int i = 0; argv[0][i] != '\0'; i++){
  		argv[0][i] = tolower(argv[0][i]);
	}

	if (motor_hold_active() && !allowed_while_held(argv[0])) {
		terminal_printf("The motor is held, release it with \"bldc stop\" first");
		return;
	}

	if (drives_motor(argv[0])) {
		if (!mc_interface_measure_begin()) {
			print_disabled();
			return;
		}
		run_command(argc, argv);
		mc_interface_measure_end();
	} else {
		run_command(argc, argv);
	}
}

__attribute__((section(".text2"))) static void run_command(int argc, char **argv) {
	for (int i = 0;i < callback_write;i++) {
		if (callbacks[i].cbf != 0 && strcmp(argv[0], callbacks[i].command) == 0) {
			callbacks[i].cbf(argc, (const char**)argv);
			return;
		}
	}

	if (strcmp(argv[0], "status") == 0) {
		terminal_printf("State       : %s", !mc_interface_is_enabled() ? "disabled" :
				motor_hold_active() ? "held" :
				mc_interface_get_state() == MC_STATE_RUNNING ? "running" : "enabled, off");
		terminal_printf("Fault       : %s", mc_interface_fault_to_string(mc_interface_get_fault()));
		terminal_printf("Supply      : %.2f V", (double)mc_interface_get_input_voltage_filtered());
		terminal_printf("Motor       : %.2f A", (double)mc_interface_get_tot_current_filtered());
		terminal_printf("Input       : %.2f A", (double)mc_interface_get_tot_current_in_filtered());
		terminal_printf("Duty        : %.3f", (double)mc_interface_get_duty_cycle_now());
		terminal_printf("Speed       : %.0f erpm", (double)mc_interface_get_rpm());
		terminal_printf("MOSFET temp : %.1f degC", (double)mc_interface_temp_fet_filtered());
	} else if (strcmp(argv[0], "hold") == 0) {
		hold_motor(argc, argv);
	} else if (strcmp(argv[0], "can_id") == 0) {
		int id = -1;
		if (argc == 1) {
			terminal_printf("CAN ID: %d", app_get_configuration()->controller_id);
		} else if (sscanf(argv[1], "%d", &id) == 1 && id >= 0 && id <= 254) { // 255 addresses all controllers
			store_can_settings(id, app_get_configuration()->can_status_msgs_r1);
		} else {
			terminal_printf("Invalid argument. The ID has to be 0 to 254.");
		}
	} else if (strcmp(argv[0], "can_status") == 0) {
		int mask = -1;
		if (argc == 1) {
			terminal_printf("CAN status messages: %d", app_get_configuration()->can_status_msgs_r1);
		} else if (sscanf(argv[1], "%d", &mask) == 1 && mask >= 0 && mask <= 63) {
			store_can_settings(app_get_configuration()->controller_id, mask);
		} else {
			terminal_printf("Invalid argument. The mask has to be 0 to 63.");
		}
	} else if (strcmp(argv[0], "motor_conf_reset") == 0) {
		mc_configuration *mcconf = mempools_alloc_mcconf();
		memset(mcconf, 0, sizeof(*mcconf));
		conf_defaults_set_mcconf(mcconf);
		if (conf_general_store_mc_configuration(mcconf, mc_interface_get_motor_thread() == 2)) {
			mc_interface_set_configuration(mcconf);
			terminal_printf("Motor configuration reset. Run the motor detection again.");
		} else {
			terminal_printf("Could not store the motor configuration");
		}
		mempools_free_mcconf(mcconf);
	} else if (strcmp(argv[0], "threads") == 0) {
		bldc_port_print_threads(terminal_printf);
		terminal_printf(" ");
	} else if (strcmp(argv[0], "fault") == 0) {
		terminal_printf("%s\n", mc_interface_fault_to_string(mc_interface_get_fault()));
	} else if (strcmp(argv[0], "faults") == 0) {
		if (fault_vec_write == 0) {
			terminal_printf("No faults registered since startup\n");
		} else {
			terminal_printf("Active fault: %s\n", mc_interface_fault_to_string(mc_interface_get_fault()));
			terminal_printf("The following faults were registered since start:\n");
			for (int i = 0;i < fault_vec_write;i++) {
				terminal_printf("Fault            : %s", mc_interface_fault_to_string(fault_vec[i].fault));
				terminal_printf("Motor            : %d", fault_vec[i].motor);
				terminal_printf("Current          : %.1f", (double)fault_vec[i].current);
				terminal_printf("Current filtered : %.1f", (double)fault_vec[i].current_filtered);
				terminal_printf("Voltage          : %.2f", (double)fault_vec[i].voltage);
#ifdef HW_HAS_GATE_DRIVER_SUPPLY_MONITOR
				terminal_printf("Gate drv voltage : %.2f", (double)fault_vec[i].gate_driver_voltage);
#endif
				terminal_printf("Duty             : %.3f", (double)fault_vec[i].duty);
				terminal_printf("RPM              : %.1f", (double)fault_vec[i].rpm);
				terminal_printf("Tacho            : %d", fault_vec[i].tacho);
				terminal_printf("Cycles running   : %d", fault_vec[i].cycles_running);
				terminal_printf("TIM duty         : %d", (int)((float)fault_vec[i].tim_top * fault_vec[i].duty));
				terminal_printf("TIM val samp     : %d", fault_vec[i].tim_val_samp);
				terminal_printf("TIM current samp : %d", fault_vec[i].tim_current_samp);
				terminal_printf("TIM top          : %d", fault_vec[i].tim_top);
				terminal_printf("Comm step        : %d", fault_vec[i].comm_step);
				terminal_printf("Temperature      : %.2f", (double)fault_vec[i].temperature);
#ifdef HW_HAS_DRV8301
				if (fault_vec[i].fault == FAULT_CODE_DRV) {
					terminal_printf("DRV8301_FAULTS   : %s", drv8301_faults_to_string(fault_vec[i].drv8301_faults));
				}
#elif defined(HW_HAS_DRV8320S)
				if (fault_vec[i].fault == FAULT_CODE_DRV) {
					terminal_printf("DRV8320S_FAULTS  : %s", drv8320s_faults_to_string(fault_vec[i].drv8301_faults));
				}
#elif defined(HW_HAS_DRV8323S)
				if (fault_vec[i].fault == FAULT_CODE_DRV) {
					terminal_printf("DRV8323S_FAULTS  : %s", drv8323s_faults_to_string(fault_vec[i].drv8301_faults));
				}
#endif
				if (fault_vec[i].info_str != 0) {
					char f_str[100];
					strcpy(f_str, "Info             : ");
					strcpy(f_str + 19, fault_vec[i].info_str);
					if (fault_vec[i].info_argn == 0) {
						terminal_printf("%s", f_str);
					} else if (fault_vec[i].info_argn == 1) {
						terminal_printf(f_str, (double)fault_vec[i].info_args[0]);
					} else if (fault_vec[i].info_argn == 2) {
						terminal_printf(f_str, (double)fault_vec[i].info_args[0], (double)fault_vec[i].info_args[1]);
					}
				}
				terminal_printf(" ");
			}
		}
	} else if (strcmp(argv[0], "volt") == 0) {
		terminal_printf("Input voltage: %.2f\n", (double)mc_interface_get_input_voltage_filtered());
#ifdef HW_HAS_GATE_DRIVER_SUPPLY_MONITOR
		terminal_printf("Gate driver power supply output voltage: %.2f\n", (double)GET_GATE_DRIVER_SUPPLY_VOLTAGE());
#endif
	} else if (strcmp(argv[0], "foc_encoder_detect") == 0) {
		if (argc == 2) {
			float current = -1.0;
			sscanf(argv[1], "%f", &current);

			mc_configuration *mcconf = mempools_alloc_mcconf();
			*mcconf = *mc_interface_get_configuration();
			terminal_printf("Detecting encoder...");
			if (current > 0.0 && current <= mcconf->l_current_max) {
				if (encoder_is_configured()) {
					mc_motor_type type_old = mcconf->motor_type;
					mcconf->motor_type = MOTOR_TYPE_FOC;
					mc_interface_set_configuration(mcconf);

					float offset = 0.0;
					float ratio = 0.0;
					bool inverted = false;
					mcpwm_foc_encoder_detect(current, true, &offset, &ratio, &inverted);

					mcconf->motor_type = type_old;
					mc_interface_set_configuration(mcconf);

					terminal_printf("Offset   : %.2f", (double)offset);
					terminal_printf("Ratio    : %.2f", (double)ratio);
					terminal_printf("Inverted : %s\n", inverted ? "true" : "false");
				} else {
					terminal_printf("Encoder not enabled.\n");
				}
			} else {
				terminal_printf("Invalid argument(s). Current must be between 0.0 and %.2f\n", (double)mcconf->l_current_max);
			}

			mempools_free_mcconf(mcconf);
		} else {
			terminal_printf("This command requires one argument. [current]\n");
		}
	} else if (strcmp(argv[0], "measure_res") == 0) {
		if (argc == 2) {
			float current = -1.0;
			sscanf(argv[1], "%f", &current);

			mc_configuration *mcconf = mempools_alloc_mcconf();
			*mcconf = *mc_interface_get_configuration();
			mc_configuration *mcconf_old = mempools_alloc_mcconf();
			*mcconf_old = *mc_interface_get_configuration();
			terminal_printf("Measuring resistance...");
			if (current > 0.0 && current <= mcconf->l_current_max) {
				mcconf->motor_type = MOTOR_TYPE_FOC;
				mc_interface_set_configuration(mcconf);
				float tmp_r = 0.0;
				int fault = mcpwm_foc_measure_resistance(current, 2000, true, &tmp_r);
				if(fault == FAULT_CODE_NONE) {
					terminal_printf("Resistance: %.6f ohm\n", (double)tmp_r);
				} else {
					terminal_printf("Resistance measurement failed due to fault: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");
				}
				mc_interface_set_configuration(mcconf_old);
			} else {
				terminal_printf("Invalid argument(s). Current must be between 0.0 and %.2f\n", (double)mcconf->l_current_max);
			}

			mempools_free_mcconf(mcconf);
			mempools_free_mcconf(mcconf_old);
		} else {
			terminal_printf("This command requires one argument. [current]\n");
		}
	} else if (strcmp(argv[0], "measure_ind") == 0) {
		if (argc == 2) {
			float duty = -1.0;
			sscanf(argv[1], "%f", &duty);
			terminal_printf("Measuring inductance...");
			if (duty > 0.0 && duty <= 0.9) {
				mc_configuration *mcconf = mempools_alloc_mcconf();
				*mcconf = *mc_interface_get_configuration();
				mc_configuration *mcconf_old = mempools_alloc_mcconf();
				*mcconf_old = *mc_interface_get_configuration();

				mcconf->motor_type = MOTOR_TYPE_FOC;
				mc_interface_set_configuration(mcconf);

				float curr, ld_lq_diff, ind;
				int fault = mcpwm_foc_measure_inductance(duty, 400, &curr, &ld_lq_diff, &ind);
				if(fault == FAULT_CODE_NONE) {
					terminal_printf("Inductance: %.2f uH, ld_lq_diff: %.2f uH (%.2f A)\n",
									(double)ind, (double)ld_lq_diff, (double)curr);
				} else {
					terminal_printf("Inductance measurement failed with fault: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");
				}
				mc_interface_set_configuration(mcconf_old);

				mempools_free_mcconf(mcconf);
				mempools_free_mcconf(mcconf_old);
			} else {
				terminal_printf("Invalid argument. Duty must be between 0.0 and 0.9 \n");
			}
		} else {
			terminal_printf("This command requires one argument. [duty]\n");
		}
	} else if (strcmp(argv[0], "measure_res_ind") == 0) {
		mc_configuration *mcconf = mempools_alloc_mcconf();
		*mcconf = *mc_interface_get_configuration();
		mc_configuration *mcconf_old = mempools_alloc_mcconf();
		*mcconf_old = *mc_interface_get_configuration();

		mcconf->motor_type = MOTOR_TYPE_FOC;
		mc_interface_set_configuration(mcconf);
		terminal_printf("Measuring resistance and inductance...");
		float res = 0.0;
		float ind = 0.0;
		float ld_lq_diff = 0.0;
		int fault = mcpwm_foc_measure_res_ind(&res, &ind, &ld_lq_diff);
		if (fault == FAULT_CODE_NONE) {
			terminal_printf("Resistance: %.6f ohm", (double)res);
			terminal_printf("Inductance: %.2f uH (Lq-Ld: %.2f uH)\n", (double)ind, (double)ld_lq_diff);
		} else {
			terminal_printf("Fault occured while measuring resistance and inductance: %s", mc_interface_fault_to_string(fault));
			terminal_printf("For more info type \"faults\" to view all logged faults\n");
		}
		

		mc_interface_set_configuration(mcconf_old);

		mempools_free_mcconf(mcconf);
		mempools_free_mcconf(mcconf_old);
	} else if (strcmp(argv[0], "measure_linkage_foc") == 0) {
		if (argc == 2) {
			float duty = -1.0;
			int fault = FAULT_CODE_NONE;
			sscanf(argv[1], "%f", &duty);
			terminal_printf("Measuring flux linkage foc...");
			if (duty > 0.0 && duty <= 0.9) {
				mc_configuration *mcconf = mempools_alloc_mcconf();
				*mcconf = *mc_interface_get_configuration();
				mc_configuration *mcconf_old = mempools_alloc_mcconf();
				*mcconf_old = *mc_interface_get_configuration();

				mcconf->motor_type = MOTOR_TYPE_FOC;
				mc_interface_set_configuration(mcconf);

				// Disable timeout
				systime_t tout = timeout_get_timeout_msec();
				float tout_c = timeout_get_brake_current();
				KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
				timeout_reset();
				timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

				for (int i = 0;i < 100;i++) {
					mc_interface_set_duty(((float)i / 100.0) * duty);
					fault = mc_interface_get_fault();
					if (fault != FAULT_CODE_NONE) {
						break;
					}
					chThdSleepMilliseconds(20);
				}

				float vq_avg = 0.0;
				float rpm_avg = 0.0;
				float samples = 0.0;
				float iq_avg = 0.0;
				for (int i = 0;i < 1000;i++) {
					vq_avg += mcpwm_foc_get_vq();
					rpm_avg += mc_interface_get_rpm();
					iq_avg += mc_interface_get_tot_current_directional();
					samples += 1.0;
					chThdSleepMilliseconds(1);
				}

				mc_interface_release_motor();
				mc_interface_wait_for_motor_release(1.0);
				mc_interface_set_configuration(mcconf_old);

				mempools_free_mcconf(mcconf);
				mempools_free_mcconf(mcconf_old);

				// Enable timeout
				timeout_configure(tout, tout_c, tout_ksw);

				vq_avg /= samples;
				rpm_avg /= samples;
				iq_avg /= samples;

				float linkage = (vq_avg - mcconf->foc_motor_r * iq_avg) / RPM2RADPS_f(rpm_avg);

				if (fault == FAULT_CODE_NONE) {
					terminal_printf("Flux linkage: %.7f\n", (double)linkage);
				} else {
					terminal_printf("Flux linkage detection failed with fault: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");

				}
			} else {
				terminal_printf("Invalid argument. Duty must be between 0.0 and 0.9\n");
			}
		} else {
			terminal_printf("This command requires one argument. [duty]\n");
		}
	} else if (strcmp(argv[0], "measure_linkage_openloop") == 0) {
		if (argc == 6) {
			float current = -1.0;
			float duty = -1.0;
			float erpm_per_sec = -1.0;
			float res = -1.0;
			float ind = -1.0;
			sscanf(argv[1], "%f", &current);
			sscanf(argv[2], "%f", &duty);
			sscanf(argv[3], "%f", &erpm_per_sec);
			sscanf(argv[4], "%f", &res);
			sscanf(argv[5], "%f", &ind);
			terminal_printf("Measuring flux linkage openloop...");
			if (current > 0.0 && current <= mc_interface_get_configuration()->l_current_max &&
					erpm_per_sec > 0.0 && duty > 0.02 && duty <= 0.9 && res >= 0.0 && ind >= 0.0) {
				float linkage = 0.0, linkage_undriven = 0.0, undriven_samples = 0.0;
				bool result;
				float enc_offset, enc_ratio;
				bool enc_inverted;

				int fault = conf_general_measure_flux_linkage_openloop(current, duty, erpm_per_sec, res, ind,
																	   &linkage, &linkage_undriven, &undriven_samples, &result,
																	   &enc_offset, &enc_ratio, &enc_inverted);
				if (fault == FAULT_CODE_NONE) {
					if (result) {
						terminal_printf(
									"Flux linkage            : %.7f\n"
									"Flux Linkage (undriven) : %.7f\n"
									"Undriven samples        : %.1f\n"
									"Encoder Offset          : %.1f\n"
									"Encoder Ratio           : %.1f\n"
									"Encoder inverted        : %d\n",
									(double)linkage, (double)linkage_undriven, (double)undriven_samples,
									(double)enc_offset, (double)enc_ratio, enc_inverted);
					} else {
						terminal_printf("Failed to measure flux linkage");
					}

				} else {
					terminal_printf("Fault occured while measuring flux linkage: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");
				}
			} else {
				terminal_printf("Invalid argument(s).");
				if (!(current > 0.0 && current <= mc_interface_get_configuration()->l_current_max)) {
					terminal_printf("Current must be between 0.0 and %.2f", (double)mc_interface_get_configuration()->l_current_max);
				}
				if (!(duty > 0.02 && duty <= 0.9)) {
					terminal_printf("Duty must be between 0.02 and 0.9");
				}
				if (!(erpm_per_sec > 0.0)) {
					terminal_printf("ERPM ramp rate must be greater than 0.0");
				}
				if (!(res >= 0.0)) {
					terminal_printf("Resistance must be greater than 0.0");
				}
				if (!(ind >= 0.0)) {
					terminal_printf("Inductance must be greater than 0.0");
				}
				terminal_printf(" ");
			}
		} else {
			terminal_printf("This command requires five arguments. [current duty erpm_ramp_per_sec resistance inductance]\n");
		}
	} else if (strcmp(argv[0], "foc_state") == 0) {
        terminal_printf("FOC State:");
		mcpwm_foc_print_state();
		terminal_printf(" ");
	} else if (strcmp(argv[0], "foc_dc_cal") == 0) {
		terminal_printf("Performing DC offset calibration...");
		int res = mcpwm_foc_dc_cal(true);
		if (res >= 0) {
			conf_general_store_mc_configuration((mc_configuration*)mc_interface_get_configuration(),
					mc_interface_get_motor_thread() == 2);
			terminal_printf("Done!\n");
		} else {
			terminal_printf("DC Cal Failed: %d\n", res);
		}
	} else if (strcmp(argv[0], "hw_status") == 0) {
		terminal_printf("Firmware: %d.%d", FW_VERSION_MAJOR, FW_VERSION_MINOR);
#ifdef HW_NAME
		terminal_printf("Hardware: %s", HW_NAME);
#endif
		terminal_printf("UUID: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
				STM32_UUID_8[0], STM32_UUID_8[1], STM32_UUID_8[2], STM32_UUID_8[3],
				STM32_UUID_8[4], STM32_UUID_8[5], STM32_UUID_8[6], STM32_UUID_8[7],
				STM32_UUID_8[8], STM32_UUID_8[9], STM32_UUID_8[10], STM32_UUID_8[11]);
#ifdef HW_HAS_PHASE_SHUNTS
		terminal_printf("Phase Shunts: Yes");
#else
		terminal_printf("Phase Shunts: No");
#endif

		terminal_printf("Odometer : %u m", (uint32_t)mc_interface_get_odometer());
		terminal_printf("Runtime  : %u s", (uint32_t)g_backup.runtime);
		terminal_printf("Enc Corr EN : %d", g_backup.enc_corr_en);
		terminal_printf("Bkp CAN ID  : %d", g_backup.can_id);
		terminal_printf("Bkp CAN Baud: %d", g_backup.can_baud);

		float curr0_offset;
		float curr1_offset;
		float curr2_offset;

		mcpwm_foc_get_current_offsets(&curr0_offset, &curr1_offset, &curr2_offset,
				mc_interface_get_motor_thread() == 2);

		terminal_printf("FOC Current Offsets: %.2f %.2f %.2f",
				(double)curr0_offset, (double)curr1_offset, (double)curr2_offset);

		float v0_offset;
		float v1_offset;
		float v2_offset;

		mcpwm_foc_get_voltage_offsets(&v0_offset, &v1_offset, &v2_offset,
				mc_interface_get_motor_thread() == 2);

		terminal_printf("FOC Voltage Offsets: %.4f %.4f %.4f",
				(double)v0_offset, (double)v1_offset, (double)v2_offset);

		mcpwm_foc_get_voltage_offsets_undriven(&v0_offset, &v1_offset, &v2_offset,
				mc_interface_get_motor_thread() == 2);

		terminal_printf("FOC Voltage Offsets Undriven: %.4f %.4f %.4f",
				(double)v0_offset, (double)v1_offset, (double)v2_offset);

#if defined (V_REG) && defined (CURRENT_AMP_GAIN) && defined(CURRENT_SHUNT_RES)
		terminal_printf("Current Measurement Range: %.1f A", (double)((V_REG / 2.0) / (CURRENT_AMP_GAIN * CURRENT_SHUNT_RES)));
#endif

#if defined (V_REG) && defined (VIN_R1) && defined(VIN_R2)
		terminal_printf("Voltage Measurement Range: %.1f V", (double)((V_REG / 4095.0) * 4095.0 * ((VIN_R1 + VIN_R2) / VIN_R2)));
#endif

#ifdef HW_DEAD_TIME_NSEC
		terminal_printf("Dead time: %.0f ns", (double)HW_DEAD_TIME_NSEC);
#endif

		terminal_printf("Mempool mcconf now: %d highest: %d (max %d)",
				mempools_mcconf_allocated_num(), mempools_mcconf_highest(), MEMPOOLS_MCCONF_NUM - 1);
		terminal_printf("Mempool appconf now: %d highest: %d (max %d)",
				mempools_appconf_allocated_num(), mempools_appconf_highest(), MEMPOOLS_APPCONF_NUM - 1);

		terminal_printf(" ");
	} else if (strcmp(argv[0], "foc_openloop") == 0) {
		if (argc == 3) {
			float current = -1.0;
			float erpm = -1.0;
			sscanf(argv[1], "%f", &current);
			sscanf(argv[2], "%f", &erpm);
			terminal_printf("Running FOC openloop...");
			if (current > 0.0 && current <= mc_interface_get_configuration()->l_current_max && erpm >= 0.0) {
				timeout_reset();
				mc_interface_set_openloop_current(current, erpm);
				int fault = mc_interface_get_fault();
				if (fault != FAULT_CODE_NONE) {
					terminal_printf("Fault occured during openloop: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");
				}
			} else {
				terminal_printf("Invalid argument(s).");
				if (!(current > 0.0 && current <= mc_interface_get_configuration()->l_current_max)) {
					terminal_printf("Current must be between 0.0 and %.2f", (double)mc_interface_get_configuration()->l_current_max);
				}
				if (!(erpm >= 0.0)) {
					terminal_printf("ERPM must be greater than 0.0");
				}
				terminal_printf(" ");
			}
		} else {
			terminal_printf("This command requires two arguments. [current erpm]\n");
		}
	} else if (strcmp(argv[0], "foc_openloop_duty") == 0) {
		if (argc == 3) {
			float duty = -1.0;
			float erpm = -1.0;
			sscanf(argv[1], "%f", &duty);
			sscanf(argv[2], "%f", &erpm);
			terminal_printf("Running FOC openloop duty...");
			if (duty >= 0.0 && duty <= 0.9 && erpm >= 0.0) {
				timeout_reset();
				mc_interface_set_openloop_duty(duty, erpm);
				int fault = mc_interface_get_fault();
				if (fault != FAULT_CODE_NONE) {
					terminal_printf("Fault occured during openloop: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");
				}
			} else {
				terminal_printf("Invalid argument(s).");
				if (!(duty >= 0.0 && duty <= 0.9)) {
					terminal_printf("Duty must be between 0.0 and 0.9");
				}
				if (!(erpm >= 0.0)) {
					terminal_printf("ERPM must be greater than 0.0");
				}
				terminal_printf(" ");
			}
		} else {
			terminal_printf("This command requires two arguments. [duty erpm]\n");
		}
	} else if (strcmp(argv[0], "foc_sensors_detect_apply") == 0) {
		if (argc == 2) {
			float current = -1.0;
			sscanf(argv[1], "%f", &current);
			terminal_printf("Detecting sensors for FOC...");
			if (current > 0.0 && current <= mc_interface_get_configuration()->l_current_max) {
				int res;
				int fault = conf_general_autodetect_apply_sensors_foc(current, true, &res);

				if (fault == FAULT_CODE_NONE) {
					if (res == 0) {
						terminal_printf("No sensors found, using sensorless mode.\n");
					} else if (res == 1) {
						terminal_printf("Found hall sensors, using them.\n");
					} else if (res == 2) {
						terminal_printf("Found AS5047 encoder, using it.\n");
					} else {
						terminal_printf("Detection error: %d\n", res);
					}
				} else {
					terminal_printf("Fault occured while detecting sensors: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");
				}
			} else {
				terminal_printf("Invalid argument(s). Current must be between 0.0 and %.2f\n", (double)mc_interface_get_configuration()->l_current_max);
			}
		} else {
			terminal_printf("This command requires one argument. [current]\n");
		}
	} else if (strcmp(argv[0], "rotor_lock_openloop") == 0) {
		if (argc == 4) {
			float current = -1.0;
			float time = -1.0;
			float angle = -1.0;
			int fault = FAULT_CODE_NONE;
			sscanf(argv[1], "%f", &current);
			sscanf(argv[2], "%f", &time);
			sscanf(argv[3], "%f", &angle);
			terminal_printf("Locking rotor with openloop...");
			if (fabsf(current) <= mc_interface_get_configuration()->l_current_max &&
					angle >= 0.0 && angle <= 360.0) {
				if (time <= 1e-6) {
					timeout_reset();
					mc_interface_set_openloop_phase(current, angle);
					fault = mc_interface_get_fault();
					if (fault != FAULT_CODE_NONE) {
						terminal_printf("Fault occured during openloop: %s", mc_interface_fault_to_string(fault));
						terminal_printf("For more info type \"faults\" to view all logged faults\n");
						return;
					}
					terminal_printf("OK\n");
				} else {
					int print_div = 0;
					for (float t = 0.0;t < time;t += 0.002) {
						timeout_reset();
						mc_interface_set_openloop_phase(current, angle);
						fault = mc_interface_get_fault();
						if (fault != FAULT_CODE_NONE) {
							terminal_printf("Fault occured during openloop: %s", mc_interface_fault_to_string(fault));
							terminal_printf("For more info type \"faults\" to view all logged faults\n");
							return;
						}
						chThdSleepMilliseconds(2);

						print_div++;
						if (print_div >= 200) {
							print_div = 0;
							terminal_printf("T left: %.2f s", (double)(time - t));
						}
					}

					mc_interface_set_current(0.0);

					terminal_printf("Done\n");
				}
			} else {
				terminal_printf("Invalid argument(s).");
				if (!(fabsf(current) <= mc_interface_get_configuration()->l_current_max)) {
					terminal_printf("Current must be less than %.2f", (double)mc_interface_get_configuration()->l_current_max);
				}
				if (!(angle >= 0.0 && angle <= 360.0)) {
					terminal_printf("Angle must be between 0.0 and 360.0");
				}
				terminal_printf(" ");
			}
		} else {
			terminal_printf("This command requires three arguments. [current time angle]\n");
		}
	} else if (strcmp(argv[0], "foc_detect_apply_all") == 0) {
		if (argc == 2) {
			float max_power_loss = -1.0;
			sscanf(argv[1], "%f", &max_power_loss);
			terminal_printf("Running detection...");
			if (max_power_loss > 0.0) {
				int motor_thread_old = mc_interface_get_motor_thread();

				int res = conf_general_detect_apply_all_foc(max_power_loss, true);

				terminal_printf("Result: %d", res);
				mc_interface_select_motor_thread(1);

				if (res >= 0) {
					terminal_printf("Detection finished and applied. Results:");
					const volatile mc_configuration *mcconf = mc_interface_get_configuration();
#ifdef HW_HAS_DUAL_MOTORS
					terminal_printf("\nMOTOR 1\n");
#endif
					terminal_printf("Motor Current       : %.1f A", (double)(mcconf->l_current_max));
					terminal_printf("Motor R             : %.2f mOhm", (double)(mcconf->foc_motor_r * 1e3));
					terminal_printf("Motor L             : %.2f uH", (double)(mcconf->foc_motor_l * 1e6));
					terminal_printf("Motor Flux Linkage  : %.3f mWb", (double)(mcconf->foc_motor_flux_linkage * 1e3));
					terminal_printf("Temp Comp           : %s", mcconf->foc_temp_comp ? "true" : "false");
					if (mcconf->foc_temp_comp) {
						terminal_printf("Temp Comp Base Temp : %.1f degC", (double)mcconf->foc_temp_comp_base_temp);
					}

					if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS) {
						terminal_printf("No sensors found, using sensorless mode.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_HALL) {
						terminal_printf("Found hall sensors, using them.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_ENCODER) {
						terminal_printf("Found AS5047 encoder, using it.\n");
					} else {
						terminal_printf("Detection error: %d\n", res);
					}
#ifdef HW_HAS_DUAL_MOTORS
					mc_interface_select_motor_thread(2);
					mcconf = mc_interface_get_configuration();
					terminal_printf("\nMOTOR 2\n");
					terminal_printf("Motor Current       : %.1f A", (double)(mcconf->l_current_max));
					terminal_printf("Motor R             : %.2f mOhm", (double)(mcconf->foc_motor_r * 1e3));
					terminal_printf("Motor L             : %.2f uH", (double)(mcconf->foc_motor_l * 1e6));
					terminal_printf("Motor Flux Linkage  : %.3f mWb", (double)(mcconf->foc_motor_flux_linkage * 1e3));
					terminal_printf("Temp Comp           : %s", mcconf->foc_temp_comp ? "true" : "false");
					if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS) {
						terminal_printf("No sensors found, using sensorless mode.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_HALL) {
						terminal_printf("Found hall sensors, using them.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_ENCODER) {
						terminal_printf("Found AS5047 encoder, using it.\n");
					} else {
						terminal_printf("Detection error: %d\n", res);
					}
#endif
				} else {
					if (res == -10) {
						terminal_printf("Could not measure flux linkage.");
					} else if (res == -11) {
						terminal_printf("Persistent fault occurred during detection.");
					} else {
						terminal_printf("Fault code occurred during detection: %s\n", mc_interface_fault_to_string(res+100)); // faults are offset by -100 here
						terminal_printf("For more info type \"faults\" to view all logged faults\n");
					}


					terminal_printf("Detection failed.\n");
				}

				mc_interface_select_motor_thread(motor_thread_old);
			} else {
				terminal_printf("Invalid argument. Max power loss must be greater than 0\n");
			}
		} else {
			terminal_printf("This command requires one argument. [Max_power_loss]\n");
		}
	} else if (strcmp(argv[0], "foc_detect_apply_all_can") == 0) {
		if (argc == 2) {
			float max_power_loss = -1.0;
			sscanf(argv[1], "%f", &max_power_loss);
			terminal_printf("Running detection...");
			if (max_power_loss > 0.0) {

				int res = conf_general_detect_apply_all_foc_can(true, max_power_loss, 0.0, 0.0, 0.0, 0.0);

				terminal_printf("Res: %d", res);

				if (res >= 0) {
					terminal_printf("Detection finished and applied. Results:");
#ifdef HW_HAS_DUAL_MOTORS
					terminal_printf("\nMOTOR 1\n");
#endif
					const volatile mc_configuration *mcconf = mc_interface_get_configuration();
					terminal_printf("Motor Current       : %.1f A", (double)(mcconf->l_current_max));
					terminal_printf("Motor R             : %.2f mOhm", (double)(mcconf->foc_motor_r * 1e3));
					terminal_printf("Motor L             : %.2f microH", (double)(mcconf->foc_motor_l * 1e6));
					terminal_printf("Motor Flux Linkage  : %.3f mWb", (double)(mcconf->foc_motor_flux_linkage * 1e3));
					terminal_printf("Temp Comp           : %s", mcconf->foc_temp_comp ? "true" : "false");
					if (mcconf->foc_temp_comp) {
						terminal_printf("Temp Comp Base Temp : %.1f degC", (double)mcconf->foc_temp_comp_base_temp);
					}

					if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS) {
						terminal_printf("No sensors found, using sensorless mode.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_HALL) {
						terminal_printf("Found hall sensors, using them.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_ENCODER) {
						terminal_printf("Found AS5047 encoder, using it.\n");
					} else {
						terminal_printf("Detection error: %d\n", res);
					}
#ifdef HW_HAS_DUAL_MOTORS
					mc_interface_select_motor_thread(2);
					mcconf = mc_interface_get_configuration();
					terminal_printf("\nMOTOR 2\n");
					terminal_printf("Motor Current       : %.1f A", (double)(mcconf->l_current_max));
					terminal_printf("Motor R             : %.2f mOhm", (double)(mcconf->foc_motor_r * 1e3));
					terminal_printf("Motor L             : %.2f microH", (double)(mcconf->foc_motor_l * 1e6));
					terminal_printf("Motor Flux Linkage  : %.3f mWb", (double)(mcconf->foc_motor_flux_linkage * 1e3));
					terminal_printf("Temp Comp           : %s", mcconf->foc_temp_comp ? "true" : "false");
					if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS) {
						terminal_printf("No sensors found, using sensorless mode.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_HALL) {
						terminal_printf("Found hall sensors, using them.\n");
					} else if (mcconf->foc_sensor_mode == FOC_SENSOR_MODE_ENCODER) {
						terminal_printf("Found AS5047 encoder, using it.\n");
					} else {
						terminal_printf("Detection error: %d\n", res);
					}
					terminal_printf("\nNote that this is only printing values of motors 1");
					terminal_printf("and 2 of the currently connected unit, other motors");
					terminal_printf("may have been detected, but won't be printed here");
#endif
				} else {
					if (res == -10) {
						terminal_printf("Could not measure flux linkage.");
					} else if (res == -11) {
						terminal_printf("Persistent fault occurred during detection.");
					} else {
						terminal_printf("Fault code occurred during detection: %s\n", mc_interface_fault_to_string(res+100)); // faults are offset by -100 here
						terminal_printf("For more info type \"faults\" to view all logged faults\n");
					}

					terminal_printf("Detection failed.\n");
				}
			} else {
				terminal_printf("Invalid argument. Max power loss must be greater than 0\n");
			}
		} else {
			terminal_printf("This command requires one argument. [Max_power_loss]\n");
		}
	} else if (strcmp(argv[0], "uptime") == 0) {
		terminal_printf("Uptime: %.2f s\n", (double)chVTGetSystemTimeX() / (double)CH_CFG_ST_FREQUENCY);
	} else if (strcmp(argv[0], "hall_analyze") == 0) {
		if (argc == 2) {
			float current = -1.0;
			int fault = FAULT_CODE_NONE;
			sscanf(argv[1], "%f", &current);
			terminal_printf("Starting hall sensor analysis...\n");
			if (current > 0.0 && current <= mc_interface_get_configuration()->l_current_max) {
				mc_interface_lock();
				mc_configuration *mcconf = mempools_alloc_mcconf();
				*mcconf = *mc_interface_get_configuration();
				mc_motor_type motor_type_old = mcconf->motor_type;
				mcconf->motor_type = MOTOR_TYPE_FOC;
				mc_interface_set_configuration(mcconf);

				float phase = 0.0;

				for (int i = 0;i < 1000;i++) {
					timeout_reset();
					mc_interface_lock_override_once();
					mc_interface_set_openloop_phase((float)i * current / 1000.0, phase);
					fault = mc_interface_get_fault();
					if (fault != FAULT_CODE_NONE) {
						break;
					}
					chThdSleepMilliseconds(1);
				}

				bool is_second_motor = mc_interface_get_motor_thread() == 2;
				int hall_last = utils_read_hall(is_second_motor, mcconf->m_hall_extra_samples);
				float transitions[7] = {0.0};
				int states[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
				int transition_index = 0;

				if (fault == FAULT_CODE_NONE) {

					for (int i = 0;i < 720;i++) {
						int hall = utils_read_hall(is_second_motor, mcconf->m_hall_extra_samples);
						if (hall_last != hall) {
							if (transition_index < 7) {
								transitions[transition_index++] = phase;
							}

							for (int j = 0;j < 8;j++) {
								if (states[j] == hall || states[j] == -1) {
									states[j] = hall;
									break;
								}
							}
						}
						hall_last = hall;

						phase += 1.0;
						timeout_reset();
						mc_interface_lock_override_once();
						mc_interface_set_openloop_phase(current, phase);
						fault = mc_interface_get_fault();
						if (fault != FAULT_CODE_NONE) {
							break;
						}
						chThdSleepMilliseconds(20);
					}
				}
				mc_interface_lock_override_once();
				mc_interface_release_motor();
				mc_interface_wait_for_motor_release(1.0);
				mcconf->motor_type = motor_type_old;
				mc_interface_set_configuration(mcconf);
				mempools_free_mcconf(mcconf);
				mc_interface_unlock();

				if (fault != FAULT_CODE_NONE) {
					terminal_printf("Fault occured while analyzing hall sensors: %s", mc_interface_fault_to_string(fault));
					terminal_printf("For more info type \"faults\" to view all logged faults\n");
				} else {
					int state_num = 0;
					for (int i = 0;i < 8;i++) {
						if (states[i] != -1) {
							state_num++;
						}
					}

					if (state_num == 6) {
						terminal_printf("Found 6 different states. This seems correct.\n");
					} else {
						terminal_printf("Found %d different states. Something is most likely wrong...\n", state_num);
					}

					float min = 900.0;
					float max = 0.0;
					for (int i = 0;i < 6;i++) {
						float diff = fabsf(utils_angle_difference(transitions[i], transitions[i + 1]));
						terminal_printf("Hall diff %d: %.1f degrees", i + 1, (double)diff);
						if (diff < min) {
							min = diff;
						}
						if (diff > max) {
							max = diff;
						}
					}

					float deviation = (max - min) / 2.0;
					if (deviation < 5) {
						terminal_printf("Maximum deviation: %.2f degrees. This is good alignment.\n", (double)deviation);
					} else if ((max - min) < 10) {
						terminal_printf("Maximum deviation: %.2f degrees. This is OK, but not great alignment.\n", (double)deviation);
					} else if ((max - min) < 15) {
						terminal_printf("Maximum deviation: %.2f degrees. This is bad, but probably usable alignment.\n", (double)deviation);
					} else {
						terminal_printf("Maximum deviation: %.2f degrees. The hall sensors are significantly misaligned. This has "
										"to be fixed for proper operation.\n", (double)(max - min));
					}

					terminal_printf("Done. Go to the Realtime Data > Experiment page to see the plot.\n");
				}
			} else {
				terminal_printf("Invalid argument(s). Current must be between 0.0 and %.2f\n", (double)mc_interface_get_configuration()->l_current_max);
			}
		} else {
			terminal_printf("This command requires one argument. [current]\n");
		}
	} else if (strcmp(argv[0], "crc") == 0) {
		unsigned mc_crc0 = mc_interface_get_configuration()->crc;
		unsigned mc_crc1 = mc_interface_calc_crc(NULL, false);
		unsigned app_crc0 = app_get_configuration()->crc;
		unsigned app_crc1 = app_calc_crc(NULL);
		terminal_printf("MC CFG crc: 0x%04X (stored)  0x%04X (recalc)", mc_crc0, mc_crc1);
		terminal_printf("APP CFG crc: 0x%04X (stored)  0x%04X (recalc)", app_crc0, app_crc1);
		terminal_printf("Discrepancy is expected due to run-time recalculation of config params.\n");
	} else if (strcmp(argv[0], "drv_reset_faults") == 0) {
		HW_RESET_DRV_FAULTS();
	} else if (strcmp(argv[0], "update_pid_pos_offset") == 0) {
		if (argc == 3) {
			float angle_now = -500.0;
			int store = false;

			sscanf(argv[1], "%f", &angle_now);
			sscanf(argv[2], "%d", &store);

			if (angle_now > -360.0 && angle_now < 360.0) {
				mc_interface_update_pid_pos_offset(angle_now, store);
				terminal_printf("OK\n");
			} else {
				terminal_printf("Invalid arguments\n");
			}
		}
	} else if (strcmp(argv[0], "rebootwdt") == 0) {
		chSysLock();
		for (;;) {__NOP();}
	} else if (strcmp(argv[0], "crash_diag") == 0) {
		if (argc == 2 && strcmp(argv[1], "clear") == 0) {
			// Erase the data, keeping the reset_flags as they still describe the current boot
			uint32_t reset_flags = crash_info.reset_flags;
			memset(&crash_info, 0, sizeof(crash_info));
			crash_info.magic = CRASH_INFO_MAGIC;
			crash_info.boot_count = 1;
			crash_info.reset_flags = reset_flags;
		} else {
			crash_diag();
		}
	}

	// The help command
	else if (strcmp(argv[0], "help") == 0) {
		terminal_printf("Valid commands are:");
		terminal_printf("help");
		terminal_printf("  Show this help");

		terminal_printf("threads");
		terminal_printf("  List all threads");

		terminal_printf("fault");
		terminal_printf("  Prints the current fault code");

		terminal_printf("faults");
		terminal_printf("  Prints all stored fault codes and conditions when they arrived");

		terminal_printf("enable");
		terminal_printf("  Allow the motor to be driven. It is disabled after a reset.");

		terminal_printf("disable");
		terminal_printf("  Switch the motor off and ignore all motor commands until \"enable\"");

		terminal_printf("hold [current]");
		terminal_printf("  Stop the motor and hold the rotor until \"stop\". Without a current %.1f A.", (double)MOTOR_HOLD_CURRENT_DEFAULT);

		terminal_printf("stop");
		terminal_printf("  Release the motor and abort the command that is running. Motor control stays enabled.");

		terminal_printf("status");
		terminal_printf("  Print the motor state and measurements");

		terminal_printf("can_id [id]");
		terminal_printf("  Print or set the CAN ID of this controller");

		terminal_printf("can_status [mask]");
		terminal_printf("  Print or set which status messages are sent periodically on the CAN bus.");
		terminal_printf("  Bit 0 is status 1, bit 5 is status 6. 0 turns them off.");

		terminal_printf("motor_conf_reset");
		terminal_printf("  Replace the stored motor configuration with the defaults");

		terminal_printf("volt");
		terminal_printf("  Prints different voltages");

		terminal_printf("foc_encoder_detect [current]");
		terminal_printf("  Run the motor at 1Hz on open loop and compute encoder settings");

		terminal_printf("measure_res [current]");
		terminal_printf("  Lock the motor with a current and calculate its resistance");

		terminal_printf("measure_ind [duty]");
		terminal_printf("  Send short voltage pulses, measure the current and calculate the motor inductance");

		terminal_printf("measure_res_ind");
		terminal_printf("  Measure the motor resistance and inductance with an incremental adaptive algorithm.");

		terminal_printf("measure_linkage_foc [duty]");
		terminal_printf("  Run the motor with FOC and measure the flux linkage.");

		terminal_printf("measure_linkage_openloop [current] [duty] [erpm_per_sec] [motor_res] [motor_ind]");
		terminal_printf("  Run the motor in openloop FOC and measure the flux linkage");
		terminal_printf("  example measure_linkage_openloop 5 0.5 1000 0.076 0.000015");
		terminal_printf("  tip: measure the resistance with measure_res first");

		terminal_printf("foc_state");
		terminal_printf("  Print some FOC state variables.");

		terminal_printf("foc_dc_cal");
		terminal_printf("  Calibrate current and voltage DC offsets.");

		terminal_printf("hw_status");
		terminal_printf("  Print some hardware status information.");

		terminal_printf("foc_openloop [current] [erpm]");
		terminal_printf("  Create an open loop rotating current vector.");

		terminal_printf("foc_openloop_duty [duty] [erpm]");
		terminal_printf("  Create an open loop rotating voltage vector.");

		terminal_printf("foc_sensors_detect_apply [current]");
		terminal_printf("  Automatically detect FOC sensors, and apply settings on success.");

		terminal_printf("rotor_lock_openloop [current_A] [time_S] [angle_DEG]");
		terminal_printf("  Lock the motor with a current for a given time. Time 0 means forever, or");
		terminal_printf("  until the command timeout.");

		terminal_printf("foc_detect_apply_all [max_power_loss_W]");
		terminal_printf("  Detect and apply all motor settings, based on maximum resistive motor power losses.");

		terminal_printf("foc_detect_apply_all_can [max_power_loss_W]");
		terminal_printf("  Detect and apply all motor settings, based on maximum resistive motor power losses. Also");
		terminal_printf("  initiates detection in all controllers found on the CAN-bus.");

		terminal_printf("uptime");
		terminal_printf("  Prints how many seconds have passed since boot.");

		terminal_printf("hall_analyze [current]");
		terminal_printf("  Rotate motor in open loop and analyze hall sensors.");

		terminal_printf("crc");
		terminal_printf("  Print CRC values.");

		terminal_printf("drv_reset_faults");
		terminal_printf("  Reset gate driver faults (if possible).");

		terminal_printf("update_pid_pos_offset [angle_now] [store]");
		terminal_printf("  Update position PID offset.");

		terminal_printf("rebootwdt");
		terminal_printf("  Reboot using the watchdog timer.");

		terminal_printf("crash_diag [clear]");
		terminal_printf("  Print (or clear) the crash/reset diagnostics.");

		for (int i = 0;i < callback_write;i++) {
			if (callbacks[i].cbf == 0) {
				continue;
			}

			if (callbacks[i].arg_names) {
				terminal_printf("%s %s", callbacks[i].command, callbacks[i].arg_names);
			} else {
				terminal_printf("%s", callbacks[i].command);
			}

			if (callbacks[i].help) {
				terminal_printf("  %s", callbacks[i].help);
			} else {
				terminal_printf("  There is no help available for this command.");
			}
		}

		terminal_printf(" ");
	} else {
		terminal_printf("Invalid command: %s\n"
				"type help to list all available commands\n", argv[0]);
	}
}

void terminal_add_fault_data(fault_data *data) {
	fault_vec[fault_vec_write++] = *data;
	if (fault_vec_write >= FAULT_VEC_LEN) {
		fault_vec_write = 0;
	}
}

mc_fault_code terminal_get_first_fault(void) {
	if (fault_vec_write == 0) {
		return FAULT_CODE_NONE;
	} else {
		return fault_vec[0].fault;
	}
}

/**
 * Register a custom command  callback to the terminal. If the command
 * is already registered the old command callback will be replaced.
 *
 * @param command
 * The command name.
 *
 * @param help
 * A help text for the command. Can be NULL.
 *
 * @param arg_names
 * The argument names for the command, e.g. [arg_a] [arg_b]
 * Can be NULL.
 *
 * @param cbf
 * The callback function for the command.
 */
void terminal_register_command_callback(
		const char* command,
		const char *help,
		const char *arg_names,
		void(*cbf)(int argc, const char **argv)) {

	int callback_num = callback_write;

	for (int i = 0;i < callback_write;i++) {
		// First check the address in case the same callback is registered more than once.
		if (callbacks[i].command == command) {
			callback_num = i;
			break;
		}

		// Check by string comparison.
		if (strcmp(callbacks[i].command, command) == 0) {
			callback_num = i;
			break;
		}

		// Check if the callback is empty (unregistered)
		if (callbacks[i].cbf == 0) {
			callback_num = i;
			break;
		}
	}

	callbacks[callback_num].command = command;
	callbacks[callback_num].help = help;
	callbacks[callback_num].arg_names = arg_names;
	callbacks[callback_num].cbf = cbf;

	if (callback_num == callback_write) {
		callback_write++;
		if (callback_write >= CALLBACK_LEN) {
			callback_write = 0;
		}
	}
}

void terminal_unregister_callback(void(*cbf)(int argc, const char **argv)) {
	for (int i = 0;i < callback_write;i++) {
		if (callbacks[i].cbf == cbf) {
			callbacks[i].cbf = 0;
		}
	}
}
