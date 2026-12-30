/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Interfaces between the motor control code and its Zephyr drivers. */

#ifndef BLDC_PORT_H_
#define BLDC_PORT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ch_port.c */
void bldc_port_print_threads(int (*print)(const char *format, ...));

/* storage.c: waits for the external flash, returns 0 or a negative errno */
int bldc_storage_init(void);
/*
 * Returns why the stored configuration is not used and what to do, or NULL. The motor
 * cannot be enabled then. A configuration that was never stored is not a problem.
 */
const char *bldc_storage_problem(void);
/*
 * A configuration that could not be read is not overwritten, until the user asks for
 * it. The problem is solved when the new configuration is stored.
 */
void bldc_storage_allow_replace_motor(void);
void bldc_storage_allow_replace_app(void);

/* hw_asr_h7.c: checks the silicon and the devices, returns 0 or a negative errno */
int bldc_hw_init(void);
/*
 * Starts the PWM and sampling timers with the outputs off. f_zv is the zero
 * vector frequency in Hz, twice the switching frequency.
 */
void bldc_hw_timer_start(int f_zv);
/* Sets MOE and clears a latched break, unless nFAULT is active */
void bldc_hw_outputs_enable(void);
void bldc_hw_adc_start(void);
/* Off while the virtual motor feeds the FOC code with simulated samples */
void bldc_hw_adc_irq_set(bool enable);
/* Switches all MOSFETs off. Can be called from any context. */
void bldc_hw_motor_off(void);
void bldc_hw_motor_deinit(void);
/* True if EN_GATE stays low, see CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE */
bool bldc_hw_gate_driver_locked(void);

/* terminal_shell.c: starts the thread that runs the shell commands */
void bldc_shell_init(void);

#endif /* BLDC_PORT_H_ */
