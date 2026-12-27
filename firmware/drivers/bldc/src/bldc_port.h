/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Interfaces between the motor control code and its Zephyr drivers. */

#ifndef BLDC_PORT_H_
#define BLDC_PORT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ch_port.c */
void bldc_port_print_threads(int (*print)(const char *format, ...));

/* storage.c: opens the ZMS partition, returns 0 or a negative errno */
int bldc_storage_init(void);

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
