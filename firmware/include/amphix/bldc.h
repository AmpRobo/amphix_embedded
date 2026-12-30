/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Application interface of the BLDC motor controller. */

#ifndef AMPHIX_BLDC_H_
#define AMPHIX_BLDC_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

struct bldc_status {
	float erpm;            /* Electrical speed: mechanical rpm x pole pairs */
	float duty;            /* -1.0 to 1.0 */
	float motor_current;   /* A */
	float input_current;   /* A */
	float input_voltage;   /* V */
	float fet_temperature; /* deg C, fixed value without the fet-ntc property */
	int fault;             /* 0 = no fault, see bldc_fault_name() */
	bool enabled;          /* See bldc_enable() */
	bool running;
};

/*
 * Starts the motor controller, the CAN interface, the shell commands and the
 * watchdog. Call it once from a thread, after amphix_storage_start(). It blocks for
 * up to about 20 s, because it waits for the external flash and for a stable supply
 * voltage, and measures the current offsets.
 *
 * If the stored configuration cannot be read, the default configuration is used, also
 * for the CAN ID and the CAN bitrate. The motor cannot be enabled then.
 *
 * Returns 0 or a negative errno value. On an error the gate driver stays off.
 */
int bldc_init(void);

/*
 * Allows the motor to be driven, by the functions below, over CAN and from the
 * shell. It does not start the motor. Motor control is disabled after a reset.
 * The shell commands "bldc enable" and "bldc disable" and the CAN commands 69
 * and 70 call these two functions.
 *
 * Returns 0, -EAGAIN before bldc_init() has finished, -EPERM if the gate driver
 * is locked by CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE, -EIO if the stored
 * configuration cannot be read ("bldc status" shows what to do), or -EBUSY while a
 * motor detection that bldc_disable() has aborted is still ending.
 */
int bldc_enable(void);

/*
 * Switches all MOSFETs off and ignores all motor commands until bldc_enable().
 * The motor coasts, it is not braked.
 */
int bldc_disable(void);

/*
 * Motor commands. They have to be repeated: the motor is released when no
 * command arrives within the timeout of the app configuration (default 1 s).
 *
 * Return 0, -EAGAIN before bldc_init() has finished, -EPERM while motor control
 * is disabled, -EBUSY while the shell command "bldc hold" holds the motor, or
 * -EINVAL.
 */
int bldc_set_current(float current);
int bldc_set_brake_current(float current);
int bldc_set_duty(float duty);
int bldc_set_erpm(float erpm);

/* Switches all MOSFETs off, the motor coasts. Also ends "bldc hold". */
int bldc_release(void);

int bldc_get_status(struct bldc_status *status);
const char *bldc_fault_name(int fault);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_BLDC_H_ */
