/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Application interface of the BLDC motor controller. */

#ifndef AMPHIX_BLDC_H_
#define AMPHIX_BLDC_H_

#include <stdbool.h>
#include <stdint.h>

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
	int tachometer;        /* 6 counts per electrical turn, 0 after a reset */
	/* Since the last reset. "charged" is the energy that went back to the supply. */
	float amp_hours;
	float amp_hours_charged;
	float watt_hours;
	float watt_hours_charged;
	int fault;            /* 0 = no fault, see bldc_fault_name() */
	int last_fault;       /* Last fault since the reset, 0 without one */
	uint16_t fault_count; /* Number of faults since the reset */
	bool enabled;         /* See bldc_enable() */
	bool running;
};

/*
 * Starts the motor controller, the shell commands and the watchdog. Call it once
 * from a thread, after amphix_storage_start(). It blocks for up to about 20 s,
 * because it waits for the external flash and for a stable supply voltage, and
 * measures the current offsets.
 *
 * If the stored motor configuration cannot be read, the default configuration is used
 * and the motor cannot be enabled.
 *
 * Returns 0 or a negative errno value. On an error the gate driver stays off.
 */
int bldc_init(void);

/*
 * Allows the motor to be driven, by the functions below and from the shell. It
 * does not start the motor. Motor control is disabled after a reset. The shell
 * commands "bldc enable" and "bldc disable" call these two functions.
 *
 * Returns 0, -EAGAIN before bldc_init() has finished, -EPERM if the gate driver
 * is locked by CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE, -EIO if the stored
 * motor configuration cannot be read ("bldc status" shows what to do), or -EBUSY while a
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
 * is disabled, -EINVAL, or -EBUSY if the motor cannot be driven at the moment:
 * during a motor detection, while the shell command "bldc hold" holds the motor,
 * for 500 ms after a fault, and while the configuration is stored.
 */
int bldc_set_current(float current);
int bldc_set_brake_current(float current);
/* Holds the rotor with a current of fixed direction. Does not brake it first. */
int bldc_set_handbrake(float current);
int bldc_set_duty(float duty);
int bldc_set_erpm(float erpm);

/* Switches all MOSFETs off, the motor coasts. Also ends "bldc hold". */
int bldc_release(void);

int bldc_get_status(struct bldc_status *status);
const char *bldc_fault_name(int fault);

/*
 * Motor configuration, in A, V and erpm. Changes take effect immediately, but are
 * lost after a reset without bldc_store_config(). Call these functions from a
 * thread that may block, not from the one that sends the motor commands.
 *
 * Return 0, -EAGAIN before bldc_init() has finished, -EBUSY during a motor
 * detection, or -EINVAL.
 */

/* min is negative and limits the braking. Limited to max-current-milliamps. */
int bldc_set_current_limits(float min, float max);
/* min is negative and limits the current that goes back to the supply */
int bldc_set_input_current_limits(float min, float max);
/* Speed of the open loop start, and speed above which only the observer is used */
int bldc_set_openloop_erpm(float openloop, float sensorless);
/* Supply voltage at which the current is reduced, and at which it is 0 */
int bldc_set_battery_cut(float start, float end);

/*
 * Stores the motor configuration in the flash. Releases the motor and blocks, up
 * to several seconds. Returns -EIO if it could not be stored.
 */
int bldc_store_config(void);

/* Result of bldc_detect() if it was not allowed to start, or was stopped */
#define BLDC_DETECT_ABORTED (-65)

/*
 * Measures the motor parameters, applies and stores them. THE MOTOR TURNS. Motor
 * control has to be enabled, bldc_disable() aborts the detection. It blocks for
 * 10 s or more and needs 5 KB of stack.
 *
 * max_power_loss: heat that the motor may produce, in W
 *
 * Returns 0 or more on success, -10 if the flux linkage could not be measured,
 * BLDC_DETECT_ABORTED, or another fault code - 100.
 */
int bldc_detect(float max_power_loss);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_BLDC_H_ */
