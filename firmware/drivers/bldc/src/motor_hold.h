/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Holds the rotor with a constant current, until it is told to stop. */

#ifndef MOTOR_HOLD_H_
#define MOTOR_HOLD_H_

#include <stdbool.h>

#define MOTOR_HOLD_CURRENT_DEFAULT 0.2f
/* The current controller switches the motor off below 0.05 A (cc_min_current) */
#define MOTOR_HOLD_CURRENT_MIN     0.1f

/* Starts the thread that keeps the motor held */
void motor_hold_init(void);

/*
 * Brakes a turning motor, then holds the rotor. Other motor commands are ignored
 * until motor_hold_stop(). Blocks until the rotor is held, for up to about 5 s.
 * While the motor is held already, only the current is changed.
 *
 * The current is not checked against the configured limits here, the current
 * controller truncates it.
 *
 * Returns 0 or a negative errno value:
 *   -EPERM      motor control is disabled, see bldc_enable()
 *   -EBUSY      motor commands are not accepted at the moment
 *   -ETIMEDOUT  the motor does not stop turning
 *   -ECANCELED  stopped by motor_hold_stop(), a fault or another user of the motor
 */
int motor_hold_start(float current);

/* Releases the motor if it is held. Returns true if it was. */
bool motor_hold_stop(void);

bool motor_hold_active(void);

#endif /* MOTOR_HOLD_H_ */
