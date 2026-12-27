/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Holds the rotor with a constant current vector at a fixed electrical angle.
 *
 * This works without a position sensor. The rotor turns to the nearest pole when
 * the current rises, and it slips when the load exceeds the torque of the current.
 */

#include <errno.h>
#include <math.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "ch.h"
#include "mc_interface.h"
#include "mcpwm_foc.h"
#include "motor_hold.h"
#include "timeout.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

/* Well below the command timeout, which is reset in each period */
#define HOLD_PERIOD_MS 10
/* The current rises slowly, so that the rotor does not jump to the pole */
#define HOLD_RAMP_MS   200
/* A faster motor is braked first, it cannot follow a vector that stands still */
#define BRAKE_ERPM     500.0f
#define BRAKE_MAX_MS   3000
/* The brake works down to standstill, but the speed is not measured that far */
#define BRAKE_END_MS   200
/* A small holding current could not brake the motor, so at least half the limit */
#define BRAKE_CURRENT  0.5f
/* Longest time that commands are ignored after a stop, with some margin */
#define ACCEPT_WAIT_MS 1200

enum hold_state {
	HOLD_OFF,
	HOLD_BRAKE,
	HOLD_BRAKE_END,
	HOLD_RAMP,
	HOLD_ON,
};

static THD_WORKING_AREA(m_hold_wa, 1024);
static K_MUTEX_DEFINE(m_mtx);
static K_SEM_DEFINE(m_start, 0, 1);

/* Written with m_mtx locked */
static volatile enum hold_state m_state;
static volatile int m_result;
static float m_current;
static int m_time_ms;
static bool m_driven;

static void end_locked(int result)
{
	m_state = HOLD_OFF;
	m_result = result;
	mc_interface_unlock();
	mc_interface_release_motor_override();
}

static void update_locked(void)
{
	int result = 0;

	/*
	 * mc_interface is locked against other commands, so the FOC functions are
	 * called directly. The scheduler lock keeps threads that switch the motor
	 * off from running between the check and the command.
	 */
	k_sched_lock();

	/* Something else has switched the motor off: do not switch it on again */
	if (!mc_interface_is_enabled() || timeout_kill_sw_active() ||
	    (mc_interface_get_fault() != FAULT_CODE_NONE) ||
	    (m_driven && (mc_interface_get_state() == MC_STATE_OFF))) {
		result = -ECANCELED;
	} else {
		timeout_reset();
		/* In case other code has unlocked it */
		mc_interface_lock();

		if ((m_state == HOLD_BRAKE) && (fabsf(mc_interface_get_rpm()) < BRAKE_ERPM)) {
			m_state = HOLD_BRAKE_END;
			m_time_ms = 0;
		} else if ((m_state == HOLD_BRAKE_END) && (m_time_ms >= BRAKE_END_MS)) {
			m_state = HOLD_RAMP;
			m_time_ms = 0;
		}

		if ((m_state == HOLD_BRAKE) || (m_state == HOLD_BRAKE_END)) {
			const float limit = mc_interface_get_configuration()->l_current_max;

			mcpwm_foc_set_brake_current(fmaxf(m_current, limit * BRAKE_CURRENT));
			if (m_time_ms >= BRAKE_MAX_MS) {
				result = -ETIMEDOUT;
			}
		} else {
			float current = m_current;

			if (m_state == HOLD_RAMP) {
				/* Not from zero, that would switch the motor off */
				current = MOTOR_HOLD_CURRENT_MIN +
					  ((m_current - MOTOR_HOLD_CURRENT_MIN) *
					   (float)m_time_ms / HOLD_RAMP_MS);
			}
			mcpwm_foc_set_openloop_phase(current, 0.0f);
			if (m_time_ms >= HOLD_RAMP_MS) {
				m_state = HOLD_ON;
			}
		}

		m_driven = true;
		m_time_ms = MIN(m_time_ms + HOLD_PERIOD_MS, BRAKE_MAX_MS);
	}

	k_sched_unlock();

	if (result != 0) {
		end_locked(result);
	}
}

static THD_FUNCTION(hold_thread, arg)
{
	ARG_UNUSED(arg);
	chRegSetThreadName("Motor hold");

	for (;;) {
		(void)k_sem_take(&m_start, K_FOREVER);

		for (;;) {
			bool was_on;
			bool ended;

			k_mutex_lock(&m_mtx, K_FOREVER);
			if (m_state == HOLD_OFF) {
				k_mutex_unlock(&m_mtx);
				break;
			}
			was_on = (m_state == HOLD_ON);
			update_locked();
			ended = (m_state == HOLD_OFF);
			k_mutex_unlock(&m_mtx);

			/* Not a surprise after bldc_disable() */
			if (ended && was_on && mc_interface_is_enabled()) {
				const mc_fault_code fault = mc_interface_get_fault();

				LOG_WRN("The motor is no longer held: %s",
					(fault == FAULT_CODE_NONE) ? "switched off by another function"
								   : mc_interface_fault_to_string(fault));
			}

			chThdSleepMilliseconds(HOLD_PERIOD_MS);
		}
	}
}

void motor_hold_init(void)
{
	(void)chThdCreateStatic(m_hold_wa, sizeof(m_hold_wa), NORMALPRIO, hold_thread, NULL);
}

int motor_hold_start(float current)
{
	if (!mc_interface_is_enabled()) {
		return -EPERM;
	}

	k_mutex_lock(&m_mtx, K_FOREVER);
	if (m_state != HOLD_OFF) {
		m_current = current;
		k_mutex_unlock(&m_mtx);
	} else {
		k_mutex_unlock(&m_mtx);

		for (int t = 0; mc_interface_try_input() != 0; t += HOLD_PERIOD_MS) {
			if (t >= ACCEPT_WAIT_MS) {
				return -EBUSY;
			}
			chThdSleepMilliseconds(HOLD_PERIOD_MS);
		}

		k_mutex_lock(&m_mtx, K_FOREVER);
		/* An expired timeout would unlock the interface again */
		timeout_reset();
		mc_interface_lock();
		m_current = current;
		m_time_ms = 0;
		m_driven = false;
		m_result = 0;
		m_state = HOLD_BRAKE;
		k_mutex_unlock(&m_mtx);
		k_sem_give(&m_start);
	}

	while ((m_state != HOLD_ON) && (m_state != HOLD_OFF)) {
		chThdSleepMilliseconds(HOLD_PERIOD_MS);
	}

	return (m_state == HOLD_ON) ? 0 : m_result;
}

bool motor_hold_stop(void)
{
	bool held;

	k_mutex_lock(&m_mtx, K_FOREVER);
	held = (m_state != HOLD_OFF);
	if (held) {
		end_locked(-ECANCELED);
	}
	k_mutex_unlock(&m_mtx);

	return held;
}

bool motor_hold_active(void)
{
	return m_state != HOLD_OFF;
}
