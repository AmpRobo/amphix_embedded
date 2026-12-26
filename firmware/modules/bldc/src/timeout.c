/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Command timeout and watchdog, based on timeout.c of the VESC firmware.
 *
 * IWDG1 is accessed directly, because the reload value has to be changed
 * while the watchdog is running, which the Zephyr watchdog API does not allow.
 */

#include <zephyr/init.h>

#include "main.h"
#include "mc_interface.h"
#include "timeout.h"
#include "utils_sys.h"

/* Above the other BLDC threads, so that they cannot starve the watchdog */
#define TIMEOUT_THREAD_PRIO (HIGHPRIO - 2)

#define BLDC_IWDG_KEY_RELOAD 0xAAAAU
#define BLDC_IWDG_KEY_WRITE  0x5555U
#define BLDC_IWDG_KEY_ENABLE 0xCCCCU

/*
 * The LSI of the STM32H7 is 32 kHz +/- 5 %. The thread below runs every 10 ms.
 * Divider 4 and reload 319 give 38 ms to 42 ms, so a few late iterations are
 * tolerated.
 */
#define IWDG_RUN_PR   0U
#define IWDG_RUN_RLR  319U
/* Divider 256 and reload 4000: 32 s, used while the flash is erased */
#define IWDG_SLOW_PR  6U
#define IWDG_SLOW_RLR 4000U

static volatile bool m_init_done;
static volatile systime_t m_timeout_msec;
static volatile systime_t m_last_update_time;
static volatile float m_brake_current;
static volatile KILL_SW_MODE m_kill_sw_mode;
static volatile bool m_has_timeout;
static volatile bool m_kill_sw_active;
static volatile bool m_kill_sw_ext_set;
static volatile uint32_t m_feed_counter[MAX_THREADS_MONITOR];

static THD_WORKING_AREA(m_timeout_wa, 512);

static void iwdg_wait_update(void)
{
	while ((IWDG1->SR & (IWDG_SR_RVU | IWDG_SR_PVU)) != 0U) {
		IWDG1->KR = BLDC_IWDG_KEY_RELOAD;
	}
}

static void iwdg_configure(uint32_t pr, uint32_t rlr)
{
	iwdg_wait_update();
	IWDG1->KR = BLDC_IWDG_KEY_WRITE;
	IWDG1->PR = pr;
	IWDG1->RLR = rlr;
	iwdg_wait_update();
	IWDG1->KR = BLDC_IWDG_KEY_RELOAD;
}

static bool threads_alive(void)
{
	bool ok = m_feed_counter[THREAD_MCPWM] >= MIN_THREAD_ITERATIONS;

#if CAN_ENABLE
	ok = ok && (m_feed_counter[THREAD_CANBUS] >= MIN_THREAD_ITERATIONS);
#endif

	return ok;
}

static THD_FUNCTION(timeout_thread, arg)
{
	systime_t last_alive = chVTGetSystemTimeX();

	ARG_UNUSED(arg);
	chRegSetThreadName("Timeout");

	for (;;) {
		const bool kill_sw = m_kill_sw_ext_set;

		if (kill_sw || ((m_timeout_msec != 0U) &&
				(chVTTimeElapsedSinceX(m_last_update_time) >
				 MS2ST(m_timeout_msec)))) {
			if (!m_has_timeout && !m_kill_sw_active) {
				mc_interface_release_motor_override();
			}
			mc_interface_unlock();
			mc_interface_set_brake_current(m_brake_current);

			if (kill_sw) {
				mc_interface_ignore_input_both(20);
			} else {
				m_has_timeout = true;
			}
		} else {
			m_has_timeout = false;
		}
		m_kill_sw_active = kill_sw;

		/*
		 * This thread preempts the monitored ones, so they may not have run
		 * since the last iteration. Give them 25 ms before the watchdog is
		 * no longer fed.
		 */
		if (threads_alive()) {
			last_alive = chVTGetSystemTimeX();
			for (int i = 0; i < MAX_THREADS_MONITOR; i++) {
				m_feed_counter[i] = 0;
			}
		}
		if (chVTTimeElapsedSinceX(last_alive) <= MS2ST(25)) {
			IWDG1->KR = BLDC_IWDG_KEY_RELOAD;
		}

		chThdSleepMilliseconds(10);
	}
}

void timeout_init(void)
{
	m_timeout_msec = 1000;
	m_last_update_time = 0;
	m_brake_current = 0.0f;
	m_kill_sw_mode = KILL_SW_MODE_DISABLED;
	m_has_timeout = false;
	m_kill_sw_active = false;

	/* Stop the watchdog while the CPU is halted by a debugger */
	DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;

	IWDG1->KR = BLDC_IWDG_KEY_ENABLE;
	iwdg_configure(IWDG_RUN_PR, IWDG_RUN_RLR);
	m_init_done = true;

	(void)chThdCreateStatic(m_timeout_wa, sizeof(m_timeout_wa), TIMEOUT_THREAD_PRIO,
				timeout_thread, NULL);
}

void timeout_configure(systime_t timeout, float brake_current, KILL_SW_MODE kill_sw_mode)
{
	/* The board has no kill switch input, only timeout_set_kill_sw_ext() works */
	m_timeout_msec = timeout;
	m_brake_current = brake_current;
	m_kill_sw_mode = kill_sw_mode;
}

void timeout_reset(void)
{
	m_last_update_time = chVTGetSystemTimeX();
}

bool timeout_has_timeout(void)
{
	return m_has_timeout;
}

float timeout_secs_since_update(void)
{
	return UTILS_AGE_S(m_last_update_time);
}

bool timeout_kill_sw_active(void)
{
	return m_kill_sw_active;
}

systime_t timeout_get_timeout_msec(void)
{
	return m_timeout_msec;
}

float timeout_get_brake_current(void)
{
	return m_brake_current;
}

KILL_SW_MODE timeout_get_kill_sw_mode(void)
{
	return m_kill_sw_mode;
}

void timeout_set_kill_sw_ext(bool kill_set)
{
	m_kill_sw_ext_set = kill_set;
}

void timeout_feed_WDT(uint8_t index)
{
	++m_feed_counter[index];
}

void timeout_configure_IWDT_slowest(void)
{
	if (m_init_done) {
		iwdg_configure(IWDG_SLOW_PR, IWDG_SLOW_RLR);
	}
}

void timeout_configure_IWDT(void)
{
	if (m_init_done) {
		iwdg_configure(IWDG_RUN_PR, IWDG_RUN_RLR);
	}
}

bool timeout_had_IWDG_reset(void)
{
	return (crash_info.reset_flags & RCC_CSR_WDGRSTF) != 0U;
}
