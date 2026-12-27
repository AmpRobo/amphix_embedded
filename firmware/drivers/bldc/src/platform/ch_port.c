/* SPDX-License-Identifier: GPL-3.0-or-later */
/* ChibiOS kernel calls and the BLDC utils_sys module on Zephyr. */

#include <string.h>

#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>

#include "ch.h"
#include "hw.h"
#include "main.h"
#include "utils_sys.h"
#include "bldc_port.h"

LOG_MODULE_REGISTER(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

#define BLDC_THREADS_MAX 24

/* Zephyr priorities the ChibiOS priorities are mapped to */
#define BLDC_PRIO_HIGHEST 1
#define BLDC_PRIO_LOWEST  (CONFIG_NUM_PREEMPT_PRIORITIES - 1)

int (*utils_read_hall_fun)(bool is_second_motor, int samples) = utils_read_hall_hw;

static thread_t m_threads[BLDC_THREADS_MAX];
/* Returned for threads that were not created with chThdCreateStatic() */
static thread_t m_foreign_thread = {
	.events = Z_EVENT_INITIALIZER(m_foreign_thread.events),
};
static K_MUTEX_DEFINE(m_threads_mtx);

static unsigned int m_lock_key;
static volatile int m_lock_cnt;

void chSysLock(void)
{
	const unsigned int key = irq_lock();

	if (m_lock_cnt == 0) {
		m_lock_key = key;
	}
	m_lock_cnt++;
}

void chSysUnlock(void)
{
	if (m_lock_cnt == 0) {
		return;
	}

	m_lock_cnt--;
	if (m_lock_cnt == 0) {
		irq_unlock(m_lock_key);
	}
}

void utils_sys_lock_cnt(void)
{
	chSysLock();
}

void utils_sys_unlock_cnt(void)
{
	chSysUnlock();
}

void chSysHalt(const char *reason)
{
	main_system_halt(reason);
	CODE_UNREACHABLE;
}

static int prio_to_zephyr(tprio_t prio)
{
	return CLAMP(CONFIG_AMPHIX_BLDC_THREAD_PRIORITY - (prio - NORMALPRIO), BLDC_PRIO_HIGHEST,
		     BLDC_PRIO_LOWEST);
}

static void thread_entry(void *p1, void *p2, void *p3)
{
	thread_t *tp = p1;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_thread_custom_data_set(tp);
	tp->func(tp->arg);
}

thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, tfunc_t func, void *arg)
{
	thread_t *tp = NULL;
	bool reused = false;

	k_mutex_lock(&m_threads_mtx, K_FOREVER);

	for (size_t i = 0; i < ARRAY_SIZE(m_threads); i++) {
		if (m_threads[i].wsp == wsp) {
			tp = &m_threads[i];
			reused = true;
			break;
		}
		if ((tp == NULL) && (m_threads[i].wsp == NULL)) {
			tp = &m_threads[i];
		}
	}

	if (tp == NULL) {
		k_mutex_unlock(&m_threads_mtx);
		LOG_ERR("Thread table is full, increase BLDC_THREADS_MAX");
		k_panic();
		return NULL;
	}

	if (reused) {
		/* The same working area is restarted: let the old thread finish first */
		(void)k_thread_join(&tp->k, K_FOREVER);
	}

	memset(tp, 0, sizeof(*tp));
	tp->wsp = wsp;
	tp->func = func;
	tp->arg = arg;
	k_event_init(&tp->events);

	(void)k_thread_create(&tp->k, (k_thread_stack_t *)wsp, size - K_KERNEL_STACK_RESERVED,
			      thread_entry, tp, NULL, NULL, prio_to_zephyr(prio), 0, K_NO_WAIT);

	k_mutex_unlock(&m_threads_mtx);

	return tp;
}

thread_t *chThdGetSelfX(void)
{
	thread_t *tp = k_is_in_isr() ? NULL : k_thread_custom_data_get();

	return (tp != NULL) ? tp : &m_foreign_thread;
}

void chThdTerminate(thread_t *tp)
{
	tp->terminate = true;
}

msg_t chThdWait(thread_t *tp)
{
	(void)k_thread_join(&tp->k, K_FOREVER);
	return MSG_OK;
}

bool chThdShouldTerminateX(void)
{
	return chThdGetSelfX()->terminate;
}

void chRegSetThreadName(const char *name)
{
	thread_t *tp = chThdGetSelfX();

	if (tp != &m_foreign_thread) {
		tp->p_name = name;
		(void)k_thread_name_set(&tp->k, name);
	}
}

void chThdSleep(systime_t ticks)
{
	if (ticks == TIME_IMMEDIATE) {
		k_yield();
		return;
	}

	/*
	 * A relative k_sleep() rounds up to the next tick. The BLDC loops use a
	 * fixed time step, so wake up exactly after the requested tick count.
	 */
	k_sleep(K_TIMEOUT_ABS_TICKS(k_uptime_ticks() + ticks));
}

void chEvtSignal(thread_t *tp, eventmask_t mask)
{
	if (tp != NULL) {
		(void)k_event_post(&tp->events, mask);
	}
}

eventmask_t chEvtWaitAnyTimeout(eventmask_t mask, systime_t timeout)
{
	k_timeout_t to;

	if (timeout == TIME_INFINITE) {
		to = K_FOREVER;
	} else if (timeout == TIME_IMMEDIATE) {
		to = K_NO_WAIT;
	} else {
		to = K_TICKS(timeout);
	}

	return k_event_wait_safe(&chThdGetSelfX()->events, mask, false, to);
}

eventmask_t chEvtWaitAny(eventmask_t mask)
{
	return chEvtWaitAnyTimeout(mask, TIME_INFINITE);
}

eventmask_t chEvtGetAndClearEvents(eventmask_t mask)
{
	return chEvtWaitAnyTimeout(mask, TIME_IMMEDIATE);
}

void chEvtRegister(event_source_t *source, event_listener_t *el, int event)
{
	chSysLock();
	el->source = source;
	source->mask = BIT(event);
	source->tp = chThdGetSelfX();
	chSysUnlock();
}

void chEvtUnregister(event_source_t *source, event_listener_t *el)
{
	chSysLock();
	source->tp = NULL;
	el->source = NULL;
	chSysUnlock();
}

void bldc_port_print_threads(int (*print)(const char *format, ...))
{
	print("stack free / size  prio  name");
	for (size_t i = 0; i < ARRAY_SIZE(m_threads); i++) {
		thread_t *tp = &m_threads[i];
		size_t unused = 0;

		if (tp->wsp == NULL) {
			continue;
		}

		(void)k_thread_stack_space_get(&tp->k, &unused);
		print("%10u / %5u %5d  %s", (unsigned int)unused,
		      (unsigned int)tp->k.stack_info.size, k_thread_priority_get(&tp->k),
		      (tp->p_name != NULL) ? tp->p_name : "?");
	}
}

/* utils_sys */

void utils_sys_stop_threads(thread_t *thds[], size_t count)
{
	for (size_t i = 0; i < count; i++) {
		if (thds[i] != NULL) {
			chThdTerminate(thds[i]);
		}
	}

	for (size_t i = 0; i < count; i++) {
		if (thds[i] != NULL) {
			(void)chThdWait(thds[i]);
			thds[i] = NULL;
		}
	}
}

uint8_t utils_second_motor_id(void)
{
	return 0;
}

int utils_read_hall_hw(bool is_second_motor, int samples)
{
	ARG_UNUSED(is_second_motor);
	ARG_UNUSED(samples);

	return READ_HALL1() | (READ_HALL2() << 1) | (READ_HALL3() << 2);
}

const char *utils_hw_type_to_string(HW_TYPE hw)
{
	switch (hw) {
	case HW_TYPE_BLDC:
		return "HW_TYPE_BLDC";
	case HW_TYPE_BMS:
		return "HW_TYPE_BMS";
	case HW_TYPE_CUSTOM_MODULE:
		return "HW_TYPE_CUSTOM_MODULE";
	default:
		return "FAULT_HARDWARE";
	}
}

int utils_check_min_stack_left(thread_t *th)
{
	size_t unused = 0;

	(void)k_thread_stack_space_get(&th->k, &unused);
	return (int)unused;
}

int utils_stack_left_now(void)
{
	return (int)(__get_PSP() - k_current_get()->stack_info.start);
}

bool utils_is_func_valid(void *addr)
{
	const uintptr_t a = (uintptr_t)addr;

	return (a >= CONFIG_FLASH_BASE_ADDRESS) &&
	       (a < (CONFIG_FLASH_BASE_ADDRESS + KB(CONFIG_FLASH_SIZE)));
}
