/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * ChibiOS/RT kernel API used by the BLDC sources, implemented on Zephyr.
 *
 * Only the calls the BLDC files use are provided. Differences from ChibiOS:
 *  - THD_WORKING_AREA() sizes are enlarged (BLDC_STACK_SIZE), because Zephyr
 *    threads need room for the larger Cortex-M7 FPU exception frame.
 *  - chSysLock() and friends nest. Never sleep while holding the lock.
 */

#ifndef BLDC_PORT_CH_H_
#define BLDC_PORT_CH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>

/* Time: BLDC assumes a 10 kHz system tick, chThdSleep(1) is 100 us. */
typedef uint32_t systime_t;

#define CH_CFG_ST_FREQUENCY CONFIG_SYS_CLOCK_TICKS_PER_SEC
BUILD_ASSERT(CH_CFG_ST_FREQUENCY == 10000, "BLDC needs CONFIG_SYS_CLOCK_TICKS_PER_SEC=10000");

#define S2ST(s)   ((systime_t)((uint32_t)(s) * CH_CFG_ST_FREQUENCY))
#define MS2ST(ms) ((systime_t)((((uint64_t)(ms)) * CH_CFG_ST_FREQUENCY + 999U) / 1000U))
#define US2ST(us) ((systime_t)((((uint64_t)(us)) * CH_CFG_ST_FREQUENCY + 999999U) / 1000000U))
#define ST2S(n)   ((uint32_t)(n) / CH_CFG_ST_FREQUENCY)
#define ST2MS(n)  ((uint32_t)(((uint64_t)(n) * 1000U) / CH_CFG_ST_FREQUENCY))

#define TIME_IMMEDIATE ((systime_t)0)
#define TIME_INFINITE  ((systime_t)-1)

typedef int32_t msg_t;
#define MSG_OK      ((msg_t)0)
#define MSG_TIMEOUT ((msg_t)-1)
#define MSG_RESET   ((msg_t)-2)

static inline systime_t chVTGetSystemTimeX(void)
{
	return (systime_t)k_uptime_ticks();
}

static inline systime_t chVTGetSystemTime(void)
{
	return chVTGetSystemTimeX();
}

static inline systime_t chVTTimeElapsedSinceX(systime_t start)
{
	return chVTGetSystemTimeX() - start;
}

/* Threads */
typedef uint32_t eventmask_t;
typedef int tprio_t;
typedef void (*tfunc_t)(void *arg);

typedef struct ch_thread {
	struct k_thread k;
	struct k_event events;
	const char *p_name;
	int motor_selected;
	volatile bool terminate;
	void *wsp;
	tfunc_t func;
	void *arg;
} thread_t;

#define LOWPRIO    2
#define NORMALPRIO 64
#define HIGHPRIO   127

#define BLDC_STACK_SIZE(n) ((n) * 2 + 1024)

/* No section attribute here, some BLDC files put the working area in .ram4. */
#define THD_WORKING_AREA(name, size) K_KERNEL_STACK_MEMBER(name, BLDC_STACK_SIZE(size))
#define THD_FUNCTION(name, arg)      void name(void *arg)

thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, tfunc_t func, void *arg);
thread_t *chThdGetSelfX(void);
void chThdTerminate(thread_t *tp);
msg_t chThdWait(thread_t *tp);
bool chThdShouldTerminateX(void);
void chRegSetThreadName(const char *name);

void chThdSleep(systime_t ticks);

#define chThdSleepMilliseconds(ms) chThdSleep(MS2ST(ms))
#define chThdSleepMicroseconds(us) chThdSleep(US2ST(us))
#define chThdSleepSeconds(s)       chThdSleep(S2ST(s))

/* System lock */
void chSysLock(void);
void chSysUnlock(void);
#define chSysLockFromISR()   chSysLock()
#define chSysUnlockFromISR() chSysUnlock()
FUNC_NORETURN void chSysHalt(const char *reason);

/* Mutexes */
typedef struct k_mutex mutex_t;

static inline void chMtxObjectInit(mutex_t *mtx)
{
	k_mutex_init(mtx);
}

static inline void chMtxLock(mutex_t *mtx)
{
	k_mutex_lock(mtx, K_FOREVER);
}

static inline void chMtxUnlock(mutex_t *mtx)
{
	k_mutex_unlock(mtx);
}

/* Events */
#define ALL_EVENTS ((eventmask_t)-1)

typedef struct {
	thread_t *tp;
	eventmask_t mask;
} event_source_t;

typedef struct {
	event_source_t *source;
} event_listener_t;

void chEvtSignal(thread_t *tp, eventmask_t mask);
#define chEvtSignalI(tp, mask) chEvtSignal(tp, mask)
eventmask_t chEvtWaitAny(eventmask_t mask);
eventmask_t chEvtWaitAnyTimeout(eventmask_t mask, systime_t timeout);
eventmask_t chEvtGetAndClearEvents(eventmask_t mask);

/* One listener per source is enough for the controller CAN driver. */
void chEvtRegister(event_source_t *source, event_listener_t *el, int event);
void chEvtUnregister(event_source_t *source, event_listener_t *el);

#endif /* BLDC_PORT_CH_H_ */
