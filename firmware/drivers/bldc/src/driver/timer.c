/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Time base of the BLDC code on TIM5, replaces driver/timer.c. */

#include <zephyr/sys/util.h>

#include <stm32h7xx_ll_bus.h>

#include "conf_general.h"
#include "timer.h"

#define TIMER_HZ 10000000

BUILD_ASSERT(SYSTEM_CORE_CLOCK % TIMER_HZ == 0);

void timer_init(void)
{
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM5);

	TIM5->CR1 = 0U;
	TIM5->PSC = SYSTEM_CORE_CLOCK / TIMER_HZ - 1;
	TIM5->ARR = UINT32_MAX;
	TIM5->EGR = TIM_EGR_UG;
	TIM5->CR1 = TIM_CR1_CEN;
}

float timer_calc_diff(uint32_t start, uint32_t time)
{
	return (float)(time - start) / (float)TIMER_HZ;
}

float timer_seconds_elapsed_since(uint32_t time)
{
	return timer_calc_diff(time, timer_time_now());
}

void timer_sleep(float seconds)
{
	const uint32_t start = timer_time_now();

	while (timer_seconds_elapsed_since(start) < seconds) {
	}
}
