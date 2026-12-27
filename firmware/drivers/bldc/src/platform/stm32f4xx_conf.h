/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * STM32F4 StdPeriph names used by the BLDC sources, mapped to the STM32H7.
 *
 * The timer helpers follow the StdPeriph implementations: the capture/compare
 * registers have the same layout on both families, and TIM_SelectOCxM()
 * disables the channel before it changes the mode.
 */

#ifndef BLDC_PORT_STM32F4XX_CONF_H_
#define BLDC_PORT_STM32F4XX_CONF_H_

#include <soc.h>
#include <stm32h7xx_ll_tim.h>

/* Compare channels, as CCER bit offsets */
#define TIM_Channel_1 0x0000U
#define TIM_Channel_2 0x0004U
#define TIM_Channel_3 0x0008U
#define TIM_Channel_4 0x000CU

/* OCxM values, in the position of channel 1/3 in CCMRx */
#define TIM_OCMode_PWM1           0x0060U
#define TIM_ForcedAction_Active   0x0050U
#define TIM_ForcedAction_InActive 0x0040U

#define TIM_CCx_Enable   0x0001U
#define TIM_CCx_Disable  0x0000U
#define TIM_CCxN_Enable  0x0004U
#define TIM_CCxN_Disable 0x0000U

/* The STM32 HAL defines the same name in its legacy header */
#ifndef TIM_EventSource_COM
#define TIM_EventSource_COM TIM_EGR_COMG
#endif
#define TIM_FLAG_Break      TIM_SR_BIF

static inline void TIM_SelectOCxM(TIM_TypeDef *tim, uint32_t channel, uint32_t mode)
{
	volatile uint32_t *ccmr = (channel < TIM_Channel_3) ? &tim->CCMR1 : &tim->CCMR2;
	const uint32_t shift = ((channel == TIM_Channel_1) || (channel == TIM_Channel_3)) ? 0U : 8U;

	tim->CCER &= ~(TIM_CCER_CC1E << channel);
	*ccmr = (*ccmr & ~(TIM_CCMR1_OC1M << shift)) | (mode << shift);
}

static inline void TIM_CCxCmd(TIM_TypeDef *tim, uint32_t channel, uint32_t state)
{
	tim->CCER = (tim->CCER & ~(TIM_CCER_CC1E << channel)) | (state << channel);
}

static inline void TIM_CCxNCmd(TIM_TypeDef *tim, uint32_t channel, uint32_t state)
{
	tim->CCER = (tim->CCER & ~(TIM_CCER_CC1NE << channel)) | (state << channel);
}

static inline void TIM_GenerateEvent(TIM_TypeDef *tim, uint32_t event)
{
	tim->EGR = event;
}

static inline FlagStatus TIM_GetFlagStatus(TIM_TypeDef *tim, uint32_t flag)
{
	return ((tim->SR & flag) != 0U) ? SET : RESET;
}

/* Reset flags of the F4 RCC_CSR register, filled in from the H7 RCC_RSR. */
#define RCC_CSR_BORRSTF  BIT(25)
#define RCC_CSR_PADRSTF  BIT(26)
#define RCC_CSR_PORRSTF  BIT(27)
#define RCC_CSR_SFTRSTF  BIT(28)
#define RCC_CSR_WDGRSTF  BIT(29)
#define RCC_CSR_WWDGRSTF BIT(30)
#define RCC_CSR_LPWRRSTF BIT(31)

#endif /* BLDC_PORT_STM32F4XX_CONF_H_ */
