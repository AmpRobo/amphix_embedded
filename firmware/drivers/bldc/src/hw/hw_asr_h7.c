/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * STM32H743 timers, ADCs and gate driver control for the BLDC FOC code.
 *
 *  TIM1  Center-aligned PWM on CH1..3 and CH1N..3N, break input from nFAULT.
 *        TRGO is the update event, twice per PWM period (V0 and V7).
 *  TIM2  Reset by the TRGO of TIM1. CC1 starts the ADCs a short time after the
 *        zero vector begins, and its interrupt generates the COM event.
 *  TIM5  Free running time base (timer_port.c).
 *  TIM8  Clocked, but not started. The FOC code writes to it in a few places.
 *  ADC1, ADC2, ADC3  Injected groups with the same trigger, so that the three
 *        phase currents are sampled at the same time. The results are read
 *        from the data registers in the ADC1 end-of-sequence interrupt.
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <soc.h>
#include <stm32h7xx_ll_adc.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_system.h>
#include <stm32h7xx_ll_tim.h>

#include "conf_general.h"
#include "hal.h"
#include "hw.h"
#include "mc_interface.h"
#include "mcpwm_foc.h"
#include "utils_math.h"
#include "bldc_port.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

BUILD_ASSERT(DT_NODE_EXISTS(BLDC_MOTOR_NODE), "No enabled bldc-motor devicetree node");
BUILD_ASSERT(DT_PROP(BLDC_RCC_NODE, d2ppre1) <= 2 && DT_PROP(BLDC_RCC_NODE, d2ppre2) <= 2,
	     "The timers do not run at the AHB clock");
/* The ADC clock is AHB / 4, divided by 2 again in the ADC */
BUILD_ASSERT(SYSTEM_CORE_CLOCK <= 240000000, "The ADC clock is too high");

/* Highest interrupt priority. The other peripherals need a lower one. */
#define BLDC_IRQ_PRIO 0

#define BLDC_FAULT_PORT BLDC_GPIO_PORT(BLDC_MOTOR_NODE, fault_gpios)
#define BLDC_FAULT_PIN  BLDC_GPIO_PIN(BLDC_MOTOR_NODE, fault_gpios)

/* DRV8323H: an ENABLE low pulse of 8 us to 40 us resets the faults */
#define DRV_RESET_PULSE_US 20
/* DRV8323H: at most 1 ms from ENABLE to ready, nFAULT is low until then */
#define DRV_WAKE_MS        2

/* Break input filter: 8 samples at the timer clock */
#define BLDC_BREAK_FILTER (3U << TIM_BDTR_BKF_Pos)

/* First silicon revision that supports 480 MHz (V) */
#define STM32H743_REV_V 0x2003U

PINCTRL_DT_DEFINE(BLDC_MOTOR_NODE);

static const struct pinctrl_dev_config *const m_pcfg = PINCTRL_DT_DEV_CONFIG_GET(BLDC_MOTOR_NODE);
static const struct gpio_dt_spec m_en_gate = GPIO_DT_SPEC_GET(BLDC_MOTOR_NODE, en_gate_gpios);
static const struct gpio_dt_spec m_led_green = GPIO_DT_SPEC_GET(BLDC_LED_GREEN, gpios);
static const struct gpio_dt_spec m_led_red = GPIO_DT_SPEC_GET(BLDC_LED_RED, gpios);

struct bldc_adc_channel {
	uint32_t channel;
	uint32_t sampling;
	uint8_t index; /* Index in ADC_Value[] */
};

/*
 * Sequence of each ADC. The phase current is first, so the three currents are
 * sampled together. ADC1 has the longest sequence and raises the interrupt.
 *
 * At 30 MHz a conversion takes the sampling time plus 6.5 clocks. The sequence
 * of ADC1 takes 2.8 us.
 *
 * ADC_IND_SENSx is the voltage of phase x, the phase of Hx, Lx and BR_SOx. The
 * nets SENS1 and SENS3 are the other way round: the driver board connects SENS1
 * to PHASE_3 and SENS3 to PHASE_1.
 */
#define SMP_CURRENT LL_ADC_SAMPLINGTIME_8CYCLES_5
#define SMP_VOLTAGE LL_ADC_SAMPLINGTIME_16CYCLES_5

static const struct bldc_adc_channel m_adc1_seq[] = {
	{LL_ADC_CHANNEL_4, SMP_CURRENT, ADC_IND_CURR3},     /* PC4, BR_SO3 */
	{LL_ADC_CHANNEL_14, SMP_VOLTAGE, ADC_IND_SENS3},    /* PA2, SENS1 = PHASE_3 */
	{LL_ADC_CHANNEL_8, SMP_VOLTAGE, ADC_IND_SENS1},     /* PC5, SENS3 = PHASE_1 */
	{LL_ADC_CHANNEL_16, SMP_VOLTAGE, ADC_IND_TEMP_MOS}, /* PA0, ADC_TEMP */
};

static const struct bldc_adc_channel m_adc2_seq[] = {
	{LL_ADC_CHANNEL_10, SMP_CURRENT, ADC_IND_CURR1},   /* PC0, BR_SO1 */
	{LL_ADC_CHANNEL_15, SMP_VOLTAGE, ADC_IND_SENS2},   /* PA3, SENS2 = PHASE_2 */
	{LL_ADC_CHANNEL_5, SMP_VOLTAGE, ADC_IND_VIN_SENS}, /* PB1, AN_IN */
};

static const struct bldc_adc_channel m_adc3_seq[] = {
	{LL_ADC_CHANNEL_11, SMP_CURRENT, ADC_IND_CURR2}, /* PC1, BR_SO2 */
};

static const uint32_t m_adc_ranks[] = {
	LL_ADC_INJ_RANK_1,
	LL_ADC_INJ_RANK_2,
	LL_ADC_INJ_RANK_3,
	LL_ADC_INJ_RANK_4,
};

static const uint32_t m_adc_lengths[] = {
	LL_ADC_INJ_SEQ_SCAN_DISABLE,
	LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS,
	LL_ADC_INJ_SEQ_SCAN_ENABLE_3RANKS,
	LL_ADC_INJ_SEQ_SCAN_ENABLE_4RANKS,
};

static void adc_read_sequence(const ADC_TypeDef *adc, const struct bldc_adc_channel *seq,
			      size_t len)
{
	const volatile uint32_t *jdr = &adc->JDR1;

	for (size_t i = 0; i < len; i++) {
		ADC_Value[seq[i].index] = (uint16_t)jdr[i];
	}
}

static void adc_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if ((ADC1->ISR & ADC_ISR_JEOS) == 0U) {
		return;
	}
	ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;

	adc_read_sequence(ADC1, m_adc1_seq, ARRAY_SIZE(m_adc1_seq));
	adc_read_sequence(ADC2, m_adc2_seq, ARRAY_SIZE(m_adc2_seq));
	adc_read_sequence(ADC3, m_adc3_seq, ARRAY_SIZE(m_adc3_seq));

	mcpwm_foc_adc_int_handler(NULL, 0);
}

static void tim2_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if ((TIM2->SR & TIM_SR_CC1IF) != 0U) {
		TIM2->SR = ~TIM_SR_CC1IF;
		mcpwm_foc_tim_sample_int_handler();
	}
}

static int adc_wait(const volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
	return WAIT_FOR((*reg & mask) == value, 100000, k_busy_wait(1)) ? 0 : -ETIMEDOUT;
}

static int adc_setup(ADC_TypeDef *adc, const struct bldc_adc_channel *seq, size_t len)
{
	int ret;

	LL_ADC_DisableDeepPowerDown(adc);
	LL_ADC_EnableInternalRegulator(adc);
	k_busy_wait(LL_ADC_DELAY_INTERNAL_REGUL_STAB_US);
	ret = adc_wait(&adc->ISR, ADC_ISR_LDORDY, ADC_ISR_LDORDY);
	if (ret < 0) {
		return ret;
	}

	LL_ADC_SetBoostMode(adc, LL_ADC_BOOST_MODE_50MHZ);

	LL_ADC_StartCalibration(adc, LL_ADC_CALIB_OFFSET_LINEARITY, LL_ADC_SINGLE_ENDED);
	ret = adc_wait(&adc->CR, ADC_CR_ADCAL, 0U);
	if (ret < 0) {
		return ret;
	}
	/* At least four ADC clocks between the calibration and ADEN */
	k_busy_wait(1);

	/* 12 bits, because the BLDC code expects values from 0 to 4095 */
	LL_ADC_SetResolution(adc, LL_ADC_RESOLUTION_12B);
	LL_ADC_INJ_SetQueueMode(adc, LL_ADC_INJ_QUEUE_DISABLE);
	LL_ADC_INJ_SetTriggerSource(adc, LL_ADC_INJ_TRIG_EXT_TIM2_CH1);
	LL_ADC_INJ_SetTriggerEdge(adc, LL_ADC_INJ_TRIG_EXT_FALLING);
	LL_ADC_INJ_SetSequencerLength(adc, m_adc_lengths[len - 1U]);

	for (size_t i = 0; i < len; i++) {
		LL_ADC_SetChannelPreselection(adc, seq[i].channel);
		LL_ADC_SetChannelSingleDiff(adc, seq[i].channel, LL_ADC_SINGLE_ENDED);
		LL_ADC_SetChannelSamplingTime(adc, seq[i].channel, seq[i].sampling);
		LL_ADC_INJ_SetSequencerRanks(adc, m_adc_ranks[i], seq[i].channel);
	}

	LL_ADC_ClearFlag_ADRDY(adc);
	LL_ADC_Enable(adc);

	return adc_wait(&adc->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY);
}

static int adc_init(void)
{
	int ret;

	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_ADC12);
	LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_ADC3);
	LL_AHB1_GRP1_ForceReset(LL_AHB1_GRP1_PERIPH_ADC12);
	LL_AHB1_GRP1_ReleaseReset(LL_AHB1_GRP1_PERIPH_ADC12);
	LL_AHB4_GRP1_ForceReset(LL_AHB4_GRP1_PERIPH_ADC3);
	LL_AHB4_GRP1_ReleaseReset(LL_AHB4_GRP1_PERIPH_ADC3);

	/*
	 * The clocks derived from AHB keep the delay between the timer and the
	 * start of the sampling constant.
	 */
	LL_ADC_SetCommonClock(ADC12_COMMON, LL_ADC_CLOCK_SYNC_PCLK_DIV4);
	LL_ADC_SetCommonClock(ADC3_COMMON, LL_ADC_CLOCK_SYNC_PCLK_DIV4);

	ret = adc_setup(ADC1, m_adc1_seq, ARRAY_SIZE(m_adc1_seq));
	if (ret == 0) {
		ret = adc_setup(ADC2, m_adc2_seq, ARRAY_SIZE(m_adc2_seq));
	}
	if (ret == 0) {
		ret = adc_setup(ADC3, m_adc3_seq, ARRAY_SIZE(m_adc3_seq));
	}

	return ret;
}

int bldc_hw_init(void)
{
	const uint32_t rev = LL_DBGMCU_GetRevisionID();
	int ret;

	/* The gate driver stays off until mcpwm_foc_init() */
	if (!gpio_is_ready_dt(&m_en_gate)) {
		return -ENODEV;
	}
	ret = gpio_pin_configure_dt(&m_en_gate, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		return ret;
	}

	if (rev < STM32H743_REV_V) {
		LOG_ERR("STM32H743 revision 0x%04x is not supported, V or later is needed", rev);
		return -ENOTSUP;
	}

	(void)gpio_pin_configure_dt(&m_led_green, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&m_led_red, GPIO_OUTPUT_INACTIVE);

	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1 | LL_APB2_GRP1_PERIPH_TIM8);
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);

	/*
	 * Stop the timers when a debugger halts the CPU. The outputs of TIM1 are
	 * switched off then, otherwise the last duty cycle would stay on the motor.
	 */
	DBGMCU->APB2FZ1 |= DBGMCU_APB2FZ1_DBG_TIM1;
	DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM2;

	ret = pinctrl_apply_state(m_pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	ret = adc_init();
	if (ret < 0) {
		LOG_ERR("ADC setup failed: %d", ret);
		return ret;
	}

	IRQ_CONNECT(TIM2_IRQn, BLDC_IRQ_PRIO, tim2_isr, NULL, 0);
	IRQ_CONNECT(ADC_IRQn, BLDC_IRQ_PRIO, adc_isr, NULL, 0);

#if !DT_NODE_HAS_PROP(BLDC_MOTOR_NODE, fet_ntc)
	LOG_WRN("No fet-ntc property: MOSFET over-temperature protection is off");
#endif

	return 0;
}

void bldc_hw_adc_start(void)
{
	ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
	LL_ADC_EnableIT_JEOS(ADC1);
	irq_enable(ADC_IRQn);

	/* ADC1 last, its interrupt reads the results of the others */
	LL_ADC_INJ_StartConversion(ADC3);
	LL_ADC_INJ_StartConversion(ADC2);
	LL_ADC_INJ_StartConversion(ADC1);
}

void bldc_hw_adc_irq_set(bool enable)
{
	if (enable) {
		ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
		irq_enable(ADC_IRQn);
	} else {
		irq_disable(ADC_IRQn);
	}
}

void bldc_hw_timer_start(int f_zv)
{
	const uint32_t top = SYSTEM_CORE_CLOCK / f_zv;
	const uint32_t deadtime =
		conf_general_calculate_deadtime(HW_DEAD_TIME_NSEC, SYSTEM_CORE_CLOCK);

	LL_APB2_GRP1_ForceReset(LL_APB2_GRP1_PERIPH_TIM1 | LL_APB2_GRP1_PERIPH_TIM8);
	LL_APB2_GRP1_ReleaseReset(LL_APB2_GRP1_PERIPH_TIM1 | LL_APB2_GRP1_PERIPH_TIM8);
	LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_TIM2);
	LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_TIM2);

	/* TIM1: center-aligned, all registers of the outputs are preloaded */
	TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;
	TIM1->PSC = 0U;
	TIM1->ARR = top;
	TIM1->RCR = 0U;
	TIM1->CCR1 = top / 2U;
	TIM1->CCR2 = top / 2U;
	TIM1->CCR3 = top / 2U;
	TIM1->CCMR1 = TIM_OCMode_PWM1 | TIM_CCMR1_OC1PE | (TIM_OCMode_PWM1 << 8) | TIM_CCMR1_OC2PE;
	TIM1->CCMR2 = TIM_OCMode_PWM1 | TIM_CCMR2_OC3PE;
	TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE |
		     TIM_CCER_CC3E | TIM_CCER_CC3NE;

	/*
	 * Break input active low. A low nFAULT switches all outputs off without
	 * software: the idle state of every output (OISx, OISxN) is low.
	 */
	TIM1->BDTR = TIM_BDTR_OSSR | TIM_BDTR_OSSI | TIM_BDTR_BKE | BLDC_BREAK_FILTER |
		     (deadtime << TIM_BDTR_DTG_Pos);
	/* TRGO = update event, output changes take effect with the COM event */
	TIM1->CR2 = TIM_CR2_MMS_1 | TIM_CR2_CCPC;
	TIM1->SMCR = TIM_SMCR_MSM;
	TIM1->EGR = TIM_EGR_UG | TIM_EGR_COMG;

	/* TIM2: counts up from every TIM1 update, OC1REF falls at the sample point */
	TIM2->CR1 = TIM_CR1_ARPE;
	TIM2->PSC = 0U;
	TIM2->ARR = UINT32_MAX;
	TIM2->CCR1 = MCPWM_FOC_CURRENT_SAMP_OFFSET;
	TIM2->CCMR1 = TIM_OCMode_PWM1 | TIM_CCMR1_OC1PE;
	TIM2->CCER = TIM_CCER_CC1E;
	/* Slave mode reset, trigger ITR0 = TRGO of TIM1 */
	TIM2->SMCR = TIM_SMCR_SMS_2;
	TIM2->EGR = TIM_EGR_UG;
	TIM2->SR = 0U;
	TIM2->DIER = TIM_DIER_CC1IE;
	irq_enable(TIM2_IRQn);

	TIM2->CR1 |= TIM_CR1_CEN;
	TIM1->CR1 |= TIM_CR1_CEN;
}

static bool fault_pin_active(void)
{
	return palReadPad(BLDC_FAULT_PORT, BLDC_FAULT_PIN) == 0U;
}

void bldc_hw_outputs_enable(void)
{
	/* The hardware ignores MOE while the break input is active */
	if (!fault_pin_active()) {
		TIM1->SR = ~TIM_SR_BIF;
		TIM1->BDTR |= TIM_BDTR_MOE;
	}
}

void bldc_hw_motor_off(void)
{
	/* Also called from the fatal error handler, so no driver calls here */
	TIM1->BDTR &= ~TIM_BDTR_MOE;
	palClearPad(BLDC_GPIO_PORT(BLDC_MOTOR_NODE, en_gate_gpios),
		    BLDC_GPIO_PIN(BLDC_MOTOR_NODE, en_gate_gpios));
}

void bldc_hw_motor_deinit(void)
{
	bldc_hw_motor_off();
	irq_disable(TIM2_IRQn);
	irq_disable(ADC_IRQn);
	TIM1->CR1 &= ~TIM_CR1_CEN;
	TIM2->CR1 &= ~TIM_CR1_CEN;
	LL_ADC_INJ_StopConversion(ADC1);
	LL_ADC_INJ_StopConversion(ADC2);
	LL_ADC_INJ_StopConversion(ADC3);
}

bool bldc_hw_gate_driver_locked(void)
{
	return !IS_ENABLED(CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE);
}

void hw_gate_enable(void)
{
#if defined(CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE)
	(void)gpio_pin_set_dt(&m_en_gate, 1);
	k_sleep(K_MSEC(DRV_WAKE_MS));
#else
	LOG_WRN("Gate driver is off: check the bldc-motor node, then set "
		"CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE=y");
#endif
	bldc_hw_outputs_enable();
}

void hw_gate_disable(void)
{
	(void)gpio_pin_set_dt(&m_en_gate, 0);
}

bool hw_drv_fault(void)
{
	/* BIF stays set after a short nFAULT pulse, when the outputs are off */
	return ((TIM1->SR & TIM_SR_BIF) != 0U) || fault_pin_active();
}

void hw_reset_drv_faults(void)
{
#if defined(CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE)
	(void)gpio_pin_set_dt(&m_en_gate, 0);
	k_busy_wait(DRV_RESET_PULSE_US);
	(void)gpio_pin_set_dt(&m_en_gate, 1);
	k_busy_wait(DRV_RESET_PULSE_US);
#endif
	/* If nFAULT is still low, the FOC code tries again later */
	bldc_hw_outputs_enable();
}

uint8_t hw_id_from_uuid(void)
{
	/* 10 and 11 are used by common BMSs, 1 to 4 by other devices */
	static const uint8_t reserved[] = {1, 2, 3, 4, 10, 11};
	uint8_t id = utils_crc32c(STM32_UUID_8, 12) & 0x7F;

	for (size_t i = 0; i < ARRAY_SIZE(reserved);) {
		if (id == reserved[i]) {
			id = (id + 1U) & 0x7FU;
			i = 0;
		} else {
			i++;
		}
	}

	return id;
}
