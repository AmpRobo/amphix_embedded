/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * BLDC hardware definition for an STM32H743 controller with an external
 * DRV8323H power stage (three low-side shunts, no hall sensors or encoder).
 *
 * Everything that depends on the power stage comes from the "asr,bldc-motor"
 * devicetree node.
 */

#ifndef HW_ASR_H7_H_
#define HW_ASR_H7_H_

#include <zephyr/devicetree.h>
#include <zephyr/devicetree/gpio.h>
#include <zephyr/sys/util.h>

#define BLDC_MOTOR_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(asr_bldc_motor)

#define HW_NAME CONFIG_ASR_BLDC_HW_NAME

#define HW_HAS_3_SHUNTS

/*
 * Timer clock of TIM1, TIM2, TIM5 and TIM8. With an APB prescaler of 1 or 2 it
 * is equal to the AHB clock (TIMPRE = 0).
 */
#define BLDC_RCC_NODE DT_NODELABEL(rcc)
#define SYSTEM_CORE_CLOCK                                                                          \
	(DT_PROP(BLDC_RCC_NODE, clock_frequency) / DT_PROP(BLDC_RCC_NODE, d1cpre) /                \
	 DT_PROP(BLDC_RCC_NODE, hpre))

#define STM32_UUID   ((uint32_t *)0x1FF1E800)
#define STM32_UUID_8 ((uint8_t *)0x1FF1E800)

/* Not available */
#define HAS_BLACKMAGIC 0

#define HW_DEAD_TIME_NSEC ((float)DT_PROP(BLDC_MOTOR_NODE, dead_time_ns))

/*
 * TIM2 runs at the clock of TIM1. 24 ticks are 100 ns at 240 MHz, long enough
 * for the ADC trigger input to see the pulse.
 */
#define MCPWM_FOC_CURRENT_SAMP_OFFSET 24

/* Indexes in ADC_Value[], filled in by the ADC interrupt in hw_asr_h7.c */
#define ADC_IND_CURR1      0
#define ADC_IND_CURR2      1
#define ADC_IND_CURR3      2
#define ADC_IND_SENS1      3
#define ADC_IND_SENS2      4
#define ADC_IND_SENS3      5
#define ADC_IND_VIN_SENS   6
#define ADC_IND_TEMP_MOS   7
/* No such input on this board, always 0 */
#define ADC_IND_UNUSED     8
#define ADC_IND_TEMP_MOTOR ADC_IND_UNUSED
#define ADC_IND_EXT        ADC_IND_UNUSED
#define HW_ADC_CHANNELS    9

#define V_REG 3.3

/* Supply voltage divider: R1 to the supply, R2 to ground */
#define VIN_R1 ((float)DT_PROP_BY_IDX(BLDC_MOTOR_NODE, vbus_divider_ohms, 0))
#define VIN_R2 ((float)DT_PROP_BY_IDX(BLDC_MOTOR_NODE, vbus_divider_ohms, 1))
#define PHASE_R1 ((float)DT_PROP_BY_IDX(BLDC_MOTOR_NODE, phase_divider_ohms, 0))
#define PHASE_R2 ((float)DT_PROP_BY_IDX(BLDC_MOTOR_NODE, phase_divider_ohms, 1))
#define ADC_VOLTS_PH_FACTOR (((PHASE_R1 + PHASE_R2) / PHASE_R2) / ((VIN_R1 + VIN_R2) / VIN_R2))

#define CURRENT_SHUNT_RES ((float)DT_PROP(BLDC_MOTOR_NODE, shunt_micro_ohms) * 1e-6f)
#define CURRENT_AMP_GAIN  ((float)DT_PROP(BLDC_MOTOR_NODE, current_sense_gain))
#if DT_PROP(BLDC_MOTOR_NODE, current_sense_inverted)
#define INVERTED_SHUNT_POLARITY
#endif

#define GET_INPUT_VOLTAGE()                                                                        \
	((V_REG / 4095.0f) * (float)ADC_Value[ADC_IND_VIN_SENS] * ((VIN_R1 + VIN_R2) / VIN_R2))

/* MOSFET temperature: NTC to ground with a pull-up, or NTC to the supply */
#if DT_NODE_HAS_PROP(BLDC_MOTOR_NODE, fet_ntc)
#define BLDC_NTC_R25    ((float)DT_PROP_BY_IDX(BLDC_MOTOR_NODE, fet_ntc, 0))
#define BLDC_NTC_BETA   ((float)DT_PROP_BY_IDX(BLDC_MOTOR_NODE, fet_ntc, 1))
#define BLDC_NTC_SERIES ((float)DT_PROP_BY_IDX(BLDC_MOTOR_NODE, fet_ntc, 2))
#define BLDC_NTC_ADC(val) ((float)CLAMP((int)(val), 1, 4094))
#if DT_PROP(BLDC_MOTOR_NODE, fet_ntc_high_side)
#define NTC_RES(val) (BLDC_NTC_SERIES * (4095.0f / BLDC_NTC_ADC(val) - 1.0f))
#else
#define NTC_RES(val) (BLDC_NTC_SERIES / (4095.0f / BLDC_NTC_ADC(val) - 1.0f))
#endif
#define NTC_TEMP(ind)                                                                              \
	(1.0f / ((logf(NTC_RES(ADC_Value[ind]) / BLDC_NTC_R25) / BLDC_NTC_BETA) +                  \
		 (1.0f / 298.15f)) - 273.15f)
#else
/* No sensor data in devicetree: fixed value, no over-temperature protection */
#define NTC_TEMP(ind) ((void)(ind), 25.0f)
#endif

/* No motor temperature sensor */
#define NTC_RES_MOTOR(val)   (((void)(val)), 10000.0f)
#define NTC_TEMP_MOTOR(beta) (((void)(beta)), 25.0f)

#define ADC_VOLTS(ch) ((float)ADC_Value[ch] / 4096.0f * V_REG)

#define ADC_V_L1   ADC_Value[ADC_IND_SENS1]
#define ADC_V_L2   ADC_Value[ADC_IND_SENS2]
#define ADC_V_L3   ADC_Value[ADC_IND_SENS3]
#define ADC_V_ZERO (ADC_Value[ADC_IND_VIN_SENS] / 2)

/* No hall sensors */
#define READ_HALL1() 0
#define READ_HALL2() 0
#define READ_HALL3() 0

/* LEDs, led0 is used as the green BLDC LED and led1 as the red one */
#define BLDC_GPIO_PORT(node, prop) ((GPIO_TypeDef *)DT_REG_ADDR(DT_GPIO_CTLR(node, prop)))
#define BLDC_GPIO_PIN(node, prop)  DT_GPIO_PIN(node, prop)

#define BLDC_LED_GREEN DT_ALIAS(led0)
#define BLDC_LED_RED   DT_ALIAS(led1)
#define LED_GREEN_ON()                                                                             \
	palSetPad(BLDC_GPIO_PORT(BLDC_LED_GREEN, gpios), BLDC_GPIO_PIN(BLDC_LED_GREEN, gpios))
#define LED_GREEN_OFF()                                                                            \
	palClearPad(BLDC_GPIO_PORT(BLDC_LED_GREEN, gpios), BLDC_GPIO_PIN(BLDC_LED_GREEN, gpios))
#define LED_RED_ON()                                                                               \
	palSetPad(BLDC_GPIO_PORT(BLDC_LED_RED, gpios), BLDC_GPIO_PIN(BLDC_LED_RED, gpios))
#define LED_RED_OFF()                                                                              \
	palClearPad(BLDC_GPIO_PORT(BLDC_LED_RED, gpios), BLDC_GPIO_PIN(BLDC_LED_RED, gpios))

/* Gate driver */
#define ENABLE_GATE()         hw_gate_enable()
#define DISABLE_GATE()        hw_gate_disable()
#define IS_DRV_FAULT()        hw_drv_fault()
#define HW_RESET_DRV_FAULTS() hw_reset_drv_faults()

/* FDCAN pins are set up from devicetree */
#define HW_CANRX_PORT  0
#define HW_CANRX_PIN   0
#define HW_CANTX_PORT  0
#define HW_CANTX_PIN   0
#define HW_CAN_GPIO_AF 0
#define HW_CAN_DEV     CAND1

/*
 * Largest current the amplifiers can measure. Their output is VREF / 2 at 0 A
 * and linear from 0.25 V to VREF - 0.25 V.
 */
#define BLDC_CURRENT_FULL_SCALE ((V_REG / 2.0f - 0.25f) / (CURRENT_SHUNT_RES * CURRENT_AMP_GAIN))
#define BLDC_CURRENT_LIMIT      ((float)DT_PROP(BLDC_MOTOR_NODE, max_current_milliamps) * 1e-3f)
/* The overcurrent fault trips at this current */
#define BLDC_CURRENT_FAULT      MIN(BLDC_CURRENT_LIMIT * 1.5f, BLDC_CURRENT_FULL_SCALE * 0.9f)

/* Limits a stored or received configuration cannot exceed */
#define HW_LIM_CURRENT     -BLDC_CURRENT_LIMIT, BLDC_CURRENT_LIMIT
#define HW_LIM_CURRENT_IN  -BLDC_CURRENT_LIMIT, BLDC_CURRENT_LIMIT
#define HW_LIM_CURRENT_ABS 0.0f, BLDC_CURRENT_FAULT
#define HW_LIM_VIN                                                                                 \
	((float)DT_PROP(BLDC_MOTOR_NODE, min_voltage_millivolts) * 1e-3f),                         \
		((float)DT_PROP(BLDC_MOTOR_NODE, max_voltage_millivolts) * 1e-3f)
#define HW_LIM_ERPM     -200e3f, 200e3f
#define HW_LIM_DUTY_MIN 0.0f, 0.1f
#define HW_LIM_DUTY_MAX 0.0f, 0.95f
#define HW_LIM_TEMP_FET -40.0f, 110.0f
/* TIM1 has a 16-bit reload register, at 240 MHz this needs at least 3.7 kHz */
#define HW_LIM_FOC_CTRL_LOOP_FREQ 4000.0f, 30000.0f

/* Defaults of the motor configuration */
#define MCCONF_DEFAULT_MOTOR_TYPE      MOTOR_TYPE_FOC
#define MCCONF_FOC_SENSOR_MODE         FOC_SENSOR_MODE_SENSORLESS
#define MCCONF_L_CURRENT_MAX           BLDC_CURRENT_LIMIT
#define MCCONF_L_CURRENT_MIN           -BLDC_CURRENT_LIMIT
#define MCCONF_L_IN_CURRENT_MAX        BLDC_CURRENT_LIMIT
#define MCCONF_L_IN_CURRENT_MIN        (BLDC_CURRENT_LIMIT * -0.5f)
#define MCCONF_L_MAX_ABS_CURRENT       BLDC_CURRENT_FAULT
#define MCCONF_L_MIN_VOLTAGE           ((float)DT_PROP(BLDC_MOTOR_NODE, min_voltage_millivolts) * 1e-3f)
#define MCCONF_L_MAX_VOLTAGE           ((float)DT_PROP(BLDC_MOTOR_NODE, max_voltage_millivolts) * 1e-3f)
#define MCCONF_L_LIM_TEMP_FET_START    80.0f
#define MCCONF_L_LIM_TEMP_FET_END      100.0f
#define MCCONF_M_MOTOR_TEMP_SENS_TYPE  TEMP_SENSOR_DISABLED

/* Defaults of the application configuration */
#define APPCONF_APP_TO_USE APP_NONE
#define APPCONF_IMU_TYPE   IMU_TYPE_OFF

/* Functions */
uint8_t hw_id_from_uuid(void);
void hw_gate_enable(void);
void hw_gate_disable(void);
bool hw_drv_fault(void);
void hw_reset_drv_faults(void);

#endif /* HW_ASR_H7_H_ */
