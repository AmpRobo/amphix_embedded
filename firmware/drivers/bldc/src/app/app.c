/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Application configuration and output lock. Based on app.c of the VESC firmware,
 * without the input apps (PPM, ADC, nunchuk, PAS, UART).
 */

#include "app.h"
#include "ch.h"
#include "comm_can.h"
#include "crc.h"
#include "hw.h"
#include "pwm_servo.h"
#include "servo_dec.h"
#include "shutdown.h"

static app_configuration m_appconf;
static bool m_configured;
static volatile bool m_disabled_forever;
static volatile bool m_disabled;
static volatile systime_t m_disabled_until;

const app_configuration *app_get_configuration(void)
{
	return &m_appconf;
}

void app_set_configuration(app_configuration *conf)
{
#if CAN_ENABLE
	/* The first time always, 125 kbit/s has the value of the cleared struct */
	if (!m_configured || (conf->can_baud_rate != m_appconf.can_baud_rate)) {
		comm_can_set_baud(conf->can_baud_rate, 0);
	}
#endif

	m_appconf = *conf;
	m_configured = true;
}

/* time_ms: 0 enables the output now, -1 disables it until it is enabled again */
void app_disable_output(int time_ms)
{
	chSysLock();
	m_disabled = (time_ms != 0);
	m_disabled_forever = (time_ms < 0);
	m_disabled_until = chVTGetSystemTimeX() + MS2ST(MAX(time_ms, 0));
	chSysUnlock();
}

bool app_is_output_disabled(void)
{
	bool ret;

	chSysLock();
	if (m_disabled && !m_disabled_forever &&
	    ((int32_t)(chVTGetSystemTimeX() - m_disabled_until) >= 0)) {
		m_disabled = false;
	}
	ret = m_disabled;
	chSysUnlock();

	return ret;
}

unsigned short app_calc_crc(app_configuration *conf)
{
	unsigned short crc_old;
	unsigned short crc_new;

	if (conf == NULL) {
		conf = &m_appconf;
	}

	crc_old = conf->crc;
	conf->crc = 0;
	crc_new = crc16((uint8_t *)conf, sizeof(app_configuration));
	conf->crc = crc_old;

	return crc_new;
}

float app_ppm_get_decoded_level(void)
{
	return 0.0f;
}

float app_adc_get_decoded_level(void)
{
	return 0.0f;
}

float app_adc_get_voltage(void)
{
	return 0.0f;
}

float app_adc_get_decoded_level2(void)
{
	return 0.0f;
}

float app_adc_get_voltage2(void)
{
	return 0.0f;
}

float app_nunchuk_get_decoded_y(void)
{
	return 0.0f;
}

void app_nunchuk_update_output(chuck_data *data)
{
	ARG_UNUSED(data);
}

float servodec_get_servo(int servo_num)
{
	ARG_UNUSED(servo_num);
	return 0.0f;
}

float servodec_get_last_pulse_len(int servo_num)
{
	ARG_UNUSED(servo_num);
	return 0.0f;
}

void pwm_servo_set_servo_out(float output)
{
	ARG_UNUSED(output);
}

/* The board has no power switch */
void shutdown_reset_timer(void)
{
}

bool do_shutdown(bool resample)
{
	ARG_UNUSED(resample);
	return false;
}
