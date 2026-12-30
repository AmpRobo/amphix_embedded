/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Environment module of the CAN protocol: barometer and magnetometer.
 */

#include "can_module.h"

#include <amphix/bmp581.h>
#include <amphix/mmc5983ma.h>

#define SCALE_PRESSURE    100.0f  /* Pa */
#define SCALE_TEMPERATURE 100.0f  /* deg C */
#define SCALE_FIELD       4000.0f /* gauss, up to 8.19 G */

static void send_baro(void)
{
	struct amphix_bmp581_sample baro = {0};
	uint16_t age = CAN_AGE_NO_DATA;
	uint8_t buf[8];

	if (amphix_bmp581_get_latest(&baro) == 0) {
		age = can_age_ms(baro.timestamp_ms);
	}

	can_put_scaled32(&buf[0], baro.pressure_pa, SCALE_PRESSURE);
	can_put_scaled16(&buf[4], baro.temperature_c, SCALE_TEMPERATURE);
	sys_put_be16(age, &buf[6]);

	(void)can_module_send(CAN_REPORT_BARO, buf, sizeof(buf));
}

static void send_mag(void)
{
	struct amphix_mmc5983ma_sample mag = {0};
	uint16_t age = CAN_AGE_NO_DATA;
	uint8_t buf[8];

	if (amphix_mmc5983ma_get_latest(&mag) == 0) {
		age = can_age_ms(mag.timestamp_ms);
	}

	for (int i = 0; i < 3; i++) {
		can_put_scaled16(&buf[2 * i], mag.field_gauss[i], SCALE_FIELD);
	}
	sys_put_be16(age, &buf[6]);

	(void)can_module_send(CAN_REPORT_MAG, buf, sizeof(buf));
}

static void env_report(uint8_t reports)
{
	if ((reports & BIT(0)) != 0U) {
		send_baro();
	}
	if ((reports & BIT(1)) != 0U) {
		send_mag();
	}
}

CAN_MODULE_DEFINE(env_module) = {
	.name = "env",
	.number = CAN_MODULE_ENV,
	.report = env_report,
};
