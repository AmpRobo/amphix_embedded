/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Motor module of the CAN protocol. The motor controller is firmware/drivers/bldc.
 */

#include "can_module.h"

#include <errno.h>
#include <stdbool.h>

#include <zephyr/logging/log.h>

#include <amphix/bldc.h>

LOG_MODULE_DECLARE(can_protocol, CONFIG_AMPHIX_CAN_PROTOCOL_LOG_LEVEL);

/* Scales of the received values */
#define SCALE_DUTY  100000.0f
#define SCALE_MILLI 1000.0f

/*
 * Commands that block: the motor detection takes 10 s or more, and the flash is written
 * after the motor was released. They run in the order they were received, and are answered
 * when they are done. Only the detection is answered at its start.
 */
struct motor_job {
	uint8_t n;
	int32_t value[2];
};

#define JOB_QUEUE_LEN 8
/* Like the thread that runs the shell commands of the motor controller */
#define JOB_PRIO      CONFIG_AMPHIX_BLDC_THREAD_PRIORITY
/* For bldc_detect(), which also stores the result (about 1.8 KB) */
#define JOB_STACK     7168

K_MSGQ_DEFINE(motor_jobs, sizeof(struct motor_job), JOB_QUEUE_LEN, 4);

static K_THREAD_STACK_DEFINE(job_stack, JOB_STACK);
static struct k_thread job_thread;

/* CAN_DETECT_... and the result in one value, so that a report cannot mix two detections */
#define DETECT_STATUS(state, result) (((state) << 8) | (uint8_t)(int8_t)(result))

static atomic_t detect_status = ATOMIC_INIT(DETECT_STATUS(CAN_DETECT_NONE, 0));

static void run_detection(float max_power_loss)
{
	const int result = bldc_detect(max_power_loss);

	LOG_INF("Motor detection result: %d", result);
	(void)atomic_set(&detect_status,
			 DETECT_STATUS(CAN_DETECT_DONE, CLAMP(result, INT8_MIN, INT8_MAX)));
	/* Without a request, so that the host does not have to poll for it */
	can_module_request_reports(CAN_MODULE_MOTOR,
				   BIT(CAN_REPORT_MOTOR_DETECT - CAN_REPORT(CAN_MODULE_MOTOR, 0)));
}

static void run_job(const struct motor_job *job)
{
	const float a = (float)job->value[0];
	const float b = (float)job->value[1];
	int ret = 0;

	switch (CAN_CMD(CAN_MODULE_MOTOR, job->n)) {
	case CAN_CMD_MOTOR_DETECT:
		run_detection(a / SCALE_MILLI);
		return;
	case CAN_CMD_MOTOR_LIMITS:
		ret = bldc_set_current_limits(a / SCALE_MILLI, b / SCALE_MILLI);
		break;
	case CAN_CMD_MOTOR_INPUT_LIMITS:
		ret = bldc_set_input_current_limits(a / SCALE_MILLI, b / SCALE_MILLI);
		break;
	case CAN_CMD_MOTOR_OPENLOOP:
		ret = bldc_set_openloop_erpm(a, b);
		break;
	case CAN_CMD_MOTOR_BATTERY_CUT:
		ret = bldc_set_battery_cut(a / SCALE_MILLI, b / SCALE_MILLI);
		break;
	case CAN_CMD_MOTOR_STORE:
		ret = bldc_store_config();
		break;
	default:
		break;
	}

	if (ret < 0) {
		LOG_WRN("Motor configuration command %u failed: %d", job->n, ret);
	}
	can_module_answer(CAN_CMD(CAN_MODULE_MOTOR, job->n), ret);
}

static void job_thread_entry(void *p1, void *p2, void *p3)
{
	struct motor_job job;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		(void)k_msgq_get(&motor_jobs, &job, K_FOREVER);
		run_job(&job);
	}
}

static void motor_init(void)
{
	k_thread_create(&job_thread, job_stack, K_THREAD_STACK_SIZEOF(job_stack),
			job_thread_entry, NULL, NULL, NULL, JOB_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&job_thread, "can_motor");
}

static bool detection_running(void)
{
	return atomic_get(&detect_status) == DETECT_STATUS(CAN_DETECT_RUNNING, 0);
}

static bool put_job(uint8_t n, const uint8_t *data)
{
	const struct motor_job job = {
		.n = n,
		.value = {(int32_t)sys_get_be32(&data[0]), (int32_t)sys_get_be32(&data[4])},
	};

	return k_msgq_put(&motor_jobs, &job, K_NO_WAIT) == 0;
}

static int add_job(uint8_t n, const uint8_t *data)
{
	/* The host would have to wait for the answer until the detection is done */
	if (detection_running() || !put_job(n, data)) {
		return -EBUSY;
	}

	return CAN_ANSWER_LATER;
}

/* Returns 0 if the detection starts. The result follows in CAN_REPORT_MOTOR_DETECT. */
static int request_detection(uint8_t n, const uint8_t *data)
{
	const atomic_val_t previous = atomic_get(&detect_status);
	struct bldc_status status;
	const int ret = bldc_get_status(&status);

	if (ret < 0) {
		return ret;
	}
	if (!status.enabled) {
		return -EPERM;
	}
	if (detection_running()) {
		return -EBUSY;
	}

	/*
	 * Not when the job starts, so that a host that requests the state now never takes
	 * the previous result for the new one
	 */
	(void)atomic_set(&detect_status, DETECT_STATUS(CAN_DETECT_RUNNING, 0));
	if (!put_job(n, data)) {
		(void)atomic_set(&detect_status, previous);
		return -EBUSY;
	}

	return 0;
}

/* The frames may be sent periodically, so only changes are logged */
static int enable_motor(bool enable)
{
	static int last_ret = -EINVAL;
	static bool last_enable;
	const int ret = enable ? bldc_enable() : bldc_disable();

	if (ret != last_ret || enable != last_enable) {
		if (ret < 0) {
			LOG_WRN("Motor control not %s: %d", enable ? "enabled" : "disabled", ret);
		} else {
			LOG_INF("Motor control %s", enable ? "enabled" : "disabled");
		}
	}
	last_ret = ret;
	last_enable = enable;

	return ret;
}

static int drive_motor(uint8_t n, float value)
{
	static int last_ret;
	int ret;

	switch (CAN_CMD(CAN_MODULE_MOTOR, n)) {
	case CAN_CMD_MOTOR_DUTY:
		ret = bldc_set_duty(value / SCALE_DUTY);
		break;
	case CAN_CMD_MOTOR_CURRENT:
		ret = bldc_set_current(value / SCALE_MILLI);
		break;
	case CAN_CMD_MOTOR_BRAKE:
		ret = bldc_set_brake_current(value / SCALE_MILLI);
		break;
	case CAN_CMD_MOTOR_SPEED:
		ret = bldc_set_erpm(value);
		break;
	case CAN_CMD_MOTOR_HANDBRAKE:
		ret = bldc_set_handbrake(value / SCALE_MILLI);
		break;
	default:
		return -ENOSYS;
	}

	if (ret < 0 && ret != last_ret) {
		LOG_WRN("Motor command %u refused: %d", n, ret);
	}
	last_ret = ret;

	return ret;
}

static int motor_command(uint8_t n, const uint8_t *data, uint8_t len)
{
	const float value = (float)(int32_t)sys_get_be32(data);

	switch (CAN_CMD(CAN_MODULE_MOTOR, n)) {
	case CAN_CMD_MOTOR_ENABLE:
		return (len >= 1U && data[0] <= 1U) ? enable_motor(data[0] == 1U) : -EINVAL;

	case CAN_CMD_MOTOR_DUTY:
	case CAN_CMD_MOTOR_CURRENT:
	case CAN_CMD_MOTOR_BRAKE:
	case CAN_CMD_MOTOR_SPEED:
	case CAN_CMD_MOTOR_HANDBRAKE:
		return (len >= 4U) ? drive_motor(n, value) : -EINVAL;

	case CAN_CMD_MOTOR_DETECT:
		return (len >= 4U && value > 0.0f) ? request_detection(n, data) : -EINVAL;

	case CAN_CMD_MOTOR_LIMITS:
	case CAN_CMD_MOTOR_INPUT_LIMITS:
	case CAN_CMD_MOTOR_OPENLOOP:
	case CAN_CMD_MOTOR_BATTERY_CUT:
		return (len == 8U) ? add_job(n, data) : -EINVAL;

	case CAN_CMD_MOTOR_STORE:
		return add_job(n, data);

	default:
		return -ENOSYS;
	}
}

static void motor_report(uint8_t reports)
{
	struct bldc_status status = {0};
	uint8_t flags = 0U;
	uint8_t buf[8];

	/* All values are 0 while the motor controller is not ready */
	if (bldc_get_status(&status) == 0) {
		flags |= CAN_MOTOR_READY;
	}

	if ((reports & BIT(0)) != 0U) {
		can_put_scaled32(&buf[0], status.erpm, 1.0f);
		can_put_scaled16(&buf[4], status.motor_current, 100.0f);
		can_put_scaled16(&buf[6], status.duty, 10000.0f);
		(void)can_module_send(CAN_REPORT_MOTOR_SPEED, buf, 8);
	}
	if ((reports & BIT(1)) != 0U) {
		if (status.enabled) {
			flags |= CAN_MOTOR_ENABLED;
		}
		if (status.running) {
			flags |= CAN_MOTOR_RUNNING;
		}
		sys_put_be32((uint32_t)status.tachometer, &buf[0]);
		can_put_scaled16(&buf[4], status.input_voltage, 100.0f);
		buf[6] = flags;
		buf[7] = (uint8_t)status.fault;
		(void)can_module_send(CAN_REPORT_MOTOR_STATE, buf, 8);
	}
	if ((reports & BIT(2)) != 0U) {
		can_put_scaled16(&buf[0], status.fet_temperature, 100.0f);
		can_put_scaled16(&buf[2], status.input_current, 100.0f);
		sys_put_be16(status.fault_count, &buf[4]);
		buf[6] = (uint8_t)status.last_fault;
		(void)can_module_send(CAN_REPORT_MOTOR_HEALTH, buf, 7);
	}
	if ((reports & BIT(3)) != 0U) {
		can_put_scaled32(&buf[0], status.amp_hours, 10000.0f);
		can_put_scaled32(&buf[4], status.amp_hours_charged, 10000.0f);
		(void)can_module_send(CAN_REPORT_MOTOR_CHARGE, buf, 8);
	}
	if ((reports & BIT(4)) != 0U) {
		can_put_scaled32(&buf[0], status.watt_hours, 10000.0f);
		can_put_scaled32(&buf[4], status.watt_hours_charged, 10000.0f);
		(void)can_module_send(CAN_REPORT_MOTOR_ENERGY, buf, 8);
	}
	if ((reports & BIT(5)) != 0U) {
		sys_put_be16((uint16_t)atomic_get(&detect_status), &buf[0]);
		(void)can_module_send(CAN_REPORT_MOTOR_DETECT, buf, 2);
	}
}

CAN_MODULE_DEFINE(motor_module) = {
	.name = "motor",
	.number = CAN_MODULE_MOTOR,
	.init = motor_init,
	.command = motor_command,
	.report = motor_report,
};
