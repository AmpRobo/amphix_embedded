/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Servo module of the CAN protocol, for up to 8 Dynamixel servos on RS-485.
 *
 * An access to the servos takes many milliseconds. So the functions called by
 * can_protocol.c only store what was requested, and a thread executes it.
 */

#include "can_module.h"

#include <errno.h>
#include <stdbool.h>

#include <zephyr/logging/log.h>

#include <amphix/dynamixel.h>

LOG_MODULE_DECLARE(can_protocol, CONFIG_AMPHIX_CAN_PROTOCOL_LOG_LEVEL);

#define SERVO_STACK 2048

#define SERVO_MAX AMPHIX_DYNAMIXEL_MAX_SERVOS

/* A servo that does not answer blocks every access for 20 ms or more */
#define SERVO_RETRY_MS 1000

/*
 * What a command does with a servo. A step waits until the earlier ones in this list are
 * done for the same servo.
 */
enum servo_step {
	STEP_TORQUE_OFF,
	STEP_INIT,
	STEP_TORQUE_ON,
	STEP_MOVE,
	STEP_COUNT,
};

/* A command that has not been answered yet. Bit n of the masks is servo n. */
struct servo_command {
	uint8_t command; /* CAN_CMD_SERVO_... */
	uint8_t number;  /* First data byte */
	uint8_t waiting; /* Servos that are not done, 0 if this entry is free */
	uint8_t failed;
	int result; /* 0 or the first error */
};

/* Each waiting step can belong to another command, and one step at a time is executed */
static struct servo_command commands[SERVO_MAX * STEP_COUNT + SERVO_MAX];

static struct servo {
	/* Protected by servo_lock */
	struct servo_command *pending[STEP_COUNT];
	/*
	 * Only the latest goal is kept, so that the servo does not lag behind when goals
	 * arrive faster than they can be sent to it
	 */
	int32_t goal;
	bool move_before_torque_on;

	/* Only used by the thread */
	struct amphix_dynamixel_state state; /* Last known state */
	int64_t read_ms;                     /* Time it was read */
	bool read_valid;
	int64_t no_answer_ms;
	bool no_answer;
	int last_result; /* Of the last command */
} servos[SERVO_MAX];

static K_MUTEX_DEFINE(servo_lock);
static K_SEM_DEFINE(servo_sem, 0, 1);

/* Servos whose report is requested */
static atomic_t servo_reports;

static K_THREAD_STACK_DEFINE(servo_stack, SERVO_STACK);
static struct k_thread servo_thread;

static uint8_t all_servos(void)
{
	return (uint8_t)BIT_MASK(amphix_dynamixel_count());
}

/* --- commands, with servo_lock -------------------------------------------- */

/* Answers the command when all of its servos are done */
static void finish_servo(struct servo_command *cmd, uint8_t servo, int ret)
{
	if (ret < 0) {
		if (cmd->failed == 0U) {
			cmd->result = ret;
		}
		cmd->failed |= BIT(servo);
	}

	cmd->waiting &= ~BIT(servo);
	if (cmd->waiting == 0U) {
		can_module_answer_details(cmd->command, cmd->result, cmd->number, cmd->failed);
	}
}

/* For a step that is not executed because of a later command */
static void cancel_step(uint8_t servo, enum servo_step step)
{
	struct servo_command *const cmd = servos[servo].pending[step];

	if (cmd != NULL) {
		servos[servo].pending[step] = NULL;
		finish_servo(cmd, servo, -ECANCELED);
	}
}

static struct servo_command *new_command(void)
{
	for (size_t i = 0U; i < ARRAY_SIZE(commands); i++) {
		if (commands[i].waiting == 0U) {
			return &commands[i];
		}
	}

	__ASSERT(false, "more commands than steps");
	return &commands[0];
}

/* --- thread ---------------------------------------------------------------- */

/* Keeps track of the servos that do not answer, after each access */
static void note_answer(uint8_t servo, int ret)
{
	if (ret == -ETIMEDOUT) {
		servos[servo].no_answer = true;
		servos[servo].no_answer_ms = k_uptime_get();
	} else if (ret == 0) {
		servos[servo].no_answer = false;
	}
}

static bool wait_for_retry(uint8_t servo)
{
	return servos[servo].no_answer &&
	       (k_uptime_get() - servos[servo].no_answer_ms < SERVO_RETRY_MS);
}

static void read_states(uint8_t mask, int results[])
{
	struct amphix_dynamixel_state states[SERVO_MAX];

	amphix_dynamixel_get_states(mask, states, results);

	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		if ((mask & BIT(i)) == 0U) {
			continue;
		}
		note_answer(i, results[i]);
		if (results[i] == 0) {
			servos[i].state = states[i];
			servos[i].read_ms = k_uptime_get();
			servos[i].read_valid = true;
		}
	}
}

/* Sets held if the torque was off, so that the current position is the new goal */
static int torque_on(uint8_t servo, bool *held)
{
	int results[SERVO_MAX];
	int ret;

	if (!amphix_dynamixel_app_is_ready(servo)) {
		return -EAGAIN;
	}

	read_states(BIT(servo), results);
	if (results[servo] < 0 || servos[servo].state.torque) {
		/* A repeated command must not stop a movement */
		return results[servo];
	}

	*held = true;
	ret = amphix_dynamixel_app_hold(servo);
	note_answer(servo, ret);
	if (ret == 0) {
		servos[servo].state.torque = true;
	}

	return ret;
}

static void move(uint8_t mask, const int32_t goals[], int results[])
{
	uint8_t access = 0U;

	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		if ((mask & BIT(i)) == 0U) {
			continue;
		}
		if (wait_for_retry(i)) {
			results[i] = -ETIMEDOUT;
		} else {
			access |= BIT(i);
		}
	}

	amphix_dynamixel_app_move_together(access, goals, results);

	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		if ((access & BIT(i)) != 0U) {
			note_answer(i, results[i]);
		}
	}
}

/* Executes a step for those servos in the mask that wait for it. Returns false if none do. */
static bool execute_step(enum servo_step step, uint8_t mask)
{
	static const char *const names[STEP_COUNT] = {
		[STEP_TORQUE_OFF] = "torque off",
		[STEP_INIT] = "setup",
		[STEP_TORQUE_ON] = "torque on",
		[STEP_MOVE] = "position",
	};
	struct servo_command *cmds[SERVO_MAX];
	struct servo_command *moves[SERVO_MAX] = {0};
	int32_t goals[SERVO_MAX];
	int results[SERVO_MAX] = {0};
	bool held[SERVO_MAX] = {0};

	k_mutex_lock(&servo_lock, K_FOREVER);
	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		struct servo *const s = &servos[i];
		bool ready = s->pending[step] != NULL;

		for (int earlier = 0; earlier < (int)step; earlier++) {
			ready = ready && s->pending[earlier] == NULL;
		}
		if (!ready) {
			mask &= ~BIT(i);
		}
		if ((mask & BIT(i)) == 0U) {
			continue;
		}

		cmds[i] = s->pending[step];
		s->pending[step] = NULL;
		goals[i] = s->goal;
		if (step == STEP_TORQUE_ON && s->move_before_torque_on) {
			moves[i] = s->pending[STEP_MOVE];
			s->pending[STEP_MOVE] = NULL;
		}
	}
	k_mutex_unlock(&servo_lock);

	if (mask == 0U) {
		return false;
	}

	if (step == STEP_TORQUE_OFF) {
		amphix_dynamixel_torque_off(mask, results);
	} else if (step == STEP_MOVE) {
		move(mask, goals, results);
	}
	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		if ((mask & BIT(i)) == 0U) {
			continue;
		}
		if (step == STEP_INIT) {
			results[i] = amphix_dynamixel_app_init(i);
			note_answer(i, results[i]);
		} else if (step == STEP_TORQUE_ON) {
			results[i] = torque_on(i, &held[i]);
		} else if (step == STEP_TORQUE_OFF) {
			note_answer(i, results[i]);
			if (results[i] == 0) {
				servos[i].state.torque = false;
			}
		}

		/* Commands can be repeated many times per second, so only log changes */
		if (results[i] < 0 && results[i] != servos[i].last_result) {
			LOG_WRN("Servo %u %s failed: %d", i, names[step], results[i]);
		}
		servos[i].last_result = results[i];
	}

	k_mutex_lock(&servo_lock, K_FOREVER);
	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		struct servo *const s = &servos[i];

		if ((mask & BIT(i)) == 0U) {
			continue;
		}
		if (moves[i] != NULL) {
			if (held[i] || s->pending[STEP_MOVE] != NULL ||
			    s->pending[STEP_TORQUE_OFF] != NULL) {
				finish_servo(moves[i], i, -ECANCELED);
			} else {
				s->pending[STEP_MOVE] = moves[i];
				s->move_before_torque_on = false;
			}
		}
		finish_servo(cmds[i], i, results[i]);
	}
	k_mutex_unlock(&servo_lock);

	return true;
}

static void send_reports(void)
{
	const uint8_t reports = (uint8_t)atomic_clear(&servo_reports) & all_servos();
	int results[SERVO_MAX];
	uint8_t access = 0U;

	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		if ((reports & BIT(i)) != 0U && amphix_dynamixel_app_is_ready(i) &&
		    !wait_for_retry(i)) {
			access |= BIT(i);
		}
	}
	read_states(access, results);

	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		const struct servo *const s = &servos[i];
		uint8_t flags = 0U;
		uint8_t buf[8];

		if ((reports & BIT(i)) == 0U) {
			continue;
		}

		if (amphix_dynamixel_app_is_ready(i)) {
			flags |= CAN_SERVO_READY;
		}
		if (s->state.torque) {
			flags |= CAN_SERVO_TORQUE;
		}
		if (s->last_result < 0) {
			flags |= CAN_SERVO_FAILED;
		}

		sys_put_be32((uint32_t)s->state.position, &buf[0]);
		buf[4] = flags;
		buf[5] = s->state.hardware_error;
		sys_put_be16(s->read_valid ? can_age_ms(s->read_ms) : CAN_AGE_NO_DATA, &buf[6]);

		(void)can_module_send(CAN_REPORT_SERVO(i), buf, sizeof(buf));
	}
}

static void servo_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		(void)k_sem_take(&servo_sem, K_FOREVER);

		(void)execute_step(STEP_TORQUE_OFF, all_servos());

		for (enum servo_step step = STEP_INIT; step <= STEP_TORQUE_ON; step++) {
			for (uint8_t i = 0U; i < SERVO_MAX; i++) {
				/* Switching off does not wait for the other servos */
				if (execute_step(step, BIT(i))) {
					(void)execute_step(STEP_TORQUE_OFF, all_servos());
				}
			}
		}

		/* All at once, so that the servos start at the same time */
		(void)execute_step(STEP_MOVE, all_servos());

		send_reports();
	}
}

static void servo_init(void)
{
	k_thread_create(&servo_thread, servo_stack, K_THREAD_STACK_SIZEOF(servo_stack),
			servo_thread_entry, NULL, NULL, NULL,
			CONFIG_AMPHIX_CAN_PROTOCOL_SERVO_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&servo_thread, "can_servo");
}

/* --- called by can_protocol.c ---------------------------------------------- */

/* goals are only used for STEP_MOVE */
static void request_step(uint8_t command, uint8_t number, enum servo_step step, uint8_t mask,
			 const int32_t goals[])
{
	struct servo_command *cmd;

	/* Only held for a short time, never during an access to the servos */
	k_mutex_lock(&servo_lock, K_FOREVER);

	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		struct servo *const s = &servos[i];

		if ((mask & BIT(i)) == 0U) {
			continue;
		}
		if (step == STEP_TORQUE_OFF) {
			cancel_step(i, STEP_TORQUE_ON);
			cancel_step(i, STEP_MOVE);
		} else if (step == STEP_TORQUE_ON) {
			/* Of repeated commands only the first switches the torque on */
			if (s->pending[STEP_TORQUE_ON] == NULL) {
				s->move_before_torque_on = s->pending[STEP_MOVE] != NULL;
			}
		} else if (step == STEP_MOVE) {
			s->goal = goals[i];
			s->move_before_torque_on = false;
		}
		cancel_step(i, step);
	}

	cmd = new_command();
	*cmd = (struct servo_command){.command = command, .number = number, .waiting = mask};
	for (uint8_t i = 0U; i < SERVO_MAX; i++) {
		if ((mask & BIT(i)) != 0U) {
			servos[i].pending[step] = cmd;
		}
	}

	k_mutex_unlock(&servo_lock);

	k_sem_give(&servo_sem);
}

/* Servos that a servo number addresses, 0 if there is no such servo */
static uint8_t get_mask(uint8_t number)
{
	if (number == CAN_SERVO_ALL) {
		return all_servos();
	}

	return (number < amphix_dynamixel_count()) ? BIT(number) : 0U;
}

static int servo_command(uint8_t n, const uint8_t *data, uint8_t len)
{
	const uint8_t command = CAN_CMD(CAN_MODULE_SERVO, n);
	const uint8_t number = data[0];
	int32_t goals[SERVO_MAX] = {0};
	enum servo_step step;
	uint8_t mask = 0U;

	switch (command) {
	case CAN_CMD_SERVO_TORQUE:
		step = (data[1] == 0U) ? STEP_TORQUE_OFF : STEP_TORQUE_ON;
		if (len >= 2U && data[1] <= 1U) {
			mask = get_mask(number);
		}
		break;

	case CAN_CMD_SERVO_POSITION:
		step = STEP_MOVE;
		if (len >= 5U) {
			mask = get_mask(number);
		}
		for (uint8_t i = 0U; i < SERVO_MAX; i++) {
			goals[i] = (int32_t)sys_get_be32(&data[1]);
		}
		break;

	case CAN_CMD_SERVO_INIT:
		step = STEP_INIT;
		if (len >= 1U) {
			mask = get_mask(number);
		}
		break;

	case CAN_CMD_SERVO_POSITIONS:
		step = STEP_MOVE;
		if (len < 1U + 2U * CAN_SERVO_POSITIONS_COUNT) {
			break;
		}
		for (uint8_t i = 0U; i < CAN_SERVO_POSITIONS_COUNT; i++) {
			const uint16_t goal = sys_get_be16(&data[1U + 2U * i]);

			if (goal == CAN_SERVO_POSITION_NONE) {
				continue;
			}
			if (number + i >= amphix_dynamixel_count()) {
				mask = 0U;
				break;
			}
			mask |= BIT(number + i);
			goals[number + i] = goal;
		}
		break;

	default:
		return -ENOSYS;
	}

	if (mask == 0U) {
		can_module_answer_details(command, -EINVAL, number, 0U);
	} else {
		request_step(command, number, step, mask, goals);
	}

	return CAN_ANSWER_LATER;
}

static void servo_report(uint8_t reports)
{
	(void)atomic_or(&servo_reports, reports);
	k_sem_give(&servo_sem);
}

CAN_MODULE_DEFINE(servo_module) = {
	.name = "servo",
	.number = CAN_MODULE_SERVO,
	.init = servo_init,
	.command = servo_command,
	.report = servo_report,
};
