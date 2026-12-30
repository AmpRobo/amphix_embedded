/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Interface between can_protocol.c and the modules, one file per function of the board.
 * To add a module: give it a number in amphix/can_protocol.h, define it with
 * CAN_MODULE_DEFINE() in a new file, and describe it in CAN_PROTOCOL.md.
 */

#ifndef CAN_MODULE_H_
#define CAN_MODULE_H_

#include <math.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/iterable_sections.h>
#include <zephyr/sys/util.h>

#include <amphix/can_protocol.h>

/* Returned by a command function that calls can_module_answer() later */
#define CAN_ANSWER_LATER 1

struct can_module {
	const char *name;
	uint8_t number; /* CAN_MODULE_... */

	/* Called once before the CAN interface starts. Optional. */
	void (*init)(void);

	/*
	 * Command n (0 to 15) for this controller. data always has 8 bytes, those after
	 * len are 0. Runs in the thread that receives all frames, so it must not wait: a
	 * command that takes longer is passed to a thread of the module. Optional.
	 *
	 * Returns the result for the host like can_module_answer(), -ENOSYS if there is
	 * no command n, or CAN_ANSWER_LATER.
	 */
	int (*command)(uint8_t n, const uint8_t *data, uint8_t len);

	/*
	 * Sends the requested reports with can_module_send(), bit n is report n. Bits
	 * without a report are ignored. Runs in the thread that sends all reports, so
	 * only values that are available at once are sent here.
	 */
	void (*report)(uint8_t reports);
};

#define CAN_MODULE_DEFINE(name) static const STRUCT_SECTION_ITERABLE(can_module, name)

/*
 * Sends a frame with a CAN_REPORT_... number. Only for reports requested with the report
 * function. Waits up to 5 ms while the bus is busy, so it is not for the command function.
 * Returns 0 or a negative errno if the frame was dropped.
 */
int can_module_send(uint8_t report, const uint8_t *data, uint8_t len);

/*
 * Tells the host the result of a command (CAN_CMD_...): 0 or a negative errno, which
 * is converted to a CAN_RESULT_... Exactly once for each command whose command function
 * has returned CAN_ANSWER_LATER. Does not wait.
 */
void can_module_answer(uint8_t command, int result);

/* The same with two more bytes, their meaning depends on the command */
void can_module_answer_details(uint8_t command, int result, uint8_t detail0, uint8_t detail1);

/*
 * Has the report function of a module called like after a request of the host. Does not
 * wait. The protocol is request and response, so a module only uses this for the result of
 * a command that takes many seconds.
 */
void can_module_request_reports(uint8_t module, uint8_t reports);

/* Writes value x scale as an int16, limited to its range */
static inline void can_put_scaled16(uint8_t *buf, float value, float scale)
{
	const float scaled = CLAMP(value * scale, (float)INT16_MIN, (float)INT16_MAX);

	sys_put_be16((uint16_t)(int16_t)lroundf(scaled), buf);
}

/* Writes value x scale as an int32 */
static inline void can_put_scaled32(uint8_t *buf, float value, float scale)
{
	sys_put_be32((uint32_t)lroundf(value * scale), buf);
}

/* Milliseconds since a k_uptime_get() value, for the age of a report */
static inline uint16_t can_age_ms(int64_t timestamp_ms)
{
	return (uint16_t)CLAMP(k_uptime_get() - timestamp_ms, 0, CAN_AGE_NO_DATA - 1);
}

/* can_protocol.c, for the shell commands */
uint8_t can_protocol_get_id(void);
/* 0 to 254. Takes effect immediately and is stored. Returns 0 or a negative errno. */
int can_protocol_set_id(uint8_t id);
uint32_t can_protocol_get_bitrate(void);
/* Stops the communication for pause_ms, then changes the bitrate and stores it */
int can_protocol_set_bitrate(uint32_t bitrate, uint32_t pause_ms);

#endif /* CAN_MODULE_H_ */
