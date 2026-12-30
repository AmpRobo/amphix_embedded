/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef AMPHIX_DYNAMIXEL_H_
#define AMPHIX_DYNAMIXEL_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Servos on one RS-485 bus. They are addressed with the servo number, which is the
 * position in the devicetree property servo-ids and starts at 0. In a parameter "servos",
 * bit n is servo n, and arrays have an entry for each servo number up to the highest.
 *
 * The functions wait for the servos, from a few ms up to the reply timeout for each servo
 * that does not answer.
 */
#define AMPHIX_DYNAMIXEL_MAX_SERVOS 8

/** Number of servos in the devicetree. */
uint8_t amphix_dynamixel_count(void);

/** Dynamixel ID of a servo. */
uint8_t amphix_dynamixel_id(uint8_t servo);

/**
 * Validate that the configured Dynamixel bus device is ready.
 *
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_init(void);

/**
 * Ping a servo.
 *
 * @param model_number      Optional output for the servo model number.
 * @param firmware_version  Optional output for the firmware version.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_ping(uint8_t servo, uint16_t *model_number, uint8_t *firmware_version);

/**
 * Read the servo Operating Mode(11).
 *
 * @param mode  Output operating mode value.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_get_operating_mode(uint8_t servo, uint8_t *mode);

/**
 * Write the servo Operating Mode(11).
 *
 * @param mode  Raw operating mode value.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_set_operating_mode(uint8_t servo, uint8_t mode);

/**
 * Set the servo torque enable state.
 *
 * @param enable  True to enable torque, false to disable it.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_set_torque(uint8_t servo, bool enable);

/**
 * Read the servo Status Return Level(68).
 *
 * @param level  Output status return level.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_get_status_return_level(uint8_t servo, uint8_t *level);

/**
 * Write the servo Status Return Level(68).
 *
 * @param level  Status return level value.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_set_status_return_level(uint8_t servo, uint8_t level);

/**
 * Write the servo goal position using Dynamixel Protocol 2.0.
 *
 * @param goal_position  Raw Goal Position(116) value.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_set_goal_position(uint8_t servo, int32_t goal_position);

/**
 * Read the servo Present Position(132).
 *
 * @param position  Output current position value.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_get_present_position(uint8_t servo, int32_t *position);

/**
 * Read the servo Hardware Error Status(70).
 *
 * @param status  Output hardware error bitfield.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_get_hardware_error_status(uint8_t servo, uint8_t *status);

/**
 * Read the servo Min/Max Position Limit(52/48).
 *
 * @param min_pos  Output minimum position limit.
 * @param max_pos  Output maximum position limit.
 * @return 0 on success, negative errno otherwise.
 */
int amphix_dynamixel_get_position_limits(uint8_t servo, int32_t *min_pos, int32_t *max_pos);

struct amphix_dynamixel_state {
	int32_t position;       /**< Present Position(132) */
	uint8_t hardware_error; /**< Hardware Error Status(70), 0 without an error */
	bool torque;            /**< Torque Enable(64) */
};

/**
 * Read the state of several servos, faster than one by one.
 *
 * @param servos   Servos to read.
 * @param states   Output, only written for servos with the result 0.
 * @param results  Output for the servos in @p servos, 0 or a negative errno.
 */
void amphix_dynamixel_get_states(uint8_t servos, struct amphix_dynamixel_state states[],
				 int results[]);

/**
 * Write the goal positions of several servos, which start to move at the same time.
 * Reads them back, because the servos do not confirm it.
 *
 * @param servos          Servos to move.
 * @param goal_positions  Raw Goal Position(116) values.
 * @param results         Output for the servos in @p servos, 0 or a negative errno.
 */
void amphix_dynamixel_set_goal_positions(uint8_t servos, const int32_t goal_positions[],
					 int results[]);

/**
 * Switch the torque of several servos off at the same time, and read it back.
 *
 * @param servos   Servos to switch off.
 * @param results  Output for the servos in @p servos, 0 or a negative errno.
 */
void amphix_dynamixel_torque_off(uint8_t servos, int results[]);

/* -------------------------------------------------------------------------
 * Application-level helpers (cached bring-up state + comm-callback wrappers)
 *
 * These wrap the lower-level driver above and add readiness/range checking
 * suitable for the screw-unit application. The bring-up is normally driven by
 * the Dynamixel thread (see amphix/dynamixel_thread.h); the handlers below match
 * the amphix_comm_callbacks signatures so they can be registered directly.
 * -------------------------------------------------------------------------*/

/**
 * Run the Dynamixel bring-up sequence: ping the servo, validate the model and
 * mode, fetch position limits, and cache the current position. Updates the
 * internal state used by the handlers below.
 *
 * @return 0 on success, negative errno on failure.
 */
int amphix_dynamixel_app_init(uint8_t servo);

/**
 * Run @ref amphix_dynamixel_app_init for all servos.
 *
 * @return Number of servos that are ready.
 */
int amphix_dynamixel_app_init_all(void);

/** True after a successful @ref amphix_dynamixel_app_init. */
bool amphix_dynamixel_app_is_ready(uint8_t servo);

/**
 * Enable the torque and hold the current position. The servo keeps its last goal
 * position while the torque is off, so the current position is made the goal first.
 *
 * @return 0 on success, -EAGAIN if the servo is not ready, -ERANGE if the current
 *         position is outside of the position limits, another negative errno
 *         otherwise. The torque is only switched on after the goal was set.
 */
int amphix_dynamixel_app_hold(uint8_t servo);

/**
 * Move to a position. The servo only moves with the torque on.
 *
 * @param goal_position  Goal within the position limits of the servo.
 * @return 0 on success, -EAGAIN if the servo is not ready, -ERANGE if the goal is
 *         outside of the position limits, another negative errno otherwise.
 */
int amphix_dynamixel_app_move(uint8_t servo, int32_t goal_position);

/**
 * Move several servos, which start at the same time.
 *
 * @param servos          Servos to move.
 * @param goal_positions  Goals within the position limits of the servos.
 * @param results         Output for the servos in @p servos, with the same values as
 *                        @ref amphix_dynamixel_app_move. An error of one servo does not
 *                        stop the others.
 */
void amphix_dynamixel_app_move_together(uint8_t servos, const int32_t goal_positions[],
					int results[]);

/**
 * Comm-callback: enable/disable torque on a servo. Performs
 * readiness checks and ignores commands targeting unmapped joints.
 */
void amphix_dynamixel_app_handle_torque(uint8_t id, bool enable);

/**
 * Comm-callback: send a goal position to a servo. The goal is
 * range-checked against the cached position limits.
 */
void amphix_dynamixel_app_handle_goal_position(uint8_t id, int32_t goal_position);

/**
 * Read the present position of a servo. Performs the same
 * readiness/mapping checks as the comm-callback handlers and logs the value
 * on success. Intended for the USB control read-back path.
 *
 * @param id        Joint index, the same as the servo number.
 * @param position  Output present position; only written on success.
 * @return 0 on success, negative errno on failure.
 */
int amphix_dynamixel_app_handle_position_read(uint8_t id, int32_t *position);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_DYNAMIXEL_H_ */
