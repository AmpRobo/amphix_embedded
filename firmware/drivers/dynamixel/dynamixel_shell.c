/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shell commands to test the servo on the bench: "dxl <command>".
 */

#include <amphix/dynamixel.h>

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/shell/shell.h>

#define DXL_COUNTS_PER_TURN 4096

static int dxl_error(const struct shell *sh, const char *what, int ret)
{
	if (ret == -ETIMEDOUT) {
		shell_error(sh, "%s failed: no answer from the servo", what);
	} else {
		shell_error(sh, "%s failed: %d", what, ret);
	}

	return ret;
}

static int dxl_check_ready(const struct shell *sh)
{
	if (amphix_dynamixel_app_is_ready()) {
		return 0;
	}

	shell_error(sh, "The servo is not set up, run \"dxl init\" first");
	return -EAGAIN;
}

/* Returns -ERANGE for a position that the servo does not accept as a goal */
static int dxl_check_limits(const struct shell *sh, long position)
{
	int32_t min_position;
	int32_t max_position;
	int ret;

	ret = amphix_dynamixel_get_position_limits(&min_position, &max_position);
	if (ret < 0) {
		return dxl_error(sh, "Reading the position limits", ret);
	}

	if (position < min_position || position > max_position) {
		shell_error(sh, "Position %ld is outside of the limits %ld to %ld", position,
			    (long)min_position, (long)max_position);
		return -ERANGE;
	}

	return 0;
}

static int cmd_dxl_init(const struct shell *sh, size_t argc, char **argv)
{
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = amphix_dynamixel_app_init();
	if (ret < 0) {
		return dxl_error(sh, "Setup", ret);
	}

	shell_print(sh, "Servo ready");
	return 0;
}

static int cmd_dxl_ping(const struct shell *sh, size_t argc, char **argv)
{
	uint16_t model_number;
	uint8_t firmware_version;
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = amphix_dynamixel_ping(&model_number, &firmware_version);
	if (ret < 0) {
		return dxl_error(sh, "Ping", ret);
	}

	shell_print(sh, "Model %u, firmware %u", model_number, firmware_version);
	return 0;
}

/*
 * The servo keeps its last goal position while the torque is off, and could move
 * there when the torque is switched on. Make the current position the goal.
 */
static int dxl_hold_position(const struct shell *sh)
{
	int32_t position;
	int ret;

	ret = amphix_dynamixel_get_present_position(&position);
	if (ret < 0) {
		return dxl_error(sh, "Reading the position", ret);
	}

	/*
	 * Without torque the servo counts several turns. It goes back to the
	 * position within one turn when the torque is switched on.
	 */
	position %= DXL_COUNTS_PER_TURN;
	if (position < 0) {
		position += DXL_COUNTS_PER_TURN;
	}

	ret = dxl_check_limits(sh, position);
	if (ret < 0) {
		return ret;
	}

	ret = amphix_dynamixel_set_goal_position(position);
	if (ret < 0) {
		return dxl_error(sh, "Setting the goal position", ret);
	}

	return 0;
}

static int cmd_dxl_torque(const struct shell *sh, size_t argc, char **argv)
{
	bool enable;
	int ret = 0;

	ARG_UNUSED(argc);

	enable = shell_strtobool(argv[1], 10, &ret);
	if (ret < 0) {
		shell_error(sh, "Expected \"on\" or \"off\"");
		return ret;
	}

	/* Switching off is always allowed */
	if (enable) {
		ret = dxl_check_ready(sh);
		if (ret == 0) {
			ret = dxl_hold_position(sh);
		}
		if (ret < 0) {
			shell_error(sh, "The torque was not switched on");
			return ret;
		}
	}

	ret = amphix_dynamixel_set_torque(enable);
	if (ret < 0) {
		return dxl_error(sh, "Setting the torque", ret);
	}

	shell_print(sh, "Torque %s", enable ? "on" : "off");
	return 0;
}

static int cmd_dxl_position(const struct shell *sh, size_t argc, char **argv)
{
	int32_t position;
	long goal;
	int ret = 0;

	if (argc == 1) {
		ret = amphix_dynamixel_get_present_position(&position);
		if (ret < 0) {
			return dxl_error(sh, "Reading the position", ret);
		}
		shell_print(sh, "Position %ld", (long)position);
		return 0;
	}

	goal = shell_strtol(argv[1], 10, &ret);
	if (ret < 0) {
		shell_error(sh, "\"%s\" is not a valid position", argv[1]);
		return ret;
	}

	ret = dxl_check_ready(sh);
	if (ret == 0) {
		ret = dxl_check_limits(sh, goal);
	}
	if (ret < 0) {
		return ret;
	}

	ret = amphix_dynamixel_set_goal_position((int32_t)goal);
	if (ret < 0) {
		return dxl_error(sh, "Setting the goal position", ret);
	}

	shell_print(sh, "Goal position %ld, the servo only moves with the torque on", goal);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(dxl_commands,
	SHELL_CMD_ARG(init, NULL, "Set up the servo again, if it was powered up late",
		      cmd_dxl_init, 1, 0),
	SHELL_CMD_ARG(ping, NULL, "Show the model number and firmware version",
		      cmd_dxl_ping, 1, 0),
	SHELL_CMD_ARG(position, NULL,
		      "Show the position, or move to a position: position [0..4095]",
		      cmd_dxl_position, 1, 1),
	SHELL_CMD_ARG(torque, NULL,
		      "Hold the current position, or release the servo: torque <on|off>",
		      cmd_dxl_torque, 2, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(dxl, &dxl_commands, "Dynamixel servo", NULL);
