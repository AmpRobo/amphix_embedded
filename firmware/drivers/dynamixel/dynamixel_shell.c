/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shell commands to test the servos on the bench: "dxl <command>".
 */

#include <amphix/dynamixel.h>

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>

static int dxl_error(const struct shell *sh, const char *what, int ret)
{
	if (ret == -ETIMEDOUT) {
		shell_error(sh, "%s failed: no answer from the servo", what);
	} else {
		shell_error(sh, "%s failed: %d", what, ret);
	}

	return ret;
}

/* Reads the servo number from an argument */
static int dxl_get_servo(const struct shell *sh, const char *arg, uint8_t *servo)
{
	unsigned long value;
	int ret = 0;

	value = shell_strtoul(arg, 10, &ret);
	if (ret < 0 || value >= amphix_dynamixel_count()) {
		shell_error(sh, "The servo number has to be 0 to %u", amphix_dynamixel_count() - 1);
		return -EINVAL;
	}

	*servo = (uint8_t)value;
	return 0;
}

static int dxl_check_ready(const struct shell *sh, uint8_t servo)
{
	if (amphix_dynamixel_app_is_ready(servo)) {
		return 0;
	}

	shell_error(sh, "Servo %u is not set up, run \"dxl init %u\" first", servo, servo);
	return -EAGAIN;
}

/* Returns -ERANGE for a position that the servo does not accept as a goal */
static int dxl_check_limits(const struct shell *sh, uint8_t servo, long position)
{
	int32_t min_position;
	int32_t max_position;
	int ret;

	ret = amphix_dynamixel_get_position_limits(servo, &min_position, &max_position);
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
	uint8_t servo;
	int ret;

	if (argc == 1) {
		shell_print(sh, "%d of %u servos ready", amphix_dynamixel_app_init_all(),
			    amphix_dynamixel_count());
		return 0;
	}

	ret = dxl_get_servo(sh, argv[1], &servo);
	if (ret < 0) {
		return ret;
	}

	ret = amphix_dynamixel_app_init(servo);
	if (ret < 0) {
		return dxl_error(sh, "Setup", ret);
	}

	shell_print(sh, "Servo %u ready", servo);
	return 0;
}

static int cmd_dxl_status(const struct shell *sh, size_t argc, char **argv)
{
	struct amphix_dynamixel_state states[AMPHIX_DYNAMIXEL_MAX_SERVOS];
	int results[AMPHIX_DYNAMIXEL_MAX_SERVOS];

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	amphix_dynamixel_get_states(BIT_MASK(amphix_dynamixel_count()), states, results);

	shell_print(sh, "Servo   ID  Position  Torque  Error  Set up");
	for (uint8_t i = 0U; i < amphix_dynamixel_count(); i++) {
		if (results[i] < 0) {
			shell_print(sh, "%5u  %3u  no answer (%d)", i, amphix_dynamixel_id(i),
				    results[i]);
			continue;
		}
		shell_print(sh, "%5u  %3u  %8ld  %6s   0x%02x  %6s", i, amphix_dynamixel_id(i),
			    (long)states[i].position, states[i].torque ? "on" : "off",
			    states[i].hardware_error,
			    amphix_dynamixel_app_is_ready(i) ? "yes" : "no");
	}

	return 0;
}

static int cmd_dxl_ping(const struct shell *sh, size_t argc, char **argv)
{
	uint16_t model_number;
	uint8_t firmware_version;
	uint8_t servo;
	int ret;

	ARG_UNUSED(argc);

	ret = dxl_get_servo(sh, argv[1], &servo);
	if (ret < 0) {
		return ret;
	}

	ret = amphix_dynamixel_ping(servo, &model_number, &firmware_version);
	if (ret < 0) {
		return dxl_error(sh, "Ping", ret);
	}

	shell_print(sh, "Model %u, firmware %u", model_number, firmware_version);
	return 0;
}

static int cmd_dxl_torque(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t servo;
	bool enable;
	int ret;

	ARG_UNUSED(argc);

	ret = dxl_get_servo(sh, argv[1], &servo);
	if (ret < 0) {
		return ret;
	}

	enable = shell_strtobool(argv[2], 10, &ret);
	if (ret < 0) {
		shell_error(sh, "Expected \"on\" or \"off\"");
		return ret;
	}

	if (enable) {
		ret = dxl_check_ready(sh, servo);
		if (ret < 0) {
			return ret;
		}
		ret = amphix_dynamixel_app_hold(servo);
	} else {
		/* Always allowed */
		ret = amphix_dynamixel_set_torque(servo, false);
	}

	if (ret == -ERANGE) {
		shell_error(sh, "The current position is outside of the position limits, "
				"the torque was not switched on");
		return ret;
	}
	if (ret < 0) {
		return dxl_error(sh, "Setting the torque", ret);
	}

	shell_print(sh, "Torque %s", enable ? "on" : "off");
	return 0;
}

static int cmd_dxl_position(const struct shell *sh, size_t argc, char **argv)
{
	int32_t position;
	uint8_t servo;
	long goal;
	int ret;

	ret = dxl_get_servo(sh, argv[1], &servo);
	if (ret < 0) {
		return ret;
	}

	if (argc == 2) {
		ret = amphix_dynamixel_get_present_position(servo, &position);
		if (ret < 0) {
			return dxl_error(sh, "Reading the position", ret);
		}
		shell_print(sh, "Position %ld", (long)position);
		return 0;
	}

	goal = shell_strtol(argv[2], 10, &ret);
	if (ret < 0) {
		shell_error(sh, "\"%s\" is not a valid position", argv[2]);
		return ret;
	}

	ret = dxl_check_ready(sh, servo);
	if (ret == 0) {
		ret = dxl_check_limits(sh, servo, goal);
	}
	if (ret < 0) {
		return ret;
	}

	ret = amphix_dynamixel_set_goal_position(servo, (int32_t)goal);
	if (ret < 0) {
		return dxl_error(sh, "Setting the goal position", ret);
	}

	shell_print(sh, "Goal position %ld, the servo only moves with the torque on", goal);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(dxl_commands,
	SHELL_CMD_ARG(init, NULL,
		      "Set up a servo again, if it was powered up late, or all: init [servo]",
		      cmd_dxl_init, 1, 1),
	SHELL_CMD_ARG(ping, NULL, "Show the model number and firmware version: ping <servo>",
		      cmd_dxl_ping, 2, 0),
	SHELL_CMD_ARG(position, NULL,
		      "Show the position, or move to a position: position <servo> [0..4095]",
		      cmd_dxl_position, 2, 1),
	SHELL_CMD_ARG(status, NULL, "Show all servos", cmd_dxl_status, 1, 0),
	SHELL_CMD_ARG(torque, NULL,
		      "Hold the current position, or release the servo: torque <servo> <on|off>",
		      cmd_dxl_torque, 3, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(dxl, &dxl_commands, "Dynamixel servos", NULL);
