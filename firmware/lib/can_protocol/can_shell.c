/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shell commands for the CAN interface: "canbus <command>".
 */

#include "can_module.h"

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/shell/shell.h>

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	static const char *const states[] = {
		[CAN_STATE_ERROR_ACTIVE] = "ok",
		[CAN_STATE_ERROR_WARNING] = "errors (warning)",
		[CAN_STATE_ERROR_PASSIVE] = "errors (passive), no other node or wrong bitrate?",
		[CAN_STATE_BUS_OFF] = "bus off",
		[CAN_STATE_STOPPED] = "stopped",
	};
	struct can_bus_err_cnt errors;
	enum can_state state;
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = can_get_state(DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus)), &state, &errors);
	if (ret < 0) {
		shell_error(sh, "Reading the state failed: %d", ret);
		return ret;
	}

	shell_print(sh, "ID       : %u", can_protocol_get_id());
	shell_print(sh, "Bitrate  : %u kbit/s", can_protocol_get_bitrate() / 1000U);
	shell_print(sh, "Bus      : %s", states[state]);
	shell_print(sh, "Errors   : %u sending, %u receiving", errors.tx_err_cnt,
		    errors.rx_err_cnt);
	shell_print(sh, "Protocol : version %u, modules:", CAN_PROTOCOL_VERSION);
	for (int i = 0; i < CAN_MODULE_COUNT; i++) {
		STRUCT_SECTION_FOREACH(can_module, module) {
			if (module->number == i) {
				shell_print(sh, "  %u %s", module->number, module->name);
			}
		}
	}

	return 0;
}

static int cmd_id(const struct shell *sh, size_t argc, char **argv)
{
	unsigned long id;
	int ret = 0;

	if (argc == 1) {
		shell_print(sh, "ID %u", can_protocol_get_id());
		return 0;
	}

	id = shell_strtoul(argv[1], 10, &ret);
	if (ret < 0 || id >= CAN_ID_ALL) {
		shell_error(sh, "The ID has to be 0 to 254");
		return -EINVAL;
	}

	ret = can_protocol_set_id((uint8_t)id);
	if (ret < 0) {
		shell_error(sh, "Changing the ID failed: %d", ret);
		return ret;
	}

	shell_print(sh, "ID %lu stored", id);
	return 0;
}

static int cmd_bitrate(const struct shell *sh, size_t argc, char **argv)
{
	unsigned long kbits;
	int ret = 0;

	if (argc == 1) {
		shell_print(sh, "%u kbit/s", can_protocol_get_bitrate() / 1000U);
		return 0;
	}

	kbits = shell_strtoul(argv[1], 10, &ret);
	if (ret == 0) {
		ret = (kbits <= 1000UL) ? can_protocol_set_bitrate((uint32_t)kbits * 1000U, 0U)
					: -EINVAL;
	}
	if (ret == -EINVAL) {
		shell_error(sh, "The bitrate has to be 10, 20, 50, 75, 100, 125, 250, 500 or 1000");
		return ret;
	}
	if (ret < 0) {
		shell_error(sh, "Changing the bitrate failed: %d", ret);
		return ret;
	}

	shell_print(sh, "%lu kbit/s stored", kbits);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(canbus_commands,
	SHELL_CMD_ARG(bitrate, NULL, "Show or change the bitrate: bitrate [kbit/s]",
		      cmd_bitrate, 1, 1),
	SHELL_CMD_ARG(id, NULL, "Show or change the ID of this controller: id [0..254]",
		      cmd_id, 1, 1),
	SHELL_CMD_ARG(status, NULL, "Show the state of the bus and the modules",
		      cmd_status, 1, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(canbus, &canbus_commands, "CAN interface", NULL);
