/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Runs the commands of terminal.c from the Zephyr shell: "bldc <command>", and
 * "amphix <command>" for those that concern the CAN bus.
 *
 * Motor measurements take up to several minutes, so the commands run in their
 * own thread. The shell stays usable and "bldc stop" can abort them.
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>

#include "amphix/bldc.h"
#include "bldc_port.h"
#include "ch.h"
#include "mc_interface.h"
#include "motor_hold.h"
#include "terminal.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

#define PRINT_BUFFER_SIZE 256

static K_MUTEX_DEFINE(m_print_mtx);

#ifdef CONFIG_AMPHIX_BLDC_SHELL

#define EVT_COMMAND BIT(0)

/* Commands that end within this time print before the next prompt */
#define SHELL_WAIT K_MSEC(300)

/* The motor is held off with a fault, which has to be renewed before it expires */
#define STOP_PERIOD K_MSEC(10)

/* Storing a configuration needs about 1.8 KB of it */
static THD_WORKING_AREA(m_command_wa, 5000);
static thread_t *m_command_tp;
static char m_command[CONFIG_SHELL_CMD_BUFF_SIZE];
/* Shell that waits for the output, NULL while no command runs */
static const struct shell *volatile m_shell;
static atomic_t m_busy;
static K_SEM_DEFINE(m_done, 0, 1);

static THD_FUNCTION(command_thread, arg)
{
	ARG_UNUSED(arg);
	chRegSetThreadName("Terminal");

	for (;;) {
		(void)chEvtWaitAny(EVT_COMMAND);

		mc_interface_select_motor_thread(1);
		terminal_process_string(m_command);

		m_shell = NULL;
		atomic_clear(&m_busy);
		k_sem_give(&m_done);
	}
}

static int enable(const struct shell *sh)
{
	const int ret = bldc_enable();

	if (ret == 0) {
		shell_print(sh, "Motor control enabled");
	} else if (ret == -EPERM) {
		shell_error(sh, "The gate driver is locked (CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE=n)");
	} else if (ret == -EIO) {
		shell_error(sh, "Motor control is locked. %s", bldc_storage_problem());
	} else {
		shell_error(sh, "The aborted motor detection has not ended yet, try again");
	}

	return ret;
}

/*
 * The measurements only end early on a fault. Hold it until the command has
 * returned, otherwise its next step would drive the motor again.
 */
static void abort_command(const struct shell *sh)
{
	shell_print(sh, "Motor released, waiting for the command to end...");
	do {
		mc_interface_fault_stop(FAULT_CODE_USER_STOP, false, false);
	} while (atomic_get(&m_busy) && (k_sem_take(&m_done, STOP_PERIOD) != 0));
	/* The command may have been "hold" */
	(void)motor_hold_stop();
}

static int disable(const struct shell *sh)
{
	(void)bldc_disable();

	if (atomic_get(&m_busy)) {
		abort_command(sh);
	}
	shell_print(sh, "Motor control disabled");

	return 0;
}

static int stop(const struct shell *sh)
{
	(void)motor_hold_stop();

	if (!atomic_get(&m_busy)) {
		mc_interface_ignore_input_both(1000);
		mc_interface_release_motor_override_both();
		shell_print(sh, "Motor released");
		return 0;
	}

	abort_command(sh);
	shell_print(sh, "Stopped");

	return 0;
}

/* Runs a command of terminal.c, argv[0] is its name */
static int run_command(const struct shell *sh, size_t argc, char **argv)
{
	size_t len = 0;

	if (m_command_tp == NULL) {
		shell_error(sh, "The motor controller is not running");
		return -EAGAIN;
	}

	if (!atomic_cas(&m_busy, 0, 1)) {
		shell_error(sh, "Another command is running, \"bldc stop\" aborts it");
		return -EBUSY;
	}

	/* Always fits, the shell has split a line of at most this size */
	for (size_t i = 0; i < argc; i++) {
		len += snprintf(&m_command[len], sizeof(m_command) - len, "%s%s",
				(i > 0) ? " " : "", argv[i]);
	}

	k_sem_reset(&m_done);
	m_shell = sh;
	chEvtSignal(m_command_tp, EVT_COMMAND);
	(void)k_sem_take(&m_done, SHELL_WAIT);

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	m_amphix_commands,
	SHELL_CMD_ARG(can_id, NULL,
		      SHELL_HELP("Print or set the CAN ID of this controller", "[<0..254>]"),
		      run_command, 1, 1),
	SHELL_CMD_ARG(can_status, NULL,
		      SHELL_HELP("Print or set which status messages are sent periodically.\n"
				 "Bit 0 is status 1, bit 5 is status 6. 0 turns them off.",
				 "[<0..63>]"),
		      run_command, 1, 1),
	SHELL_CMD_ARG(foc_detect_apply_all_can, NULL,
		      SHELL_HELP("Detect and apply the motor settings of all controllers on the "
				 "CAN bus. The motors turn.",
				 "<max. motor power loss in W>"),
		      run_command, 2, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(amphix, &m_amphix_commands, "CAN bus commands", NULL);

static bool is_amphix_command(const char *name)
{
	for (size_t i = 0; m_amphix_commands.entry[i].syntax != NULL; i++) {
		if (strcmp(name, m_amphix_commands.entry[i].syntax) == 0) {
			return true;
		}
	}

	return false;
}

static int cmd_bldc(const struct shell *sh, size_t argc, char **argv)
{
	if (m_command_tp == NULL) {
		shell_error(sh, "The motor controller is not running");
		return -EAGAIN;
	}

	if (argc < 2) {
		shell_print(sh, "Usage: bldc <command> [arguments], see \"bldc help\"");
		return -EINVAL;
	}

	/* These also work while another command is running */
	if (strcmp(argv[1], "stop") == 0) {
		return stop(sh);
	}
	if (strcmp(argv[1], "disable") == 0) {
		return disable(sh);
	}
	if (strcmp(argv[1], "enable") == 0) {
		if (argc > 2) {
			shell_error(sh, "\"enable\" has no arguments, \"bldc hold [current]\" holds the rotor");
			return -EINVAL;
		}
		return enable(sh);
	}

	if (is_amphix_command(argv[1])) {
		shell_error(sh, "Use \"amphix %s\"", argv[1]);
		return -EINVAL;
	}

	return run_command(sh, argc - 1, &argv[1]);
}

SHELL_CMD_REGISTER(bldc, NULL, "BLDC motor controller, see \"bldc help\"", cmd_bldc);

void bldc_shell_init(void)
{
	m_command_tp = chThdCreateStatic(m_command_wa, sizeof(m_command_wa), NORMALPRIO,
					 command_thread, NULL);
}

#else

void bldc_shell_init(void)
{
}

#endif /* CONFIG_AMPHIX_BLDC_SHELL */

/* Prints one line to the shell that runs a command, otherwise to the log */
int terminal_printf(const char *format, ...)
{
	static char buffer[PRINT_BUFFER_SIZE];
	va_list args;
	int len;

	k_mutex_lock(&m_print_mtx, K_FOREVER);

	va_start(args, format);
	len = vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);

#ifdef CONFIG_AMPHIX_BLDC_SHELL
	const struct shell *sh = m_shell;

	if (sh != NULL) {
		shell_print(sh, "%s", buffer);
		k_mutex_unlock(&m_print_mtx);
		return len;
	}
#endif
	LOG_INF("%s", buffer);

	k_mutex_unlock(&m_print_mtx);

	return len;
}
