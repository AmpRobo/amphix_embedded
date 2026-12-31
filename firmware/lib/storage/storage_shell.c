/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shell commands for the external flash: "storage <command>". The files can be
 * listed and read with the "fs" command of Zephyr.
 */

#include <amphix/storage.h>

#include <errno.h>

#include <zephyr/fs/fs.h>
#include <zephyr/shell/shell.h>

#include "storage_internal.h"

static void print_volume(const struct shell *sh, const char *dir, int status)
{
	struct fs_statvfs stat;

	if (status == 0) {
		status = fs_statvfs(dir, &stat);
	}
	if (status == -EAGAIN) {
		shell_print(sh, "%s: not mounted yet", dir);
	} else if (status < 0) {
		shell_error(sh, "%s: not available (%d)", dir, status);
	} else {
		shell_print(sh, "%s: %lu of %lu KiB free", dir,
			    stat.f_bfree * stat.f_frsize / 1024,
			    stat.f_blocks * stat.f_frsize / 1024);
	}
}

static int cmd_storage_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	print_volume(sh, STORAGE_CONFIG_DIR, amphix_storage_wait_ready(K_NO_WAIT));
	print_volume(sh, STORAGE_LOG_DIR, storage_log_fs_status());

#ifdef CONFIG_AMPHIX_STORAGE_LOG
	struct storage_log_status log;

	storage_log_get_status(&log);
	if (log.error < 0) {
		shell_error(sh, "Log: stopped by error %d", log.error);
	} else if (log.file != 0) {
		shell_print(sh, "Log: %s/%08u.log, %u bytes lost", STORAGE_LOG_DIR,
			    (unsigned int)log.file, (unsigned int)log.lost_bytes);
	}
#endif

	return 0;
}

static int cmd_storage_format(const struct shell *sh, size_t argc, char **argv)
{
	int ret = storage_format_config();

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (ret == -EBUSY) {
		shell_error(sh, "%s works, delete single files with \"fs rm\"",
			    STORAGE_CONFIG_DIR);
	} else if (ret < 0) {
		shell_error(sh, "Formatting failed: %d", ret);
	} else {
		shell_print(sh, "%s formatted", STORAGE_CONFIG_DIR);
	}

	return ret;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_storage,
	SHELL_CMD_ARG(status, NULL, "Show the state of the file systems", cmd_storage_status, 1,
		      0),
	SHELL_CMD_ARG(format, NULL,
		      "Format the configuration file system if it cannot be mounted",
		      cmd_storage_format, 1, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(storage, &sub_storage, "External flash commands", NULL);
