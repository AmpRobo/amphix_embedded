# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(
	storage.c
	storage_config.c
)

zephyr_library_sources_ifdef(CONFIG_AMPHIX_STORAGE_LOG storage_log.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_STORAGE_SHELL storage_shell.c)
