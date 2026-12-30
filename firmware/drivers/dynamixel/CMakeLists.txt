# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(
	dynamixel_packet.c
	dynamixel_bus.c
	dynamixel.c
)

zephyr_library_sources_ifdef(CONFIG_AMPHIX_DYNAMIXEL_SHELL dynamixel_shell.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_DYNAMIXEL_THREAD dynamixel_thread.c)
