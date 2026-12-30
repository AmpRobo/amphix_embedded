# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(can_protocol.c)
zephyr_library_sources_ifdef(CONFIG_SHELL can_shell.c)

# One file per module of the protocol, as far as the application uses the driver
zephyr_library_sources_ifdef(CONFIG_AMPHIX_BLDC can_motor.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_DYNAMIXEL can_servo.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_ICM45686 can_imu.c)
if(CONFIG_AMPHIX_BMP581 AND CONFIG_AMPHIX_MMC5983MA)
	zephyr_library_sources(can_env.c)
endif()

zephyr_linker_sources(ROM_SECTIONS can_modules.ld)
