# SPDX-License-Identifier: GPL-3.0-or-later

zephyr_library_named(amphix_bldc)

# platform comes first: it has the replacements for the ChibiOS and StdPeriph headers
zephyr_library_include_directories(
	src/platform
	src
	src/app
	src/comm
	src/config
	src/driver
	src/hw
	src/motor
	src/util
)

zephyr_library_compile_definitions(
	_GNU_SOURCE
	HW_HEADER="hw_asr_h7.h"
	HW_SOURCE="hw_asr_h7.c"
)

# The FOC code relies on them for speed.
zephyr_library_compile_options(
	-O2
	-fno-math-errno
	-fsingle-precision-constant
)

zephyr_library_sources(
	src/bldc_main.c
	src/events.c
	src/motor_hold.c
	src/terminal.c
	src/terminal_shell.c
	src/timeout.c
	src/app/app.c
	src/comm/bms.c
	src/comm/comm_can.c
	src/config/conf_defaults.c
	src/config/conf_general.c
	src/config/storage.c
	src/driver/ledpwm.c
	src/driver/timer.c
	src/hw/hw_asr_h7.c
	src/motor/foc_math.c
	src/motor/mc_interface.c
	src/motor/mcpwm_foc.c
	src/motor/motor_stubs.c
	src/motor/virtual_motor.c
	src/platform/can_port.c
	src/platform/ch_port.c
	src/util/buffer.c
	src/util/crc.c
	src/util/digital_filter.c
	src/util/mempools.c
	src/util/utils_math.c
	src/util/worker.c
)

# Arithmetic on a void pointer, a GNU extension
set_source_files_properties(src/comm/bms.c PROPERTIES
	COMPILE_OPTIONS -Wno-pointer-arith)

zephyr_linker_sources(NOINIT ram4.ld)
zephyr_linker_sources(ROM_SECTIONS text2.ld)
