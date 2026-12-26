# SPDX-License-Identifier: GPL-3.0-or-later

if(NOT CONFIG_ASR_BLDC)
  return()
endif()

set(BLDC_DIR ${ZEPHYR_CURRENT_MODULE_DIR})

zephyr_include_directories(${BLDC_DIR}/include)

zephyr_library_named(asr_bldc)

# platform comes first: it has the replacements for the ChibiOS and StdPeriph headers
zephyr_library_include_directories(
	${BLDC_DIR}/src/platform
	${BLDC_DIR}/src
	${BLDC_DIR}/src/app
	${BLDC_DIR}/src/comm
	${BLDC_DIR}/src/config
	${BLDC_DIR}/src/driver
	${BLDC_DIR}/src/hw
	${BLDC_DIR}/src/motor
	${BLDC_DIR}/src/util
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
	${BLDC_DIR}/src/bldc_main.c
	${BLDC_DIR}/src/events.c
	${BLDC_DIR}/src/motor_hold.c
	${BLDC_DIR}/src/terminal.c
	${BLDC_DIR}/src/terminal_shell.c
	${BLDC_DIR}/src/timeout.c
	${BLDC_DIR}/src/app/app.c
	${BLDC_DIR}/src/comm/bms.c
	${BLDC_DIR}/src/comm/comm_can.c
	${BLDC_DIR}/src/config/conf_defaults.c
	${BLDC_DIR}/src/config/conf_general.c
	${BLDC_DIR}/src/config/storage.c
	${BLDC_DIR}/src/driver/ledpwm.c
	${BLDC_DIR}/src/driver/timer.c
	${BLDC_DIR}/src/hw/hw_asr_h7.c
	${BLDC_DIR}/src/motor/foc_math.c
	${BLDC_DIR}/src/motor/mc_interface.c
	${BLDC_DIR}/src/motor/mcpwm_foc.c
	${BLDC_DIR}/src/motor/motor_stubs.c
	${BLDC_DIR}/src/motor/virtual_motor.c
	${BLDC_DIR}/src/platform/can_port.c
	${BLDC_DIR}/src/platform/ch_port.c
	${BLDC_DIR}/src/util/buffer.c
	${BLDC_DIR}/src/util/crc.c
	${BLDC_DIR}/src/util/digital_filter.c
	${BLDC_DIR}/src/util/mempools.c
	${BLDC_DIR}/src/util/utils_math.c
	${BLDC_DIR}/src/util/worker.c
)

# Arithmetic on a void pointer, a GNU extension
set_source_files_properties(${BLDC_DIR}/src/comm/bms.c PROPERTIES
	COMPILE_OPTIONS -Wno-pointer-arith)

zephyr_linker_sources(NOINIT ram4.ld)
zephyr_linker_sources(ROM_SECTIONS text2.ld)
