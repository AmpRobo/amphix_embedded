# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)

# Custom board definition (STM32H743VIT6) lives in this project's boards/ dir.
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

list(APPEND ZEPHYR_EXTRA_MODULES
	${CMAKE_CURRENT_SOURCE_DIR}/../../modules/common
	${CMAKE_CURRENT_SOURCE_DIR}/../../modules/bldc
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(screw_controller)

target_sources(app PRIVATE src/main.c)
