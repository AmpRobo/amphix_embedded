# SPDX-License-Identifier: Apache-2.0
#
# CMake entry point of the Zephyr module, see zephyr/module.yml.

zephyr_include_directories(include)

add_subdirectory(drivers)
add_subdirectory(lib)
