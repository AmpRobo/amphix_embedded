# SPDX-License-Identifier: Apache-2.0

add_subdirectory_ifdef(CONFIG_AMPHIX_COMM comm)
add_subdirectory_ifdef(CONFIG_AMPHIX_AHRS fusion)
add_subdirectory_ifdef(CONFIG_AMPHIX_USB_INTERFACE interface)
add_subdirectory_ifdef(CONFIG_AMPHIX_CPU_MONITOR monitor)
