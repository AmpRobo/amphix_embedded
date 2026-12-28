# SPDX-License-Identifier: Apache-2.0

add_subdirectory_ifdef(CONFIG_AMPHIX_BARO baro)
add_subdirectory_ifdef(CONFIG_AMPHIX_BLDC bldc)
add_subdirectory_ifdef(CONFIG_AMPHIX_DYNAMIXEL dynamixel)
add_subdirectory_ifdef(CONFIG_AMPHIX_ICM45686 icm45686)
add_subdirectory(led)
add_subdirectory_ifdef(CONFIG_AMPHIX_MAG mag)
