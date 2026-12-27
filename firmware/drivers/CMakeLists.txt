# SPDX-License-Identifier: Apache-2.0

add_subdirectory_ifdef(CONFIG_AMPHIX_BLDC bldc)
add_subdirectory_ifdef(CONFIG_AMPHIX_DYNAMIXEL dynamixel)
add_subdirectory_ifdef(CONFIG_AMPHIX_IMU imu)
add_subdirectory(led)
