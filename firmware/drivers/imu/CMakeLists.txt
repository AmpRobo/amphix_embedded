# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(imu.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_IMU_THREAD imu_thread.c)
