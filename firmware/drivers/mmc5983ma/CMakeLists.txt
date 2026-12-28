# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(
	mmc5983ma.c
	mmc5983ma_sensor.c
)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_MMC5983MA_THREAD mmc5983ma_thread.c)
