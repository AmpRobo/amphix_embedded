# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(
	mag.c
	mmc5983ma.c
)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_MAG_THREAD mag_thread.c)
