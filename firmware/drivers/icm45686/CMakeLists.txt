# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(icm45686.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_ICM45686_THREAD icm45686_thread.c)
