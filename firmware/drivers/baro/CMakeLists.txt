# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(baro.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_BARO_THREAD baro_thread.c)
