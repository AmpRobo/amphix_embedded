# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(bmp581.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_BMP581_THREAD bmp581_thread.c)
