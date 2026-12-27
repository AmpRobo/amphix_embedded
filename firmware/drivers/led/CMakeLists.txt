# SPDX-License-Identifier: Apache-2.0

if(NOT CONFIG_AMPHIX_USR_LED AND NOT CONFIG_AMPHIX_RGB_LED)
  return()
endif()

zephyr_library()

zephyr_library_sources_ifdef(CONFIG_AMPHIX_USR_LED usr_led.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_RGB_LED rgb_led.c)
zephyr_library_sources_ifdef(CONFIG_AMPHIX_LED_THREAD led_thread.c)
