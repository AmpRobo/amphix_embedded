# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(
	FusionAhrs.c
	FusionCompass.c
	fusion_offset.c
)
