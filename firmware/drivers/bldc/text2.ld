/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Functions with .text2, they are not time critical. */
SECTION_PROLOGUE(bldc_text2,,)
{
	*(.text2)
	*(".text2.*")
} GROUP_LINK_IN(ROMABLE_REGION)
