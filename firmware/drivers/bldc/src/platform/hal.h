/* SPDX-License-Identifier: GPL-3.0-or-later */
/* ChibiOS HAL subset used by the BLDC sources: GPIO pads. */

#ifndef BLDC_PORT_HAL_H_
#define BLDC_PORT_HAL_H_

#include "ch.h"
#include "stm32f4xx_conf.h"

/* PAL */
#define palReadPad(port, pad)  (((port)->IDR >> (pad)) & 1U)
#define palSetPad(port, pad)   ((port)->BSRR = 1UL << (pad))
#define palClearPad(port, pad) ((port)->BSRR = 1UL << ((pad) + 16U))

#endif /* BLDC_PORT_HAL_H_ */
