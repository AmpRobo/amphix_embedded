/* SPDX-License-Identifier: GPL-3.0-or-later */
/* ChibiOS HAL subset used by the BLDC sources: GPIO pads and the CAN driver. */

#ifndef BLDC_PORT_HAL_H_
#define BLDC_PORT_HAL_H_

#include "ch.h"
#include "stm32f4xx_conf.h"

/* PAL */
#define palReadPad(port, pad)  (((port)->IDR >> (pad)) & 1U)
#define palSetPad(port, pad)   ((port)->BSRR = 1UL << (pad))
#define palClearPad(port, pad) ((port)->BSRR = 1UL << ((pad) + 16U))

/*
 * CAN. The bxCAN register values of the original driver are kept, so that
 * comm_can.c stays as it is. canStart() turns them into a bitrate.
 */
#define BLDC_CAN_BXCAN_CLOCK 42000000U

#define CAN_MCR_ABOM 0U
#define CAN_MCR_AWUM 0U
#define CAN_MCR_TXFP 0U

#define CAN_BTR_BRP(n) ((uint32_t)(n))
#define CAN_BTR_TS1(n) ((uint32_t)(n) << 16)
#define CAN_BTR_TS2(n) ((uint32_t)(n) << 20)
#define CAN_BTR_SJW(n) ((uint32_t)(n) << 24)

#define CAN_IDE_STD     0U
#define CAN_IDE_EXT     1U
#define CAN_RTR_DATA    0U
#define CAN_RTR_REMOTE  1U
#define CAN_ANY_MAILBOX 0U

typedef struct {
	uint8_t DLC;
	uint8_t RTR;
	uint8_t IDE;
	union {
		uint32_t SID;
		uint32_t EID;
	};
	union {
		uint8_t data8[8];
		uint16_t data16[4];
		uint32_t data32[2];
	};
} CANTxFrame;

typedef CANTxFrame CANRxFrame;

typedef struct {
	uint32_t mcr;
	uint32_t btr;
} CANConfig;

typedef struct {
	event_source_t rxfull_event;
	bool initialized;
	bool started;
} CANDriver;

extern CANDriver CAND1;
extern CANDriver CAND2;

void canStart(CANDriver *drv, const CANConfig *config);
void canStop(CANDriver *drv);
msg_t canTransmit(CANDriver *drv, uint32_t mailbox, const CANTxFrame *frame, systime_t timeout);
msg_t canReceive(CANDriver *drv, uint32_t mailbox, CANRxFrame *frame, systime_t timeout);

/* The CAN pins are configured from devicetree. */
#define PAL_MODE_ALTERNATE(af)  0U
#define PAL_STM32_OTYPE_PUSHPULL 0U
#define PAL_STM32_OSPEED_MID1    0U
#define palSetPadMode(port, pad, mode) ((void)0)

#endif /* BLDC_PORT_HAL_H_ */
