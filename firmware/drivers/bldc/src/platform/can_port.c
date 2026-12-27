/* SPDX-License-Identifier: GPL-3.0-or-later */
/* ChibiOS CAN driver calls of comm_can.c on the Zephyr CAN API (zephyr,canbus). */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/logging/log.h>

#include "hal.h"

LOG_MODULE_DECLARE(bldc, CONFIG_AMPHIX_BLDC_LOG_LEVEL);

#define BLDC_CAN_RX_QUEUE_LEN 64

CANDriver CAND1;
CANDriver CAND2; /* Only compared with CAND1 by comm_can_init(), never started */

static const struct device *const m_can = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

K_MSGQ_DEFINE(m_can_rxq, sizeof(struct can_frame), BLDC_CAN_RX_QUEUE_LEN, 4);

static void rx_cb(const struct device *dev, struct can_frame *frame, void *user_data)
{
	CANDriver *drv = user_data;

	ARG_UNUSED(dev);

	/* A full queue drops the frame, like the hardware FIFO of the F4 */
	(void)k_msgq_put(&m_can_rxq, frame, K_NO_WAIT);
	chEvtSignalI(drv->rxfull_event.tp, drv->rxfull_event.mask);
}

/*
 * can_send() without a callback waits until the frame is acknowledged, which is
 * forever when no other node is on the bus. canTransmit() only has to wait for
 * a free mailbox, so the result of the transmission is ignored here.
 */
static void tx_cb(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(error);
	ARG_UNUSED(user_data);
}

static uint32_t btr_to_bitrate(uint32_t btr)
{
	const uint32_t brp = btr & 0x3FFU;
	const uint32_t ts1 = (btr >> 16) & 0xFU;
	const uint32_t ts2 = (btr >> 20) & 0x7U;

	return BLDC_CAN_BXCAN_CLOCK / ((brp + 1U) * (3U + ts1 + ts2));
}

void canStart(CANDriver *drv, const CANConfig *config)
{
	const struct can_filter std_filter = {.id = 0U, .mask = 0U, .flags = 0U};
	const struct can_filter ext_filter = {.id = 0U, .mask = 0U, .flags = CAN_FILTER_IDE};
	const uint32_t bitrate = btr_to_bitrate(config->btr);
	int ret;

	if (!device_is_ready(m_can)) {
		LOG_ERR("CAN device is not ready");
		return;
	}

	if (!drv->initialized) {
		const int std_id = can_add_rx_filter(m_can, rx_cb, drv, &std_filter);
		const int ext_id = can_add_rx_filter(m_can, rx_cb, drv, &ext_filter);

		if ((std_id < 0) || (ext_id < 0)) {
			LOG_ERR("CAN RX filter failed: %d %d", std_id, ext_id);
			return;
		}
		drv->initialized = true;
	}

	(void)can_stop(m_can);
	ret = can_set_bitrate(m_can, bitrate);
	if (ret < 0) {
		/* Keep the previous bitrate, the bus stays usable */
		LOG_ERR("CAN bitrate %u is not supported: %d", bitrate, ret);
	}

	ret = can_start(m_can);
	if (ret < 0) {
		LOG_ERR("CAN start failed: %d", ret);
		return;
	}
	drv->started = true;
}

void canStop(CANDriver *drv)
{
	if (drv->started) {
		(void)can_stop(m_can);
		drv->started = false;
	}
}

msg_t canTransmit(CANDriver *drv, uint32_t mailbox, const CANTxFrame *frame, systime_t timeout)
{
	struct can_frame tx = {0};
	int ret;

	ARG_UNUSED(mailbox);

	if (!drv->started) {
		return MSG_RESET;
	}

	tx.dlc = MIN(frame->DLC, CAN_MAX_DLC);
	if (frame->IDE == CAN_IDE_EXT) {
		tx.id = frame->EID & CAN_EXT_ID_MASK;
		tx.flags |= CAN_FRAME_IDE;
	} else {
		tx.id = frame->SID & CAN_STD_ID_MASK;
	}
	if (frame->RTR == CAN_RTR_REMOTE) {
		tx.flags |= CAN_FRAME_RTR;
	} else {
		memcpy(tx.data, frame->data8, tx.dlc);
	}

	ret = can_send(m_can, &tx, (timeout == TIME_IMMEDIATE) ? K_NO_WAIT : K_TICKS(timeout),
		       tx_cb, NULL);

	return (ret == 0) ? MSG_OK : MSG_TIMEOUT;
}

msg_t canReceive(CANDriver *drv, uint32_t mailbox, CANRxFrame *frame, systime_t timeout)
{
	struct can_frame rx;

	ARG_UNUSED(drv);
	ARG_UNUSED(mailbox);

	if (k_msgq_get(&m_can_rxq, &rx,
		       (timeout == TIME_IMMEDIATE) ? K_NO_WAIT : K_TICKS(timeout)) != 0) {
		return MSG_TIMEOUT;
	}

	memset(frame, 0, sizeof(*frame));
	frame->DLC = MIN(rx.dlc, CAN_MAX_DLC);
	frame->RTR = ((rx.flags & CAN_FRAME_RTR) != 0U) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
	if ((rx.flags & CAN_FRAME_IDE) != 0U) {
		frame->IDE = CAN_IDE_EXT;
		frame->EID = rx.id;
	} else {
		frame->IDE = CAN_IDE_STD;
		frame->SID = rx.id;
	}
	if (frame->RTR == CAN_RTR_DATA) {
		memcpy(frame->data8, rx.data, frame->DLC);
	}

	return MSG_OK;
}
