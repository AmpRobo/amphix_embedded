/*
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT dynamixel_rs485

#include <amphix/dynamixel.h>

#include "dynamixel_packet.h"

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(amphix_dynamixel, LOG_LEVEL_INF);

#define DXL_ADDR_OPERATING_MODE       11U
#define DXL_ADDR_MAX_POSITION_LIMIT   48U
#define DXL_ADDR_MIN_POSITION_LIMIT   52U
#define DXL_ADDR_TORQUE_ENABLE        64U
#define DXL_ADDR_STATUS_RETURN_LEVEL  68U
#define DXL_ADDR_HARDWARE_ERROR       70U
#define DXL_ADDR_GOAL_POSITION        116U
#define DXL_ADDR_PRESENT_POSITION     132U

#define AMPHIX_DXL_DEFAULT_BAUDRATE      57600U

/* Without a byte for this time, no servo is sending any more */
#define DXL_IDLE_TIME K_MSEC(5)

#define SERVO_COUNT DT_INST_PROP_LEN(0, servo_ids)

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
	     "CONFIG_AMPHIX_DYNAMIXEL requires one dynamixel-rs485 node");
BUILD_ASSERT(SERVO_COUNT <= AMPHIX_DYNAMIXEL_MAX_SERVOS, "Too many servo-ids");

#define CHECK_ID(node, prop, idx)                                                                  \
	BUILD_ASSERT(DT_PROP_BY_IDX(node, prop, idx) <= 252, "servo-ids have to be 0 to 252");
DT_INST_FOREACH_PROP_ELEM(0, servo_ids, CHECK_ID)

struct amphix_dynamixel_config {
	const struct device *uart;
	/* Without a port the UART controls the transceiver direction */
	struct gpio_dt_spec dir_gpio;
	uint8_t servo_ids[SERVO_COUNT];
	uint32_t baudrate;
	uint32_t reply_timeout_us;
	uint32_t turnaround_delay_us;
};

static const struct amphix_dynamixel_config bus_config = {
	.uart = DEVICE_DT_GET(DT_INST_PARENT(0)),
	.dir_gpio = GPIO_DT_SPEC_INST_GET_OR(0, dir_gpios, {0}),
	.servo_ids = DT_INST_PROP(0, servo_ids),
	.baudrate = DT_PROP_OR(DT_INST_PARENT(0), current_speed, AMPHIX_DXL_DEFAULT_BAUDRATE),
	.reply_timeout_us = DT_INST_PROP(0, reply_timeout_us),
	.turnaround_delay_us = DT_INST_PROP(0, turnaround_delay_us),
};

/* For all servos, because only one packet can be on the bus */
static K_MUTEX_DEFINE(bus_lock);

/* Servos with an alert in their last status packet, bit n is servo n */
static uint8_t bus_alerts;

/*
 * Received bytes. The interrupt stores them, because a thread that polls the UART loses
 * bytes when it is interrupted by the sensor or motor threads.
 */
K_MSGQ_DEFINE(rx_bytes, sizeof(uint8_t), 256, 1);

/* --- UART ---------------------------------------------------------------- */

static void amphix_dynamixel_uart_isr(const struct device *uart, void *user_data)
{
	uint8_t buffer[16];
	int count;

	ARG_UNUSED(user_data);

	(void)uart_irq_update(uart);
	while (uart_irq_rx_ready(uart) > 0) {
		count = uart_fifo_read(uart, buffer, sizeof(buffer));
		if (count <= 0) {
			break;
		}
		for (int i = 0; i < count; i++) {
			(void)k_msgq_put(&rx_bytes, &buffer[i], K_NO_WAIT);
		}
	}
}

static bool amphix_dynamixel_has_dir_gpio(void)
{
	return bus_config.dir_gpio.port != NULL;
}

static int amphix_dynamixel_set_direction(int value)
{
	if (!amphix_dynamixel_has_dir_gpio()) {
		return 0;
	}

	return gpio_pin_set_dt(&bus_config.dir_gpio, value);
}

static uint32_t amphix_dynamixel_tx_time_us(size_t bytes)
{
	const uint64_t bits = (uint64_t)bytes * 10ULL * USEC_PER_SEC;

	return (uint32_t)DIV_ROUND_UP(bits, bus_config.baudrate);
}

/*
 * Sends an instruction packet. Returns the time in us until the first byte of the answer
 * has to arrive, or a negative errno.
 */
static int amphix_dynamixel_send(uint8_t id, uint8_t instruction, const uint8_t *params,
				 size_t param_len, bool expect_status)
{
	uint8_t packet[AMPHIX_DYNAMIXEL_MAX_PACKET_SIZE];
	uint32_t tx_time_us;
	size_t len;
	int ret;

	len = amphix_dynamixel_build_instruction_packet(id, instruction, params, param_len,
							packet, sizeof(packet));
	if (len == 0U) {
		return -EINVAL;
	}
	tx_time_us = amphix_dynamixel_tx_time_us(len);

	k_msgq_purge(&rx_bytes);

	ret = amphix_dynamixel_set_direction(1);
	if (ret < 0) {
		return ret;
	}

	for (size_t i = 0U; i < len; ++i) {
		uart_poll_out(bus_config.uart, packet[i]);
	}

	/* Now some of the bytes may still be in the FIFO of the UART */
	if (amphix_dynamixel_has_dir_gpio()) {
		k_busy_wait(tx_time_us);
		ret = amphix_dynamixel_set_direction(0);
		if (ret < 0) {
			return ret;
		}
		k_busy_wait(bus_config.turnaround_delay_us);
	} else if (!expect_status) {
		k_usleep((int32_t)tx_time_us);
	}

	return (int)(tx_time_us + bus_config.reply_timeout_us);
}

/* Receives a status packet, whose first byte has to arrive within timeout_us */
static int amphix_dynamixel_receive(int timeout_us, struct amphix_dynamixel_status_packet *status)
{
	static const uint8_t header[AMPHIX_DYNAMIXEL_HEADER_SIZE] = {0xFFU, 0xFFU, 0xFDU, 0x00U};
	uint8_t packet[AMPHIX_DYNAMIXEL_MAX_PACKET_SIZE];
	size_t len = 7U; /* Up to the length field */
	size_t pos = 0U;

	while (pos < len) {
		if (k_msgq_get(&rx_bytes, &packet[pos], K_USEC(timeout_us)) != 0) {
			return -ETIMEDOUT;
		}
		timeout_us = (int)bus_config.reply_timeout_us;
		pos++;

		if (pos == sizeof(header) && memcmp(packet, header, sizeof(header)) != 0) {
			/* Look for the header one byte later */
			memmove(&packet[0], &packet[1], --pos);
		} else if (pos == 7U) {
			len = 7U + sys_get_le16(&packet[5]);
			if (len > sizeof(packet)) {
				return -EMSGSIZE;
			}
		}
	}

	return amphix_dynamixel_parse_status_packet(packet, len, status);
}

/* Returns the result in a status packet of this servo */
static int amphix_dynamixel_check_status(uint8_t servo,
					 const struct amphix_dynamixel_status_packet *status)
{
	/* The servo may be polled, so only log the change */
	if (status->alert && (bus_alerts & BIT(servo)) == 0U) {
		LOG_WRN("舵机 %u (ID %u) 返回硬件告警位, error=0x%02x", servo, status->id,
			status->error);
	}
	WRITE_BIT(bus_alerts, servo, status->alert);

	return amphix_dynamixel_map_status_error(status->error);
}

/* --- instructions for one servo ------------------------------------------- */

static int amphix_dynamixel_check_servo(uint8_t servo)
{
	if (servo >= SERVO_COUNT) {
		return -EINVAL;
	}

	return amphix_dynamixel_init();
}

/* Without a status pointer the servo is not expected to answer */
static int amphix_dynamixel_transaction(uint8_t servo, uint8_t instruction, const uint8_t *params,
					size_t param_len,
					struct amphix_dynamixel_status_packet *status)
{
	uint8_t id;
	int ret;

	ret = amphix_dynamixel_check_servo(servo);
	if (ret < 0) {
		return ret;
	}
	id = bus_config.servo_ids[servo];

	k_mutex_lock(&bus_lock, K_FOREVER);

	ret = amphix_dynamixel_send(id, instruction, params, param_len, status != NULL);
	if (ret >= 0) {
		ret = (status != NULL) ? amphix_dynamixel_receive(ret, status) : 0;
	}
	if (ret == 0 && status != NULL) {
		ret = (status->id == id) ? amphix_dynamixel_check_status(servo, status) : -ENOMSG;
	}

	k_mutex_unlock(&bus_lock);

	if (ret < 0) {
		LOG_DBG("Servo %u (ID %u) instruction 0x%02x failed: %d", servo, id, instruction,
			ret);
	}

	return ret;
}

static int amphix_dynamixel_read(uint8_t servo, uint16_t address, uint8_t *buffer, size_t len)
{
	struct amphix_dynamixel_status_packet status = {0};
	uint8_t params[4];
	int ret;

	sys_put_le16(address, &params[0]);
	sys_put_le16((uint16_t)len, &params[2]);

	ret = amphix_dynamixel_transaction(servo, AMPHIX_DYNAMIXEL_INST_READ, params,
					   sizeof(params), &status);
	if (ret < 0) {
		return ret;
	}

	if (status.param_len != len) {
		return -EMSGSIZE;
	}

	memcpy(buffer, status.params, len);
	return 0;
}

static int amphix_dynamixel_read_u8(uint8_t servo, uint16_t address, uint8_t *value)
{
	if (value == NULL) {
		return -EINVAL;
	}

	return amphix_dynamixel_read(servo, address, value, sizeof(*value));
}

static int amphix_dynamixel_read_le32(uint8_t servo, uint16_t address, int32_t *value)
{
	uint8_t buffer[4];
	int ret;

	if (value == NULL) {
		return -EINVAL;
	}

	ret = amphix_dynamixel_read(servo, address, buffer, sizeof(buffer));
	if (ret < 0) {
		return ret;
	}

	*value = (int32_t)sys_get_le32(buffer);
	return 0;
}

static int amphix_dynamixel_write(uint8_t servo, uint16_t address, const uint8_t *payload,
				  size_t payload_len, bool expect_status)
{
	struct amphix_dynamixel_status_packet status = {0};
	uint8_t params[2U + 4U];

	if (payload_len > sizeof(params) - 2U) {
		return -EINVAL;
	}

	sys_put_le16(address, &params[0]);
	memcpy(&params[2], payload, payload_len);

	return amphix_dynamixel_transaction(servo, AMPHIX_DYNAMIXEL_INST_WRITE, params,
					    payload_len + 2U, expect_status ? &status : NULL);
}

/* --- instructions for several servos --------------------------------------- */

/* Writes len bytes to each servo, from data + n * len for servo n. They do not answer. */
static int amphix_dynamixel_sync_write(uint8_t servos, uint16_t address, const uint8_t *data,
				       size_t len)
{
	uint8_t params[AMPHIX_DYNAMIXEL_MAX_PARAMS];
	size_t pos = 4U;
	int ret;

	sys_put_le16(address, &params[0]);
	sys_put_le16((uint16_t)len, &params[2]);

	for (uint8_t i = 0U; i < SERVO_COUNT; i++) {
		if ((servos & BIT(i)) == 0U) {
			continue;
		}
		if (pos + 1U + len > sizeof(params)) {
			return -EINVAL;
		}
		params[pos++] = bus_config.servo_ids[i];
		memcpy(&params[pos], &data[i * len], len);
		pos += len;
	}

	k_mutex_lock(&bus_lock, K_FOREVER);
	ret = amphix_dynamixel_send(AMPHIX_DYNAMIXEL_BROADCAST_ID, AMPHIX_DYNAMIXEL_INST_SYNC_WRITE,
				    params, pos, false);
	k_mutex_unlock(&bus_lock);

	return MIN(ret, 0);
}

/*
 * Reads len bytes from each servo to data + n * len for servo n. The servos answer one
 * after the other. If one does not answer, those behind it may not answer either, so they
 * are asked again.
 */
static void amphix_dynamixel_sync_read(uint8_t servos, uint16_t address, uint8_t *data,
				       size_t len, int results[])
{
	struct amphix_dynamixel_status_packet status;
	uint8_t params[4U + SERVO_COUNT];

	sys_put_le16(address, &params[0]);
	sys_put_le16((uint16_t)len, &params[2]);

	k_mutex_lock(&bus_lock, K_FOREVER);

	while (servos != 0U) {
		size_t pos = 4U;
		int timeout_us;

		for (uint8_t i = 0U; i < SERVO_COUNT; i++) {
			if ((servos & BIT(i)) != 0U) {
				params[pos++] = bus_config.servo_ids[i];
			}
		}
		timeout_us = amphix_dynamixel_send(AMPHIX_DYNAMIXEL_BROADCAST_ID,
						   AMPHIX_DYNAMIXEL_INST_SYNC_READ, params, pos,
						   true);

		while (servos != 0U) {
			const uint8_t servo = (uint8_t)(find_lsb_set(servos) - 1U);
			int ret = timeout_us;

			if (ret >= 0) {
				ret = amphix_dynamixel_receive(timeout_us, &status);
			}
			if (ret == 0 && status.id != bus_config.servo_ids[servo]) {
				/* From a servo behind this one */
				ret = -ETIMEDOUT;
			}

			servos &= ~BIT(servo);
			results[servo] = ret;
			if (ret < 0) {
				uint8_t discard;

				while (k_msgq_get(&rx_bytes, &discard, DXL_IDLE_TIME) == 0) {
				}
				break;
			}

			ret = amphix_dynamixel_check_status(servo, &status);
			if (ret == 0 && status.param_len != len) {
				ret = -EMSGSIZE;
			}
			if (ret == 0) {
				memcpy(&data[servo * len], status.params, len);
			}
			results[servo] = ret;
			timeout_us = (int)bus_config.reply_timeout_us;
		}
	}

	k_mutex_unlock(&bus_lock);
}

/* --- public functions ------------------------------------------------------ */

static int amphix_dynamixel_device_init(const struct device *dev)
{
	const struct uart_config uart_cfg = {
		.baudrate = bus_config.baudrate,
		.parity = UART_CFG_PARITY_NONE,
		.stop_bits = UART_CFG_STOP_BITS_1,
		.data_bits = UART_CFG_DATA_BITS_8,
		/* The UART drives its DE pin only in RS-485 mode */
		.flow_ctrl = amphix_dynamixel_has_dir_gpio() ? UART_CFG_FLOW_CTRL_NONE
							     : UART_CFG_FLOW_CTRL_RS485,
	};
	int ret;

	ARG_UNUSED(dev);

	if (!device_is_ready(bus_config.uart)) {
		LOG_ERR("Dynamixel UART 未就绪");
		return -ENODEV;
	}

	if (amphix_dynamixel_has_dir_gpio() && !gpio_is_ready_dt(&bus_config.dir_gpio)) {
		LOG_ERR("Dynamixel 方向 GPIO 未就绪");
		return -ENODEV;
	}

	if (bus_config.baudrate == 0U) {
		return -EINVAL;
	}

	ret = uart_configure(bus_config.uart, &uart_cfg);
	if (ret < 0) {
		LOG_ERR("Dynamixel UART 配置失败: %d", ret);
		return ret;
	}

	if (amphix_dynamixel_has_dir_gpio()) {
		ret = gpio_pin_configure_dt(&bus_config.dir_gpio, GPIO_OUTPUT_INACTIVE);
		if (ret < 0) {
			return ret;
		}
	}

	ret = uart_irq_callback_set(bus_config.uart, amphix_dynamixel_uart_isr);
	if (ret < 0) {
		LOG_ERR("Dynamixel UART 中断配置失败: %d", ret);
		return ret;
	}
	uart_irq_rx_enable(bus_config.uart);

	LOG_INF("Dynamixel bus on %s @ %u, %u servos, dir=%s", bus_config.uart->name,
		(unsigned int)bus_config.baudrate, (unsigned int)SERVO_COUNT,
		amphix_dynamixel_has_dir_gpio() ? "GPIO" : "UART DE");

	return 0;
}

DEVICE_DT_INST_DEFINE(0, amphix_dynamixel_device_init, NULL, NULL, NULL, POST_KERNEL,
		      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, NULL);

int amphix_dynamixel_init(void)
{
	return device_is_ready(DEVICE_DT_INST_GET(0)) ? 0 : -ENODEV;
}

uint8_t amphix_dynamixel_count(void)
{
	return SERVO_COUNT;
}

uint8_t amphix_dynamixel_id(uint8_t servo)
{
	return (servo < SERVO_COUNT) ? bus_config.servo_ids[servo] : AMPHIX_DYNAMIXEL_BROADCAST_ID;
}

int amphix_dynamixel_ping(uint8_t servo, uint16_t *model_number, uint8_t *firmware_version)
{
	struct amphix_dynamixel_status_packet status = {0};
	int ret;

	ret = amphix_dynamixel_transaction(servo, AMPHIX_DYNAMIXEL_INST_PING, NULL, 0U, &status);
	if (ret < 0) {
		return ret;
	}

	if (status.param_len != 3U) {
		return -EMSGSIZE;
	}

	if (model_number != NULL) {
		*model_number = sys_get_le16(status.params);
	}

	if (firmware_version != NULL) {
		*firmware_version = status.params[2];
	}

	return 0;
}

int amphix_dynamixel_get_operating_mode(uint8_t servo, uint8_t *mode)
{
	return amphix_dynamixel_read_u8(servo, DXL_ADDR_OPERATING_MODE, mode);
}

int amphix_dynamixel_set_operating_mode(uint8_t servo, uint8_t mode)
{
	return amphix_dynamixel_write(servo, DXL_ADDR_OPERATING_MODE, &mode, sizeof(mode), true);
}

int amphix_dynamixel_set_torque(uint8_t servo, bool enable)
{
	const uint8_t value = enable ? 1U : 0U;

	return amphix_dynamixel_write(servo, DXL_ADDR_TORQUE_ENABLE, &value, sizeof(value), true);
}

int amphix_dynamixel_get_status_return_level(uint8_t servo, uint8_t *level)
{
	return amphix_dynamixel_read_u8(servo, DXL_ADDR_STATUS_RETURN_LEVEL, level);
}

int amphix_dynamixel_set_status_return_level(uint8_t servo, uint8_t level)
{
	uint8_t actual_level;
	int ret;

	if (level > 2U) {
		return -ERANGE;
	}

	if (level == 2U) {
		ret = amphix_dynamixel_write(servo, DXL_ADDR_STATUS_RETURN_LEVEL, &level,
					     sizeof(level), false);
		if (ret < 0) {
			return ret;
		}

		/* It depends on the old level whether the servo answers, so let it finish */
		k_msleep(5);
		ret = amphix_dynamixel_read_u8(servo, DXL_ADDR_STATUS_RETURN_LEVEL, &actual_level);
		if (ret < 0) {
			return ret;
		}

		return (actual_level == level) ? 0 : -EIO;
	}

	return amphix_dynamixel_write(servo, DXL_ADDR_STATUS_RETURN_LEVEL, &level, sizeof(level),
				      true);
}

int amphix_dynamixel_set_goal_position(uint8_t servo, int32_t goal_position)
{
	uint8_t payload[4];

	sys_put_le32((uint32_t)goal_position, payload);
	return amphix_dynamixel_write(servo, DXL_ADDR_GOAL_POSITION, payload, sizeof(payload),
				      true);
}

int amphix_dynamixel_get_present_position(uint8_t servo, int32_t *position)
{
	return amphix_dynamixel_read_le32(servo, DXL_ADDR_PRESENT_POSITION, position);
}

int amphix_dynamixel_get_hardware_error_status(uint8_t servo, uint8_t *status)
{
	return amphix_dynamixel_read_u8(servo, DXL_ADDR_HARDWARE_ERROR, status);
}

int amphix_dynamixel_get_position_limits(uint8_t servo, int32_t *min_pos, int32_t *max_pos)
{
	const int ret = amphix_dynamixel_read_le32(servo, DXL_ADDR_MIN_POSITION_LIMIT, min_pos);

	return (ret < 0) ? ret
			 : amphix_dynamixel_read_le32(servo, DXL_ADDR_MAX_POSITION_LIMIT, max_pos);
}

void amphix_dynamixel_get_states(uint8_t servos, struct amphix_dynamixel_state states[],
				 int results[])
{
	/* One read for the torque and the error */
	uint8_t regs[SERVO_COUNT][DXL_ADDR_HARDWARE_ERROR - DXL_ADDR_TORQUE_ENABLE + 1U];
	uint8_t positions[SERVO_COUNT][4];

	servos &= BIT_MASK(SERVO_COUNT);

	amphix_dynamixel_sync_read(servos, DXL_ADDR_TORQUE_ENABLE, &regs[0][0], sizeof(regs[0]),
				   results);
	for (uint8_t i = 0U; i < SERVO_COUNT; i++) {
		if ((servos & BIT(i)) != 0U && results[i] < 0) {
			servos &= ~BIT(i);
		}
	}

	amphix_dynamixel_sync_read(servos, DXL_ADDR_PRESENT_POSITION, &positions[0][0],
				   sizeof(positions[0]), results);
	for (uint8_t i = 0U; i < SERVO_COUNT; i++) {
		if ((servos & BIT(i)) != 0U && results[i] == 0) {
			states[i].torque = regs[i][0] != 0U;
			states[i].hardware_error =
				regs[i][DXL_ADDR_HARDWARE_ERROR - DXL_ADDR_TORQUE_ENABLE];
			states[i].position = (int32_t)sys_get_le32(positions[i]);
		}
	}
}

void amphix_dynamixel_set_goal_positions(uint8_t servos, const int32_t goal_positions[],
					 int results[])
{
	uint8_t goals[SERVO_COUNT][4];
	uint8_t actual[SERVO_COUNT][4];
	int ret;

	servos &= BIT_MASK(SERVO_COUNT);

	for (uint8_t i = 0U; i < SERVO_COUNT; i++) {
		if ((servos & BIT(i)) != 0U) {
			sys_put_le32((uint32_t)goal_positions[i], goals[i]);
		}
	}

	ret = amphix_dynamixel_sync_write(servos, DXL_ADDR_GOAL_POSITION, &goals[0][0],
					  sizeof(goals[0]));
	if (ret == 0) {
		/* The servos do not confirm a sync write */
		amphix_dynamixel_sync_read(servos, DXL_ADDR_GOAL_POSITION, &actual[0][0],
					   sizeof(actual[0]), results);
	}

	for (uint8_t i = 0U; i < SERVO_COUNT; i++) {
		if ((servos & BIT(i)) == 0U) {
			continue;
		}
		if (ret < 0) {
			results[i] = ret;
		} else if (results[i] == 0 && memcmp(actual[i], goals[i], sizeof(goals[i])) != 0) {
			results[i] = -EIO;
		}
	}
}

void amphix_dynamixel_torque_off(uint8_t servos, int results[])
{
	const uint8_t off[SERVO_COUNT] = {0};
	uint8_t actual[SERVO_COUNT];
	int ret;

	servos &= BIT_MASK(SERVO_COUNT);

	ret = amphix_dynamixel_sync_write(servos, DXL_ADDR_TORQUE_ENABLE, off, sizeof(off[0]));
	if (ret == 0) {
		amphix_dynamixel_sync_read(servos, DXL_ADDR_TORQUE_ENABLE, actual, sizeof(actual[0]),
					   results);
	}

	for (uint8_t i = 0U; i < SERVO_COUNT; i++) {
		if ((servos & BIT(i)) == 0U) {
			continue;
		}
		if (ret < 0) {
			results[i] = ret;
		} else if (results[i] == 0 && actual[i] != 0U) {
			results[i] = -EIO;
		}
	}
}
