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

struct amphix_dynamixel_config {
	const struct device *uart;
	/* Without a port the UART controls the transceiver direction */
	struct gpio_dt_spec dir_gpio;
	uint8_t servo_id;
	uint32_t baudrate;
	uint32_t reply_timeout_us;
	uint32_t turnaround_delay_us;
};

struct amphix_dynamixel_data {
	struct k_mutex lock;
};

struct amphix_dynamixel_driver_api {
	int (*ping)(const struct device *dev, uint16_t *model_number,
		    uint8_t *firmware_version);
	int (*get_operating_mode)(const struct device *dev, uint8_t *mode);
	int (*set_operating_mode)(const struct device *dev, uint8_t mode);
	int (*set_torque)(const struct device *dev, bool enable);
	int (*get_status_return_level)(const struct device *dev, uint8_t *level);
	int (*set_status_return_level)(const struct device *dev, uint8_t level);
	int (*set_goal_position)(const struct device *dev, int32_t goal_position);
	int (*get_present_position)(const struct device *dev, int32_t *position);
	int (*get_hardware_error_status)(const struct device *dev, uint8_t *status);
	int (*get_position_limits)(const struct device *dev, int32_t *min_pos,
				   int32_t *max_pos);
};

BUILD_ASSERT(DT_HAS_COMPAT_STATUS_OKAY(dynamixel_rs485),
	     "CONFIG_AMPHIX_DYNAMIXEL requires a dynamixel-rs485 node");

#define AMPHIX_DYNAMIXEL_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(dynamixel_rs485)

static const struct device *const amphix_dynamixel_dev =
	DEVICE_DT_GET(AMPHIX_DYNAMIXEL_NODE);

static bool amphix_dynamixel_has_dir_gpio(const struct amphix_dynamixel_config *config)
{
	return config->dir_gpio.port != NULL;
}

static int amphix_dynamixel_set_direction(const struct amphix_dynamixel_config *config,
					  int value)
{
	if (!amphix_dynamixel_has_dir_gpio(config)) {
		return 0;
	}

	return gpio_pin_set_dt(&config->dir_gpio, value);
}

static const struct amphix_dynamixel_driver_api *
amphix_dynamixel_get_api(const struct device *dev)
{
	return (const struct amphix_dynamixel_driver_api *)dev->api;
}

static void amphix_dynamixel_flush_rx(const struct device *uart)
{
	unsigned char discard;

	while (uart_poll_in(uart, &discard) == 0) {
	}
}

static uint32_t amphix_dynamixel_tx_time_us(const struct amphix_dynamixel_config *config,
					    size_t bytes)
{
	uint64_t bits = (uint64_t)bytes * 10ULL * USEC_PER_SEC;

	return (uint32_t)((bits + config->baudrate - 1U) / config->baudrate);
}

static const char *
amphix_dynamixel_dir_mode_name(const struct amphix_dynamixel_config *config)
{
	return amphix_dynamixel_has_dir_gpio(config) ? "manual-dir" : "uart-de";
}

static int amphix_dynamixel_wait_byte(const struct amphix_dynamixel_config *config,
				      uint8_t *byte)
{
	int64_t deadline_ms =
		k_uptime_get() +
		MAX(1, (int32_t)DIV_ROUND_UP(config->reply_timeout_us, 1000U));

	while (k_uptime_get() < deadline_ms) {
		if (uart_poll_in(config->uart, byte) == 0) {
			return 0;
		}

		k_busy_wait(50U);
	}

	return -ETIMEDOUT;
}

static int amphix_dynamixel_receive_status(const struct amphix_dynamixel_config *config,
					   uint8_t *buffer, size_t *buffer_len)
{
	uint8_t window[4] = {0};
	size_t seen = 0U;
	size_t pos = 0U;
	uint16_t length;
	uint8_t byte;
	int ret;

	while (true) {
		ret = amphix_dynamixel_wait_byte(config, &byte);
		if (ret < 0) {
			if (ret == -ETIMEDOUT) {
				LOG_WRN("Dynamixel status header timeout: id=%u baud=%u timeout_us=%u mode=%s",
					(unsigned int)config->servo_id,
					(unsigned int)config->baudrate,
					(unsigned int)config->reply_timeout_us,
					amphix_dynamixel_dir_mode_name(config));
			}
			return ret;
		}

		if (seen < ARRAY_SIZE(window)) {
			window[seen++] = byte;
		} else {
			memmove(&window[0], &window[1], ARRAY_SIZE(window) - 1U);
			window[ARRAY_SIZE(window) - 1U] = byte;
		}

		if ((seen == ARRAY_SIZE(window)) &&
		    (window[0] == 0xFFU) &&
		    (window[1] == 0xFFU) &&
		    (window[2] == 0xFDU) &&
		    (window[3] == 0x00U)) {
			memcpy(buffer, window, ARRAY_SIZE(window));
			break;
		}
	}

	pos = 4U;
	while (pos < 7U) {
		ret = amphix_dynamixel_wait_byte(config, &buffer[pos]);
		if (ret < 0) {
			if (ret == -ETIMEDOUT) {
				LOG_WRN("Dynamixel status length timeout after header: id=%u pos=%u",
					(unsigned int)config->servo_id,
					(unsigned int)pos);
			}
			return ret;
		}
		pos++;
	}

	length = sys_get_le16(&buffer[5]);
	if ((7U + length) > AMPHIX_DYNAMIXEL_MAX_PACKET_SIZE) {
		return -EMSGSIZE;
	}

	while (pos < (size_t)(7U + length)) {
		ret = amphix_dynamixel_wait_byte(config, &buffer[pos]);
		if (ret < 0) {
			if (ret == -ETIMEDOUT) {
				LOG_WRN("Dynamixel status payload timeout: id=%u expected=%u received=%u",
					(unsigned int)config->servo_id,
					(unsigned int)(7U + length),
					(unsigned int)pos);
			}
			return ret;
		}
		pos++;
	}

	*buffer_len = pos;
	return 0;
}

static int amphix_dynamixel_transaction(const struct device *dev, uint8_t instruction,
					const uint8_t *params, size_t param_len,
					bool expect_status,
					struct amphix_dynamixel_status_packet *status)
{
	const struct amphix_dynamixel_config *config = dev->config;
	struct amphix_dynamixel_data *data = dev->data;
	uint8_t tx_buffer[AMPHIX_DYNAMIXEL_MAX_PACKET_SIZE];
	uint8_t rx_buffer[AMPHIX_DYNAMIXEL_MAX_PACKET_SIZE];
	size_t tx_len;
	size_t rx_len;
	int ret;

	tx_len = amphix_dynamixel_build_instruction_packet(config->servo_id, instruction,
							   params, param_len,
							   tx_buffer,
							   sizeof(tx_buffer));
	if (tx_len == 0U) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	amphix_dynamixel_flush_rx(config->uart);

	ret = amphix_dynamixel_set_direction(config, 1);
	if (ret < 0) {
		goto out_unlock;
	}

	for (size_t i = 0U; i < tx_len; ++i) {
		uart_poll_out(config->uart, tx_buffer[i]);
	}

	k_busy_wait(amphix_dynamixel_tx_time_us(config, tx_len));

	ret = amphix_dynamixel_set_direction(config, 0);
	if (ret < 0) {
		goto out_unlock;
	}

	k_busy_wait(config->turnaround_delay_us);

	if (!expect_status) {
		ret = 0;
		goto out_unlock;
	}

	ret = amphix_dynamixel_receive_status(config, rx_buffer, &rx_len);
	if (ret < 0) {
		if (ret == -ETIMEDOUT) {
			LOG_WRN("Dynamixel instruction 0x%02x timed out waiting for reply: id=%u tx_len=%u turnaround_us=%u",
				(unsigned int)instruction,
				(unsigned int)config->servo_id,
				(unsigned int)tx_len,
				(unsigned int)config->turnaround_delay_us);
		}
		goto out_unlock;
	}

	ret = amphix_dynamixel_parse_status_packet(rx_buffer, rx_len, status);
	if (ret < 0) {
		goto out_unlock;
	}

	if (status->id != config->servo_id) {
		ret = -ENOMSG;
		goto out_unlock;
	}

	if (status->alert) {
		LOG_WRN("舵机返回硬件告警位, error=0x%02x", status->error);
	}

	ret = amphix_dynamixel_map_status_error(status->error);

out_unlock:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int amphix_dynamixel_read_u8(const struct device *dev, uint16_t address,
				    uint8_t *value)
{
	struct amphix_dynamixel_status_packet status = {0};
	uint8_t params[4];
	int ret;

	if (value == NULL) {
		return -EINVAL;
	}

	sys_put_le16(address, &params[0]);
	sys_put_le16(1U, &params[2]);

	ret = amphix_dynamixel_transaction(dev, AMPHIX_DYNAMIXEL_INST_READ, params,
					   sizeof(params), true, &status);
	if (ret < 0) {
		return ret;
	}

	if (status.param_len != 1U) {
		return -EMSGSIZE;
	}

	*value = status.params[0];
	return 0;
}

static int amphix_dynamixel_read_le32(const struct device *dev, uint16_t address,
				      int32_t *value)
{
	struct amphix_dynamixel_status_packet status = {0};
	uint8_t params[4];
	int ret;

	if (value == NULL) {
		return -EINVAL;
	}

	sys_put_le16(address, &params[0]);
	sys_put_le16(4U, &params[2]);

	ret = amphix_dynamixel_transaction(dev, AMPHIX_DYNAMIXEL_INST_READ, params,
					   sizeof(params), true, &status);
	if (ret < 0) {
		return ret;
	}

	if (status.param_len != 4U) {
		return -EMSGSIZE;
	}

	*value = (int32_t)sys_get_le32(status.params);
	return 0;
}

static int amphix_dynamixel_write(const struct device *dev, uint16_t address,
				  const uint8_t *payload, size_t payload_len,
				  bool expect_status)
{
	struct amphix_dynamixel_status_packet status = {0};
	uint8_t params[2U + AMPHIX_DYNAMIXEL_MAX_PARAMS];

	if ((payload == NULL) || (payload_len > AMPHIX_DYNAMIXEL_MAX_PARAMS)) {
		return -EINVAL;
	}

	sys_put_le16(address, &params[0]);
	memcpy(&params[2], payload, payload_len);

	return amphix_dynamixel_transaction(dev, AMPHIX_DYNAMIXEL_INST_WRITE, params,
					    payload_len + 2U, expect_status,
					    expect_status ? &status : NULL);
}

static int amphix_dynamixel_dev_ping(const struct device *dev,
				     uint16_t *model_number,
				     uint8_t *firmware_version)
{
	struct amphix_dynamixel_status_packet status = {0};
	int ret;

	ret = amphix_dynamixel_transaction(dev, AMPHIX_DYNAMIXEL_INST_PING, NULL, 0U,
					   true, &status);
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

static int amphix_dynamixel_dev_get_operating_mode(const struct device *dev,
						   uint8_t *mode)
{
	return amphix_dynamixel_read_u8(dev, DXL_ADDR_OPERATING_MODE, mode);
}

static int amphix_dynamixel_dev_set_operating_mode(const struct device *dev,
						   uint8_t mode)
{
	return amphix_dynamixel_write(dev, DXL_ADDR_OPERATING_MODE, &mode,
				      sizeof(mode), true);
}

static int amphix_dynamixel_dev_set_torque(const struct device *dev, bool enable)
{
	uint8_t value = enable ? 1U : 0U;

	return amphix_dynamixel_write(dev, DXL_ADDR_TORQUE_ENABLE, &value,
				      sizeof(value), true);
}

static int amphix_dynamixel_dev_get_status_return_level(const struct device *dev,
							uint8_t *level)
{
	return amphix_dynamixel_read_u8(dev, DXL_ADDR_STATUS_RETURN_LEVEL, level);
}

static int amphix_dynamixel_dev_set_status_return_level(const struct device *dev,
							uint8_t level)
{
	uint8_t actual_level;
	int ret;

	if (level > 2U) {
		return -ERANGE;
	}

	if (level == 2U) {
		ret = amphix_dynamixel_write(dev, DXL_ADDR_STATUS_RETURN_LEVEL, &level,
					     sizeof(level), false);
		if (ret < 0) {
			return ret;
		}

		k_busy_wait(1000U);
		ret = amphix_dynamixel_read_u8(dev, DXL_ADDR_STATUS_RETURN_LEVEL,
					       &actual_level);
		if (ret < 0) {
			return ret;
		}

		return (actual_level == level) ? 0 : -EIO;
	}

	return amphix_dynamixel_write(dev, DXL_ADDR_STATUS_RETURN_LEVEL, &level,
				      sizeof(level), true);
}

static int amphix_dynamixel_dev_set_goal_position(const struct device *dev,
						  int32_t goal_position)
{
	uint8_t payload[4];

	sys_put_le32((uint32_t)goal_position, payload);
	return amphix_dynamixel_write(dev, DXL_ADDR_GOAL_POSITION, payload,
				      sizeof(payload), true);
}

static int amphix_dynamixel_dev_get_present_position(const struct device *dev,
						     int32_t *position)
{
	return amphix_dynamixel_read_le32(dev, DXL_ADDR_PRESENT_POSITION, position);
}

static int amphix_dynamixel_dev_get_hardware_error_status(const struct device *dev,
							  uint8_t *status)
{
	return amphix_dynamixel_read_u8(dev, DXL_ADDR_HARDWARE_ERROR, status);
}

static int amphix_dynamixel_dev_get_position_limits(const struct device *dev,
						    int32_t *min_pos,
						    int32_t *max_pos)
{
	int ret;

	if ((min_pos == NULL) || (max_pos == NULL)) {
		return -EINVAL;
	}

	ret = amphix_dynamixel_read_le32(dev, DXL_ADDR_MIN_POSITION_LIMIT, min_pos);
	if (ret < 0) {
		return ret;
	}

	ret = amphix_dynamixel_read_le32(dev, DXL_ADDR_MAX_POSITION_LIMIT, max_pos);
	if (ret < 0) {
		return ret;
	}

	return 0;
}

static int amphix_dynamixel_device_init(const struct device *dev)
{
	const struct amphix_dynamixel_config *config = dev->config;
	struct amphix_dynamixel_data *data = dev->data;
	const struct uart_config uart_cfg = {
		.baudrate = config->baudrate,
		.parity = UART_CFG_PARITY_NONE,
		.stop_bits = UART_CFG_STOP_BITS_1,
		.data_bits = UART_CFG_DATA_BITS_8,
		/* The UART drives its DE pin only in RS-485 mode */
		.flow_ctrl = amphix_dynamixel_has_dir_gpio(config)
				     ? UART_CFG_FLOW_CTRL_NONE
				     : UART_CFG_FLOW_CTRL_RS485,
	};
	int ret;

	if (!device_is_ready(config->uart)) {
		LOG_ERR("Dynamixel UART 未就绪");
		return -ENODEV;
	}

	if (amphix_dynamixel_has_dir_gpio(config) &&
	    !gpio_is_ready_dt(&config->dir_gpio)) {
		LOG_ERR("Dynamixel 方向 GPIO 未就绪");
		return -ENODEV;
	}

	if (config->baudrate == 0U) {
		return -EINVAL;
	}

	k_mutex_init(&data->lock);

	ret = uart_configure(config->uart, &uart_cfg);
	if (ret < 0) {
		LOG_ERR("Dynamixel UART 配置失败: %d", ret);
		return ret;
	}

	if (!amphix_dynamixel_has_dir_gpio(config)) {
		LOG_INF("Dynamixel bus on %s @ %u, id=%u, dir=UART DE",
			config->uart->name,
			(unsigned int)config->baudrate,
			(unsigned int)config->servo_id);
		return 0;
	}

	ret = gpio_pin_configure_dt(&config->dir_gpio, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		return ret;
	}

	LOG_INF("Dynamixel bus on %s @ %u, id=%u, dir=%s pin=%u",
		config->uart->name,
		(unsigned int)config->baudrate,
		(unsigned int)config->servo_id,
		config->dir_gpio.port->name,
		(unsigned int)config->dir_gpio.pin);

	return 0;
}

static const struct amphix_dynamixel_driver_api amphix_dynamixel_api = {
	.ping = amphix_dynamixel_dev_ping,
	.get_operating_mode = amphix_dynamixel_dev_get_operating_mode,
	.set_operating_mode = amphix_dynamixel_dev_set_operating_mode,
	.set_goal_position = amphix_dynamixel_dev_set_goal_position,
	.set_torque = amphix_dynamixel_dev_set_torque,
	.get_status_return_level = amphix_dynamixel_dev_get_status_return_level,
	.set_status_return_level = amphix_dynamixel_dev_set_status_return_level,
	.get_hardware_error_status = amphix_dynamixel_dev_get_hardware_error_status,
	.get_present_position = amphix_dynamixel_dev_get_present_position,
	.get_position_limits = amphix_dynamixel_dev_get_position_limits,
};

#define AMPHIX_DYNAMIXEL_DEFINE(inst)                                              \
	static struct amphix_dynamixel_data amphix_dynamixel_data_##inst;          \
	static const struct amphix_dynamixel_config amphix_dynamixel_config_##inst = { \
		.uart = DEVICE_DT_GET(DT_INST_PARENT(inst)),                        \
		.dir_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, dir_gpios, {0}),         \
		.servo_id = DT_INST_PROP(inst, servo_id),                           \
		.baudrate = DT_PROP_OR(DT_INST_PARENT(inst), current_speed,         \
				      AMPHIX_DXL_DEFAULT_BAUDRATE),                   \
		.reply_timeout_us = DT_INST_PROP(inst, reply_timeout_us),           \
		.turnaround_delay_us = DT_INST_PROP(inst, turnaround_delay_us),     \
	};                                                                         \
	DEVICE_DT_INST_DEFINE(inst, amphix_dynamixel_device_init, NULL,             \
			      &amphix_dynamixel_data_##inst,                       \
			      &amphix_dynamixel_config_##inst, POST_KERNEL,        \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE,                \
			      &amphix_dynamixel_api)

DT_INST_FOREACH_STATUS_OKAY(AMPHIX_DYNAMIXEL_DEFINE);

int amphix_dynamixel_init(void)
{
	return device_is_ready(amphix_dynamixel_dev) ? 0 : -ENODEV;
}

int amphix_dynamixel_ping(uint16_t *model_number, uint8_t *firmware_version)
{
	const struct amphix_dynamixel_driver_api *api = amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->ping(amphix_dynamixel_dev, model_number, firmware_version);
}

int amphix_dynamixel_get_operating_mode(uint8_t *mode)
{
	const struct amphix_dynamixel_driver_api *api =
		amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->get_operating_mode(amphix_dynamixel_dev, mode);
}

int amphix_dynamixel_set_operating_mode(uint8_t mode)
{
	const struct amphix_dynamixel_driver_api *api =
		amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->set_operating_mode(amphix_dynamixel_dev, mode);
}

int amphix_dynamixel_set_torque(bool enable)
{
	const struct amphix_dynamixel_driver_api *api = amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->set_torque(amphix_dynamixel_dev, enable);
}

int amphix_dynamixel_get_status_return_level(uint8_t *level)
{
	const struct amphix_dynamixel_driver_api *api =
		amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->get_status_return_level(amphix_dynamixel_dev, level);
}

int amphix_dynamixel_set_status_return_level(uint8_t level)
{
	const struct amphix_dynamixel_driver_api *api =
		amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->set_status_return_level(amphix_dynamixel_dev, level);
}

int amphix_dynamixel_set_goal_position(int32_t goal_position)
{
	const struct amphix_dynamixel_driver_api *api = amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->set_goal_position(amphix_dynamixel_dev, goal_position);
}

int amphix_dynamixel_get_present_position(int32_t *position)
{
	const struct amphix_dynamixel_driver_api *api = amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->get_present_position(amphix_dynamixel_dev, position);
}

int amphix_dynamixel_get_hardware_error_status(uint8_t *status)
{
	const struct amphix_dynamixel_driver_api *api = amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->get_hardware_error_status(amphix_dynamixel_dev, status);
}

int amphix_dynamixel_get_position_limits(int32_t *min_pos, int32_t *max_pos)
{
	const struct amphix_dynamixel_driver_api *api =
		amphix_dynamixel_get_api(amphix_dynamixel_dev);

	if (!device_is_ready(amphix_dynamixel_dev)) {
		return -ENODEV;
	}

	return api->get_position_limits(amphix_dynamixel_dev, min_pos, max_pos);
}
