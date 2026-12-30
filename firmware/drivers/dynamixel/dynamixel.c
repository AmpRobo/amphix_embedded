/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Application-level Dynamixel helpers: bring-up sequence, cached position
 * limits, and the comm-callback handlers wired up by the screw-unit
 * application. The lower-level register-access helpers live in
 * dynamixel_bus.c / dynamixel_packet.c.
 */

#include <amphix/dynamixel.h>

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_DECLARE(amphix_dynamixel, LOG_LEVEL_INF);

#define DXL_MODEL_XM430_W350        1020U
#define DXL_MODE_POSITION_CONTROL   3U
#define DXL_STATUS_RETURN_LEVEL_ALL 2U
#define DXL_COUNTS_PER_TURN         4096

static struct dxl_state {
	bool ready;
	int32_t min_position;
	int32_t max_position;
} dxl_states[AMPHIX_DYNAMIXEL_MAX_SERVOS];

bool amphix_dynamixel_app_is_ready(uint8_t servo)
{
	return servo < amphix_dynamixel_count() && dxl_states[servo].ready;
}

/* Returns 0 if the servo can be moved to this position */
static int dxl_check_goal_position(uint8_t servo, int32_t goal_position)
{
	if (!amphix_dynamixel_app_is_ready(servo)) {
		return -EAGAIN;
	}

	return (goal_position >= dxl_states[servo].min_position &&
		goal_position <= dxl_states[servo].max_position)
		       ? 0
		       : -ERANGE;
}

int amphix_dynamixel_app_init(uint8_t servo)
{
	const unsigned int id = amphix_dynamixel_id(servo);
	uint16_t model_number = 0U;
	uint8_t firmware_version = 0U;
	uint8_t mode = 0U;
	uint8_t status_return_level = 0U;
	int32_t present_position = 0;
	int ret;

	if (servo >= amphix_dynamixel_count()) {
		return -EINVAL;
	}

	memset(&dxl_states[servo], 0, sizeof(dxl_states[servo]));

	ret = amphix_dynamixel_init();
	if (ret < 0) {
		LOG_WRN("Dynamixel 驱动初始化失败: %d", ret);
		return ret;
	}

	ret = amphix_dynamixel_ping(servo, &model_number, &firmware_version);
	if (ret < 0) {
		LOG_WRN("舵机 %u (ID %u) PING 失败: %d", servo, id, ret);
		return ret;
	}

	LOG_INF("舵机 %u (ID %u) online: model=%u fw=%u", servo, id, (unsigned int)model_number,
		(unsigned int)firmware_version);

	if (model_number != DXL_MODEL_XM430_W350) {
		LOG_WRN("检测到的型号不是 XM430-W350-R: %u", (unsigned int)model_number);
	}

	ret = amphix_dynamixel_get_status_return_level(servo, &status_return_level);
	if (ret < 0) {
		LOG_WRN("读取 Status Return Level 失败: %d", ret);
		return ret;
	}

	LOG_INF("Status Return Level=%u", (unsigned int)status_return_level);
	if (status_return_level != DXL_STATUS_RETURN_LEVEL_ALL) {
		ret = amphix_dynamixel_set_status_return_level(servo, DXL_STATUS_RETURN_LEVEL_ALL);
		if (ret < 0) {
			LOG_WRN("设置 Status Return Level 失败: %d", ret);
			return ret;
		}
		LOG_INF("Status Return Level 已设置为 %u",
			(unsigned int)DXL_STATUS_RETURN_LEVEL_ALL);
	}

	ret = amphix_dynamixel_get_operating_mode(servo, &mode);
	if (ret < 0) {
		LOG_WRN("读取 Operating Mode 失败: %d", ret);
		return ret;
	}

	LOG_INF("Operating Mode=%u", (unsigned int)mode);
	if (mode != DXL_MODE_POSITION_CONTROL) {
		ret = amphix_dynamixel_set_torque(servo, false);
		if (ret < 0) {
			LOG_WRN("关闭舵机扭矩失败: %d", ret);
			return ret;
		}

		ret = amphix_dynamixel_set_operating_mode(servo, DXL_MODE_POSITION_CONTROL);
		if (ret < 0) {
			LOG_WRN("设置 Operating Mode 失败: %d", ret);
			return ret;
		}

		LOG_INF("Operating Mode 已切换为 Position Control(%u)",
			(unsigned int)DXL_MODE_POSITION_CONTROL);
	}

	ret = amphix_dynamixel_get_position_limits(servo, &dxl_states[servo].min_position,
						   &dxl_states[servo].max_position);
	if (ret < 0) {
		LOG_WRN("读取位置限位失败: %d", ret);
		return ret;
	}

	ret = amphix_dynamixel_get_present_position(servo, &present_position);
	if (ret < 0) {
		LOG_WRN("读取当前位置失败: %d", ret);
		return ret;
	}

	dxl_states[servo].ready = true;
	LOG_INF("舵机 %u (ID %u) ready: pos=%ld, limit=[%ld, %ld]", servo, id,
		(long)present_position, (long)dxl_states[servo].min_position,
		(long)dxl_states[servo].max_position);

	return 0;
}

int amphix_dynamixel_app_init_all(void)
{
	int ready = 0;

	for (uint8_t servo = 0U; servo < amphix_dynamixel_count(); servo++) {
		if (amphix_dynamixel_app_init(servo) == 0) {
			ready++;
		}
	}

	LOG_INF("%d of %u servos ready", ready, amphix_dynamixel_count());
	return ready;
}

int amphix_dynamixel_app_move(uint8_t servo, int32_t goal_position)
{
	const int ret = dxl_check_goal_position(servo, goal_position);

	return (ret < 0) ? ret : amphix_dynamixel_set_goal_position(servo, goal_position);
}

void amphix_dynamixel_app_move_together(uint8_t servos, const int32_t goal_positions[],
					int results[])
{
	uint8_t valid = 0U;

	for (uint8_t servo = 0U; servo < AMPHIX_DYNAMIXEL_MAX_SERVOS; servo++) {
		if ((servos & BIT(servo)) == 0U) {
			continue;
		}
		results[servo] = dxl_check_goal_position(servo, goal_positions[servo]);
		if (results[servo] == 0) {
			valid |= BIT(servo);
		}
	}

	if (IS_POWER_OF_TWO(valid)) {
		/* This is confirmed by the servo */
		const uint8_t servo = (uint8_t)(find_lsb_set(valid) - 1U);

		results[servo] = amphix_dynamixel_set_goal_position(servo, goal_positions[servo]);
	} else if (valid != 0U) {
		amphix_dynamixel_set_goal_positions(valid, goal_positions, results);
	}
}

int amphix_dynamixel_app_hold(uint8_t servo)
{
	int32_t position;
	int ret;

	if (!amphix_dynamixel_app_is_ready(servo)) {
		return -EAGAIN;
	}

	ret = amphix_dynamixel_get_present_position(servo, &position);
	if (ret < 0) {
		return ret;
	}

	/*
	 * Without torque the servo counts several turns. It goes back to the
	 * position within one turn when the torque is switched on.
	 */
	position %= DXL_COUNTS_PER_TURN;
	if (position < 0) {
		position += DXL_COUNTS_PER_TURN;
	}

	ret = amphix_dynamixel_app_move(servo, position);
	if (ret < 0) {
		return ret;
	}

	return amphix_dynamixel_set_torque(servo, true);
}

void amphix_dynamixel_app_handle_torque(uint8_t id, bool enable)
{
	int ret;

	if (id >= amphix_dynamixel_count()) {
		LOG_DBG("忽略未映射的舵机扭矩命令: joint=%u", id + 1U);
		return;
	}

	if (!amphix_dynamixel_app_is_ready(id)) {
		LOG_WRN("舵机未就绪, 忽略扭矩命令");
		return;
	}

	ret = amphix_dynamixel_set_torque(id, enable);
	if (ret < 0) {
		LOG_ERR("舵机扭矩设置失败: %d", ret);
		return;
	}

	LOG_INF("舵机扭矩已%s", enable ? "使能" : "关闭");
}

void amphix_dynamixel_app_handle_goal_position(uint8_t id, int32_t goal_position)
{
	int ret;
	int32_t present_position;

	if (id >= amphix_dynamixel_count()) {
		LOG_DBG("忽略未映射的舵机位置命令: joint=%u", id + 1U);
		return;
	}

	if (!amphix_dynamixel_app_is_ready(id)) {
		LOG_WRN("舵机未就绪, 忽略位置命令");
		return;
	}

	if (dxl_check_goal_position(id, goal_position) < 0) {
		LOG_WRN("舵机目标位置越界: goal=%ld, limit=[%ld, %ld]",
			(long)goal_position,
			(long)dxl_states[id].min_position,
			(long)dxl_states[id].max_position);
		return;
	}

	ret = amphix_dynamixel_set_goal_position(id, goal_position);
	if (ret < 0) {
		LOG_ERR("舵机目标位置设置失败: %d", ret);
		return;
	}

	ret = amphix_dynamixel_get_present_position(id, &present_position);
	if (ret < 0) {
		LOG_WRN("舵机位置回读失败: %d", ret);
		return;
	}

	LOG_INF("舵机目标位置=%ld, 当前回读位置=%ld",
		(long)goal_position, (long)present_position);
}

int amphix_dynamixel_app_handle_position_read(uint8_t id, int32_t *position)
{
	int ret;
	int32_t present_position;

	if (id >= amphix_dynamixel_count()) {
		LOG_DBG("忽略未映射的舵机读位置命令: joint=%u", id + 1U);
		return -ENOENT;
	}

	if (!amphix_dynamixel_app_is_ready(id)) {
		LOG_WRN("舵机未就绪, 忽略读位置命令");
		return -EAGAIN;
	}

	if (position == NULL) {
		return -EINVAL;
	}

	ret = amphix_dynamixel_get_present_position(id, &present_position);
	if (ret < 0) {
		LOG_ERR("读取舵机当前位置失败: %d", ret);
		return ret;
	}

	*position = present_position;
	LOG_INF("舵机当前位置=%ld", (long)present_position);
	return 0;
}
