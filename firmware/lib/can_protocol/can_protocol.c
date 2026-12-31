/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Core of the CAN protocol: owns the CAN controller, passes the commands to the modules
 * and collects the reports the host has requested. The controller only answers: nothing
 * is sent without a request of the host, except for the result of the motor detection.
 * Every command is answered, with the requested reports or with its result.
 *
 * Commands and reports are processed by two threads. Sending can wait for the bus, and a
 * command such as switching the motor off must not wait for that.
 */

#include "can_module.h"

#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>

#include <amphix/storage.h>

LOG_MODULE_REGISTER(can_protocol, CONFIG_AMPHIX_CAN_PROTOCOL_LOG_LEVEL);

#define RX_QUEUE_LEN 32
#define TX_TIMEOUT   K_MSEC(5)

/* A servo or motor command can be answered later than RX_QUEUE_LEN others */
#define ANSWER_QUEUE_LEN 64
/* Longest wait for the answers before the bitrate is changed */
#define FLUSH_MS         50

/* Files on the external flash. Separate, so that a change of one keeps the other. */
#define FILE_ID      "can-id"
#define FILE_BITRATE "can-bitrate"
#define FILE_VERSION 1U

/* The external flash is formatted at the first start */
#define STORAGE_TIMEOUT K_SECONDS(5)

/* Writing a file needs about 1.8 KB */
#define STORE_STACK_SIZE 3072
/* Below all threads that use the CAN bus */
#define STORE_PRIORITY   K_PRIO_PREEMPT(10)

/* Bits 16 to 28 of the frame ID are 0. Bit 15 is set in reports, which are not received. */
#define FILTER_MASK (CAN_EXT_ID_MASK & ~0x7F00U)

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

CAN_MSGQ_DEFINE(rx_msgq, RX_QUEUE_LEN);

static const struct can_module *modules[CAN_MODULE_COUNT];

/* Data of CAN_REPORT_ANSWER */
struct answer {
	uint8_t len;
	uint8_t data[4]; /* Command, CAN_RESULT_... and details */
};

K_MSGQ_DEFINE(answer_msgq, sizeof(struct answer), ANSWER_QUEUE_LEN, 1);

/* Frames that the CAN controller has not sent yet */
static atomic_t tx_pending;

/* Requested reports of each module */
static atomic_t pending_reports[CAN_MODULE_COUNT];
static K_SEM_DEFINE(report_sem, 0, 1);

static K_THREAD_STACK_DEFINE(rx_stack, CONFIG_AMPHIX_CAN_PROTOCOL_STACK_SIZE);
static struct k_thread rx_thread;
static K_THREAD_STACK_DEFINE(report_stack, CONFIG_AMPHIX_CAN_PROTOCOL_STACK_SIZE);
static struct k_thread report_thread;

/* Changes of the ID and the bitrate, from the bus and from the shell */
static K_MUTEX_DEFINE(config_mutex);
static uint8_t controller_id;
static int id_filter = -1;
static uint32_t bitrate;
static bool started;

/* Held while a file is written, so that the last change is also stored last */
static K_MUTEX_DEFINE(store_mutex);
static K_THREAD_STACK_DEFINE(store_stack, STORE_STACK_SIZE);
static struct k_work_q store_queue;

/* --- sending ------------------------------------------------------------- */

/*
 * can_send() without a callback waits until another node has acknowledged the frame,
 * which is forever when no other node is on the bus.
 */
static void tx_done(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(error);
	ARG_UNUSED(user_data);

	(void)atomic_dec(&tx_pending);
}

int can_module_send(uint8_t report, const uint8_t *data, uint8_t len)
{
	struct can_frame frame = {
		.id = ((uint32_t)report << 8) | controller_id,
		.dlc = len,
		.flags = CAN_FRAME_IDE,
	};

	int ret;

	if (len > CAN_MAX_DLC) {
		return -EINVAL;
	}

	memcpy(frame.data, data, len);
	(void)atomic_inc(&tx_pending);
	ret = can_send(can_dev, &frame, TX_TIMEOUT, tx_done, NULL);
	if (ret < 0) {
		(void)atomic_dec(&tx_pending);
	}

	return ret;
}

static uint8_t result_code(int result)
{
	switch (result) {
	case 0:
		return CAN_RESULT_OK;
	case -ENOSYS:
		return CAN_RESULT_UNKNOWN;
	case -EINVAL:
	case -ERANGE:
		return CAN_RESULT_INVALID;
	case -EAGAIN:
		return CAN_RESULT_NOT_READY;
	case -EPERM:
		return CAN_RESULT_NOT_ALLOWED;
	case -EBUSY:
		return CAN_RESULT_BUSY;
	case -ECANCELED:
		return CAN_RESULT_REPLACED;
	case -ETIMEDOUT:
		return CAN_RESULT_NO_REPLY;
	default:
		return CAN_RESULT_FAILED;
	}
}

static void put_answer(const struct answer *answer)
{
	if (k_msgq_put(&answer_msgq, answer, K_NO_WAIT) != 0) {
		LOG_WRN_RATELIMIT("Answer to command 0x%02x dropped, the bus is too busy",
				  answer->data[0]);
	}
	k_sem_give(&report_sem);
}

void can_module_answer(uint8_t command, int result)
{
	const struct answer answer = {
		.len = 2U,
		.data = {command, result_code(result)},
	};

	put_answer(&answer);
}

void can_module_answer_details(uint8_t command, int result, uint8_t detail0, uint8_t detail1)
{
	const struct answer answer = {
		.len = 4U,
		.data = {command, result_code(result), detail0, detail1},
	};

	put_answer(&answer);
}

static void send_answers(void)
{
	struct answer answer;

	/* Removed after it was sent, so that flush() does not miss it */
	while (k_msgq_peek(&answer_msgq, &answer) == 0) {
		(void)can_module_send(CAN_REPORT_ANSWER, answer.data, answer.len);
		(void)k_msgq_get(&answer_msgq, &answer, K_NO_WAIT);
	}
}

/* Waits until the answers have been sent */
static void flush(void)
{
	for (int i = 0; i < FLUSH_MS; i++) {
		if (k_msgq_num_used_get(&answer_msgq) == 0U && atomic_get(&tx_pending) <= 0) {
			break;
		}
		k_msleep(1);
	}
}

void can_module_request_reports(uint8_t module, uint8_t reports)
{
	(void)atomic_or(&pending_reports[module], reports);
	k_sem_give(&report_sem);
}

static void report_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		(void)k_sem_take(&report_sem, K_FOREVER);
		send_answers();

		for (int i = 0; i < CAN_MODULE_COUNT; i++) {
			const uint8_t reports = (uint8_t)atomic_clear(&pending_reports[i]);

			if (reports != 0U && modules[i] != NULL) {
				modules[i]->report(reports);
				/* Not only after all reports, which can take 7 ms */
				send_answers();
			}
		}
	}
}

/* --- receiving ----------------------------------------------------------- */

static void rx_thread_entry(void *p1, void *p2, void *p3)
{
	struct can_frame frame;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		(void)k_msgq_get(&rx_msgq, &frame, K_FOREVER);

		/* The filters only let commands for this controller pass */
		const uint8_t command = (uint8_t)(frame.id >> 8);
		const struct can_module *module = modules[command / 0x10U];
		const uint8_t len = MIN(frame.dlc, CAN_MAX_DLC);
		uint8_t data[CAN_MAX_DLC] = {0};
		int ret = -ENOSYS;

		if (module != NULL && module->command != NULL) {
			memcpy(data, frame.data, len);
			ret = module->command(command % 0x10U, data, len);
		}
		if (ret != CAN_ANSWER_LATER) {
			can_module_answer(command, ret);
		}
	}
}

static int add_filter(uint8_t id)
{
	const struct can_filter filter = {
		.id = id,
		.mask = FILTER_MASK,
		.flags = CAN_FILTER_IDE,
	};

	return can_add_rx_filter_msgq(can_dev, &rx_msgq, &filter);
}

/* --- ID and bitrate ------------------------------------------------------ */

static bool bitrate_valid(uint32_t value)
{
	static const uint32_t valid[] = {10000,  20000,  50000,  75000,  100000,
					 125000, 250000, 500000, 1000000};

	for (size_t i = 0; i < ARRAY_SIZE(valid); i++) {
		if (value == valid[i]) {
			return true;
		}
	}

	return false;
}

/* Different for each chip, so that new controllers can usually share a bus at once */
static uint8_t default_id(void)
{
	uint8_t uid[16];
	const ssize_t len = hwinfo_get_device_id(uid, sizeof(uid));

	return (len > 0) ? (crc32_c(0, uid, (size_t)len, true, true) & 0x7FU) : 0U;
}

/* Returns true if there is a stored value. It is normal that there is none. */
static bool load_file(const char *file, void *data, size_t len)
{
	const int ret = amphix_storage_config_load(file, FILE_VERSION, data, len);

	if (ret < 0 && ret != -ENOENT) {
		LOG_ERR("Reading %s failed: %d, using the default", file, ret);
	}

	return ret == 0;
}

static void load_config(void)
{
	uint8_t stored_id;
	uint32_t stored_bitrate;
	int ret;

	controller_id = default_id();
	bitrate = DT_PROP_OR(DT_CHOSEN(zephyr_canbus), bitrate, CONFIG_CAN_DEFAULT_BITRATE);

	ret = amphix_storage_wait_ready(STORAGE_TIMEOUT);
	if (ret < 0) {
		LOG_ERR("The external flash does not work: %d, using the default ID and bitrate",
			ret);
		return;
	}

	if (load_file(FILE_ID, &stored_id, sizeof(stored_id)) && stored_id != CAN_ID_ALL) {
		controller_id = stored_id;
	}
	if (load_file(FILE_BITRATE, &stored_bitrate, sizeof(stored_bitrate)) &&
	    bitrate_valid(stored_bitrate)) {
		bitrate = stored_bitrate;
	}
}

static int store_id(void)
{
	uint8_t value;
	int ret;

	k_mutex_lock(&store_mutex, K_FOREVER);
	value = controller_id;
	ret = amphix_storage_config_save(FILE_ID, FILE_VERSION, &value, sizeof(value));
	k_mutex_unlock(&store_mutex);

	return ret;
}

static int store_bitrate(void)
{
	uint32_t value;
	int ret;

	k_mutex_lock(&store_mutex, K_FOREVER);
	value = bitrate;
	ret = amphix_storage_config_save(FILE_BITRATE, FILE_VERSION, &value, sizeof(value));
	k_mutex_unlock(&store_mutex);

	return ret;
}

static void store_bitrate_handler(struct k_work *work)
{
	const int ret = store_bitrate();

	ARG_UNUSED(work);

	if (ret < 0) {
		LOG_ERR("Storing the bitrate failed: %d", ret);
	}
}

static K_WORK_DEFINE(store_bitrate_work, store_bitrate_handler);

uint8_t can_protocol_get_id(void)
{
	return controller_id;
}

int can_protocol_set_id(uint8_t id)
{
	int filter;
	int ret;

	if (id == CAN_ID_ALL) {
		return -EINVAL;
	}
	if (!started) {
		return -EAGAIN;
	}

	k_mutex_lock(&config_mutex, K_FOREVER);

	/* The new filter first, so that the old ID stays usable if there is an error */
	filter = add_filter(id);
	if (filter < 0) {
		ret = filter;
	} else {
		can_remove_rx_filter(can_dev, id_filter);
		id_filter = filter;
		controller_id = id;
		ret = 0;
	}

	k_mutex_unlock(&config_mutex);

	return (ret == 0) ? store_id() : ret;
}

uint32_t can_protocol_get_bitrate(void)
{
	return bitrate;
}

/* Does not store the bitrate */
static int change_bitrate(uint32_t value, uint32_t pause_ms)
{
	int start_ret;
	int ret;

	if (!bitrate_valid(value)) {
		return -EINVAL;
	}
	if (!started) {
		return -EAGAIN;
	}

	k_mutex_lock(&config_mutex, K_FOREVER);

	flush();
	(void)can_stop(can_dev);
	k_msleep((int32_t)pause_ms);

	ret = can_set_bitrate(can_dev, value);
	if (ret == 0) {
		bitrate = value;
	}

	/* With the previous bitrate after an error */
	start_ret = can_start(can_dev);

	k_mutex_unlock(&config_mutex);

	return (ret == 0) ? start_ret : ret;
}

int can_protocol_set_bitrate(uint32_t value, uint32_t pause_ms)
{
	const int ret = change_bitrate(value, pause_ms);

	return (ret == 0) ? store_bitrate() : ret;
}

/* --- system module ------------------------------------------------------- */

static int system_command(uint8_t n, const uint8_t *data, uint8_t len)
{
	uint32_t new_bitrate;
	int ret;

	switch (CAN_CMD(CAN_MODULE_SYSTEM, n)) {
	case CAN_CMD_POLL:
		if (len == 0U) {
			can_module_request_reports(CAN_MODULE_SYSTEM, BIT(0));
		}
		for (uint8_t i = 0U; i < len; i++) {
			if (data[i] != 0U) {
				can_module_request_reports(i, data[i]);
			}
		}
		/* The reports are the answer */
		return CAN_ANSWER_LATER;

	case CAN_CMD_SET_BITRATE:
		new_bitrate = sys_get_be16(&data[0]) * 1000U;
		if ((len != 4U && len != 8U) || !bitrate_valid(new_bitrate)) {
			return -EINVAL;
		}
		/* Now, because the host may not use the new bitrate yet after the change */
		can_module_answer(CAN_CMD_SET_BITRATE, 0);
		/* May block this thread, because no frames arrive during the pause */
		ret = change_bitrate(new_bitrate, sys_get_be16(&data[2]));
		if (ret < 0) {
			LOG_ERR("Changing the bitrate to %u failed: %d", new_bitrate, ret);
		} else {
			LOG_INF("Bitrate changed to %u", new_bitrate);
			/* This thread must not wait for the flash */
			(void)k_work_submit_to_queue(&store_queue, &store_bitrate_work);
		}
		return CAN_ANSWER_LATER;

	default:
		return -ENOSYS;
	}
}

static void system_report(uint8_t reports)
{
	uint8_t buf[6] = {CAN_PROTOCOL_VERSION};

	if ((reports & BIT(0)) == 0U) {
		return;
	}

	for (int i = 0; i < CAN_MODULE_COUNT; i++) {
		if (modules[i] != NULL) {
			buf[1] |= BIT(i);
		}
	}
	sys_put_be32(k_uptime_get_32(), &buf[2]);

	(void)can_module_send(CAN_REPORT_INFO, buf, sizeof(buf));
}

CAN_MODULE_DEFINE(system_module) = {
	.name = "system",
	.number = CAN_MODULE_SYSTEM,
	.command = system_command,
	.report = system_report,
};

/* --- start --------------------------------------------------------------- */

static int start_can(void)
{
	int all_filter;
	int ret;

	id_filter = add_filter(controller_id);
	all_filter = add_filter(CAN_ID_ALL);
	if (id_filter < 0 || all_filter < 0) {
		LOG_ERR("CAN filters failed: %d %d", id_filter, all_filter);
		return -ENOSPC;
	}

	ret = can_set_bitrate(can_dev, bitrate);
	if (ret < 0) {
		LOG_ERR("CAN bitrate %u is not supported: %d", bitrate, ret);
		return ret;
	}

	ret = can_start(can_dev);
	if (ret < 0) {
		LOG_ERR("CAN start failed: %d", ret);
	}

	return ret;
}

int amphix_can_protocol_init(void)
{
	static const struct k_work_queue_config store_config = {.name = "can_store"};
	int ret;

	if (started) {
		return -EALREADY;
	}
	if (!device_is_ready(can_dev)) {
		LOG_ERR("CAN device is not ready");
		return -ENODEV;
	}

	load_config();

	STRUCT_SECTION_FOREACH(can_module, module) {
		__ASSERT(modules[module->number] == NULL, "module number %u is used twice",
			 module->number);
		modules[module->number] = module;
		if (module->init != NULL) {
			module->init();
		}
	}

	ret = start_can();
	if (ret < 0) {
		return ret;
	}
	started = true;

	k_work_queue_start(&store_queue, store_stack, K_THREAD_STACK_SIZEOF(store_stack),
			   STORE_PRIORITY, &store_config);
	k_thread_create(&rx_thread, rx_stack, K_THREAD_STACK_SIZEOF(rx_stack), rx_thread_entry,
			NULL, NULL, NULL, CONFIG_AMPHIX_CAN_PROTOCOL_RX_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&rx_thread, "can_rx");
	k_thread_create(&report_thread, report_stack, K_THREAD_STACK_SIZEOF(report_stack),
			report_thread_entry, NULL, NULL, NULL,
			CONFIG_AMPHIX_CAN_PROTOCOL_REPORT_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&report_thread, "can_report");

	LOG_INF("CAN protocol started, ID %u, %u bit/s", controller_id, bitrate);

	return 0;
}
