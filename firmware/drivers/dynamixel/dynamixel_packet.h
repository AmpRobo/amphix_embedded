/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef AMPHIX_DYNAMIXEL_PACKET_H_
#define AMPHIX_DYNAMIXEL_PACKET_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AMPHIX_DYNAMIXEL_HEADER_SIZE     4U
/* The longest is a sync write of 4 bytes to 8 servos: 4 + 8 x 5 bytes */
#define AMPHIX_DYNAMIXEL_MAX_PARAMS      44U
#define AMPHIX_DYNAMIXEL_MAX_PACKET_SIZE 72U

/* Addresses all servos, only for instructions that name the servos in the parameters */
#define AMPHIX_DYNAMIXEL_BROADCAST_ID 0xFEU

#define AMPHIX_DYNAMIXEL_INST_PING       0x01U
#define AMPHIX_DYNAMIXEL_INST_READ       0x02U
#define AMPHIX_DYNAMIXEL_INST_WRITE      0x03U
#define AMPHIX_DYNAMIXEL_INST_SYNC_READ  0x82U
#define AMPHIX_DYNAMIXEL_INST_SYNC_WRITE 0x83U

#define AMPHIX_DYNAMIXEL_STATUS_INST 0x55U

struct amphix_dynamixel_status_packet {
	uint8_t id;
	uint8_t error;
	bool alert;
	uint8_t params[AMPHIX_DYNAMIXEL_MAX_PARAMS];
	size_t param_len;
};

size_t amphix_dynamixel_build_instruction_packet(uint8_t id, uint8_t instruction,
						 const uint8_t *params,
						 size_t param_len, uint8_t *out,
						 size_t out_size);

int amphix_dynamixel_parse_status_packet(const uint8_t *packet, size_t packet_len,
					 struct amphix_dynamixel_status_packet *status);

int amphix_dynamixel_map_status_error(uint8_t error);

#endif /* AMPHIX_DYNAMIXEL_PACKET_H_ */
