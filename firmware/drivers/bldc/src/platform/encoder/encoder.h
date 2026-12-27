/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The board has no encoder input: only the interface the FOC code uses. */

#ifndef ENCODER_ENCODER_H_
#define ENCODER_ENCODER_H_

#include "datatypes.h"

typedef enum {
	ENCODER_TYPE_NONE = 0,
} encoder_type_t;

bool encoder_init(volatile mc_configuration *conf);
void encoder_update_config(volatile mc_configuration *conf);
void encoder_deinit(void);
float encoder_read_deg(void);
float encoder_read_deg_multiturn(void);
void encoder_set_deg(float deg);
encoder_type_t encoder_is_configured(void);
bool encoder_index_found(void);
void encoder_check_faults(volatile mc_configuration *m_conf, bool is_second_motor);

#endif /* ENCODER_ENCODER_H_ */
