/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Default configurations, the values are in mcconf_default.h and appconf_default.h. */

#ifndef CONF_DEFAULTS_H_
#define CONF_DEFAULTS_H_

#include "datatypes.h"

void conf_defaults_set_mcconf(mc_configuration *conf);
void conf_defaults_set_appconf(app_configuration *conf);

#endif /* CONF_DEFAULTS_H_ */
