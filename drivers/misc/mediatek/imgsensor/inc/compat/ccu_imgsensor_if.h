/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_CCU_IMGSENSOR_IF_H_
#define _COMPAT_CCU_IMGSENSOR_IF_H_

#include <linux/types.h>
#include "kd_imgsensor_define.h"

struct ccu_sensor_info {
	int sensor_type;
	int sensor_id;
	void *i2c_client;
};

static inline void ccu_set_sensor_info(enum IMGSENSOR_SENSOR_IDX idx,
				       struct ccu_sensor_info *info)
{
}

#endif /* _COMPAT_CCU_IMGSENSOR_IF_H_ */
