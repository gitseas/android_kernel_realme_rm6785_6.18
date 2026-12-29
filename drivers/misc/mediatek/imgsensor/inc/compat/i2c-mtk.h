/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_I2C_MTK_H_
#define _COMPAT_I2C_MTK_H_

#include <linux/i2c.h>

#define I2C_DIRECTION_FLAG	0x0000
#define I2C_WR_FLAG		0x0001
#define I2C_RS_FLAG		0x0002
#define I2C_DMA_FLAG		0x0004
#define I2C_HS_FLAG		0x0008
#define I2C_A_FILTER_MSG	0x0020

#define mtk_i2c_transfer(adap, msgs, num, ext_flag, timing) \
	i2c_transfer((adap), (msgs), (num))

static inline int hw_trig_i2c_enable(struct i2c_adapter *adap) { return 0; }
static inline int hw_trig_i2c_disable(struct i2c_adapter *adap) { return 0; }

#endif /* _COMPAT_I2C_MTK_H_ */
