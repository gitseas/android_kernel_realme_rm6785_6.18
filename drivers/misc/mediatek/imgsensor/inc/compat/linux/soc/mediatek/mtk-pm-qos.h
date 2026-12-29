/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_MTK_PM_QOS_H_
#define _COMPAT_MTK_PM_QOS_H_

#include <linux/types.h>

enum {
	MTK_PM_QOS_DDR_OPP = 0,
};

struct mtk_pm_qos_request {
	int dummy;
};

static inline void mtk_pm_qos_add_request(struct mtk_pm_qos_request *req,
					  int pm_qos_class, s32 value)
{
}

static inline void mtk_pm_qos_update_request(struct mtk_pm_qos_request *req,
					     s32 new_value)
{
}

static inline void mtk_pm_qos_remove_request(struct mtk_pm_qos_request *req)
{
}

#endif /* _COMPAT_MTK_PM_QOS_H_ */
