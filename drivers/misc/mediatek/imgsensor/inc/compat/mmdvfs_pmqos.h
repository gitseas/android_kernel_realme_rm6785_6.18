/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_MMDVFS_PMQOS_H_
#define _COMPAT_MMDVFS_PMQOS_H_

#include <linux/types.h>
#include <linux/plist.h>
#include <linux/soc/mediatek/mtk-pm-qos.h>

enum {
	PM_QOS_CAM_FREQ = 0,
	PM_QOS_MM_MEMORY_BANDWIDTH,
};

struct mm_qos_request {
	int dummy;
};

static inline void mm_qos_add_request(void *plist, struct mm_qos_request *req, u32 master) {}
static inline void mm_qos_set_request(struct mm_qos_request *req, u32 bw, u32 hrt, int comp) {}
static inline void mm_qos_update_all_request(void *plist) {}
static inline void mm_qos_update_all_request_zero(void *plist) {}
static inline void mm_qos_remove_all_request(void *plist) {}
static inline int mmdvfs_qos_get_freq_steps(u32 pm_qos_class, u64 *freq_steps, u32 *step_size)
{
	if (step_size)
		*step_size = 0;
	return 0;
}
static inline int mmdvfs_qos_get_freq(u32 pm_qos_class)
{
	return 0;
}

#endif /* _COMPAT_MMDVFS_PMQOS_H_ */
