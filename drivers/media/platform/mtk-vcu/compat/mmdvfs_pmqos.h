/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCU_COMPAT_MMDVFS_PMQOS_H_
#define _MTK_VCU_COMPAT_MMDVFS_PMQOS_H_
#include <linux/types.h>
#define MAX_FREQ_STEP 16
#define PM_QOS_VDEC_FREQ 0
#define PM_QOS_VENC_FREQ 1
struct mtk_pm_qos_request { int dummy; };
static inline void mtk_pm_qos_add_request(struct mtk_pm_qos_request *r, int c, int v) {}
static inline void mtk_pm_qos_update_request(struct mtk_pm_qos_request *r, int v) {}
static inline void mtk_pm_qos_remove_request(struct mtk_pm_qos_request *r) {}
static inline int mmdvfs_qos_get_freq_steps(int c, u64 *steps, u32 *size) { *size = 0; return 0; }
#endif
