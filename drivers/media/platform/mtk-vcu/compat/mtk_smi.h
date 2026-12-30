/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCU_COMPAT_MTK_SMI_H_
#define _MTK_VCU_COMPAT_MTK_SMI_H_
#include <linux/list.h>
#define SMI_LARB0 0
#define SMI_LARB1 1
#define SMI_LARB2 2
#define SMI_LARB3 3
#define SMI_LARB4 4
#define SMI_LARB5 5
struct mm_qos_request { struct list_head list; };
static inline int smi_bus_prepare_enable(int larb, const char *name) { return 0; }
static inline int smi_bus_disable_unprepare(int larb, const char *name) { return 0; }
static inline int mm_qos_add_request(struct plist_head *l, struct mm_qos_request *r, int p) { return 0; }
static inline int mm_qos_set_request(struct mm_qos_request *r, int bw, int hrt, int comp) { return 0; }
static inline int mm_qos_update_all_request(struct plist_head *l) { return 0; }
static inline int mm_qos_update_all_request_zero(struct plist_head *l) { return 0; }
static inline void mm_qos_remove_all_request(struct plist_head *l) {}
static inline void plist_head_init_unused(void) {}

#define BW_COMP_NONE 0
#define BW_COMP_DEFAULT 1
#define SMI_HW_VDEC_MC_EXT 0
#define SMI_HW_VDEC_UFO_EXT 1
#define SMI_HW_VDEC_PP_EXT 2
#define SMI_HW_VDEC_PRED_RD_EXT 3
#define SMI_HW_VDEC_PRED_WR_EXT 4
#define SMI_HW_VDEC_PPWRAP_EXT 5
#define SMI_HW_VDEC_TILE_EXT 6
#define SMI_HW_VDEC_VLD_EXT 7
#define SMI_HW_VDEC_VLD2_EXT 8
#define SMI_HW_VDEC_AVC_MV_EXT 9
#define SMI_HW_VDEC_UFO_ENC_EXT 10
#define SMI_HW_VDEC_RG_CTRL_DMA_EXT 11
#define SMI_VENC_RCPU 0
#define SMI_VENC_REC 1
#define SMI_VENC_BSDMA 2
#define SMI_VENC_SV_COMV 3
#define SMI_VENC_RD_COMV 4
#define SMI_VENC_CUR_LUMA 5
#define SMI_VENC_CUR_CHROMA 6
#define SMI_VENC_REF_LUMA 7
#define SMI_VENC_REF_CHROMA 8
#define SMI_VENC_NBM_RDMA 9
#define SMI_VENC_NBM_WDMA 10
#define SMI_VENC_NBM_RDMA_LITE 11
#define SMI_VENC_NBM_WDMA_LITE 12
#endif
