/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCU_COMPAT_DMA_CONTIG_H_
#define _MTK_VCU_COMPAT_DMA_CONTIG_H_
#include <media/videobuf2-dma-contig.h>
#define mtk_dma_contig_memops vb2_dma_contig_memops
static inline void mtk_dma_contig_set_secure_mode(struct device *dev, int mode) {}
#endif
