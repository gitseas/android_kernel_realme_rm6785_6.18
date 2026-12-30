/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCU_COMPAT_SMI_PUBLIC_H_
#define _MTK_VCU_COMPAT_SMI_PUBLIC_H_
#include "mtk_smi.h"
static inline int smi_debug_bus_hang_detect(int a, const char *b) { return 0; }
#endif
