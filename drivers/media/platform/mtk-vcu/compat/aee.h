/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCU_COMPAT_AEE_H_
#define _MTK_VCU_COMPAT_AEE_H_
#define DB_OPT_MMPROFILE_BUFFER 0
#define DB_OPT_NE_JBT_TRACES 0
#define aee_kernel_warning_api(file, line, opt, tag, fmt, args...) \
	pr_warn(tag ": " fmt, ##args)
#endif
