/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_SMI_PUBLIC_H_
#define _COMPAT_SMI_PUBLIC_H_

#include <linux/types.h>

enum {
	SMI_LARB0 = 0,
	SMI_LARB1,
	SMI_LARB2,
	SMI_LARB3,
	SMI_LARB4,
	SMI_LARB5,
	SMI_LARB6,
	SMI_LARB7,
};

static inline int smi_bus_prepare_enable(int larb_id, const char *user_name)
{
	return 0;
}

static inline int smi_bus_disable_unprepare(int larb_id, const char *user_name)
{
	return 0;
}

static inline int smi_debug_bus_hang_detect(bool dump_all, const char *user_name)
{
	return 0;
}

#endif /* _COMPAT_SMI_PUBLIC_H_ */
