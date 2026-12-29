/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_OPLUS_PROJECT_H_
#define _COMPAT_OPLUS_PROJECT_H_

#include <linux/types.h>

enum {
	OPPO_20682 = 20682,
	OPERATOR_UNKOWN = 0,
	OPERATOR_20682_ASIA_SIMPLE = 140,
	OPERATOR_20682_All_BAND = 141,
	OPERATOR_20682_All_BAND_VIETNAM = 142,
	OPERATOR_20682_SALA_A_ASIA_SIMPLE = 143,
	OPERATOR_20682_SALA_A_All_BAND = 144,
	OPERATOR_20682_SALA_A_All_BAND_VIETNAM = 145,
	OPERATOR_20682_SALA_All_BAND_NFC = 146,
	OPERATOR_20682_SALA_A_INTERNATIONAL = 147,
	OPERATOR_20682_SALA_LITE_INTERNATIONAL = 148,
	OPERATOR_20682_SALA_THAILAND = 149,
	OPERATOR_20682_SALA_ASIA_SIMPLE_THERR_CAMERA = 90,
	OPERATOR_20682_SALA_INTERNATIONAL_NFC_THERR_CAMERA = 92,
	OPERATOR_20682_SALA_LITE_VODAFONE = 94,
};

static inline unsigned int get_project(void)
{
	return 20682;
}

static inline int is_project(int project)
{
	return project == 20682;
}

static inline int get_Operator_Version(void)
{
	return 143;
}

static inline int get_PCB_Version(void)
{
	return 10;
}

static inline int register_device_proc(const char *name, const char *version,
				       const char *manufacture)
{
	return 0;
}

#endif /* _COMPAT_OPLUS_PROJECT_H_ */
