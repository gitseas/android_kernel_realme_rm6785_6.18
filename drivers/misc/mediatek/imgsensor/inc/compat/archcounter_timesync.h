/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_ARCHCOUNTER_TIMESYNC_H_
#define _COMPAT_ARCHCOUNTER_TIMESYNC_H_

#include <linux/ktime.h>
#include <linux/types.h>

static inline unsigned long long sched_clock_boot(void)
{
	return ktime_get_boottime_ns();
}

static inline unsigned long long get_time_us(void)
{
	return ktime_get_boottime_ns() / 1000ULL;
}

static inline void archcounter_timesync_init(unsigned char status)
{
	(void)status;
}

static inline u64 archcounter_timesync_to_monotonic(u64 hw_ticks)
{
	(void)hw_ticks;
	return ktime_get_ns();
}

static inline u64 archcounter_timesync_to_boot(u64 hw_ticks)
{
	(void)hw_ticks;
	return ktime_get_boottime_ns();
}

#endif /* _COMPAT_ARCHCOUNTER_TIMESYNC_H_ */
