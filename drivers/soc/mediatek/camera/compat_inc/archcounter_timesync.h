/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BG_ARCHCOUNTER_TIMESYNC_H__
#define __BG_ARCHCOUNTER_TIMESYNC_H__
#include <linux/ktime.h>
static inline u64 archcounter_timesync_to_monotonic(u64 hwclock)
{
	return ktime_get_ns();
}
static inline u64 archcounter_timesync_to_boot(u64 hwclock)
{
	return ktime_get_boottime_ns();
}
static inline void archcounter_timesync_init(int enable) {}
#endif
