/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BG_MMPROFILE_H__
#define __BG_MMPROFILE_H__
typedef unsigned int mmp_event;
typedef unsigned int MMP_Event;
enum mmp_log_type {
	MMPROFILE_FLAG_START = 1,
	MMPROFILE_FLAG_END = 2,
	MMPROFILE_FLAG_PULSE = 4,
};
static inline mmp_event mmprofile_register_event(mmp_event parent, const char *name) { return 0; }
static inline void mmprofile_enable_event_recursive(mmp_event event, int enable) {}
static inline void mmprofile_enable_event(mmp_event event, int enable) {}
static inline void mmprofile_enable(int enable) {}
static inline void mmprofile_start(int start) {}
static inline void mmprofile_log_ex(mmp_event event, int type, u32 d1, u32 d2) {}
#define mmprofile_log(e, t) do {} while (0)
#define MMP_RootEvent 0
#define MMP_ROOT_EVENT 0
#endif
