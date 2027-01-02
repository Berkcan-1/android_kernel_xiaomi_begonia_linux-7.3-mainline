/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_BEGONIA_TRACE_H
#define _LINUX_BEGONIA_TRACE_H
#include <linux/kconfig.h>
#if defined(CONFIG_BEGONIA_LAB) && IS_BUILTIN(CONFIG_PSTORE_RAM)
void bg_pm_stamp(const char *stage, int value);
#else
static inline void bg_pm_stamp(const char *stage, int value) { }
#endif
#endif
