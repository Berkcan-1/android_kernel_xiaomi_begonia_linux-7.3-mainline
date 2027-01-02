/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_BEGONIA_PM_H
#define _LINUX_BEGONIA_PM_H
#include <linux/types.h>
#ifdef CONFIG_BEGONIA_LAB
void bg_spm_wakeup_pending(void);
#else
static inline void bg_spm_wakeup_pending(void) {}
#endif
struct seq_file;
bool bg_usb_asleep(void);
int bg_scp_clk_snapshot(u32 *v);
int bg_scp_pm_sync(void);
bool bg_ufs_context_ok(void);
void bg_scp_sample(u32 *now, u32 *target, u32 *state);
bool bg_gfx_trial(void);
int bg_mfg_suspend_domains(void);
u32 bg_disp_gate(bool gate);
bool bg_ufs_asleep(void);
bool bg_ufs_can_test(void);
bool bg_ufs_gated(void);
bool bg_ufs_trial(void);
int bg_ufs_xo(bool on);
void bg_ufs_show(struct seq_file *m);
s64 bg_alarm_remaining_ns(void);
#endif
