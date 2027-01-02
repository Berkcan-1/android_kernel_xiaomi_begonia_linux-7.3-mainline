/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BG_MMDVFS_PMQOS_H__
#define __BG_MMDVFS_PMQOS_H__
#define PM_QOS_CAM_FREQ 0
static inline int mmdvfs_qos_get_freq_steps(int q, u64 *steps, u32 *cnt)
{
	if (cnt)
		*cnt = 1;
	if (steps)
		steps[0] = 546000000ULL;
	return 0;
}
static inline u64 mmdvfs_qos_get_freq(int q) { return 546000000ULL; }
#endif
