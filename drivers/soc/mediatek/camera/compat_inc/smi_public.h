/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BG_SMI_PUBLIC_H__
#define __BG_SMI_PUBLIC_H__

#define SMI_LARB0	0
#define SMI_LARB1	1
#define SMI_LARB2	2
#define SMI_LARB3	3
#define SMI_LARB4	4
#define SMI_LARB5	5
#define SMI_LARB6	6
#define SMI_LARB7	7

int bg_smi_larb_enable(u32 larb_id, const char *user);
int bg_smi_larb_disable(u32 larb_id, const char *user);

static inline s32 smi_bus_prepare_enable(const u32 id, const char *user)
{
	return bg_smi_larb_enable(id, user);
}
static inline s32 smi_bus_disable_unprepare(const u32 id, const char *user)
{
	return bg_smi_larb_disable(id, user);
}
static inline void smi_debug_bus_hang_detect(const bool gce, char *name) {}
static inline int smi_mm_first_get(void) { return 1; }
#endif
