#ifndef _MACH_MTK_PBM_H_
#define _MACH_MTK_PBM_H_
enum pbm_kicker {
	KR_MD1 = 0,
	KR_MD3 = 1,
};
extern void kicker_pbm_by_md(enum pbm_kicker kicker, bool status);
#endif
