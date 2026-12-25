#ifndef _MT_EMI_API_H_
#define _MT_EMI_API_H_
#include <linux/types.h>
struct emi_region_info_t {
	unsigned long long start;
	unsigned long long end;
	unsigned int region;
	unsigned int apc[4];
};
#define LOCK 1
#define FORBIDDEN 3
#define NO_PROTECTION 0
#define SET_ACCESS_PERMISSION(apc, lock, ...) do { (void)(apc); (void)(lock); } while (0)
static inline int emi_mpu_set_protection(struct emi_region_info_t *info) { return 0; }
#endif
