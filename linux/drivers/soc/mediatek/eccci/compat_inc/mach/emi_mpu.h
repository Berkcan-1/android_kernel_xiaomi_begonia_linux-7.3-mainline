#ifndef _MACH_EMI_MPU_H_
#define _MACH_EMI_MPU_H_
#define SET_ACCESS_PERMISSON(lock, d7, d6, d5, d4, d3, d2, d1, d0) 0
#define FORBIDDEN 0
#define NO_PROTECTION 0
#define SEC_R_NSEC_R 0
#define SEC_RW 0
#define LOCK 1
#define UNLOCK 0
struct emi_region_info_t { unsigned long long start, end; unsigned int region; unsigned int apc[16]; };
static inline int emi_mpu_set_protection(struct emi_region_info_t *info) { return 0; }
static inline int emi_mpu_set_region_protection(unsigned long long s, unsigned long long e, int r, unsigned int a) { return 0; }
#endif
