#ifndef _MT_PLAT_UPMU_COMMON_H_
#define _MT_PLAT_UPMU_COMMON_H_
#include <linux/begonia-io.h>
static inline unsigned int pmic_config_interface(unsigned int reg, unsigned int val, unsigned int mask, unsigned int shift)
{
	return bg_pmic_update(reg, mask << shift, (val & mask) << shift);
}
static inline unsigned int pmic_read_interface(unsigned int reg, unsigned int *val, unsigned int mask, unsigned int shift)
{
	int raw = bg_pmic_read(reg);

	if (raw < 0)
		return raw;
	if (val)
		*val = ((unsigned int)raw >> shift) & mask;
	return 0;
}
#endif
