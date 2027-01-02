/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BG_CAM_UPMU_COMMON_H__
#define __BG_CAM_UPMU_COMMON_H__

#define PMIC_RG_BUCK_VS2_VOTER_EN_SET_ADDR	0x18acU
#define PMIC_RG_BUCK_VS2_VOTER_EN_SET_MASK	0xFFFU
#define PMIC_RG_BUCK_VS2_VOTER_EN_SET_SHIFT	0
#define PMIC_RG_BUCK_VS2_VOTER_EN_CLR_ADDR	0x18aeU
#define PMIC_RG_BUCK_VS2_VOTER_EN_CLR_MASK	0xFFFU
#define PMIC_RG_BUCK_VS2_VOTER_EN_CLR_SHIFT	0

extern unsigned int pmic_config_interface(unsigned int RegNum, unsigned int val,
					  unsigned int MASK, unsigned int SHIFT);
#endif
