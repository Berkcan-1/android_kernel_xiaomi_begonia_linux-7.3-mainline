#ifndef _UPMU_COMMON_H_
#define _UPMU_COMMON_H_
#include <linux/types.h>
#define PMIC_RG_LDO_VCN18_LP	0x1c2a
#define PMIC_RG_LDO_VCN33_1_LP	0x1bd8
#define PMIC_RG_LDO_VCN33_2_LP	0x1c08
#define PMIC_RG_LDO_VCN18_EN	0x1c2a
#define PMIC_RG_LDO_VCN33_1_EN	0x1bd8
#define PMIC_RG_LDO_VCN33_2_EN	0x1c08
unsigned int pmic_set_register_value(unsigned int flagname, unsigned int val);
unsigned int pmic_get_register_value(unsigned int flagname);
unsigned int pmic_config_interface(unsigned int RegNum, unsigned int val, unsigned int MASK, unsigned int SHIFT);
unsigned int pmic_read_interface(unsigned int RegNum, unsigned int *val, unsigned int MASK, unsigned int SHIFT);
#endif
