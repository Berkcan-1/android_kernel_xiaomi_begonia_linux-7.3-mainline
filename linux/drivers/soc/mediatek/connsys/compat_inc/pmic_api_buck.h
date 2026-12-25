#ifndef _MTK_PMIC_API_BUCK_H_
#define _MTK_PMIC_API_BUCK_H_
#include <linux/types.h>
enum { SW = 0, SRCLKEN0 = 1, SRCLKEN1 = 2, SRCLKEN2 = 3, SRCLKEN10 = 4 };
enum { SW_OFF = 0, HW_OFF = 0, HW_LP = 1 };
void bg_consys_vcn18_ctrl(int enable);
void bg_consys_vcn33_1_ctrl(int enable);
void bg_consys_vcn33_2_ctrl(int enable);
static inline int pmic_ldo_vcn18_lp(unsigned int user, int op_mode, unsigned char op_en, unsigned char op_cfg) { return 0; }
static inline int pmic_ldo_vcn33_1_lp(unsigned int user, int op_mode, unsigned char op_en, unsigned char op_cfg) { return 0; }
static inline int pmic_ldo_vcn33_2_lp(unsigned int user, int op_mode, unsigned char op_en, unsigned char op_cfg) { return 0; }
#endif
