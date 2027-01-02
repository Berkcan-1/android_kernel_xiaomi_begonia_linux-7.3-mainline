#ifndef _PMIC_API_BUCK_H_
#define _PMIC_API_BUCK_H_
static inline int pmic_set_register_value(int flag, int val) { return 0; }
static inline int pmic_get_register_value(int flag) { return 0; }
static inline int pmic_buck_vmodem_lp(int u, int en, int m, int o) { return 0; }
static inline int pmic_ldo_vsram_md_lp(int u, int en, int m, int o) { return 0; }
static inline int pmic_ldo_vfe28_lp(int u, int en, int m, int o) { return 0; }
extern void vmd1_pmic_setting_on(void);
#endif
