#ifndef _MT_PLAT_MTK_BOOT_COMMON_H_
#define _MT_PLAT_MTK_BOOT_COMMON_H_
#define NORMAL_BOOT 0
#define META_BOOT 1
#define RECOVERY_BOOT 2
#define FACTORY_BOOT 4
#define ADVMETA_BOOT 5
#define ATE_FACTORY_BOOT 6
#define KERNEL_POWER_OFF_CHARGING_BOOT 8
#define LOW_POWER_OFF_CHARGING_BOOT 9
#define BOOTDEV_UFS 2
extern unsigned int get_boot_mode(void);
extern unsigned int get_boot_type(void);
extern int is_meta_mode(void);
extern int is_advanced_meta_mode(void);
#endif
