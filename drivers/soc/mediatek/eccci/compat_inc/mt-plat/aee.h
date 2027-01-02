#ifndef _MT_PLAT_AEE_H_
#define _MT_PLAT_AEE_H_
#define DB_OPT_DEFAULT 0
#define DB_OPT_FTRACE 0
#define DB_OPT_DUMPSYS_ACTIVITY 0
#define aee_kernel_warning_api(file, line, db_opt, module, msg, ...) do {} while (0)
#define aee_kernel_exception_api(file, line, db_opt, module, msg, ...) do {} while (0)
#define aee_kernel_exception(module, msg, ...) do {} while (0)
#define aee_kernel_warning(module, msg, ...) do {} while (0)
#define aee_sram_printk(fmt, ...) do {} while (0)
#endif
