#ifndef _AEE_H_
#define _AEE_H_
#define DB_OPT_DEFAULT 0
#define DB_OPT_FTRACE 0
static inline void aee_kernel_warning_api(const char *file, const int line, const int db_opt, const char *module, const char *msg, ...) {}
static inline void aee_kernel_exception_api(const char *file, const int line, const int db_opt, const char *module, const char *msg, ...) {}
static inline void aee_kernel_dal_show(const char *msg) {}
static inline void aee_sram_printk(const char *fmt, ...) {}
#endif
