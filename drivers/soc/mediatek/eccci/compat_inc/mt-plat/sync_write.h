#ifndef _MT_PLAT_SYNC_WRITE_H_
#define _MT_PLAT_SYNC_WRITE_H_
#include <linux/io.h>
#define mt_reg_sync_writel(v, a) do { writel((v), (a)); mb(); } while (0)
#define mt_reg_sync_writew(v, a) do { writew((v), (a)); mb(); } while (0)
#define mt_reg_sync_writeb(v, a) do { writeb((v), (a)); mb(); } while (0)
#endif
