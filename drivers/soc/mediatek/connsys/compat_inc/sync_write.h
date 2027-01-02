#ifndef _SYNC_WRITE_H_
#define _SYNC_WRITE_H_
#include <linux/io.h>
#define mt_reg_sync_writel(v, a) do { writel((v), (void __iomem *)(a)); mb(); } while (0)
#define mt_reg_sync_writew(v, a) do { writew((v), (void __iomem *)(a)); mb(); } while (0)
#define mt_reg_sync_writeb(v, a) do { writeb((v), (void __iomem *)(a)); mb(); } while (0)
#endif
