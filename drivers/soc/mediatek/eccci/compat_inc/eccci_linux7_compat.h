/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ECCCI_LINUX7_COMPAT_H_
#define _ECCCI_LINUX7_COMPAT_H_

#include <linux/version.h>
#include <linux/fs.h>
#include <linux/proc_fs.h>
#include <linux/timer.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/device.h>
#include <linux/rtc.h>
#include <linux/ktime.h>
#include <linux/sched/clock.h>
#include <linux/pm_wakeup.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/vmalloc.h>
#include <linux/mm.h>
#include <linux/arm-smccc.h>
#include <asm/cacheflush.h>

#ifndef __inval_dcache_area
#define __inval_dcache_area(addr, sz) \
	dcache_inval_poc((unsigned long)(addr), (unsigned long)(addr) + (sz))
#endif

#ifndef in_irq
#define in_irq() in_hardirq()
#endif

static inline int crystal_exist_status(void) { return 0; }
static inline void init_md_section_level(unsigned int x) { (void)x; }
static inline int gpio_set_debounce(unsigned int g, unsigned int d) { return 0; }

static inline void *vmap_reserved_mem(phys_addr_t start, phys_addr_t size, pgprot_t prot)
{
	unsigned long page_count = PAGE_ALIGN(size) >> PAGE_SHIFT;
	struct page **pages;
	void *vaddr;
	unsigned long i;

	pages = vmalloc(page_count * sizeof(struct page *));
	if (!pages)
		return NULL;
	for (i = 0; i < page_count; i++)
		pages[i] = phys_to_page(start + (i << PAGE_SHIFT));
	vaddr = vmap(pages, page_count, VM_MAP, prot);
	vfree(pages);
	return vaddr;
}

#ifndef ioremap_nocache
#define ioremap_nocache(addr, size) ioremap((addr), (size))
#endif

#ifndef del_timer
#define del_timer(t) timer_delete(t)
#endif
#ifndef del_timer_sync
#define del_timer_sync(t) timer_delete_sync(t)
#endif

#ifndef from_timer
#define from_timer(var, callback_timer, timer_fieldname) \
	timer_container_of(var, callback_timer, timer_fieldname)
#endif

#ifndef _ECCCI_TIMEVAL_DEFINED
#define _ECCCI_TIMEVAL_DEFINED
struct timeval {
	long tv_sec;
	long tv_usec;
};
struct compat_timeval {
	s32 tv_sec;
	s32 tv_usec;
};
static inline void do_gettimeofday(struct timeval *tv)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	tv->tv_sec = (long)ts.tv_sec;
	tv->tv_usec = (long)(ts.tv_nsec / 1000);
}
#endif

#ifndef _ECCCI_TIMESPEC_DEFINED
#define _ECCCI_TIMESPEC_DEFINED
#define timespec timespec64
#define timespec_sub timespec64_sub
#define ktime_to_timespec(kt) ktime_to_timespec64(kt)
#define getnstimeofday(ts) ktime_get_real_ts64(ts)
#endif

static inline void rtc_time_to_tm(unsigned long time, struct rtc_time *tm)
{
	rtc_time64_to_tm((time64_t)time, tm);
}

#ifndef KERNEL_DS
typedef unsigned long mm_segment_t;
#define KERNEL_DS 0UL
static inline mm_segment_t get_fs(void) { return 0; }
static inline void set_fs(mm_segment_t fs) { (void)fs; }
#endif

#define strlcpy(d, s, n) strscpy((d), (s), (n))
static inline char *bg_eccci_strncpy(char *dst, const char *src, size_t n)
{
	size_t i;

	for (i = 0; i < n && src[i]; i++)
		dst[i] = src[i];
	for (; i < n; i++)
		dst[i] = '\0';
	return dst;
}
#undef strncpy
#define strncpy(d, s, n) bg_eccci_strncpy((d), (s), (n))
#define netif_rx_ni(skb) netif_rx(skb)
#define dma_zalloc_coherent(d, s, h, g) dma_alloc_coherent((d), (s), (h), (g))

#ifndef TASK_UNINTERRUPTIBLE
#include <linux/sched.h>
#endif

/* Compat wakeup_source_init/trash for Linux 7.3 (backed by real registered WS) */
extern void bg_eccci_pm_stay_awake(void);
extern void bg_eccci_pm_relax(void);
extern void bg_eccci_pm_wakeup_event(unsigned int msec);
static inline void bg_wakeup_source_init(struct wakeup_source *ws, const char *name)
{
	if (!ws)
		return;
	memset(ws, 0, sizeof(*ws));
	ws->name = name ? name : "ccci";
	spin_lock_init(&ws->lock);
}
static inline void bg_wakeup_source_trash(struct wakeup_source *ws)
{
	(void)ws;
}
#define wakeup_source_init(ws, name) bg_wakeup_source_init((ws), (name))
#define wakeup_source_trash(ws) bg_wakeup_source_trash(ws)
#define __pm_stay_awake(ws) bg_eccci_pm_stay_awake()
#define __pm_relax(ws) bg_eccci_pm_relax()
#define __pm_wakeup_event(ws, msec) bg_eccci_pm_wakeup_event((msec))

/* Compat timer_setup / init_timer */
#define init_timer(t) timer_setup((t), NULL, 0)

/* Compat class_create(THIS_MODULE, name) -> class_create(name) */
#define bg_class_create_1(name) class_create(name)
#define bg_class_create_2(owner, name) class_create(name)
#define bg_class_create_pick(_1, _2, fn, ...) fn
#define class_create(...) \
	bg_class_create_pick(__VA_ARGS__, bg_class_create_2, bg_class_create_1)(__VA_ARGS__)

/* Compat subsys/ATF SMC call */
static inline size_t mt_secure_call(size_t fn, size_t arg0, size_t arg1,
				    size_t arg2, size_t arg3)
{
	struct arm_smccc_res res;

	arm_smccc_smc(fn, arg0, arg1, arg2, arg3, 0, 0, 0, &res);
	return res.a0;
}
#define mt_secure_call_all(fn, a0, a1, a2, a3, r1, r2, r3) \
	mt_secure_call((fn), (a0), (a1), (a2), (a3))

extern int bg_spm_mtcmos_ctrl_md1(int enable);
extern void bg_eccci_ungate_clks(void);

#endif /* _ECCCI_LINUX7_COMPAT_H_ */
