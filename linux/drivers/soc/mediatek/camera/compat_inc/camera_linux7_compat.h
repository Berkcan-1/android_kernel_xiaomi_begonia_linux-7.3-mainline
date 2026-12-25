/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CAMERA_LINUX7_COMPAT_H__
#define __CAMERA_LINUX7_COMPAT_H__

#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/proc_fs.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/pm_wakeup.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/ktime.h>
#include <linux/i2c.h>
#include <linux/clk.h>
#include <linux/vmalloc.h>
#include <linux/pm_qos.h>
#include <asm/cacheflush.h>

#ifndef MAX_FREQ_STEP
#define MAX_FREQ_STEP 16
#endif
#ifndef time_to_tm
#define time_to_tm(t, off, tm) time64_to_tm((t), (off), (tm))
#endif
#ifndef from_timer
#define from_timer(var, callback_timer, timer_fieldname) \
	timer_container_of(var, callback_timer, timer_fieldname)
#endif
#ifndef event_trace_printk
#define event_trace_printk(ip, fmt, ...) do { (void)(ip); } while (0)
#endif
#ifndef hex_asc_hi
static inline char bg_hex_asc_hi(u8 x) { return "0123456789abcdef"[(x >> 4) & 0xf]; }
static inline char bg_hex_asc_lo(u8 x) { return "0123456789abcdef"[x & 0xf]; }
#define hex_asc_hi(x) bg_hex_asc_hi(x)
#define hex_asc_lo(x) bg_hex_asc_lo(x)
#endif
#define wakeup_source_add(ws) do { (void)(ws); } while (0)
#define PM_QOS_MM_MEMORY_BANDWIDTH 100
#define PM_QOS_MDP_FREQ            101
#define PM_QOS_IMG_FREQ            102
#define pm_qos_add_request(req, cls, val)    do { (void)(req); (void)(cls); (void)(val); } while (0)
#define pm_qos_update_request(req, val)      do { (void)(req); (void)(val); } while (0)
#define pm_qos_remove_request(req)           do { (void)(req); } while (0)
struct mm_qos_request {
	int dummy;
};
#define mm_qos_add_request(head, req, port) do { (void)(head); (void)(req); (void)(port); } while (0)
#define mm_qos_set_request(req, bw, hrt, comp) do { (void)(req); (void)(bw); (void)(hrt); (void)(comp); } while (0)
#define mm_qos_update_all_request(head) do { (void)(head); } while (0)
#define mm_qos_update_all_request_zero(head) do { (void)(head); } while (0)
#define mm_qos_remove_all_request(head) do { (void)(head); } while (0)

#ifndef __dma_flush_area
#define __dma_flush_area(addr, size) \
	dcache_clean_inval_poc((unsigned long)(addr), (unsigned long)(addr) + (size))
#endif

#ifndef PDE_DATA
#define PDE_DATA(inode) pde_data(inode)
#endif

#ifndef CONFIG_MTK_IMGSENSOR
#define CONFIG_MTK_IMGSENSOR 1
#endif

/* Compat for legacy struct timeval / do_gettimeofday */
struct bg_cam_timeval {
	long tv_sec;
	long tv_usec;
};
#define timeval bg_cam_timeval
static inline void bg_cam_do_gettimeofday(struct bg_cam_timeval *tv)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	tv->tv_sec = (long)ts.tv_sec;
	tv->tv_usec = (long)(ts.tv_nsec / 1000);
}
#define do_gettimeofday bg_cam_do_gettimeofday

/* Bare-metal camera wakelock helpers (avoid embedded struct wakeup_source) */
void bg_cam_pm_stay_awake(void);
void bg_cam_pm_relax(void);

#define wakeup_source_init(ws, name)	do { (void)(ws); (void)(name); } while (0)
#define wakeup_source_trash(ws)		do { (void)(ws); } while (0)
#define __pm_stay_awake(ws)		bg_cam_pm_stay_awake()
#define __pm_relax(ws)			bg_cam_pm_relax()

/* Stub legacy MTK headers */
static inline int get_devinfo_with_index(unsigned int index) { return 0; }
static inline int get_detect_count(void) { return 0; }
static inline void set_detect_count(int c) {}

#ifndef strncpy
static inline char *bg_cam_strncpy(char *dst, const char *src, size_t n)
{
	size_t i;

	for (i = 0; i < n && src[i]; i++)
		dst[i] = src[i];
	for (; i < n; i++)
		dst[i] = '\0';
	return dst;
}
#define strncpy bg_cam_strncpy
#endif

/* Guard CCF clk calls against ERR_PTR(-EPROBE_DEFER) since MT6785 camera
 * clocks are ungated directly via bg_smi_larb_enable().
 */
static inline int bg_safe_clk_prepare_enable(struct clk *c)
{
	return IS_ERR_OR_NULL(c) ? 0 : clk_prepare_enable(c);
}
static inline void bg_safe_clk_disable_unprepare(struct clk *c)
{
	if (!IS_ERR_OR_NULL(c))
		clk_disable_unprepare(c);
}
static inline int bg_safe_clk_prepare(struct clk *c)
{
	return IS_ERR_OR_NULL(c) ? 0 : clk_prepare(c);
}
static inline void bg_safe_clk_unprepare(struct clk *c)
{
	if (!IS_ERR_OR_NULL(c))
		clk_unprepare(c);
}
static inline int bg_safe_clk_enable(struct clk *c)
{
	return IS_ERR_OR_NULL(c) ? 0 : clk_enable(c);
}
static inline void bg_safe_clk_disable(struct clk *c)
{
	if (!IS_ERR_OR_NULL(c))
		clk_disable(c);
}
#define clk_prepare_enable(c)     bg_safe_clk_prepare_enable(c)
#define clk_disable_unprepare(c)  bg_safe_clk_disable_unprepare(c)
#define clk_prepare(c)            bg_safe_clk_prepare(c)
#define clk_unprepare(c)          bg_safe_clk_unprepare(c)
#define clk_enable(c)             bg_safe_clk_enable(c)
#define clk_disable(c)            bg_safe_clk_disable(c)

#endif
