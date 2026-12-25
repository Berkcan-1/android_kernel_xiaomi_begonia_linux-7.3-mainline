#ifndef _CONNSYS_LINUX7_COMPAT_H_
#include <linux/sched/clock.h>
#define _CONNSYS_LINUX7_COMPAT_H_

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

#ifndef ioremap_nocache
#define ioremap_nocache(addr, size) ioremap((addr), (size))
#endif

#ifndef del_timer
#define del_timer(t) timer_delete(t)
#endif
#ifndef del_timer_sync
#define del_timer_sync(t) timer_delete_sync(t)
#endif

/* Compat timeval for legacy MTK osal/wmt code */
#ifndef _CONNSYS_TIMEVAL_DEFINED
#define _CONNSYS_TIMEVAL_DEFINED
struct timeval {
	long tv_sec;
	long tv_usec;
};
static inline void do_gettimeofday(struct timeval *tv)
{
	struct timespec64 ts;
	ktime_get_real_ts64(&ts);
	tv->tv_sec = (long)ts.tv_sec;
	tv->tv_usec = (long)(ts.tv_nsec / 1000);
}
#endif

/* Legacy rtc_time_to_tm -> rtc_time64_to_tm */
static inline void rtc_time_to_tm(unsigned long time, struct rtc_time *tm)
{
	rtc_time64_to_tm((time64_t)time, tm);
}

/* Legacy get_fs/set_fs no-ops (Linux 5.10+ removed KERNEL_DS) */
#ifndef KERNEL_DS
typedef unsigned long mm_segment_t;
#define KERNEL_DS 0UL
static inline mm_segment_t get_fs(void) { return 0; }
static inline void set_fs(mm_segment_t fs) { (void)fs; }
#endif

#endif

#ifndef from_timer
#define from_timer(var, callback_timer, timer_fieldname) \
	timer_container_of(var, callback_timer, timer_fieldname)
#endif

static inline char *bg_compat_strncpy(char *dst, const char *src, size_t n)
{
	size_t i;
	for (i = 0; i < n && src[i]; i++)
		dst[i] = src[i];
	for (; i < n; i++)
		dst[i] = '\0';
	return dst;
}
#undef strncpy
#define strncpy(d, s, n) bg_compat_strncpy((d), (s), (n))

#ifndef FB_EVENT_BLANK
#define FB_EVENT_BLANK 0x09
#endif

#define KERNEL_clk_buf_ctrl(id, en) clk_buf_ctrl((id), (en))
#define KERNEL_pmic_ldo_vcn18_lp(a, b, c, d) pmic_ldo_vcn18_lp((a), (b), (c), (d))
#define KERNEL_pmic_ldo_vcn33_1_lp(a, b, c, d) pmic_ldo_vcn33_1_lp((a), (b), (c), (d))
#define KERNEL_pmic_ldo_vcn33_2_lp(a, b, c, d) pmic_ldo_vcn33_2_lp((a), (b), (c), (d))
#define KERNEL_pmic_set_register_value(a, b) pmic_set_register_value((a), (b))
#define KERNEL_pmic_get_register_value(a) pmic_get_register_value((a))
#define KERNEL_pmic_config_interface(a, b, c, d) pmic_config_interface((a), (b), (c), (d))
#define KERNEL_pmic_read_interface(a, b, c, d) pmic_read_interface((a), (b), (c), (d))
#define KERNEL_rtc_gpio_enable_32k(u) rtc_gpio_enable_32k(u)
#define KERNEL_rtc_gpio_disable_32k(u) rtc_gpio_disable_32k(u)
#define KERNEL_is_clk_buf_from_pmic() is_clk_buf_from_pmic()
#define KERNEL_clk_buf_dump_clkbuf_log() clk_buf_dump_clkbuf_log()
#define KERNEL_spm_resource_req(u, m) spm_resource_req((u), (m))
#define KERNEL_mt_ppm_sysboost_freq(u, f) mt_ppm_sysboost_freq((u), (f))
#define KERNEL_mt_ppm_sysboost_core(u, c) mt_ppm_sysboost_core((u), (c))
#define KERNEL_enable_4G() enable_4G()
#define KERNEL_emi_mpu_set_protection(i) emi_mpu_set_protection(i)
#define KERNEL_get_smem_phy_start_addr(a, b, c) get_smem_phy_start_addr((a), (b), (c))
#define KERNEL_exec_ccci_kern_func_by_md_id(a, b, c, d) exec_ccci_kern_func_by_md_id((a), (b), (c), (d))

#ifndef CONFIG_RTC_CLASS
#include <linux/alarmtimer.h>
static inline void bg_alarm_start_noop(struct alarm *a, ktime_t t) {}
#define alarm_start(a, t) bg_alarm_start_noop((a), (t))
#endif

extern int bg_spm_mtcmos_ctrl_conn(int enable);
#include <asm/cacheflush.h>
#define __dma_flush_area(addr, sz) \
	dcache_clean_inval_poc((unsigned long)(addr), (unsigned long)(addr) + (sz))
#define __dma_unmap_area(addr, sz, dir) \
	dcache_inval_poc((unsigned long)(addr), (unsigned long)(addr) + (sz))
#define dma_zalloc_coherent(d, s, h, g) dma_alloc_coherent((d), (s), (h), (g))
#ifndef _CONNSYS_TIMESPEC_DEFINED
#define _CONNSYS_TIMESPEC_DEFINED
#define timespec timespec64
#define ktime_to_timespec(kt) ktime_to_timespec64(kt)
#endif
#define strlcpy(d, s, n) strscpy((d), (s), (n))
#define netif_rx_ni(skb) netif_rx(skb)
#define MODULE_SUPPORTED_DEVICE(x)
