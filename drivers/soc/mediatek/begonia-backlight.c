// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 DISP_PWM0 (0x1100e000) hardware backlight driver for Begonia.
 *
 * Exposes /sys/class/leds/lcd-backlight (max_brightness=2047, 11-bit PWM)
 * matching xiaomi-mt6785-common.dtsi (led_mode=5, led_bits=11) and Android
 * vendor.light-default HAL.
 */
#define pr_fmt(fmt) "begonia-bl: " fmt

#include <linux/begonia-io.h>
#include <linux/io.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/stdarg.h>
#include "begonia-sleep.h"

#define BG_DIAG_SZ 8192
static char bg_diag_buf[BG_DIAG_SZ];
static size_t bg_diag_len;
static DEFINE_SPINLOCK(bg_diag_lock);

void bg_diag_log(const char *fmt, ...)
{
	va_list ap;
	unsigned long flags;
	char tmp[224];
	int n;

	va_start(ap, fmt);
	n = vscnprintf(tmp, sizeof(tmp), fmt, ap);
	va_end(ap);
	if (n <= 0)
		return;

	spin_lock_irqsave(&bg_diag_lock, flags);
	if (bg_diag_len + n >= BG_DIAG_SZ - 1) {
		size_t drop = BG_DIAG_SZ / 2;

		if (drop > bg_diag_len)
			drop = bg_diag_len;
		memmove(bg_diag_buf, bg_diag_buf + drop, bg_diag_len - drop);
		bg_diag_len -= drop;
	}
	memcpy(bg_diag_buf + bg_diag_len, tmp, n);
	bg_diag_len += n;
	bg_diag_buf[bg_diag_len] = '\0';
	spin_unlock_irqrestore(&bg_diag_lock, flags);
}
EXPORT_SYMBOL(bg_diag_log);

static ssize_t bg_diag_read(struct file *file, char __user *ubuf,
			    size_t count, loff_t *ppos)
{
	char *snap;
	size_t len;
	unsigned long flags;
	ssize_t ret;

	snap = kmalloc(BG_DIAG_SZ, GFP_KERNEL);
	if (!snap)
		return -ENOMEM;
	spin_lock_irqsave(&bg_diag_lock, flags);
	len = bg_diag_len;
	memcpy(snap, bg_diag_buf, len);
	spin_unlock_irqrestore(&bg_diag_lock, flags);
	ret = simple_read_from_buffer(ubuf, count, ppos, snap, len);
	kfree(snap);
	return ret;
}

static const struct proc_ops bg_diag_proc_ops = {
	.proc_read = bg_diag_read,
};

#define DISP_PWM_EN_OFF		0x00U
#define DISP_PWM_COMMIT_OFF	0x0CU
#define DISP_PWM_CON_0_OFF	0x18U
#define DISP_PWM_CON_1_OFF	0x1CU

static void __iomem *bg_pwm_base;
static DEFINE_MUTEX(bg_pwm_lock);

static void bg_pwm_apply(u32 level)
{
	u32 con1;

	if (!bg_pwm_base)
		return;
	mutex_lock(&bg_pwm_lock);
	if (level > 2047U)
		level = 2047U;
	con1 = readl(bg_pwm_base + DISP_PWM_CON_1_OFF);
	if ((con1 & 0xfffU) == 0)
		con1 = (con1 & ~0xfffU) | 2047U;
	if (level > 0) {
		con1 = (con1 & ~(0x3fffU << 16)) | (level << 16);
		writel(con1, bg_pwm_base + DISP_PWM_CON_1_OFF);
		writel(1U, bg_pwm_base + DISP_PWM_EN_OFF);
	} else {
		con1 = (con1 & ~(0x3fffU << 16)) | (1U << 16);
		writel(con1, bg_pwm_base + DISP_PWM_CON_1_OFF);
		writel(0U, bg_pwm_base + DISP_PWM_EN_OFF);
	}
	writel(1U, bg_pwm_base + DISP_PWM_COMMIT_OFF);
	writel(0U, bg_pwm_base + DISP_PWM_COMMIT_OFF);
	mutex_unlock(&bg_pwm_lock);
}

extern bool bg_lm36273_ready(void);
extern int bg_lm36273_set(int raw);

static DEFINE_MUTEX(bg_screen_lock);
static int bl_requested = -1, bl_result = -ENODATA;

void bg_bl_stats(struct seq_file *m)
{
	seq_printf(m, "backlight_requested %d\nbacklight_result %d\nlm36273 %d\n",
		   READ_ONCE(bl_requested), READ_ONCE(bl_result), bg_lm36273_ready());
}
static atomic_t bg_screen_on = ATOMIC_INIT(1);

bool bg_screen_is_on(void)
{
	return atomic_read(&bg_screen_on) != 0;
}
EXPORT_SYMBOL(bg_screen_is_on);

static int bg_bl_set(struct led_classdev *cdev, enum led_brightness value)
{
	bool on = value > 0;
	bool prev;
	int ret = 0;

	guard(mutex)(&bg_screen_lock);
	if (on)
		bg_sleep_block(BG_SCREEN_ACTIVE, true);
	prev = atomic_xchg(&bg_screen_on, on);
	if (on != prev) {
		if (on) {
			begonia_cpufreq_set_screen(true);
			begonia_disp_set_screen(true);
			begonia_nvt_set_screen(true);
		} else {
			begonia_nvt_set_screen(false);
			begonia_disp_set_screen(false);
			begonia_cpufreq_set_screen(false);
		}
	}
	if (bg_lm36273_ready()) {
		ret = bg_lm36273_set((int)value);
		bg_diag_log("bl_set lm36273 val=%d ret=%d\n", (int)value, ret);
	} else if (bg_pwm_base) {
		bg_pwm_apply((u32)value);
		bg_diag_log("bl_set pwm val=%u\n", (u32)value);
	} else {
		ret = -ENODEV;
	}
	WRITE_ONCE(bl_requested, (int)value);
	WRITE_ONCE(bl_result, ret);
	if (!on && !ret)
		bg_sleep_block(BG_SCREEN_ACTIVE, false);
	return ret;
}

static struct led_classdev bg_bl_led = {
	.name = "lcd-backlight",
	.max_brightness = 2047,
	.brightness_set_blocking = bg_bl_set,
};

static struct platform_device bg_leds_pdev = {
	.name = "leds-mt65xx",
	.id = PLATFORM_DEVID_NONE,
};

static int __init begonia_backlight_init(void)
{
	void __iomem *infra;
	u32 con0 = 0, con1 = 0, cur = 1024U;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	/* Unmask INFRACFG_AO_DISP_PWM_CG (INFRA2 bit 2, clr offset 0xa8). */
	infra = bg_infra();
	if (infra) {
		writel(BIT(2), infra + 0xa8U);
		iounmap(infra);
		udelay(5);
	}

	bg_pwm_base = bg_bank("/disp_pwm0@1100e000", "mediatek,disp_pwm0", 0x1100e000);
	if (bg_pwm_base) {
		con0 = readl(bg_pwm_base + DISP_PWM_CON_0_OFF);
		con1 = readl(bg_pwm_base + DISP_PWM_CON_1_OFF);
		if (con1 == U32_MAX) {
			iounmap(bg_pwm_base);
			bg_pwm_base = NULL;
		} else {
			u32 pcur = (con1 >> 16) & 0x3fffU;

			if (pcur > 0 && pcur <= 2047U)
				cur = pcur;
		}
	}
	proc_create("begonia_diag", 0444, NULL, &bg_diag_proc_ops);
	bg_bl_led.brightness = cur;

	ret = platform_device_register(&bg_leds_pdev);
	if (ret) {
		bg_diag_log("leds-mt65xx pdev register failed (%d)\n", ret);
		ret = led_classdev_register(NULL, &bg_bl_led);
	} else {
		ret = led_classdev_register(&bg_leds_pdev.dev, &bg_bl_led);
	}
	if (ret) {
		bg_diag_log("lcd-backlight register failed (%d)\n", ret);
		pr_warn("lcd-backlight register failed (%d)\n", ret);
		return ret;
	}
	bg_diag_log("bl init lm36273=%d pwm=%d con0=%#x con1=%#x cur=%u\n",
		    bg_lm36273_ready(), !!bg_pwm_base, con0, con1, cur);
	pr_info("registered /sys/class/leds/lcd-backlight (lm36273=%d pwm=%d con0=%#x con1=%#x cur=%u)\n",
		bg_lm36273_ready(), !!bg_pwm_base, con0, con1, cur);
	return 0;
}
late_initcall(begonia_backlight_init);
