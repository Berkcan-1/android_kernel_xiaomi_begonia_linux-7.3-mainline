// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6359 LDO_VIBR vibrator driver for Begonia (Linux 7.3).
 * Exposes /sys/class/leds/vibrator/{activate,duration,state} for Android Vibrator HAL.
 */
#define pr_fmt(fmt) "begonia-vibr: " fmt

#include <linux/begonia-io.h>
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#define MT6359_LDO_VIBR_CON0	0x1d4a

static DEFINE_MUTEX(bg_vibr_lock);
static struct hrtimer bg_vibr_timer;
static struct work_struct bg_vibr_work;
static unsigned int bg_vibr_duration = 50;
static bool bg_vibr_on;

static void bg_vibr_work_fn(struct work_struct *w)
{
	guard(mutex)(&bg_vibr_lock);
	bg_pmic_update(MT6359_LDO_VIBR_CON0, BIT(0), bg_vibr_on ? BIT(0) : 0);
}

static enum hrtimer_restart bg_vibr_timer_fn(struct hrtimer *t)
{
	bg_vibr_on = false;
	schedule_work(&bg_vibr_work);
	return HRTIMER_NORESTART;
}

static void bg_vibr_set(bool on, unsigned int ms)
{
	hrtimer_cancel(&bg_vibr_timer);
	bg_vibr_on = on;
	schedule_work(&bg_vibr_work);
	if (on && ms > 0) {
		if (ms > 15000)
			ms = 15000;
		hrtimer_start(&bg_vibr_timer, ms_to_ktime(ms), HRTIMER_MODE_REL);
	}
}

static void bg_vibr_brightness_set(struct led_classdev *cdev,
				   enum led_brightness val)
{
	bg_vibr_set(val != LED_OFF, val ? bg_vibr_duration : 0);
}

static ssize_t duration_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", bg_vibr_duration);
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	bg_vibr_duration = min(val, 15000u);
	return count;
}
static DEVICE_ATTR_RW(duration);

static ssize_t activate_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", bg_vibr_on ? 1 : 0);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	bg_vibr_set(val != 0, val ? bg_vibr_duration : 0);
	return count;
}
static DEVICE_ATTR_RW(activate);

static unsigned int bg_vibr_state;

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", bg_vibr_state);
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	bg_vibr_state = val ? 1 : 0;
	return count;
}
static DEVICE_ATTR_RW(state);

static struct attribute *bg_vibr_attrs[] = {
	&dev_attr_duration.attr,
	&dev_attr_activate.attr,
	&dev_attr_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(bg_vibr);

static struct led_classdev bg_vibr_cdev = {
	.name = "vibrator",
	.max_brightness = 1,
	.brightness_set = bg_vibr_brightness_set,
	.groups = bg_vibr_groups,
};

static struct platform_device bg_vibr_pdev = {
	.name = "regulator_vibrator",
	.id = PLATFORM_DEVID_NONE,
};

static int __init bg_vibr_init(void)
{
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	INIT_WORK(&bg_vibr_work, bg_vibr_work_fn);
	hrtimer_setup(&bg_vibr_timer, bg_vibr_timer_fn, CLOCK_MONOTONIC, HRTIMER_MODE_REL);

	ret = platform_device_register(&bg_vibr_pdev);
	if (ret) {
		pr_warn("failed to register regulator_vibrator pdev (%d)\n", ret);
		return 0;
	}

	ret = led_classdev_register(&bg_vibr_pdev.dev, &bg_vibr_cdev);
	if (ret)
		pr_warn("failed to register vibrator LED (%d)\n", ret);
	else
		pr_info("registered MT6359 vibrator (/sys/devices/platform/regulator_vibrator/leds/vibrator)\n");
	return 0;
}
late_initcall(bg_vibr_init);
