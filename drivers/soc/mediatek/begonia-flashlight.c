// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6360 Flashlight / Torch driver for Begonia (MT6785) on Linux 7.3.10.
 *
 * Exposes:
 *  - /dev/flashlight (MediaTek flashlight core v2 ioctl ABI for camerahalserver)
 *  - /sys/class/leds/torch-light0 (LED class interface for direct torch control)
 *  - /sys/class/leds/flash-light0 (LED class interface)
 *
 * Talks to MT6360 PMU on I2C5 (0x34) via begonia-board's bg_mt6360_* helpers.
 */
#define pr_fmt(fmt) "begonia-flash: " fmt

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/leds.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>

extern bool bg_mt6360_ready(void);
extern int bg_mt6360_read(u8 reg);
extern int bg_mt6360_write(u8 reg, u8 val);
extern int bg_mt6360_update(u8 reg, u8 mask, u8 val);

/* MT6360 PMU FLED registers */
#define MT6360_PMU_FLED1_TOR_CTRL	0x75
#define MT6360_PMU_FLED2_TOR_CTRL	0x79
#define MT6360_PMU_FLED_VMIDTRK_CTRL1	0x7A
#define MT6360_PMU_FLED_EN		0x7E

#define MT6360_ITOR_MASK		0x1F
#define MT6360_FL_TORCH_MASK		BIT(3)
#define MT6360_FL_STROBE_MASK		BIT(2)
#define MT6360_FLCS1_EN_MASK		BIT(1)
#define MT6360_FLCS2_EN_MASK		BIT(0)

/* MediaTek flashlight ioctl ABI */
#define FLASHLIGHT_MAGIC		'S'
#define FLASHLIGHT_PROTOCOL_VERSION	2

struct flashlight_user_arg {
	int type_id;
	int ct_id;
	int arg;
};

#define FLASHLIGHTIOC_X_SET_DRIVER	_IOWR(FLASHLIGHT_MAGIC, 30, int)
#define FLASH_IOC_SET_TIME_OUT_TIME_MS	_IOR(FLASHLIGHT_MAGIC, 100, int)
#define FLASH_IOC_SET_STEP		_IOR(FLASHLIGHT_MAGIC, 105, int)
#define FLASH_IOC_SET_DUTY		_IOR(FLASHLIGHT_MAGIC, 110, int)
#define FLASH_IOC_SET_ONOFF		_IOR(FLASHLIGHT_MAGIC, 115, int)
#define FLASH_IOC_UNINIT		_IOR(FLASHLIGHT_MAGIC, 120, int)
#define FLASH_IOC_PRE_ON		_IOR(FLASHLIGHT_MAGIC, 125, int)
#define FLASH_IOC_GET_PRE_ON_TIME_MS	_IOR(FLASHLIGHT_MAGIC, 130, int)
#define FLASH_IOC_GET_MAIN_PART_ID	_IOR(FLASHLIGHT_MAGIC, 155, int)
#define FLASH_IOC_GET_SUB_PART_ID	_IOR(FLASHLIGHT_MAGIC, 160, int)
#define FLASH_IOC_GET_MAIN2_PART_ID	_IOR(FLASHLIGHT_MAGIC, 165, int)
#define FLASH_IOC_GET_PART_ID		_IOR(FLASHLIGHT_MAGIC, 166, int)
#define FLASH_IOC_LOW_POWER_DETECT_START _IOR(FLASHLIGHT_MAGIC, 175, int)
#define FLASH_IOC_LOW_POWER_DETECT_END	_IOR(FLASHLIGHT_MAGIC, 180, int)
#define FLASH_IOC_IS_LOW_POWER		_IOR(FLASHLIGHT_MAGIC, 182, int)
#define FLASH_IOC_GET_ERR		_IOR(FLASHLIGHT_MAGIC, 185, int)
#define FLASH_IOC_GET_PROTOCOL_VERSION	_IOR(FLASHLIGHT_MAGIC, 190, int)
#define FLASH_IOC_IS_CHARGER_READY	_IOR(FLASHLIGHT_MAGIC, 210, int)
#define FLASH_IOC_SET_SCENARIO		_IOWR(FLASHLIGHT_MAGIC, 215, int)
#define FLASH_IOC_IS_HARDWARE_READY	_IOR(FLASHLIGHT_MAGIC, 220, int)
#define FLASH_IOC_GET_DUTY_NUMBER	_IOWR(FLASHLIGHT_MAGIC, 225, int)
#define FLASH_IOC_GET_MAX_TORCH_DUTY	_IOWR(FLASHLIGHT_MAGIC, 230, int)
#define FLASH_IOC_GET_DUTY_CURRENT	_IOWR(FLASHLIGHT_MAGIC, 235, int)
#define FLASH_IOC_GET_HW_TIMEOUT	_IOWR(FLASHLIGHT_MAGIC, 240, int)
#define FLASH_IOC_GET_HW_FAULT		_IOR(FLASHLIGHT_MAGIC, 250, int)
#define FLASH_IOC_GET_HW_FAULT2		_IOR(FLASHLIGHT_MAGIC, 251, int)

/* Safe torch duty levels (mA): 25 + reg * 12.5mA */
static const int bg_fl_current_ma[] = {
	50, 100, 150, 200, 250, 300, 350, 400
};
static const u8 bg_fl_torch_reg[] = {
	0x02, 0x06, 0x0A, 0x0E, 0x12, 0x16, 0x1A, 0x1E
};

static DEFINE_MUTEX(bg_fl_lock);
static int bg_fl_duty = 3; /* default ~200mA */
static bool bg_fl_on;

static int bg_fl_hw_set(bool on, int duty)
{
	int ret;
	u8 cur_reg;

	if (!bg_mt6360_ready())
		return -ENODEV;

	duty = clamp(duty, 0, (int)ARRAY_SIZE(bg_fl_torch_reg) - 1);
	cur_reg = bg_fl_torch_reg[duty];

	if (!on) {
		ret = bg_mt6360_update(MT6360_PMU_FLED_EN,
				       MT6360_FL_TORCH_MASK | MT6360_FL_STROBE_MASK |
				       MT6360_FLCS1_EN_MASK | MT6360_FLCS2_EN_MASK,
				       0);
		if (!ret)
			bg_fl_on = false;
		return ret;
	}

	ret = bg_mt6360_update(MT6360_PMU_FLED_VMIDTRK_CTRL1, BIT(6), BIT(6));
	if (ret) {
		pr_warn("VMIDTRK_CTRL1 update failed (%d)\n", ret);
		/* Non-fatal: continue to enable torch */
	}
	ret = bg_mt6360_update(MT6360_PMU_FLED1_TOR_CTRL, MT6360_ITOR_MASK, cur_reg);
	if (ret) {
		pr_warn("FLED1_TOR_CTRL update failed (%d)\n", ret);
		return ret;
	}
	/* Ensure strobe is off before enabling torch */
	ret = bg_mt6360_update(MT6360_PMU_FLED_EN, MT6360_FL_STROBE_MASK, 0);
	if (ret) {
		pr_warn("FLED_EN strobe off failed (%d)\n", ret);
		return ret;
	}
	udelay(500);
	ret = bg_mt6360_update(MT6360_PMU_FLED_EN,
			       MT6360_FL_TORCH_MASK | MT6360_FLCS1_EN_MASK,
			       MT6360_FL_TORCH_MASK | MT6360_FLCS1_EN_MASK);
	if (ret)
		pr_warn("FLED_EN torch on failed (%d)\n", ret);
	else
		bg_fl_on = true;
	udelay(500);
	pr_info("torch ON duty=%d cur_reg=%#x en=%#x\n",
		duty, cur_reg, bg_mt6360_read(MT6360_PMU_FLED_EN));
	return ret;
}

static long bg_fl_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct flashlight_user_arg fl_arg;
	int ret = 0;

	if (copy_from_user(&fl_arg, (void __user *)arg, sizeof(fl_arg)))
		return -EFAULT;

	mutex_lock(&bg_fl_lock);
	switch (cmd) {
	case FLASH_IOC_GET_PROTOCOL_VERSION:
		ret = FLASHLIGHT_PROTOCOL_VERSION;
		break;
	case FLASH_IOC_IS_CHARGER_READY:
	case FLASH_IOC_IS_HARDWARE_READY:
		fl_arg.arg = bg_mt6360_ready() ? 1 : 0;
		if (copy_to_user((void __user *)arg, &fl_arg, sizeof(fl_arg)))
			ret = -EFAULT;
		break;
	case FLASH_IOC_IS_LOW_POWER:
	case FLASH_IOC_GET_ERR:
	case FLASH_IOC_GET_HW_FAULT:
	case FLASH_IOC_GET_HW_FAULT2:
	case FLASH_IOC_GET_PRE_ON_TIME_MS:
		fl_arg.arg = 0;
		if (copy_to_user((void __user *)arg, &fl_arg, sizeof(fl_arg)))
			ret = -EFAULT;
		break;
	case FLASH_IOC_GET_PART_ID:
	case FLASH_IOC_GET_MAIN_PART_ID:
	case FLASH_IOC_GET_SUB_PART_ID:
	case FLASH_IOC_GET_MAIN2_PART_ID:
		fl_arg.arg = 1;
		if (copy_to_user((void __user *)arg, &fl_arg, sizeof(fl_arg)))
			ret = -EFAULT;
		break;
	case FLASH_IOC_GET_DUTY_NUMBER:
		fl_arg.arg = ARRAY_SIZE(bg_fl_current_ma);
		if (copy_to_user((void __user *)arg, &fl_arg, sizeof(fl_arg)))
			ret = -EFAULT;
		break;
	case FLASH_IOC_GET_MAX_TORCH_DUTY:
		fl_arg.arg = ARRAY_SIZE(bg_fl_current_ma) - 1;
		if (copy_to_user((void __user *)arg, &fl_arg, sizeof(fl_arg)))
			ret = -EFAULT;
		break;
	case FLASH_IOC_GET_DUTY_CURRENT: {
		int idx = clamp(fl_arg.arg, 0, (int)ARRAY_SIZE(bg_fl_current_ma) - 1);

		fl_arg.arg = bg_fl_current_ma[idx];
		if (copy_to_user((void __user *)arg, &fl_arg, sizeof(fl_arg)))
			ret = -EFAULT;
		break;
	}
	case FLASH_IOC_GET_HW_TIMEOUT:
		fl_arg.arg = 400;
		if (copy_to_user((void __user *)arg, &fl_arg, sizeof(fl_arg)))
			ret = -EFAULT;
		break;
	case FLASH_IOC_SET_DUTY:
		bg_fl_duty = clamp(fl_arg.arg, 0, (int)ARRAY_SIZE(bg_fl_torch_reg) - 1);
		if (bg_fl_on)
			ret = bg_fl_hw_set(true, bg_fl_duty);
		break;
	case FLASH_IOC_SET_ONOFF:
		ret = bg_fl_hw_set(fl_arg.arg != 0, bg_fl_duty);
		break;
	case FLASH_IOC_UNINIT:
		ret = bg_fl_hw_set(false, bg_fl_duty);
		break;
	case FLASHLIGHTIOC_X_SET_DRIVER:
	case FLASH_IOC_SET_SCENARIO:
	case FLASH_IOC_SET_TIME_OUT_TIME_MS:
	case FLASH_IOC_SET_STEP:
	case FLASH_IOC_PRE_ON:
	case FLASH_IOC_LOW_POWER_DETECT_START:
	case FLASH_IOC_LOW_POWER_DETECT_END:
		ret = 0;
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&bg_fl_lock);
	return ret;
}

static int bg_fl_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations bg_fl_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= bg_fl_ioctl,
	.compat_ioctl	= bg_fl_ioctl,
	.release	= bg_fl_release,
};

static struct miscdevice bg_fl_misc = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "flashlight",
	.fops	= &bg_fl_fops,
	.mode	= 0660,
};

static int bg_torch_led_set(struct led_classdev *cdev, enum led_brightness val)
{
	int ret, duty;

	mutex_lock(&bg_fl_lock);
	if (val == 0) {
		ret = bg_fl_hw_set(false, bg_fl_duty);
	} else {
		duty = (val * (ARRAY_SIZE(bg_fl_torch_reg) - 1)) / max(1U, cdev->max_brightness);
		bg_fl_duty = duty;
		ret = bg_fl_hw_set(true, duty);
	}
	mutex_unlock(&bg_fl_lock);
	return ret;
}

static struct led_classdev bg_torch_led = {
	.name			= "torch-light0",
	.max_brightness		= 2047,
	.brightness_set_blocking = bg_torch_led_set,
};

static struct led_classdev bg_flash_led = {
	.name			= "flash-light0",
	.max_brightness		= 2047,
	.brightness_set_blocking = bg_torch_led_set,
};

static int __init begonia_flashlight_init(void)
{
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	ret = misc_register(&bg_fl_misc);
	if (ret) {
		pr_warn("misc_register /dev/flashlight failed (%d)\n", ret);
		return ret;
	}

	led_classdev_register(NULL, &bg_torch_led);
	led_classdev_register(NULL, &bg_flash_led);

	pr_info("registered /dev/flashlight + torch-light0 (mt6360=%d)\n",
		bg_mt6360_ready());
	return 0;
}
late_initcall_sync(begonia_flashlight_init);
