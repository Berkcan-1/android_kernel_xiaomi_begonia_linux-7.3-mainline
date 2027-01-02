// SPDX-License-Identifier: GPL-2.0-only
#include <linux/begonia-io.h>
#include <linux/begonia-pm.h>
#include <linux/ioport.h>
#include <mali_kbase.h>
#include <mali_kbase_defs.h>
#include <mali_kbase_config.h>
#include "mali_kbase_config_platform.h"

extern void begonia_mfg_set_idle(bool idle);

static bool bg_gpu_powered;

static int pm_callback_power_on(struct kbase_device *kbdev)
{
	int ret;

	if (bg_gpu_powered) {
		begonia_mfg_set_idle(false);
		return 0;
	}

	ret = begonia_mfg_power_on();
	if (ret) {
		dev_err(kbdev->dev, "begonia MFG power on failed (%d)\n", ret);
		return 0;
	}
	bg_gpu_powered = true;
	return 1;
}

static void pm_callback_power_off(struct kbase_device *kbdev)
{
	begonia_mfg_power_off();
}

static void pm_callback_suspend(struct kbase_device *kbdev)
{
	if (bg_gpu_powered && !kbdev->pm.backend.gpu_powered && bg_gfx_trial() &&
	    bg_mfg_suspend_domains() != -EBUSY)
		bg_gpu_powered = false;
}

struct kbase_pm_callback_conf pm_callbacks = {
	.power_on_callback = pm_callback_power_on,
	.power_off_callback = pm_callback_power_off,
	.power_suspend_callback = pm_callback_suspend,
	.power_resume_callback = NULL,
};

static struct kbase_platform_config begonia_platform_config;

struct kbase_platform_config *kbase_get_platform_config(void)
{
	return &begonia_platform_config;
}

int kbase_platform_early_init(void)
{
	return 0;
}
