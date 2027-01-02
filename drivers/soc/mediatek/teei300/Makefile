# SPDX-License-Identifier: GPL-2.0-only
subdir-ccflags-y += \
	-I$(src)/common/include \
	-I$(src)/tz_dcih \
	-I$(src)/public \
	-I$(src)/tz_driver/include \
	-Wno-error

obj-y += tee/
obj-$(CONFIG_MICROTRUST_TZ_DRIVER) += tz_driver/
obj-$(CONFIG_MICROTRUST_VFS_DRIVER) += tz_vfs/
obj-$(CONFIG_MICROTRUST_FP_DRIVER) += teei_fp/
obj-$(CONFIG_MICROTRUST_KEYMASTER_DRIVER) += ut_keymaster/
obj-y += tz_dcih/
