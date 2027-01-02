# SPDX-License-Identifier: GPL-2.0-only
# MT6785 Begonia Camera Phase 1 (imgsensor + seninf + 14 sensors + cam_cal)

CAM_DIR := $(srctree)/drivers/soc/mediatek/camera

ccflags-y += -include $(CAM_DIR)/compat_inc/camera_linux7_compat.h
ccflags-y += -I$(CAM_DIR)/compat_inc
ccflags-y += -I$(CAM_DIR)/imgsensor
ccflags-y += -I$(CAM_DIR)/seninf
ccflags-y += -I$(CAM_DIR)/cam_cal
ccflags-y += -I$(CAM_DIR)/isp
ccflags-y += -I$(CAM_DIR)/isp/inc
ccflags-y += -I$(CAM_DIR)/isp/dip
ccflags-y += -I$(CAM_DIR)/m4u
ccflags-y += -I$(CAM_DIR)/cmdq
ccflags-y += -I$(CAM_DIR)/cmdq/mt6785
ccflags-y += -I$(CAM_DIR)/cmdq/inc

ccflags-y += -DMIPI_SWITCH -DIMGSENSOR_LEGACY_COMPAT -DCONFIG_MTK_IMGSENSOR -DCONFIG_MTK_SMI_EXT
ccflags-y += -DCMDQ_MDP_ENABLE_SPR -D_CMDQ_DISABLE_MARKER_ -DCMDQ_SPECIAL_ESD_PRIORITY
ccflags-y += -DS5KGW1SUNNY_MIPI_RAW -DS5KGW1OFILM_MIPI_RAW
ccflags-y += -DS5K3T2_MIPI_RAW -DS5K3T1SUNNY_MIPI_RAW -DS5K3T1OFILM_MIPI_RAW
ccflags-y += -DOV8856SUNNY_MIPI_RAW -DOV8856OFILM_MIPI_RAW
ccflags-y += -DOV02A10AF_MIPI_RAW -DOV02A10ALPHA_MIPI_RAW -DOV02A10BETA_MIPI_RAW
ccflags-y += -DGC2375AF_MIPI_RAW -DGC2375ALPHA_MIPI_RAW -DGC2375BETA_MIPI_RAW
ccflags-y += -DGC5035_MIPI_RAW

ccflags-y += -Wno-unused-variable -Wno-unused-function -Wno-format \
             -Wno-missing-prototypes -Wno-missing-declarations \
             -Wno-implicit-fallthrough -Wno-pointer-sign -Wno-parentheses \
             -Wno-switch -Wno-misleading-indentation

obj-y += camera_begonia_glue.o

obj-y += imgsensor/imgsensor.o
obj-y += imgsensor/imgsensor_hw.o
obj-y += imgsensor/imgsensor_cfg_table.o
obj-y += imgsensor/imgsensor_legacy.o
obj-y += imgsensor/imgsensor_proc.o
obj-y += imgsensor/imgsensor_sensor_list.o
obj-y += imgsensor/seninf.o
obj-y += isp/camera_isp.o
obj-y += isp/dip/camera_dip.o
obj-y += cam_cal/eeprom_driver.o
obj-y += cam_cal/cam_cal_list.o
obj-y += cam_cal/eeprom_i2c_common_driver.o
obj-y += cam_cal/eeprom_i2c_dev.o
obj-y += m4u/m4u.o
obj-y += m4u/m4u_hw.o
obj-y += m4u/m4u_mva.o
obj-y += m4u/m4u_pgtable.o
obj-y += cmdq/mtk-cmdq-mailbox.o
obj-y += cmdq/mtk-cmdq-helper.o
obj-y += cmdq/cmdq_record.o
obj-y += cmdq/cmdq_virtual.o
obj-y += cmdq/cmdq_device.o
obj-y += cmdq/cmdq_driver.o
obj-y += cmdq/cmdq_mdp_common.o
obj-y += cmdq/cmdq_event_common.o
obj-y += cmdq/cmdq_subsys_common.o
obj-y += cmdq/cmdq_helper_ext.o
obj-y += cmdq/mdp_ioctl_ex.o
obj-y += cmdq/mt6785/cmdq_mdp.o

obj-y += sensors/s5kgw1sunny_mipi_raw/s5kgw1sunnymipiraw_Sensor.o
obj-y += sensors/s5kgw1ofilm_mipi_raw/s5kgw1ofilmmipiraw_Sensor.o
obj-y += sensors/s5k3t2_mipi_raw/s5k3t2mipiraw_Sensor.o
obj-y += sensors/s5k3t1sunny_mipi_raw/s5k3t1sunnymipiraw_Sensor.o
obj-y += sensors/s5k3t1ofilm_mipi_raw/s5k3t1ofilmmipiraw_Sensor.o
obj-y += sensors/ov8856sunny_mipi_raw/ov8856sunnymipiraw_Sensor.o
obj-y += sensors/ov8856ofilm_mipi_raw/ov8856ofilmmipiraw_Sensor.o
obj-y += sensors/ov02a10af_mipi_raw/ov02a10afmipiraw_Sensor.o
obj-y += sensors/ov02a10alpha_mipi_raw/ov02a10alphamipiraw_Sensor.o
obj-y += sensors/ov02a10beta_mipi_raw/ov02a10betamipiraw_Sensor.o
obj-y += sensors/gc2375af_mipi_raw/gc2375af_mipi_Sensor.o
obj-y += sensors/gc2375alpha_mipi_raw/gc2375alpha_mipi_Sensor.o
obj-y += sensors/gc2375beta_mipi_raw/gc2375beta_mipi_Sensor.o
obj-y += sensors/gc5035_mipi_raw/gc5035_mipi_Sensor.o

obj-y += rsc/engine_request.o rsc/mt6785/camera_rsc.o
obj-y += fdvt/camera_fdvt.o
