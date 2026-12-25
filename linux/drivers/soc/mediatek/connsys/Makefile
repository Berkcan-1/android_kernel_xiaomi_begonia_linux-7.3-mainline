# SPDX-License-Identifier: GPL-2.0-only
# Begonia (MT6785) CONSYS WMT + BTIF + Bluetooth (stpbt) port for Linux 7.3.10

CONNSYS_ROOT := $(srctree)/drivers/soc/mediatek/connsys

ccflags-y += -include $(CONNSYS_ROOT)/compat_inc/connsys_linux7_compat.h
ccflags-y += -I$(CONNSYS_ROOT)/compat_inc
ccflags-y += -I$(CONNSYS_ROOT)/btif/common/inc -I$(CONNSYS_ROOT)/btif/common/plat_inc -I$(srctree)/drivers/mmc/core
ccflags-y += -I$(CONNSYS_ROOT)/common
ccflags-y += -I$(CONNSYS_ROOT)/common/common_detect
ccflags-y += -I$(CONNSYS_ROOT)/common/common_detect/drv_init/inc
ccflags-y += -I$(CONNSYS_ROOT)/common/common_main/include
ccflags-y += -I$(CONNSYS_ROOT)/common/common_main/core/include
ccflags-y += -I$(CONNSYS_ROOT)/common/common_main/linux/include
ccflags-y += -I$(CONNSYS_ROOT)/common/common_main/linux/pri/include
ccflags-y += -I$(CONNSYS_ROOT)/common/common_main/platform/include
ccflags-y += -I$(CONNSYS_ROOT)/common/debug_utility

ccflags-y += -DCONFIG_MTK_WCN_ARM64
ccflags-y += -DMTK_WCN_REMOVE_KERNEL_MODULE
ccflags-y += -DMTK_WCN_BUILT_IN_DRIVER
ccflags-y += -DMTK_WCN_SOC_CHIP_SUPPORT
ccflags-y += -DMTK_WCN_WLAN_GEN4
ccflags-y += -DMTK_WCN_WMT_STP_EXP_SYMBOL_ABSTRACT
ccflags-y += -DWMT_PLAT_ALPS=1
ccflags-y += -DWMT_IDC_SUPPORT=0
ccflags-y += -DWMT_UART_RX_MODE_WORK=0
ccflags-y += -DWMT_SDIO_MODE=1
ccflags-y += -DWMT_CREATE_NODE_DYNAMIC=1
ccflags-y += -DWMT_DBG_SUPPORT=0
ccflags-y += -DWMT_DEVAPC_DBG_SUPPORT=0
ccflags-y += -DCREATE_NODE_DYNAMIC=1
ccflags-y += -DPM_QOS_CONTROL=0
ccflags-y += -DCONSYS_PMIC_CTRL_6635=0
ccflags-y += -DCONFIG_MTK_COMBO_CHIP='"CONSYS_6785"'
ccflags-y += -DCONFIG_MTK_BTIF=1
ccflags-y += -DCONFIG_MTK_COMBO_BT=1
ccflags-y += -DCONFIG_MTK_COMBO_GPS=1
ccflags-y += -DCONFIG_MTK_COMBO_WIFI=1
ccflags-y += -Wno-unused-variable -Wno-unused-function -Wno-misleading-indentation
ccflags-y += -Wno-format -Wno-pointer-sign -Wno-missing-prototypes -Wno-missing-declarations
ccflags-y += -Wno-implicit-fallthrough -Wno-address -Wno-array-bounds -Wno-stringop-overflow
ccflags-y += -Wno-incompatible-pointer-types -Wno-int-conversion -Wno-dangling-pointer

obj-y += connsys_begonia_glue.o

# BTIF
obj-y += btif/common/mtk_btif.o
obj-y += btif/common/mtk_btif_exp.o
obj-y += btif/common/btif_plat.o
obj-y += btif/common/btif_dma_plat.o

# Built-in adapters
obj-y += common/connectivity_build_in_adapter.o
obj-y += common/wmt_build_in_adapter.o

# WMT detect
obj-y += common/common_detect/wmt_detect_pwr.o
obj-y += common/common_detect/wmt_detect.o
obj-y += common/common_detect/sdio_detect.o
obj-y += common/common_detect/mtk_wcn_stub_alps.o
obj-y += common/common_detect/wmt_gpio.o
obj-y += common/common_detect/drv_init/conn_drv_init.o
obj-y += common/common_detect/drv_init/common_drv_init.o
obj-y += common/common_detect/drv_init/bluetooth_drv_init.o
obj-y += common/common_detect/drv_init/wlan_drv_init.o
obj-y += common/common_detect/drv_init/fm_drv_init.o
obj-y += common/common_detect/drv_init/gps_drv_init.o

# WMT platform (MT6785)
obj-y += common/common_main/platform/mt6785.o
obj-y += common/common_main/platform/wmt_plat_alps.o
obj-y += common/common_main/platform/mtk_wcn_consys_hw.o
obj-y += common/common_main/platform/mtk_wcn_cmb_hw.o

# WMT core
obj-y += common/common_main/core/wmt_conf.o
obj-y += common/common_main/core/stp_core.o
obj-y += common/common_main/core/wmt_ctrl.o
obj-y += common/common_main/core/wmt_func.o
obj-y += common/common_main/core/wmt_core.o
obj-y += common/common_main/core/psm_core.o
obj-y += common/common_main/core/wmt_ic_soc.o
obj-y += common/common_main/core/wmt_lib.o
obj-y += common/common_main/core/stp_exp.o
obj-y += common/common_main/core/wmt_exp.o
obj-y += common/common_main/core/btm_core.o
obj-y += common/common_main/core/wmt_ic_6620.o
obj-y += common/common_main/core/wmt_ic_6628.o
obj-y += common/common_main/core/wmt_ic_6630.o
obj-y += common/common_main/core/wmt_ic_6632.o

# WMT linux
obj-y += common/common_main/linux/hif_sdio.o
obj-y += common/common_main/linux/stp_dbg_soc.o
obj-y += common/common_main/linux/stp_dbg_combo.o
obj-y += common/common_main/linux/osal.o
obj-y += common/common_main/linux/wmt_dev.o
obj-y += common/common_main/linux/stp_sdio.o
obj-y += common/common_main/linux/bgw_desense.o
obj-y += common/common_main/linux/wmt_idc.o
obj-y += common/common_main/linux/stp_uart.o
obj-y += common/common_main/linux/wmt_dbg.o
obj-y += common/common_main/linux/stp_dbg.o
obj-y += common/common_main/linux/wmt_user_proc.o
obj-y += common/common_main/linux/wmt_proc_dbg.o
obj-y += common/common_main/linux/wmt_alarm.o
obj-y += common/common_main/linux/wmt_step.o
obj-y += common/common_main/linux/stp_btif.o

# Debug utility
obj-y += common/debug_utility/ring.o
obj-y += common/debug_utility/ring_emi.o
obj-y += common/debug_utility/connsys_debug_utility.o

# Bluetooth (/dev/stpbt)
obj-y += bt/stp_chrdev_bt.o
obj-y += bt/dbg_bt.o

# GPS (/dev/stpgps)
obj-y += gps/stp_chrdev_gps.o

# Wi-Fi character device (/dev/wmtWifi)
ccflags-y += -DCFG_ANDORID_CONNINFRA_SUPPORT=0 -DCFG_ANDORID_CONNINFRA_COREDUMP_SUPPORT=0
obj-y += wlan/adaptor/wmt_cdev_wifi.o

# Wi-Fi core driver (gen4m, CONNAC, MT6785 AXI)
export CONFIG_MTK_COMBO_WIFI_HIF := axi
export MTK_COMBO_CHIP := CONNAC
export WLAN_CHIP_ID := 6785
export MTK_PLATFORM := mt6785
export MTK_ANDROID_WMT := y
export MTK_ANDROID_EMI := y
export WIFI_IP_SET := 2
export WIFI_ECO_VER := 1
export CONFIG_WLAN_DRV_BUILD_IN := y
obj-y += wlan/gen4m/
