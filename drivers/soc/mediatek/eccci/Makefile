# SPDX-License-Identifier: GPL-2.0-only
# Begonia (MT6785) ECCCI + ccci_util + ccmni Modem Driver Port for Linux 7.3.10

ECCCI_ROOT := $(srctree)/drivers/soc/mediatek/eccci

ccflags-y += -include $(ECCCI_ROOT)/compat_inc/eccci_linux7_compat.h
ccflags-y += -I$(ECCCI_ROOT)/compat_inc
ccflags-y += -I$(ECCCI_ROOT)/inc
ccflags-y += -I$(ECCCI_ROOT)
ccflags-y += -I$(ECCCI_ROOT)/mt6785
ccflags-y += -I$(ECCCI_ROOT)/fsm
ccflags-y += -I$(ECCCI_ROOT)/hif
ccflags-y += -I$(ECCCI_ROOT)/port
ccflags-y += -I$(ECCCI_ROOT)/ccci_util
ccflags-y += -I$(ECCCI_ROOT)/ccmni

ccflags-y += -DCONFIG_MTK_ECCCI_DRIVER=1
ccflags-y += -DCONFIG_MTK_ECCCI_CLDMA=1
ccflags-y += -DCONFIG_MTK_ECCCI_C2K=1
ccflags-y += -DCONFIG_MTK_CCCI_DEVICES=1
ccflags-y += -DCONFIG_MTK_NET_CCMNI=1
ccflags-y += -DCONFIG_MTK_MD1_SUPPORT=12
ccflags-y += -DCONFIG_MTK_MD3_SUPPORT=0

ccflags-y += -Wno-unused-variable -Wno-unused-function -Wno-misleading-indentation
ccflags-y += -Wno-format -Wno-pointer-sign -Wno-missing-prototypes -Wno-missing-declarations
ccflags-y += -Wno-implicit-fallthrough -Wno-address -Wno-array-bounds -Wno-stringop-overflow
ccflags-y += -Wno-incompatible-pointer-types -Wno-int-conversion -Wno-dangling-pointer
ccflags-y += -Wno-unused-but-set-variable -Wno-parentheses -Wno-switch -Wno-undef

obj-y += eccci_begonia_glue.o

# ccci_util
obj-y += ccci_util/ccci_util_lib_fo.o
obj-y += ccci_util/ccci_util_lib_load_img.o
obj-y += ccci_util/ccci_util_lib_sys.o
obj-y += ccci_util/ccci_private_log.o
obj-y += ccci_util/ccci_util_lib_time.o
obj-y += ccci_util/ccci_util_lib_main.o
obj-y += ccci_util/ccci_util_ld_md_errno.o
obj-y += ccci_util/ccci_util_broadcast.o
obj-y += ccci_util/ccci_util_sib.o

# ccmni (4G/LTE network interfaces)
obj-y += ccmni/ccmni.o

# eccci core
obj-y += ccci_core.o ccci_bm.o ccci_modem.o modem_sys1.o

# eccci fsm
obj-y += fsm/ccci_fsm.o
obj-y += fsm/ccci_fsm_ioctl.o
obj-y += fsm/ccci_fsm_monitor.o
obj-y += fsm/ccci_fsm_poller.o
obj-y += fsm/ccci_fsm_scp.o
obj-y += fsm/ccci_fsm_ee.o
obj-y += fsm/ccci_fsm_sys.o
obj-y += fsm/mdee_dumper_v1.o
obj-y += fsm/mdee_dumper_v2.o
obj-y += fsm/mdee_dumper_v3.o
obj-y += fsm/mdee_dumper_v5.o

# eccci hif
obj-y += hif/ccci_hif.o
obj-y += hif/ccci_hif_cldma.o
obj-y += hif/ccci_hif_dpmaif.o
obj-y += hif/dpmaif_drv.o
obj-y += hif/ccci_ringbuf.o
obj-y += hif/ccci_hif_ccif.o

# eccci port
obj-y += port/port_cfg.o
obj-y += port/port_char.o
obj-y += port/port_ctlmsg.o
obj-y += port/port_ipc.o
obj-y += port/port_net.o
obj-y += port/port_poller.o
obj-y += port/port_proxy.o
obj-y += port/port_rpc.o
obj-y += port/port_smem.o
obj-y += port/port_sysmsg.o
obj-y += port/ccci_swtp.o

# eccci mt6785 platform
obj-y += mt6785/ccci_platform.o
obj-y += mt6785/ap_md_reg_dump.o
obj-y += mt6785/md_sys1_platform.o
