# SPDX-License-Identifier: GPL-2.0
CAMERAISP_DIR := $(srctree)/drivers/misc/mediatek/cameraisp
IMGSENSOR_DIR := $(srctree)/drivers/misc/mediatek/imgsensor

subdir-ccflags-y += -I$(CAMERAISP_DIR)/inc \
		    -I$(CAMERAISP_DIR)/compat \
		    -I$(IMGSENSOR_DIR)/inc/compat \
		    -DEP_MARK_SMI \
		    -DEP_PMQOS \
		    -w

obj-$(CONFIG_MTK_CAMERA_ISP_RM6785) += camera_isp.o cam_qos.o rm6785_m4u_bridge.o dip/camera_dip.o rm6785_cmdq_bridge.o rm6785_rsc.o

CFLAGS_dip/camera_dip.o += -I$(CAMERAISP_DIR)/dip -DEP_CODE_MARK_CMDQ -DEP_CODE_MARK_SMI -w
