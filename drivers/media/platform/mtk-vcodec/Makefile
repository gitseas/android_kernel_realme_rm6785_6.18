# SPDX-License-Identifier: GPL-2.0
ccflags-y += -I$(src) -I$(src)/mt6785 -I$(srctree)/drivers/media/platform/mtk-vcu -I$(srctree)/drivers/media/platform/mtk-vcu/compat
ccflags-y += -include $(src)/mtk_v4l2_compat.h
ccflags-y += -DCONFIG_VIDEO_MEDIATEK_VCU

obj-$(CONFIG_RM6785_VCODEC) += rm6785-vcodec-dec.o rm6785-vcodec-enc.o rm6785-vcodec-common.o

rm6785-vcodec-dec-y := mtk_vcodec_dec_drv.o \
	vdec_drv_if.o \
	mtk_vcodec_dec.o \
	mt6785/mtk_vcodec_dec_pm.o \
	vdec/vdec_common_if.o \
	vdec_vcu_if.o

rm6785-vcodec-enc-y := mtk_vcodec_enc.o \
	mtk_vcodec_enc_drv.o \
	mt6785/mtk_vcodec_enc_pm.o \
	venc_drv_if.o \
	venc/venc_common_if.o \
	venc_vcu_if.o

rm6785-vcodec-common-y := mt6785/mtk_vcodec_intr.o \
	mtk_vcodec_util.o \
	mt6785/vcodec_dvfs.o \
	mt6785/vcodec_bw.o
