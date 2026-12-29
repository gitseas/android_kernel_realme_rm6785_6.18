# SPDX-License-Identifier: GPL-2.0
LENS_DIR := $(srctree)/drivers/misc/mediatek/lens/mtk/main
IMGSENSOR_DIR := $(srctree)/drivers/misc/mediatek/imgsensor

subdir-ccflags-y += -I$(LENS_DIR)/inc \
		    -I$(IMGSENSOR_DIR)/inc/compat \
		    -DMTK_LENS_BU64253AF_SUPPORT \
		    -DMTK_LENS_FP5516AF_SUPPORT \
		    -w

obj-$(CONFIG_MTK_LENS_RM6785) += mtk/main/main_lens.o \
				 mtk/main/common/bu64253af/BU64253AF.o \
				 mtk/main/common/fp5516af/FP5516AF.o
