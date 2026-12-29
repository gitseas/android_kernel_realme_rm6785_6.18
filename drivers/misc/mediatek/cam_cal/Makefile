# SPDX-License-Identifier: GPL-2.0
CAM_CAL_DIR := $(srctree)/drivers/misc/mediatek/cam_cal
IMGSENSOR_DIR := $(srctree)/drivers/misc/mediatek/imgsensor

subdir-ccflags-y += -I$(CAM_CAL_DIR)/inc \
		    -I$(CAM_CAL_DIR)/src/common/v1 \
		    -I$(CAM_CAL_DIR)/src/mt6785 \
		    -I$(IMGSENSOR_DIR)/inc \
		    -I$(IMGSENSOR_DIR)/inc/compat \
		    -w

obj-$(CONFIG_MTK_CAM_CAL_RM6785) += src/common/v1/eeprom_driver.o \
				    src/common/v1/eeprom_i2c_common_driver.o \
				    src/mt6785/cam_cal_list.o \
				    src/mt6785/eeprom_i2c_custom_driver.o \
				    src/mt6785/eeprom_i2c_dev.o
