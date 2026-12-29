# SPDX-License-Identifier: GPL-2.0
IMGSENSOR_DIR := $(srctree)/drivers/misc/mediatek/imgsensor

subdir-ccflags-y += -I$(IMGSENSOR_DIR)/inc \
		    -I$(IMGSENSOR_DIR)/inc/compat \
		    -I$(IMGSENSOR_DIR)/src/common/v1_1 \
		    -I$(IMGSENSOR_DIR)/src/mt6785/seninf \
		    -I$(IMGSENSOR_DIR)/src/mt6785/camera_hw \
		    -I$(IMGSENSOR_DIR)/src/OplusImgsensor \
		    -DSENINF_USE_RPM \
		    -DMT6785 \
		    -DMIPI_SWITCH \
		    -DIMX682_MIPI_RAW \
		    -DS5KGM1SP_MIPI_RAW \
		    -DSALAA_QTECH_MAIN_S5KGM1SP \
		    -DIMX471_MIPI_RAW1 \
		    -DOV8856_MIPI_RAW \
		    -DSALA_WIDE_OV8856 \
		    -DOV02B10_MIPI_RAW \
		    -DOV02B1B_MIPI_MONO \
		    -w

obj-$(CONFIG_MTK_IMGSENSOR_RM6785) += src/common/v1_1/imgsensor.o \
				      src/common/v1_1/imgsensor_hw.o \
				      src/common/v1_1/imgsensor_i2c.o \
				      src/common/v1_1/imgsensor_legacy.o \
				      src/common/v1_1/imgsensor_proc.o \
				      src/common/v1_1/imgsensor_sensor_list.o \
				      src/common/v1_1/seninf.o \
				      src/mt6785/seninf/seninf_clk.o \
				      src/mt6785/camera_hw/imgsensor_cfg_table.o \
				      src/mt6785/camera_hw/regulator/regulator.o \
				      src/mt6785/camera_hw/gpio/gpio.o \
				      src/mt6785/camera_hw/mclk/mclk.o \
				      src/mt6785/camera_hw/wl2864/wl2864.o \
				      src/OplusImgsensor/imgsensor_hwcfg_custom.o \
				      src/OplusImgsensor/imgsensor_hwcfg_mt6785.o \
				      src/mt6785/imx682_mipi_raw/imx682mipiraw_Sensor.o \
				      src/mt6785/imx682_mipi_raw/imx682_eeprom.o \
				      src/mt6785/s5kgm1sp_mipi_raw/s5kgm1spmipiraw_Sensor.o \
				      src/mt6785/salaa_qtech_main_s5kgm1sp/s5kgm1spmipiraw_Sensor.o \
				      src/mt6785/imx471_mipi_raw1/imx471mipiraw_Sensor.o \
				      src/mt6785/ov8856_mipi_raw/ov8856mipiraw_Sensor.o \
				      src/mt6785/sala_wide_ov8856/ov8856mipiraw_Sensor.o \
				      src/mt6785/ov02b10_mipi_raw/ov02b10mipiraw_Sensor.o \
				      src/mt6785/ov02b1b_mipi_mono/ov02b1bmipimono_Sensor.o
