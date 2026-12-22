# SPDX-License-Identifier: GPL-2.0
obj-$(CONFIG_ME173X_MODEM) += me173x-modem.o

subdir-ccflags-y += -DMT6628_FM -DFM_DIGITAL_INPUT -I$(src)/fm/inc -I$(src)/fm/mt6628/inc \
		   -I$(src)/fm/cust/mt6628 -I$(src)/fm/private/inc

me173x-modem-y := me173x-modem-main.o
me173x-modem-y += fm/core/fm_main.o \
		  fm/core/fm_link.o \
		  fm/core/fm_patch.o \
		  fm/core/fm_rds_parser.o \
		  fm/core/fm_utils.o \
		  fm/core/fm_config.o \
		  fm/core/fm_eint.o \
		  fm/core/fm_module.o \
		  fm/mt6628/pub/mt6628_fm_cmd.o \
		  fm/mt6628/pub/mt6628_fm_lib.o \
		  fm/mt6628/pub/mt6628_fm_config.o \
		  fm/mt6628/pub/mt6628_fm_rds.o \
		  fm/mt6628/pub/mt6628_fm_link.o
