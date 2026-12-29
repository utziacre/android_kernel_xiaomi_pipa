# SPDX-License-Identifier: GPL-2.0-only

ifdef CONFIG_SPECTRA_CAMERA
export CONFIG_SPECTRA_CAMERA_KONA=y

subdir-ccflags-y += \
	-DCONFIG_SPECTRA_CAMERA=1 \
	-DCONFIG_SPECTRA_CAMERA_KONA=1 \
	-fstrict-flex-arrays=0 \
	-I$(srctree)/drivers/media/platform/qcom/spectra/include/uapi \
	-I$(srctree)/drivers/media/platform/qcom/spectra/include

obj-y += drivers/
endif
