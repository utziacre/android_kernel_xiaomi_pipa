/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_SOCINFO_H
#define _KGSL_COMPAT_SOCINFO_H

#include <linux/errno.h>
#include <linux/soc/qcom/socinfo.h>
#include <linux/types.h>

#define SOCINFO_PART_GPU		0
#define SOCINFO_FC_W0			0x01
#define SOCINFO_FC_SUBPART_RESERVE	0x08
#define SOCINFO_FC_Y0			0x10
#define SOCINFO_FC_INT_RESERVE		0x20
#define SOCINFO_PCODE_UNKNOWN		0

static inline int socinfo_get_partinfo_chip_id(unsigned int part)
{
	return -EINVAL;
}

static inline const char *socinfo_get_partinfo_part_name(unsigned int part)
{
	return NULL;
}

static inline int socinfo_get_partinfo_vulkan_id(unsigned int part)
{
	return -EINVAL;
}

static inline int socinfo_get_feature_code(void)
{
	return SOCINFO_FC_UNKNOWN;
}

static inline int socinfo_get_pcode(void)
{
	return SOCINFO_PCODE_UNKNOWN;
}

#endif
