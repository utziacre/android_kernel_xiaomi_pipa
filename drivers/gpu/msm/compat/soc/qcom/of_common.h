/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_OF_COMMON_H
#define _KGSL_COMPAT_OF_COMMON_H

#include <linux/of.h>

static inline int of_fdt_get_ddrtype(void)
{
	struct device_node *np;
	u32 ddr_type;
	int ret = -ENOENT;

	np = of_find_node_by_type(NULL, "memory");
	if (!np)
		np = of_find_node_by_path("/memory");
	if (np) {
		if (!of_property_read_u32(np, "ddr_device_type", &ddr_type))
			ret = (int)ddr_type;
		of_node_put(np);
	}

	return ret;
}

#endif
