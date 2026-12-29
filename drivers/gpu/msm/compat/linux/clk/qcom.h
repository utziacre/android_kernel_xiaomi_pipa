/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_CLK_QCOM_H
#define _KGSL_COMPAT_CLK_QCOM_H

#include <linux/clk.h>
#include <linux/regulator/consumer.h>

static inline void qcom_clk_dump(struct clk *clk, struct regulator *regulator,
				 bool calltrace)
{
}

#endif
