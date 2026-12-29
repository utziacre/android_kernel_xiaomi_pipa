/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_QCOM_IO_PGTABLE_H
#define _KGSL_COMPAT_QCOM_IO_PGTABLE_H

#include <linux/io-pgtable.h>

#ifndef IO_PGTABLE_QUIRK_QCOM_USE_LLC_NWA
#define IO_PGTABLE_QUIRK_QCOM_USE_LLC_NWA	0
#endif

#ifndef IO_PGTABLE_QUIRK_ARM_OUTER_WBWA
#define IO_PGTABLE_QUIRK_ARM_OUTER_WBWA		0
#endif

#endif
