/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_MAILBOX_QMP_H
#define _KGSL_COMPAT_MAILBOX_QMP_H

#include <linux/types.h>

struct qmp_pkt {
	u32 size;
	void *data;
};

#endif
