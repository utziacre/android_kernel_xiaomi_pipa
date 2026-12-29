/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_SECURE_BUFFER_H
#define _KGSL_COMPAT_SECURE_BUFFER_H

#include <linux/errno.h>
#include <linux/scatterlist.h>
#include <linux/types.h>

#define VMID_HLOS		0x3
#define VMID_CP_TOUCH		0x8
#define VMID_CP_BITSTREAM	0x9
#define VMID_CP_PIXEL		0xA
#define VMID_CP_NON_PIXEL	0xB
#define VMID_CP_CAMERA		0xD
#define VMID_CP_SEC_DISPLAY	0xF
#define VMID_CP_APP		0x10

#define PERM_READ		0x4
#define PERM_WRITE		0x2
#define PERM_EXEC		0x1

static inline int hyp_assign_table(struct sg_table *table,
				   u32 *source_vm_list, int source_nelems,
				   int *dest_vmids, int *dest_perms,
				   int dest_nelems)
{
	return -EOPNOTSUPP;
}

#endif
