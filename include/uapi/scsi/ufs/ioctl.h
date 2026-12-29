/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef UAPI_UFS_IOCTL_H_
#define UAPI_UFS_IOCTL_H_

#include <linux/types.h>

/*
 * IOCTL opcode for UFS queries has the following opcode after
 * SCSI_IOCTL_GET_PCI.
 */
#define UFS_IOCTL_QUERY			0x5388

/**
 * struct ufs_ioctl_query_data - transfer query data to/from user via ioctl
 * @opcode: type of data to query (descriptor/attribute/flag)
 * @idn: id of the data structure
 * @buf_size: number of allocated bytes / data size on return
 * @buffer: data location
 */
struct ufs_ioctl_query_data {
	__u32 opcode;
	__u8 idn;
	__u16 buf_size;
	__u8 buffer[];
};

#endif /* UAPI_UFS_IOCTL_H_ */
