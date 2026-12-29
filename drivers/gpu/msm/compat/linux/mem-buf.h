/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_MEM_BUF_H
#define _KGSL_COMPAT_MEM_BUF_H

#include <linux/dma-buf.h>
#include <linux/errno.h>

static inline int mem_buf_dma_buf_copy_vmperm(struct dma_buf *dmabuf,
					      int **vmids, int **perms,
					      int *nr_acl_entries)
{
	return -EOPNOTSUPP;
}

static inline bool mem_buf_dma_buf_exclusive_owner(struct dma_buf *dmabuf)
{
	return false;
}

#endif
