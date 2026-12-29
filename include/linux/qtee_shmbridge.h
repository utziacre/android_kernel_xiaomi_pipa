/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2019, The Linux Foundation. All rights reserved.
 */

#ifndef __LINUX_QTEE_SHMBRIDGE_H__
#define __LINUX_QTEE_SHMBRIDGE_H__

#include <linux/errno.h>
#include <linux/types.h>
#include <dt-bindings/firmware/qcom,scm.h>

#ifndef VMID_HLOS
#define VMID_HLOS	QCOM_SCM_VMID_HLOS
#endif

#ifndef PERM_READ
#define PERM_READ	0x4
#endif

#ifndef PERM_WRITE
#define PERM_WRITE	0x2
#endif

struct qtee_shm {
	phys_addr_t paddr;
	void *vaddr;
	size_t size;
};

#if IS_ENABLED(CONFIG_QTEE_SHM_BRIDGE)
bool qtee_shmbridge_is_ready(void);
bool qtee_shmbridge_is_enabled(void);
int32_t qtee_shmbridge_query(phys_addr_t paddr);
int32_t qtee_shmbridge_register(phys_addr_t paddr,
				size_t size,
				uint32_t *ns_vmid_list,
				uint32_t *ns_vm_perm_list,
				uint32_t ns_vmid_num,
				uint32_t tz_perm,
				uint64_t *handle);
int32_t qtee_shmbridge_deregister(uint64_t handle);
int32_t qtee_shmbridge_allocate_shm(size_t size, struct qtee_shm *shm);
void qtee_shmbridge_free_shm(struct qtee_shm *shm);
void qtee_shmbridge_flush_shm_buf(struct qtee_shm *shm);
void qtee_shmbridge_inv_shm_buf(struct qtee_shm *shm);
#else
static inline bool qtee_shmbridge_is_ready(void)
{
	return true;
}

static inline bool qtee_shmbridge_is_enabled(void)
{
	return false;
}

static inline int32_t qtee_shmbridge_query(phys_addr_t paddr)
{
	return 0;
}

static inline int32_t qtee_shmbridge_register(phys_addr_t paddr,
					      size_t size,
					      uint32_t *ns_vmid_list,
					      uint32_t *ns_vm_perm_list,
					      uint32_t ns_vmid_num,
					      uint32_t tz_perm,
					      uint64_t *handle)
{
	return 0;
}

static inline int32_t qtee_shmbridge_deregister(uint64_t handle)
{
	return 0;
}

static inline int32_t qtee_shmbridge_allocate_shm(size_t size,
						  struct qtee_shm *shm)
{
	return -EOPNOTSUPP;
}

static inline void qtee_shmbridge_free_shm(struct qtee_shm *shm)
{
}

static inline void qtee_shmbridge_flush_shm_buf(struct qtee_shm *shm)
{
}

static inline void qtee_shmbridge_inv_shm_buf(struct qtee_shm *shm)
{
}
#endif

#endif /* __LINUX_QTEE_SHMBRIDGE_H__ */
