// SPDX-License-Identifier: GPL-2.0-only
/*
 * QTI TEE shared memory bridge driver
 *
 * Copyright (c) 2019, 2021, The Linux Foundation. All rights reserved.
 */

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/genalloc.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/qtee_shmbridge.h>
#include <linux/slab.h>

#define DEFAULT_BRIDGE_SIZE	SZ_4M

#define MAXSHMVMS		4
#define PERM_BITS		3
#define VM_BITS			16
#define SHM_NUM_VM_SHIFT	9
#define SHM_VM_MASK		0xFFFF
#define SHM_PERM_MASK		0x7

#define UPDATE_NS_VMIDS(ns_vmids, id) \
	(((uint64_t)(ns_vmids) << VM_BITS) | ((uint64_t)(id) & SHM_VM_MASK))

#define UPDATE_NS_PERMS(ns_perms, perm) \
	(((uint64_t)(ns_perms) << PERM_BITS) | ((uint64_t)(perm) & SHM_PERM_MASK))

#define UPDATE_PFN_AND_NS_PERM_FLAGS(paddr, ns_perms) \
	((uint64_t)(paddr) | (ns_perms))

#define UPDATE_IPFN_AND_S_PERM_FLAGS(ipaddr, tz_perm) \
	((uint64_t)(ipaddr) | (uint64_t)(tz_perm))

#define UPDATE_SIZE_AND_FLAGS(size, destnum) \
	((size) | ((uint64_t)(destnum) << SHM_NUM_VM_SHIFT))

struct bridge_info {
	struct device *dev;
	dma_addr_t dma_addr;
	phys_addr_t paddr;
	void *vaddr;
	size_t size;
	uint64_t handle;
	int min_alloc_order;
	struct gen_pool *genpool;
};

struct bridge_list {
	struct list_head head;
	struct mutex lock;
};

struct bridge_list_entry {
	struct list_head list;
	phys_addr_t paddr;
	uint64_t handle;
};

static struct bridge_info default_bridge;
static struct bridge_list bridge_list_head;
static bool qtee_shmbridge_enabled;
static bool qtee_shmbridge_ready;

bool qtee_shmbridge_is_ready(void)
{
	return qtee_shmbridge_ready;
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_is_ready);

bool qtee_shmbridge_is_enabled(void)
{
	return qtee_shmbridge_enabled;
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_is_enabled);

static int32_t qtee_shmbridge_list_add_nolock(phys_addr_t paddr, uint64_t handle)
{
	struct bridge_list_entry *entry;

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry)
		return -ENOMEM;

	entry->handle = handle;
	entry->paddr = paddr;
	list_add_tail(&entry->list, &bridge_list_head.head);
	return 0;
}

static void qtee_shmbridge_list_del_nolock(uint64_t handle)
{
	struct bridge_list_entry *entry;

	list_for_each_entry(entry, &bridge_list_head.head, list) {
		if (entry->handle == handle) {
			list_del(&entry->list);
			kfree(entry);
			break;
		}
	}
}

static int32_t qtee_shmbridge_query_nolock(phys_addr_t paddr)
{
	struct bridge_list_entry *entry;

	list_for_each_entry(entry, &bridge_list_head.head, list) {
		if (entry->paddr == paddr) {
			pr_debug("qtee_shmbridge: bridge on %pa exists\n", &paddr);
			return -EEXIST;
		}
	}
	return 0;
}

int32_t qtee_shmbridge_query(phys_addr_t paddr)
{
	int32_t ret;

	if (!default_bridge.genpool)
		return 0;

	mutex_lock(&bridge_list_head.lock);
	ret = qtee_shmbridge_query_nolock(paddr);
	mutex_unlock(&bridge_list_head.lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_query);

int32_t qtee_shmbridge_register(phys_addr_t paddr,
				size_t size,
				uint32_t *ns_vmid_list,
				uint32_t *ns_vm_perm_list,
				uint32_t ns_vmid_num,
				uint32_t tz_perm,
				uint64_t *handle)
{
	int32_t ret = 0;
	uint64_t ns_perms = 0;
	uint64_t ns_vmids = 0;
	uint32_t i;

	if (!qtee_shmbridge_enabled)
		return 0;

	if (!handle || !ns_vmid_list || !ns_vm_perm_list ||
	    ns_vmid_num > MAXSHMVMS) {
		pr_err("qtee_shmbridge: invalid input parameters\n");
		return -EINVAL;
	}

	mutex_lock(&bridge_list_head.lock);
	ret = qtee_shmbridge_query_nolock(paddr);
	if (ret)
		goto exit;

	for (i = 0; i < ns_vmid_num; i++) {
		ns_perms = UPDATE_NS_PERMS(ns_perms, ns_vm_perm_list[i]);
		ns_vmids = UPDATE_NS_VMIDS(ns_vmids, ns_vmid_list[i]);
	}

	ret = qcom_scm_shm_bridge_create(
		UPDATE_PFN_AND_NS_PERM_FLAGS(paddr, ns_perms),
		UPDATE_IPFN_AND_S_PERM_FLAGS(paddr, tz_perm),
		UPDATE_SIZE_AND_FLAGS(size, ns_vmid_num),
		ns_vmids,
		handle);
	if (ret) {
		pr_err("qtee_shmbridge: create failed for %pa size %zu ret=%d\n",
		       &paddr, size, ret);
		ret = -EINVAL;
		goto exit;
	}

	ret = qtee_shmbridge_list_add_nolock(paddr, *handle);
exit:
	mutex_unlock(&bridge_list_head.lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_register);

int32_t qtee_shmbridge_deregister(uint64_t handle)
{
	int32_t ret = 0;

	if (!qtee_shmbridge_enabled || !handle)
		return 0;

	mutex_lock(&bridge_list_head.lock);
	ret = qcom_scm_shm_bridge_delete(handle);
	if (ret) {
		pr_err("qtee_shmbridge: failed to delete handle %llu ret=%d\n",
		       handle, ret);
		goto exit;
	}
	qtee_shmbridge_list_del_nolock(handle);
exit:
	mutex_unlock(&bridge_list_head.lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_deregister);

int32_t qtee_shmbridge_allocate_shm(size_t size, struct qtee_shm *shm)
{
	unsigned long va;

	if (!default_bridge.genpool)
		return -ENODEV;

	if (size > default_bridge.size) {
		pr_err("qtee_shmbridge: requested size %zu > bridge size %zu\n",
		       size, default_bridge.size);
		return -EINVAL;
	}

	if (IS_ERR_OR_NULL(shm))
		return -EINVAL;

	size = roundup(size, 1 << default_bridge.min_alloc_order);
	va = gen_pool_alloc(default_bridge.genpool, size);
	if (!va) {
		pr_err("qtee_shmbridge: failed to allocate %zu bytes\n", size);
		return -ENOMEM;
	}

	memset((void *)va, 0, size);
	shm->vaddr = (void *)va;
	shm->paddr = gen_pool_virt_to_phys(default_bridge.genpool, va);
	shm->size = size;

	return 0;
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_allocate_shm);

void qtee_shmbridge_free_shm(struct qtee_shm *shm)
{
	if (IS_ERR_OR_NULL(shm) || !shm->vaddr || !default_bridge.genpool)
		return;

	gen_pool_free(default_bridge.genpool, (unsigned long)shm->vaddr,
		      shm->size);
	shm->vaddr = NULL;
	shm->paddr = 0;
	shm->size = 0;
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_free_shm);

void qtee_shmbridge_flush_shm_buf(struct qtee_shm *shm)
{
	dma_addr_t dma_addr;

	if (IS_ERR_OR_NULL(shm) || !shm->vaddr || !default_bridge.dev)
		return;

	dma_addr = default_bridge.dma_addr +
		((uintptr_t)shm->vaddr - (uintptr_t)default_bridge.vaddr);
	dma_sync_single_for_device(default_bridge.dev, dma_addr, shm->size,
				   DMA_TO_DEVICE);
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_flush_shm_buf);

void qtee_shmbridge_inv_shm_buf(struct qtee_shm *shm)
{
	dma_addr_t dma_addr;

	if (IS_ERR_OR_NULL(shm) || !shm->vaddr || !default_bridge.dev)
		return;

	dma_addr = default_bridge.dma_addr +
		((uintptr_t)shm->vaddr - (uintptr_t)default_bridge.vaddr);
	dma_sync_single_for_cpu(default_bridge.dev, dma_addr, shm->size,
				DMA_FROM_DEVICE);
}
EXPORT_SYMBOL_GPL(qtee_shmbridge_inv_shm_buf);

static int qtee_shmbridge_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	uint32_t ns_vm_ids[] = { VMID_HLOS };
	uint32_t ns_vm_perms[] = { PERM_READ | PERM_WRITE };
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	if (default_bridge.vaddr)
		return 0;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dev, "failed to set 32-bit DMA mask: %d\n", ret);
		return ret;
	}

	default_bridge.dev = dev;
	default_bridge.size = DEFAULT_BRIDGE_SIZE;
	default_bridge.vaddr = dma_alloc_coherent(dev, default_bridge.size,
						  &default_bridge.dma_addr,
						  GFP_KERNEL);
	if (!default_bridge.vaddr) {
		dev_err(dev, "failed to allocate %zu bytes coherent bridge\n",
			default_bridge.size);
		return -ENOMEM;
	}
	default_bridge.paddr = (phys_addr_t)default_bridge.dma_addr;

	default_bridge.min_alloc_order = PAGE_SHIFT;
	default_bridge.genpool = gen_pool_create(default_bridge.min_alloc_order, -1);
	if (!default_bridge.genpool) {
		ret = -ENOMEM;
		goto err_free_dma;
	}

	gen_pool_set_algo(default_bridge.genpool, gen_pool_best_fit, NULL);
	ret = gen_pool_add_virt(default_bridge.genpool,
				(uintptr_t)default_bridge.vaddr,
				default_bridge.paddr,
				default_bridge.size, -1);
	if (ret)
		goto err_destroy_pool;

	mutex_init(&bridge_list_head.lock);
	INIT_LIST_HEAD(&bridge_list_head.head);

	ret = qcom_scm_enable_shm_bridge();
	if (ret) {
		dev_warn(dev, "shmbridge enable returned %d; leaving disabled\n", ret);
		qtee_shmbridge_enabled = false;
		qtee_shmbridge_ready = true;
		return 0;
	}

	qtee_shmbridge_enabled = true;
	ret = qtee_shmbridge_register(default_bridge.paddr,
				      default_bridge.size,
				      ns_vm_ids, ns_vm_perms, 1,
				      PERM_READ | PERM_WRITE,
				      &default_bridge.handle);
	if (ret) {
		dev_err(dev, "failed to register default bridge: %d\n", ret);
		qtee_shmbridge_enabled = false;
		return ret;
	}

	qtee_shmbridge_ready = true;
	dev_notice(dev, "QTEE default bridge dma=%pad pa=%pa size=%zu enabled=1\n",
		   &default_bridge.dma_addr, &default_bridge.paddr,
		   default_bridge.size);

	return 0;

err_destroy_pool:
	gen_pool_destroy(default_bridge.genpool);
	default_bridge.genpool = NULL;
err_free_dma:
	dma_free_coherent(dev, default_bridge.size,
			  default_bridge.vaddr, default_bridge.dma_addr);
	default_bridge.vaddr = NULL;
	return ret;
}

static const struct of_device_id qtee_shmbridge_of_match[] = {
	{ .compatible = "qcom,tee-shared-memory-bridge" },
	{ }
};
MODULE_DEVICE_TABLE(of, qtee_shmbridge_of_match);

static struct platform_driver qtee_shmbridge_driver = {
	.probe = qtee_shmbridge_probe,
	.driver = {
		.name = "qtee-shmbridge",
		.of_match_table = qtee_shmbridge_of_match,
	},
};

static int __init qtee_shmbridge_init(void)
{
	return platform_driver_register(&qtee_shmbridge_driver);
}
subsys_initcall(qtee_shmbridge_init);

MODULE_DESCRIPTION("Qualcomm TEE Shared Memory Bridge driver");
MODULE_LICENSE("GPL");
