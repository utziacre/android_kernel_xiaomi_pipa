// SPDX-License-Identifier: GPL-2.0-only
/*
 * Legacy /dev/ion compatibility shim backed by DMA-BUF heaps.
 *
 * Bridges Qualcomm SM8250 ION userspace clients (libion, libQSEEComAPI,
 * qseecomd, Keymaster, Gatekeeper, gralloc) onto the kernel's native
 * DMA-BUF system and QSEECOM CMA heaps.
 */

#include <linux/atomic.h>
#include <linux/dma-heap.h>
#include <linux/errno.h>
#include <linux/fcntl.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#define ION_IOC_MAGIC			'I'
#define ION_IOC_MSM_MAGIC		'M'

#define MAX_HEAP_NAME			32
#define ION_FLAG_CACHED			1
#define LEGACY_ION_ABI_VERSION		3

enum ion_heap_type {
	ION_HEAP_TYPE_SYSTEM = 0,
	ION_HEAP_TYPE_SYSTEM_CONTIG = 1,
	ION_HEAP_TYPE_CARVEOUT = 2,
	ION_HEAP_TYPE_CHUNK = 3,
	ION_HEAP_TYPE_DMA = 4,
	ION_HEAP_TYPE_CUSTOM = 5,
};

struct ion_allocation_data {
	__u64 len;
	__u32 heap_id_mask;
	__u32 flags;
	__u32 fd;
	__u32 unused;
};

struct ion_heap_data {
	char name[MAX_HEAP_NAME];
	__u32 type;
	__u32 heap_id;
	__u32 reserved0;
	__u32 reserved1;
	__u32 reserved2;
};

struct ion_heap_query {
	__u32 cnt;
	__u32 reserved0;
	__u64 heaps;
	__u32 reserved1;
	__u32 reserved2;
};

struct ion_prefetch_data {
	__u64 len;
	__u64 regions;
	__u32 heap_id;
	__u32 nr_regions;
};

#define ION_IOC_ALLOC		_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data)
#define ION_IOC_HEAP_QUERY	_IOWR(ION_IOC_MAGIC, 8, struct ion_heap_query)
#define ION_IOC_ABI_VERSION	_IOR(ION_IOC_MAGIC, 9, __u32)
#define ION_IOC_PREFETCH	_IOWR(ION_IOC_MSM_MAGIC, 3, struct ion_prefetch_data)
#define ION_IOC_DRAIN		_IOWR(ION_IOC_MSM_MAGIC, 4, struct ion_prefetch_data)

/* Qualcomm SM8250 ION heap IDs */
#define ION_CP_MM_HEAP_ID		8
#define ION_SECURE_HEAP_ID		9
#define ION_SECURE_DISPLAY_HEAP_ID	10
#define ION_SPSS_HEAP_ID		13
#define ION_SECURE_CARVEOUT_HEAP_ID	14
#define ION_QSECOM_TA_HEAP_ID		19
#define ION_CAMERA_HEAP_ID		20
#define ION_ADSP_HEAP_ID		22
#define ION_SYSTEM_HEAP_ID		25
#define ION_USER_CONTIG_HEAP_ID		26
#define ION_QSECOM_HEAP_ID		27
#define ION_AUDIO_HEAP_ID		28

struct legacy_ion_heap_map {
	u32 heap_id;
	u32 type;
	const char *ion_name;
	const char *dma_heap_name;
	const char *fallback_heap_name;
};

static const struct legacy_ion_heap_map legacy_ion_heaps[] = {
	{
		.heap_id = ION_QSECOM_TA_HEAP_ID,
		.type = ION_HEAP_TYPE_DMA,
		.ion_name = "qsecom_ta",
		.dma_heap_name = "qsecom_ta",
		.fallback_heap_name = "qcom,qseecom-ta",
	},
	{
		.heap_id = ION_QSECOM_HEAP_ID,
		.type = ION_HEAP_TYPE_DMA,
		.ion_name = "qsecom",
		.dma_heap_name = "qsecom",
		.fallback_heap_name = "qcom,qseecom",
	},
	{
		.heap_id = ION_USER_CONTIG_HEAP_ID,
		.type = ION_HEAP_TYPE_DMA,
		.ion_name = "user_contig",
		.dma_heap_name = "user_contig",
		.fallback_heap_name = "qcom,user_contig",
	},
	{
		.heap_id = ION_SYSTEM_HEAP_ID,
		.type = ION_HEAP_TYPE_SYSTEM,
		.ion_name = "system",
		.dma_heap_name = "system",
		.fallback_heap_name = NULL,
	},
	{
		.heap_id = ION_ADSP_HEAP_ID,
		.type = ION_HEAP_TYPE_DMA,
		.ion_name = "adsp",
		.dma_heap_name = "user_contig",
		.fallback_heap_name = "system",
	},
	{
		.heap_id = ION_AUDIO_HEAP_ID,
		.type = ION_HEAP_TYPE_DMA,
		.ion_name = "audio",
		.dma_heap_name = "user_contig",
		.fallback_heap_name = "system",
	},
	{
		.heap_id = ION_CAMERA_HEAP_ID,
		.type = ION_HEAP_TYPE_SYSTEM,
		.ion_name = "camera",
		.dma_heap_name = "system",
		.fallback_heap_name = NULL,
	},
	{
		.heap_id = ION_SECURE_HEAP_ID,
		.type = ION_HEAP_TYPE_SYSTEM,
		.ion_name = "secure_heap",
		.dma_heap_name = "system",
		.fallback_heap_name = NULL,
	},
	{
		.heap_id = ION_CP_MM_HEAP_ID,
		.type = ION_HEAP_TYPE_SYSTEM,
		.ion_name = "mm",
		.dma_heap_name = "system",
		.fallback_heap_name = NULL,
	},
};

static struct dma_heap *legacy_ion_resolve_heap(u32 heap_id_mask, u32 flags)
{
	struct dma_heap *heap = NULL;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(legacy_ion_heaps); i++) {
		const struct legacy_ion_heap_map *entry = &legacy_ion_heaps[i];

		if (!(heap_id_mask & BIT(entry->heap_id)))
			continue;

		if (entry->heap_id == ION_SYSTEM_HEAP_ID &&
		    !(flags & ION_FLAG_CACHED)) {
			heap = dma_heap_find("system-uncached");
			if (heap)
				return heap;
		}

		heap = dma_heap_find(entry->dma_heap_name);
		if (heap)
			return heap;

		if (entry->fallback_heap_name) {
			heap = dma_heap_find(entry->fallback_heap_name);
			if (heap)
				return heap;
		}
	}

	if (!(flags & ION_FLAG_CACHED)) {
		heap = dma_heap_find("system-uncached");
		if (heap)
			return heap;
	}

	return dma_heap_find("system");
}

static long legacy_ion_alloc(struct ion_allocation_data __user *arg)
{
	struct ion_allocation_data data;
	struct dma_heap *heap;
	int fd;

	if (copy_from_user(&data, arg, sizeof(data)))
		return -EFAULT;

	if (!data.len)
		return -EINVAL;

	heap = legacy_ion_resolve_heap(data.heap_id_mask, data.flags);
	if (!heap) {
		pr_err("legacy_ion: no heap for mask=0x%x comm=%s\n",
		       data.heap_id_mask, current->comm);
		return -ENODEV;
	}

	fd = dma_heap_bufferfd_alloc(heap, data.len, O_RDWR | O_CLOEXEC, 0);
	dma_heap_put(heap);
	if (fd < 0)
		return fd;

	data.fd = fd;
	data.unused = 0;
	if (copy_to_user(arg, &data, sizeof(data)))
		return -EFAULT;

	return 0;
}

static long legacy_ion_heap_query(struct ion_heap_query __user *arg)
{
	struct ion_heap_query query;
	struct ion_heap_data __user *buffer;
	u32 max_cnt = ARRAY_SIZE(legacy_ion_heaps);
	u32 cnt = 0;
	size_t i;

	if (copy_from_user(&query, arg, sizeof(query)))
		return -EFAULT;

	if (!query.heaps) {
		query.cnt = max_cnt;
		if (copy_to_user(arg, &query, sizeof(query)))
			return -EFAULT;
		return 0;
	}

	if (query.cnt < max_cnt)
		max_cnt = query.cnt;

	buffer = u64_to_user_ptr(query.heaps);
	for (i = 0; i < ARRAY_SIZE(legacy_ion_heaps) && cnt < max_cnt; i++) {
		struct ion_heap_data hdata = {};

		strscpy(hdata.name, legacy_ion_heaps[i].ion_name,
			sizeof(hdata.name));
		hdata.type = legacy_ion_heaps[i].type;
		hdata.heap_id = legacy_ion_heaps[i].heap_id;

		if (copy_to_user(&buffer[cnt], &hdata, sizeof(hdata)))
			return -EFAULT;
		cnt++;
	}

	query.cnt = cnt;
	if (copy_to_user(arg, &query, sizeof(query)))
		return -EFAULT;

	return 0;
}

static int legacy_ion_open(struct inode *inode, struct file *filp)
{
	return 0;
}

static long legacy_ion_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	__u32 abi_version = LEGACY_ION_ABI_VERSION;

	switch (cmd) {
	case ION_IOC_ALLOC:
		return legacy_ion_alloc((struct ion_allocation_data __user *)arg);
	case ION_IOC_HEAP_QUERY:
		return legacy_ion_heap_query((struct ion_heap_query __user *)arg);
	case ION_IOC_ABI_VERSION:
		if (copy_to_user((void __user *)arg, &abi_version,
				 sizeof(abi_version)))
			return -EFAULT;
		return 0;
	case ION_IOC_PREFETCH:
	case ION_IOC_DRAIN:
		return 0;
	default:
		pr_warn_ratelimited("legacy_ion: unsupported ioctl=0x%x comm=%s\n",
				    cmd, current->comm);
		return -ENOTTY;
	}
}

static const struct file_operations legacy_ion_fops = {
	.owner = THIS_MODULE,
	.open = legacy_ion_open,
	.unlocked_ioctl = legacy_ion_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice legacy_ion_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ion",
	.fops = &legacy_ion_fops,
	.mode = 0660,
};

static int __init legacy_ion_init(void)
{
	int ret;

	ret = misc_register(&legacy_ion_dev);
	if (ret)
		pr_err("legacy_ion: failed to register /dev/ion: %d\n", ret);
	else
		pr_notice("legacy_ion: registered /dev/ion compatibility shim\n");

	return ret;
}
late_initcall(legacy_ion_init);

MODULE_DESCRIPTION("Legacy /dev/ion compatibility shim over DMA-BUF heaps");
MODULE_LICENSE("GPL");
