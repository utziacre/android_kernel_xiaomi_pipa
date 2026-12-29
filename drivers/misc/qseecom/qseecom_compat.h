/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QSEECOM_COMPAT_H_
#define _QSEECOM_COMPAT_H_

#include <linux/cma.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/of_reserved_mem.h>
#include <linux/qtee_shmbridge.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <linux/vmalloc.h>

#define SCM_SVC_BOOT			0x1
#define SCM_SVC_PIL			0x2
#define SCM_SVC_UTIL			0x3
#define SCM_SVC_TZ			0x4
#define SCM_SVC_IO			0x5
#define SCM_SVC_INFO			0x6
#define SCM_SVC_SSD			0x7
#define SCM_SVC_FUSE			0x8
#define SCM_SVC_PWR			0x9
#define SCM_SVC_MP			0xC
#define SCM_SVC_DCVS			0xD
#define SCM_SVC_ES			0x10
#define SCM_SVC_HDCP			0x11
#define SCM_SVC_MDTP			0x12
#define SCM_SVC_LMH			0x13
#define SCM_SVC_SMMU_PROGRAM		0x15
#define SCM_SVC_QDSS			0x16
#define SCM_SVC_RTIC			0x19
#define SCM_SVC_TSENS			0x1E
#define SCM_SVC_TZSCHEDULER		0xFC

#define SCM_SIP_FNID(s, c) \
	(((((s) & 0xFF) << 8) | ((c) & 0xFF)) | 0x02000000)
#define SCM_QSEEOS_FNID(s, c) \
	(((((s) & 0xFF) << 8) | ((c) & 0xFF)) | 0x32000000)
#define SCM_SVC_ID(s) (((s) & 0xFF00) >> 8)

#define MAX_SCM_ARGS	10
#define MAX_SCM_RETS	3

enum scm_arg_types {
	SCM_VAL,
	SCM_RO,
	SCM_RW,
	SCM_BUFVAL,
};

#define SCM_ARGS_IMPL(num, a, b, c, d, e, f, g, h, i, j, ...) ( \
	(((a) & 0xff) << 4) | \
	(((b) & 0xff) << 6) | \
	(((c) & 0xff) << 8) | \
	(((d) & 0xff) << 10) | \
	(((e) & 0xff) << 12) | \
	(((f) & 0xff) << 14) | \
	(((g) & 0xff) << 16) | \
	(((h) & 0xff) << 18) | \
	(((i) & 0xff) << 20) | \
	(((j) & 0xff) << 22) | \
	((num) & 0xffff))

#define SCM_ARGS(...) SCM_ARGS_IMPL(__VA_ARGS__, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

struct scm_desc {
	u32 arginfo;
	u64 args[MAX_SCM_ARGS];
	u64 ret[MAX_SCM_RETS];
	struct qtee_shm shm;
	u64 x5;
};

static inline int scm_call2(u32 fn_id, struct scm_desc *desc)
{
	return qcom_scm_raw_call(fn_id, desc->arginfo, desc->args, desc->ret);
}

static inline int scm_call2_noretry(u32 fn_id, struct scm_desc *desc)
{
	return qcom_scm_raw_call(fn_id, desc->arginfo, desc->args, desc->ret);
}

static inline int scm_is_call_available(u32 svc_id, u32 cmd_id)
{
	return qcom_scm_is_call_available_svc(svc_id, cmd_id) ? 1 : 0;
}

static inline int scm_get_feat_version(u32 feat)
{
	return qcom_scm_get_feat_version(feat);
}

#define kzfree(p)		kfree_sensitive(p)
#define del_timer_sync(t)	timer_delete_sync(t)

/* Legacy MSM bus scaling stubs (SM8250 qseecom uses qcom,no-clock-support) */
static inline void *msm_bus_cl_get_pdata(struct platform_device *pdev)
{
	return NULL;
}

static inline uint32_t msm_bus_scale_register_client(void *pdata)
{
	return 0;
}

static inline void msm_bus_scale_unregister_client(uint32_t cl)
{
}

static inline int msm_bus_scale_client_update_request(uint32_t cl,
						      unsigned int index)
{
	return 0;
}

/* Legacy ICE / PFK hooks (storage encryption uses mainline blk-crypto / qcom-ice) */
static inline int qcom_ice_setup_ice_hw(const char *storage_type, int enable)
{
	return 0;
}

static inline void qcom_ice_set_fde_flag(int flag)
{
}

static inline int pfk_fbe_clear_key(const unsigned char *key, size_t key_size,
				    const unsigned char *salt, size_t salt_size)
{
	return 0;
}

#endif /* _QSEECOM_COMPAT_H_ */
