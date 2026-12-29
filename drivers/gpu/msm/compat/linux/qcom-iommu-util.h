/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_QCOM_IOMMU_UTIL_H
#define _KGSL_COMPAT_QCOM_IOMMU_UTIL_H

#include <linux/errno.h>
#include <linux/iommu.h>

#ifndef IOMMU_SYS_CACHE_NWA
#define IOMMU_SYS_CACHE_NWA		0
#endif

#ifndef IOMMU_FAULT_TRANSLATION
#define IOMMU_FAULT_TRANSLATION		BIT(2)
#endif
#ifndef IOMMU_FAULT_PERMISSION
#define IOMMU_FAULT_PERMISSION		BIT(3)
#endif
#ifndef IOMMU_FAULT_EXTERNAL
#define IOMMU_FAULT_EXTERNAL		BIT(4)
#endif
#ifndef IOMMU_FAULT_TRANSACTION_STALLED
#define IOMMU_FAULT_TRANSACTION_STALLED	BIT(5)
#endif

enum qcom_iommu_fault_model {
	QCOM_IOMMU_FAULT_MODEL_NON_FATAL = 0,
	QCOM_IOMMU_FAULT_MODEL_NO_STALL,
};

static inline int qcom_iommu_set_fault_model(struct iommu_domain *domain,
					     enum qcom_iommu_fault_model model)
{
	return 0;
}

static inline int qcom_iommu_set_secure_vmid(struct iommu_domain *domain,
					     int vmid)
{
	return -EOPNOTSUPP;
}

static inline void qcom_skip_tlb_management(struct device *dev, bool skip)
{
}

#endif
