/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KGSL_COMPAT_MSM_PERFORMANCE_H
#define _KGSL_COMPAT_MSM_PERFORMANCE_H

#include <linux/types.h>

enum msm_perf_group {
	MSM_PERF_GFX = 0,
};

enum msm_perf_event {
	MSM_PERF_QUEUE = 0,
	MSM_PERF_SUBMIT,
	MSM_PERF_RETIRED,
};

static inline void msm_perf_events_update(enum msm_perf_group group,
					  enum msm_perf_event event,
					  u32 pid, u32 ctx_id, u32 ts,
					  bool val)
{
}

#endif
