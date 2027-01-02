/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Virtual-Capacity and Virtual-Delay (VCAP) scheduler interface shared
 * across CFS (fair.c) and RT (rt.c). Implementation lives in vcap.c.
 */
#ifndef _KERNEL_SCHED_VCAP_H
#define _KERNEL_SCHED_VCAP_H

#ifdef CONFIG_SCHED_VCAP

#include "venergy.h"

static inline bool vcap_rt_enabled(void)
{
	return READ_ONCE(sysctl_sched_vcap) && sched_energy_enabled();
}

static inline void vcap_rt_record_sleep(struct task_struct *p, int flags)
{
	if ((flags & DEQUEUE_SLEEP) && READ_ONCE(sysctl_sched_vcap))
		vcap_finish_burst(&p->se);
}

#ifdef CONFIG_SMP
int vcap_select_task_rq_rt(struct task_struct *p, int prev_cpu, int wake_flags);
int vcap_find_lowest_rt_cpu(struct task_struct *p,
			    struct task_struct *exec_ctx,
			    const struct cpumask *lowest_mask);
#else
static inline int vcap_select_task_rq_rt(struct task_struct *p, int prev_cpu,
					 int wake_flags)
{
	return -1;
}

static inline int vcap_find_lowest_rt_cpu(struct task_struct *p,
					  struct task_struct *exec_ctx,
					  const struct cpumask *lowest_mask)
{
	return -1;
}
#endif

#else /* !CONFIG_SCHED_VCAP */

static inline bool vcap_rt_enabled(void)
{
	return false;
}

static inline void vcap_rt_record_sleep(struct task_struct *p, int flags) { }

static inline int vcap_select_task_rq_rt(struct task_struct *p, int prev_cpu,
					 int wake_flags)
{
	return -1;
}

static inline int vcap_find_lowest_rt_cpu(struct task_struct *p,
					  struct task_struct *exec_ctx,
					  const struct cpumask *lowest_mask)
{
	return -1;
}

#endif /* CONFIG_SCHED_VCAP */

#endif /* _KERNEL_SCHED_VCAP_H */
