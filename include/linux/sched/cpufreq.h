/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SCHED_CPUFREQ_H
#define _LINUX_SCHED_CPUFREQ_H

#include <linux/types.h>

/*
 * Interface between cpufreq drivers and the scheduler:
 */

#define SCHED_CPUFREQ_IOWAIT	(1U << 0)

#ifdef CONFIG_CPU_FREQ
struct cpufreq_policy;

struct update_util_data {
       void (*func)(struct update_util_data *data, u64 time, unsigned int flags);
};

void cpufreq_add_update_util_hook(int cpu, struct update_util_data *data,
                       void (*func)(struct update_util_data *data, u64 time,
				    unsigned int flags));
void cpufreq_remove_update_util_hook(int cpu);
bool cpufreq_this_cpu_can_update(struct cpufreq_policy *policy);

static inline unsigned long map_util_freq(unsigned long util,
					unsigned long freq, unsigned long cap)
{
	return freq * util / cap;
}

static inline unsigned long map_util_perf(unsigned long util)
{
	return util + (util >> 2);
}

#ifdef CONFIG_ARM_QCOM_AIO_DEVFREQ
#include <linux/percpu-defs.h>
/* beta (dimensionless) and beta / ((1 - beta) * f_MHz), both Q20. */
DECLARE_PER_CPU(u32, qcom_aio_beta_q20);
DECLARE_PER_CPU(u32, qcom_aio_mem_q20);
static __always_inline u32 qcom_aio_cpu_stall_ratio_q20(int cpu)
{
	return READ_ONCE(per_cpu(qcom_aio_beta_q20, cpu));
}
static __always_inline u32 qcom_aio_cpu_mem_stall_q20(int cpu)
{
	return READ_ONCE(per_cpu(qcom_aio_mem_q20, cpu));
}
#else
static __always_inline u32 qcom_aio_cpu_stall_ratio_q20(int cpu)
{
	return 0;
}
static __always_inline u32 qcom_aio_cpu_mem_stall_q20(int cpu)
{
	return 0;
}
#endif
#endif /* CONFIG_CPU_FREQ */

#endif /* _LINUX_SCHED_CPUFREQ_H */
