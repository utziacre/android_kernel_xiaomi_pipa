/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Unified Virtual-Energy (VEnergy) model shared across sched_vcap (CFS),
 * vcap_rt (RT), and cpufreq_schedcvx.
 *
 * Price one microsecond of delay in EM power units. Placement and
 * frequency selection both minimize energy + price * service time.
 */
#ifndef _KERNEL_SCHED_VENERGY_H
#define _KERNEL_SCHED_VENERGY_H

#ifdef CONFIG_SCHED_VCAP

#include <linux/cacheinfo.h>
#include <linux/cpuidle.h>
#include <linux/energy_model.h>

#ifdef CONFIG_DEBUG_FS
struct vcap_counters {
	u64 domain_hits, domain_scans;
	u64 opp_hits, opp_scans;
	u64 fair_wakes, fair_owed, overload;
	u64 rt_wakes, rt_interference;
	u64 behind, ahead, lag_charges;
	u64 lag_clipped, lag_conservation;
};
DECLARE_PER_CPU(struct vcap_counters, vcap_stats);
#define vcap_count(field) this_cpu_inc(vcap_stats.field)
#else
#define vcap_count(field) ((void)sizeof(#field))
#endif

extern int sysctl_sched_venergy_bias;			/* [-100..+100], def 0 */
extern unsigned int sysctl_sched_venergy_budget_pct;	/* [25..400], def 100 */
extern unsigned int sysctl_sched_venergy_mem_weight;	/* [0..400], def 100 */
extern unsigned int sysctl_sched_venergy_mig_cost;	/* [0..400], def 100 */

/*
 * Map user preference bias [-100..+100] to Q8 energy/delay weights:
 *   -100 (battery): w_E = 320 (1.25x), w_D = 192 (0.75x) -> 0.60x ratio
 *      0 (balance): w_E = 256 (1.00x), w_D = 256 (1.00x) -> 1.00x ratio
 *   +100 (perf):    w_E = 192 (0.75x), w_D = 320 (1.25x) -> 1.67x ratio
 */
static inline void venergy_weights(u32 *w_e_q8, u32 *w_d_q8)
{
	int bias = clamp_t(int, READ_ONCE(sysctl_sched_venergy_bias), -100, 100);
	int delta = (bias * 64) / 100;

	*w_e_q8 = (u32)(256 - delta);
	*w_d_q8 = (u32)(256 + delta);
}

struct venergy_model {
	u32 ref;
	u32 price;
};

static inline struct venergy_model venergy_read_model(void)
{
	struct venergy_model m;
	u32 gamma = vcap_power_feedback(&m.ref);
	u32 energy, delay;

	venergy_weights(&energy, &delay);
	m.price = div_u64((u64)m.ref * delay * gamma, energy << 8);
	return m;
}

/*
 * Hardware EM-derived CPU power budget for delay-weight feedback:
 * scales the SoC's nominal half-capacity EM power (sum over online CPUs
 * at each domain's efficient 50%-capacity OPP) by budget_pct (default 100%).
 */
static inline u64 venergy_p_budget(u64 p_nominal, u64 p_ref)
{
	unsigned int pct = clamp_t(unsigned int,
				   READ_ONCE(sysctl_sched_venergy_budget_pct),
				   25U, 400U);

	return max_t(u64, div64_u64(p_nominal * pct, 100ULL), p_ref);
}

static inline u32 venergy_scale_mem(u32 raw_mem_q20)
{
	unsigned int mw = clamp_t(unsigned int,
				  READ_ONCE(sysctl_sched_venergy_mem_weight),
				  0U, 400U);

	if (!raw_mem_q20 || !mw)
		return 0;

	return min_t(u64, ((u64)raw_mem_q20 * mw) / 100ULL, U32_MAX);
}

/* Only a dimensionless fraction is bounded by one. */
static inline u32 venergy_eff_mem_q20(u32 beta_q20)
{
	return min(venergy_scale_mem(beta_q20), 1U << 20);
}

/* Accumulate execution across preemption, migration and slice boundaries.
 * Use the same capacity and frequency scales as PELT. PMU ratios describe
 * the sampled CPU, so charge them only while this task actually runs.
 */
static inline void vcap_account_exec(struct sched_entity *se, int cpu, u64 ns)
{
	u64 work = cap_scale(ns, arch_scale_freq_capacity(cpu));
	u32 beta = qcom_aio_cpu_stall_ratio_q20(cpu);

	se->vcap_runtime += ns;
	se->vcap_work += cap_scale(work, arch_scale_cpu_capacity(cpu));
	se->vcap_stall += mul_u64_u32_shr(ns, beta, 20);
}

u32 vcap_history_q20(u64 ns);

static inline u32 vcap_blend(u32 old, u32 sample, u32 keep)
{
	return ((u64)old * keep + (u64)sample * (BIT(20) - keep) + BIT(19)) >> 20;
}

/*
 * Project the time-smoothed work estimate onto the interval around
 * this observation with radius equal to the running mean absolute
 * prediction error. Choose the largest retention satisfying the bound.
 * Use the same retention for work, duration and stalls.
 */
static inline u32 vcap_retention(struct sched_entity *se, u32 work, u32 keep)
{
	u32 old = se->vcap_work_us;
	u32 error = max(work, old) - min(work, old);
	u32 mae = keep ? vcap_blend(se->vcap_error_us, error, keep) : 0;

	se->vcap_error_us = mae;
	if ((u64)error * keep > ((u64)mae << 20))
		return div64_u64((u64)mae << 20, error);
	return keep;
}

static inline void vcap_finish_burst(struct sched_entity *se)
{
	u64 now = ktime_get_ns();
	u64 period = now - se->vcap_last_sleep;
	u64 runtime = se->vcap_runtime;

	if (runtime) {
		u32 keep = se->burst_avg_us ? vcap_history_q20(period) : 0;
		u64 unit = NSEC_PER_USEC;
		u32 work, burst, stall;

		/* Preserve the work and stall fractions even beyond U32_MAX us. */
		if (unlikely(runtime > (u64)U32_MAX * NSEC_PER_USEC))
			unit = DIV_ROUND_UP_ULL(runtime, U32_MAX);
		burst = max_t(u64, 1, div64_u64(runtime + unit / 2, unit));
		work = max_t(u64, 1, div64_u64(se->vcap_work + unit / 2, unit));
		stall = div64_u64(se->vcap_stall + unit / 2, unit);
		keep = vcap_retention(se, work, keep);
		se->burst_avg_us = vcap_blend(se->burst_avg_us, burst, keep);
		se->vcap_work_us = vcap_blend(se->vcap_work_us, work, keep);
		se->vcap_stall_us = vcap_blend(se->vcap_stall_us, stall, keep);
		if (se->vcap_last_sleep && period) {
			u32 inst = mul_u64_u64_div_u64(min(period, se->vcap_work),
						       SCHED_CAPACITY_SCALE, period);

			se->vcap_demand = vcap_blend(se->vcap_demand, inst, keep);
		}
	}
	se->vcap_last_sleep = now;
	se->vcap_runtime = 0;
	se->vcap_work = 0;
	se->vcap_stall = 0;
	se->wakeup_urgency = 0;
}

/*
 * EEVDF already integrates entitled service minus actual execution.
 * Convert positive virtual lag back to service time using the same
 * hierarchical weight as calc_delta_fair(). Do not accrue another
 * balance on wakeups or charge a sleeping task for elapsed wall time.
 */
static inline u32 vcap_service_debt_q8(struct task_struct *p, s64 lag)
{
	u64 weight, owed, burst;

	if (lag <= 0 || task_has_idle_policy(p) || p->policy == SCHED_BATCH)
		return 0;
	weight = READ_ONCE(p->se.load.weight);
	owed = mul_u64_u64_div_u64(lag, weight, NICE_0_LOAD);
	burst = (u64)READ_ONCE(p->se.burst_avg_us) * NSEC_PER_USEC;
	if (!burst)
		burst = READ_ONCE(p->se.slice);
	if (!burst)
		return 0;
	return div64_u64(min(owed, burst) << 8, burst);
}

static inline u32 vcap_task_beta(struct sched_entity *se, u64 burst_us)
{
	return venergy_eff_mem_q20(div64_u64((u64)READ_ONCE(se->vcap_stall_us) << 20,
					     burst_us));
}

/*
 * Limit repayment to one predicted activation. Only the virtual delay
 * changes. Energy, victim time and hardware fit use the original work.
 */
static inline u64 vcap_virtual_work(u64 work, s64 lag)
{
	s64 us = div_s64(lag, NSEC_PER_USEC);

	return clamp_t(s64, (s64)work + us, 0, min_t(u64, 2 * work, U32_MAX));
}

/*
 * Virtual utilization (vutil): capacity-invariant task demand scaled upward
 * by unpaid cross-CPU virtual-capacity lag (never below physical demand).
 */
static inline unsigned long vcap_task_vutil(struct task_struct *p)
{
	unsigned long util = max_t(unsigned long, READ_ONCE(p->se.avg.util_avg),
				   READ_ONCE(p->se.avg.util_est) & ~UTIL_AVG_UNCHANGED);
	u64 work = max_t(u64, READ_ONCE(p->se.vcap_work_us), 1);
	u64 due = vcap_virtual_work(work, READ_ONCE(p->se.vcap_lag));

	if (due > work)
		util = min_t(u64, div64_u64((u64)util * due, work),
			     SCHED_CAPACITY_SCALE);
	return util;
}

/*
 * Keep speculative placement allocation-free in O(1) space for any
 * CPUFreq policy width by maintaining running sums and top-2 bounds.
 */
struct scvx_vote {
	u32 price, mem;
	int cpu;
	u16 work, floor, hi;
};

struct venergy_background {
	unsigned long work;	/* Frequency-scalable capacity units */
	unsigned long stall;	/* Fixed CPU occupancy in capacity-scale units */
	unsigned int nr;
};

struct venergy_peak {
	struct venergy_background bg;
	unsigned long first, second;
	int cpu;
#ifdef CONFIG_CPU_FREQ_GOV_SCHEDCVX
	struct scvx_policy *policy;
	int sample_cpu;
	u32 sum_work;
	u64 sum_mem;
	u32 price_first, price_second;
	int price_cpu;
	u16 floor_first, floor_second;
	int floor_cpu;
	u16 hi_first, hi_second;
	int hi_cpu;
#endif
};

static inline void venergy_add(struct venergy_peak *peak, int cpu, unsigned long u)
{
	if (u >= peak->first) {
		peak->second = peak->first;
		peak->first = u;
		peak->cpu = cpu;
	} else {
		peak->second = max(peak->second, u);
	}
}

static inline unsigned long venergy_replace(const struct venergy_peak *peak,
					    int cpu, unsigned long u)
{
	return max(u, peak->cpu == cpu ? peak->second : peak->first);
}

#ifdef CONFIG_CPU_FREQ_GOV_SCHEDCVX
static inline void scvx_peak_add(struct venergy_peak *peak,
				 const struct scvx_vote *v)
{
	peak->sum_work += v->work;
	peak->sum_mem += (u64)v->work * v->mem;
	if (v->price >= peak->price_first) {
		peak->price_second = peak->price_first;
		peak->price_first = v->price;
		peak->price_cpu = v->cpu;
	} else {
		peak->price_second = max(peak->price_second, v->price);
	}
	if (v->floor >= peak->floor_first) {
		peak->floor_second = peak->floor_first;
		peak->floor_first = v->floor;
		peak->floor_cpu = v->cpu;
	} else {
		peak->floor_second = max(peak->floor_second, v->floor);
	}
	if (v->hi >= peak->hi_first) {
		peak->hi_second = peak->hi_first;
		peak->hi_first = v->hi;
		peak->hi_cpu = v->cpu;
	} else {
		peak->hi_second = max(peak->hi_second, v->hi);
	}
}

/* A sampled governor baseline is only valid for an unmodified domain.
 * The source domain of a fair wake must first subtract the waking task.
 */
void scvx_domain_begin(struct venergy_peak *peak, int cpu, const struct cpumask *span);
void scvx_vote(struct scvx_policy *sc, struct scvx_vote *vote, int cpu,
	       struct task_struct *p, unsigned long util, unsigned long lo, unsigned long hi);
unsigned long scvx_domain_perf(const struct venergy_peak *peak,
			       const struct scvx_vote *old_vote,
			       const struct scvx_vote *new_vote, bool publish);
bool scvx_domain_snapshot(int cpu, const struct cpumask *span,
			  struct em_perf_table *table, struct venergy_peak *peak);
#else
static inline void scvx_domain_begin(struct venergy_peak *peak, int cpu,
				     const struct cpumask *span) { }

static inline bool scvx_domain_snapshot(int cpu, const struct cpumask *span,
					struct em_perf_table *table, struct venergy_peak *peak)
{
	return false;
}
#endif

static inline unsigned long venergy_request(int cpu, struct task_struct *p,
					    unsigned long util, unsigned long *lo_out,
					    unsigned long *hi_out)
{
	unsigned long lo, hi;

	util = effective_cpu_util(cpu, util, &lo, &hi);
	if (p && uclamp_is_used()) {
		unsigned long limit = uclamp_eff_value(p, UCLAMP_MAX);

		lo = max(lo, uclamp_eff_value(p, UCLAMP_MIN));
		hi = uclamp_rq_is_idle(cpu_rq(cpu)) ? limit : max(hi, limit);
	}
	*lo_out = lo;
	*hi_out = hi;
	return util;
}

static inline unsigned long venergy_cpu_perf(int cpu, struct task_struct *p,
					      unsigned long util, unsigned long lo,
					      unsigned long hi)
{
	unsigned long perf;

	if (scvx_try_effective_cpu_perf(cpu, p, util, lo, hi, &perf))
		return perf;
	return sugov_effective_cpu_perf(cpu, util, lo, hi);
}

static inline void venergy_record(struct venergy_peak *peak, int cpu, unsigned long util)
{
	unsigned long lo, hi;

	util = venergy_request(cpu, NULL, util, &lo, &hi);
#ifdef CONFIG_CPU_FREQ_GOV_SCHEDCVX
	if (peak->policy) {
		struct scvx_vote vote;

		scvx_vote(peak->policy, &vote, cpu, NULL, util, lo, hi);
		scvx_peak_add(peak, &vote);
		return;
	}
#endif
	venergy_add(peak, cpu, venergy_cpu_perf(cpu, NULL, util, lo, hi));
}

static inline unsigned long venergy_baseline(const struct venergy_peak *peak)
{
#ifdef CONFIG_CPU_FREQ_GOV_SCHEDCVX
	if (peak->policy)
		return scvx_domain_perf(peak, NULL, NULL, false);
#endif
	return peak->first;
}

static inline unsigned long venergy_predict(const struct venergy_peak *peak, int cpu,
					    struct task_struct *p,
					    unsigned long new_util,
					    unsigned long old_util)
{
	unsigned long lo, hi;

	new_util = venergy_request(cpu, p, new_util, &lo, &hi);
#ifdef CONFIG_CPU_FREQ_GOV_SCHEDCVX
	if (peak->policy) {
		unsigned long old_lo, old_hi;
		struct scvx_vote old_vote, new_vote;

		old_util = venergy_request(cpu, NULL, old_util, &old_lo, &old_hi);
		scvx_vote(peak->policy, &old_vote, cpu, NULL, old_util, old_lo, old_hi);
		scvx_vote(peak->policy, &new_vote, cpu, p, new_util, lo, hi);
		return scvx_domain_perf(peak, &old_vote, &new_vote, false);
	}
#endif
	return venergy_replace(peak, cpu, venergy_cpu_perf(cpu, p, new_util, lo, hi));
}

/*
 * Hardware-derived cache-migration cost in unified energy+delay units:
 * uses Linux's sysctl_sched_migration_cost as the continuous cache-warmth
 * decay window (measured against monotonic sleep timestamps so NOHZ-idle
 * CPUs never appear artificially warm) and hardware DTS cacheinfo
 * (size + shared_cpu_map) to weight the private cache fraction lost.
 */
static inline u64 venergy_mig_cost(u32 ref, u32 price, int cpu, int prev_cpu,
				   struct task_struct *p)
{
	unsigned int hot_ns = READ_ONCE(sysctl_sched_migration_cost);
	u32 pct = min(READ_ONCE(sysctl_sched_venergy_mig_cost), 400U);
	u64 warm_ns, lost = 0, total = 0, mig_ns;
	struct cpu_cacheinfo *ci;

	if (cpu == prev_cpu || !hot_ns || !pct)
		return 0;

	if (hot_ns == (unsigned int)-1) {
		warm_ns = TICK_NSEC;
	} else if (task_on_rq_queued(p)) {
		warm_ns = hot_ns;
	} else {
		u64 last_sleep = READ_ONCE(p->se.vcap_last_sleep);
		s64 age_ns;

		if (!last_sleep)
			return 0;
		age_ns = (s64)(ktime_get_ns() - last_sleep);
		if (age_ns < 0)
			age_ns = 0;
		if (age_ns >= (s64)hot_ns)
			return 0;
		warm_ns = hot_ns - age_ns;
	}

	ci = get_cpu_cacheinfo(prev_cpu);
	if (ci && ci->info_list && ci->cpu_map_populated) {
		unsigned int i;

		for (i = 0; i < ci->num_leaves; i++) {
			const struct cacheinfo *leaf = &ci->info_list[i];

			if (!leaf->size)
				continue;
			total += leaf->size;
			if (!cpumask_test_cpu(cpu, &leaf->shared_cpu_map))
				lost += leaf->size;
		}
	}

	if (total)
		mig_ns = mul_u64_u64_div_u64(warm_ns, lost, total);
	else
		mig_ns = cpus_share_cache(cpu, prev_cpu) ? (warm_ns >> 4) : (warm_ns >> 2);

	return div_u64(div_u64(((u64)ref + price) * mig_ns, NSEC_PER_USEC) * pct, 100);
}

/*
 * M/G/1 queueing delay sensitivity for best-effort utilization scales
 * quadratically with load (rho^2 = (u / 1024)^2 in Q8), keeping light
 * idle daemons at minimum energy OPP while ramping smoothly under load.
 */
static inline u32 venergy_util_urgency_q8(unsigned long util)
{
	u32 u = min_t(unsigned long, util, SCHED_CAPACITY_SCALE);

	return (u * u) >> (2 * SCHED_CAPACITY_SHIFT - 8);
}

/* Capacity-invariant task urgency derived from vutil, EEVDF debt, and
 * explicit latency requests (RT/DL, wakeup_urgency, short slice, uclamp_min).
 */
static inline u32 venergy_task_urgency_q8(struct task_struct *p)
{
	u32 urgency;

	if (rt_or_dl_task(p) ||
	    (READ_ONCE(p->se.custom_slice) &&
	     READ_ONCE(p->se.slice) < READ_ONCE(sysctl_sched_base_slice)))
		return 256;
	if (task_has_idle_policy(p) || p->policy == SCHED_BATCH)
		return 0;

	urgency = venergy_util_urgency_q8(vcap_task_vutil(p));
	if (uclamp_is_used()) {
		unsigned long lo = uclamp_eff_value(p, UCLAMP_MIN);

		urgency = max_t(u32, urgency,
				min(lo, SCHED_CAPACITY_SCALE) >>
				(SCHED_CAPACITY_SHIFT - 8));
	}
	/* Scale best-effort delay urgency by POSIX task weight (nice). */
	if (urgency) {
		unsigned long w = scale_load_down(READ_ONCE(p->se.load.weight));

		urgency = min_t(u64, mul_u64_u32_shr(w, urgency, SCHED_FIXEDPOINT_SHIFT),
				256U);
	}
	return max_t(u32, urgency,
		     max_t(u32, READ_ONCE(p->se.vcap_debt_q8),
			   min_t(u32, READ_ONCE(p->se.wakeup_urgency), 256U)));
}

/* A waking task has not yet contributed to its target runqueue. */
static inline u32 venergy_wake_urgency_q8(struct task_struct *p)
{
	u32 urgency = venergy_task_urgency_q8(p);

	if (urgency == 256 || READ_ONCE(p->se.on_rq))
		return urgency;
	return max(urgency, vcap_service_debt_q8(p, READ_ONCE(p->se.vlag)));
}

DECLARE_PER_CPU(u32, vcap_max_debt);
u32 vcap_policy_urgency(struct rq *rq, u32 urgency);

static inline u32 venergy_cpu_agg_urgency_q8(struct rq *rq)
{
	struct task_struct *curr;
	int cpu = cpu_of(rq);
	u32 debt = READ_ONCE(per_cpu(vcap_max_debt, cpu));
	u32 urgency;

	if (READ_ONCE(rq->rt.rt_nr_running) || READ_ONCE(rq->dl.dl_nr_running))
		return 256;

	curr = rcu_dereference_raw(rq->curr);
	if (!curr || is_idle_task(curr))
		return debt;

	urgency = max(debt, venergy_task_urgency_q8(curr));
	if (READ_ONCE(rq->cfs.h_nr_runnable) > 1)
		urgency = max(urgency, venergy_util_urgency_q8(cpu_util_cfs(cpu)));
	if (uclamp_is_used() && !uclamp_rq_is_idle(rq)) {
		unsigned long lo = uclamp_rq_get(rq, UCLAMP_MIN);

		urgency = max_t(u32, urgency,
				min(lo, SCHED_CAPACITY_SCALE) >>
				(SCHED_CAPACITY_SHIFT - 8));
	}
	return urgency;
}

static inline u32 venergy_price(const struct venergy_model *m, u32 urgency)
{
	return ((u64)m->price * urgency) >> 8;
}

static inline u64 venergy_service_us(u64 work, u64 burst, u32 beta, u64 perf)
{
	u64 cpu = div64_u64(work << SCHED_CAPACITY_SHIFT, max(perf, 1ULL));

	return clamp_t(u64, (cpu * ((1U << 20) - beta) + burst * beta) >> 20,
		       1, U32_MAX);
}

/*
 * Task PELT excludes IRQ time. As in scale_rt_capacity(), reserve
 * higher-priority task demand in task time, then scale by the fraction
 * of wall time left after IRQs. Keep the product until the final divide.
 * The input is service plus any fair-share wait, each bounded by U32_MAX.
 * This fluid delay estimate is not a worst-case response bound.
 */
static inline u64 venergy_response_us(u64 demand, u64 perf, u64 irq, u64 higher)
{
	u64 available;

	if (irq >= perf || higher >= perf)
		return U32_MAX;
	if (!irq && !higher)
		return min_t(u64, demand, U32_MAX);

	available = (perf - higher) * (perf - irq);
	return min_t(u64, U32_MAX, DIV_ROUND_UP_ULL(demand * perf * perf, available));
}

/* Compare the same background work at two OPPs. A stalled CPU stays
 * powered but its stall time does not shrink when siblings raise the OPP.
 * Split each CPU before summing so a lightly loaded sibling cannot set
 * the memory sensitivity of the entire policy. No PMU reads on wakeup.
 */
static inline void venergy_background_add(struct venergy_background *bg,
					  unsigned long busy, unsigned long perf, u32 beta)
{
	unsigned long stalled = ((u64)min(busy, perf) * beta) >> 20;

	bg->nr++;
	bg->work += busy - stalled;
	if (stalled)
		bg->stall += div64_ul((u64)stalled << SCHED_CAPACITY_SHIFT, perf);
}

static inline void venergy_background_cpu(struct venergy_peak *peak, int cpu,
					  unsigned long util)
{
	unsigned long busy = effective_cpu_util(cpu, util, NULL, NULL);
	unsigned long perf = cap_scale(arch_scale_cpu_capacity(cpu),
				       arch_scale_freq_capacity(cpu));
	u32 beta = busy && perf ? venergy_eff_mem_q20(qcom_aio_cpu_stall_ratio_q20(cpu)) : 0;

	venergy_background_add(&peak->bg, busy, perf, beta);
}

static inline s64 venergy_domain_delta(const struct venergy_background *bg, u64 horizon,
				       u64 power, u64 perf, u64 base, u64 base_perf)
{
	u64 free = ((u64)bg->nr << SCHED_CAPACITY_SHIFT) - bg->stall;
	u64 work = min_t(u64, bg->work, (free * min(perf, base_perf)) >> SCHED_CAPACITY_SHIFT);
	s64 after = div64_u64(power * work, perf);
	s64 before = div64_u64(base * work, base_perf);

	after += (power * bg->stall) >> SCHED_CAPACITY_SHIFT;
	before += (base * bg->stall) >> SCHED_CAPACITY_SHIFT;
	return (after - before) * (s64)horizon;
}

static inline u64 venergy_wake_cost(struct rq *rq, u64 idle_power, u32 price)
{
	struct cpuidle_state *state = idle_get_state(rq);
	u64 latency;

	if (!state)
		return 0;
	latency = DIV_ROUND_UP_ULL(state->exit_latency_ns, NSEC_PER_USEC);
	return (idle_power + price) * latency;
}

static inline unsigned long venergy_weighted_deficit(unsigned long deficit,
						     unsigned long weight)
{
	if (!deficit)
		return 0;
	return max_t(unsigned long, 1, ((u64)deficit * weight) >> SCHED_FIXEDPOINT_SHIFT);
}

#endif /* CONFIG_SCHED_VCAP */

#endif /* _KERNEL_SCHED_VENERGY_H */
