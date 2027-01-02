// SPDX-License-Identifier: GPL-2.0
/*
 * Virtual-Capacity and Virtual-Delay (VCAP) unified heterogeneous scheduler
 * for CFS and RT tasks.
 *
 * Included by kernel/sched/fair.c right before DEFINE_SCHED_CLASS(fair)
 * under CONFIG_SMP, replacing select_task_rq_fair() and exporting the shared
 * RT entry points (vcap_select_task_rq_rt / vcap_find_lowest_rt_cpu) to rt.c.
 */

#ifdef CONFIG_SCHED_VCAP

/* Publish the sampled task and both speeds in one aligned word. */
union vcap_rate {
	u64 value;
	struct {
		u64 pid : 22;
		u64 stamp : 20;
		u64 actual : 11;
		u64 target : 11;
	};
};

static DEFINE_PER_CPU(u64, vcap_rates);

#define VCAP_LAG_LIMIT_MAX \
	(S64_MAX / (2ULL * SCHED_CAPACITY_SCALE * SCHED_CAPACITY_SCALE))

static inline s64 vcap_lag_limit(u64 slice)
{
	u64 max_slice = VCAP_LAG_LIMIT_MAX - TICK_NSEC;

	return min_t(u64, slice, max_slice) + TICK_NSEC;
}

static inline s64 vcap_charge(s64 lag, s64 ns, s64 delta, s64 limit)
{
	return clamp(lag + div_s64(ns * delta, SCHED_CAPACITY_SCALE), -limit, limit);
}

static inline bool vcap_charge_clips(s64 lag, s64 ns, s64 delta, s64 limit)
{
	s64 change = div_s64(ns * delta, SCHED_CAPACITY_SCALE);

	return (change > 0 && lag > limit - change) ||
	       (change < 0 && lag < -limit - change);
}

static inline bool vcap_rate_valid(union vcap_rate rate, struct task_struct *p, int cpu)
{
	static_assert(BIT(22) >= PID_MAX_LIMIT);
	return rate.value && sched_vcap_enabled() &&
	       !task_has_idle_policy(p) && READ_ONCE(p->policy) != SCHED_BATCH &&
	       ((jiffies - rate.stamp) & (BIT(20) - 1)) <= 1 &&
	       (rate.pid == task_pid_nr(p) ||
		READ_ONCE(cpu_rq(cpu)->cfs.h_nr_runnable) > 1);
}

/* Only scale the elastic delay term. Physical work, memory stalls and
 * frequency bounds do not change when we redistribute service.
 */
static inline u32 vcap_share_price(u32 urgency, u32 target, u32 actual)
{
	return min(256U, DIV_ROUND_CLOSEST(urgency * target, actual));
}

u32 vcap_policy_urgency(struct rq *rq, u32 urgency)
{
	int cpu = cpu_of(rq);
	union vcap_rate rate = { .value = READ_ONCE(per_cpu(vcap_rates, cpu)) };
	unsigned long actual;
	struct task_struct *p;

	if (!rate.value || !urgency ||
	    READ_ONCE(rq->rt.rt_nr_running) ||
	    READ_ONCE(rq->dl.dl_nr_running) ||
	    !READ_ONCE(rq->cfs.h_nr_runnable))
		return urgency;
	p = rcu_dereference_raw(rq->curr);
	if (!p || READ_ONCE(p->sched_class) != &fair_sched_class ||
	    !vcap_rate_valid(rate, p, cpu))
		return urgency;

	actual = cap_scale(arch_scale_cpu_capacity(cpu),
			   arch_scale_freq_capacity(cpu));
	if (!actual)
		actual = rate.actual;
	if (!actual)
		return urgency;

	if (rate.target < actual &&
	    (READ_ONCE(p->se.wakeup_urgency) ||
	     READ_ONCE(p->se.custom_slice) ||
	     READ_ONCE(p->se.vcap_debt_q8) ||
	     (uclamp_is_used() && uclamp_rq_get(rq, UCLAMP_MIN))))
		return urgency;

	return vcap_share_price(urgency, rate.target, actual);
}

static void vcap_account_lag(struct task_struct *p, int cpu, u64 ns)
{
	union vcap_rate rate = { .value = READ_ONCE(per_cpu(vcap_rates, cpu)) };
	struct sched_entity *se = &p->se;
	unsigned long actual;
	s64 limit;

	if (!vcap_rate_valid(rate, p, cpu))
		return;

	actual = cap_scale(arch_scale_cpu_capacity(cpu),
			   arch_scale_freq_capacity(cpu));
	if (!actual)
		return;

	/* Only executed time accrues the cross-CPU correction. Waiting is
	 * handled by EEVDF. Bound carry like entity_lag(), in service ns.
	 */
	limit = vcap_lag_limit(se->slice);
	ns = min_t(u64, ns, TICK_NSEC);
	if (vcap_charge_clips(se->vcap_lag, ns,
			      (int)rate.target - (int)actual, limit))
		vcap_count(lag_clipped);
	vcap_count(lag_charges);
	WRITE_ONCE(se->vcap_lag, vcap_charge(se->vcap_lag, ns,
					     (int)rate.target - (int)actual, limit));
}

/*
 * Publish the exact maximum over runnable fair tasks before the first
 * cpufreq callback. Only the root rq owns this state, including when
 * group scheduling is enabled. A zero entity value means unaccounted.
 */
#define VCAP_DEBT_LEVELS (BIT(8) + 1)

struct vcap_debt_set {
	unsigned int count[VCAP_DEBT_LEVELS];
	DECLARE_BITMAP(nonempty, VCAP_DEBT_LEVELS);
};

DEFINE_PER_CPU(u32, vcap_max_debt);
static DEFINE_PER_CPU(struct vcap_debt_set, vcap_debts);

static void vcap_add_debt(struct rq *rq, struct sched_entity *se, u32 debt)
{
	int cpu = cpu_of(rq);
	struct vcap_debt_set *set = &per_cpu(vcap_debts, cpu);
	u32 *highest = &per_cpu(vcap_max_debt, cpu);

	lockdep_assert_rq_held(rq);
	if (!debt || se->vcap_debt_q8)
		return;
	WRITE_ONCE(se->vcap_debt_q8, debt);
	if (!set->count[debt]++)
		__set_bit(debt, set->nonempty);
	if (debt > *highest)
		WRITE_ONCE(*highest, debt);
}

static void vcap_remove_debt(struct rq *rq, struct sched_entity *se)
{
	int cpu = cpu_of(rq);
	struct vcap_debt_set *set = &per_cpu(vcap_debts, cpu);
	u32 *highest = &per_cpu(vcap_max_debt, cpu);
	u32 debt = se->vcap_debt_q8;

	lockdep_assert_rq_held(rq);
	if (!debt)
		return;
	WRITE_ONCE(se->vcap_debt_q8, 0);
	if (--set->count[debt])
		return;
	__clear_bit(debt, set->nonempty);
	if (debt == *highest) {
		unsigned long last = find_last_bit(set->nonempty, VCAP_DEBT_LEVELS);

		WRITE_ONCE(*highest, last == VCAP_DEBT_LEVELS ? 0 : last);
	}
}

static inline u32 vcap_waker_urgency_q8(struct task_struct *waker, int sync)
{
	if (!sched_vcap_enabled() || in_interrupt())
		return 0;

	if (rt_or_dl_task(waker))
		return 256;

	if (sync && fair_policy(waker->policy)) {
		if (READ_ONCE(waker->se.custom_slice) &&
		    READ_ONCE(waker->se.slice) < READ_ONCE(sysctl_sched_base_slice))
			return 256;
		return venergy_task_urgency_q8(waker);
	}

	if (uclamp_is_used()) {
		unsigned long lo = uclamp_eff_value(waker, UCLAMP_MIN);

		if (lo)
			return min(lo, SCHED_CAPACITY_SCALE) >>
			       (SCHED_CAPACITY_SHIFT - 8);
	}

	return 0;
}

static u64 vcap_avg_power;
static u32 vcap_rt_ref;

#ifdef CONFIG_DEBUG_FS
#include <linux/debugfs.h>

DEFINE_PER_CPU(struct vcap_counters, vcap_stats);
static u64 vcap_last_power, vcap_last_budget;

static int vcap_stats_show(struct seq_file *m, void *v)
{
	struct venergy_model model = venergy_read_model();
	int cpu;

	seq_printf(m, "cpu_power=%llu avg_power=%llu budget=%llu ref=%u price=%u\n",
		   READ_ONCE(vcap_last_power), READ_ONCE(vcap_avg_power),
		   READ_ONCE(vcap_last_budget),
		   model.ref, model.price);
	seq_puts(m, "cpu domain_hits domain_scans opp_hits opp_scans fair_wakes fair_owed overload rt_wakes rt_interference behind ahead lag_charges lag_clipped lag_conservation\n");
	for_each_possible_cpu(cpu) {
		struct vcap_counters *s = &per_cpu(vcap_stats, cpu);

		seq_printf(m, "%d %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu\n",
			   cpu, READ_ONCE(s->domain_hits), READ_ONCE(s->domain_scans),
			   READ_ONCE(s->opp_hits), READ_ONCE(s->opp_scans),
			   READ_ONCE(s->fair_wakes), READ_ONCE(s->fair_owed),
			   READ_ONCE(s->overload), READ_ONCE(s->rt_wakes),
			   READ_ONCE(s->rt_interference), READ_ONCE(s->behind),
			   READ_ONCE(s->ahead), READ_ONCE(s->lag_charges),
			   READ_ONCE(s->lag_clipped), READ_ONCE(s->lag_conservation));
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vcap_stats);
#endif

/* One wall-time retention factor for observed activations and power. */
u32 vcap_history_q20(u64 ns)
{
	u64 periods = ns >> 20;
	u64 fraction = ns & (BIT(20) - 1);
	u64 hi, lo;

	if (periods >= 21 * LOAD_AVG_PERIOD)
		return 0;

	hi = runnable_avg_yN_inv[periods % LOAD_AVG_PERIOD] >> (periods / LOAD_AVG_PERIOD);
	periods++;
	lo = runnable_avg_yN_inv[periods % LOAD_AVG_PERIOD] >> (periods / LOAD_AVG_PERIOD);
	return (hi - (((hi - lo) * fraction) >> 20) + BIT(11)) >> 12;
}

static u64 vcap_filter_power(u64 old, u64 power, unsigned long elapsed)
{
	u64 keep;

	if (elapsed > VCAP_POWER_TTL)
		return power;
	keep = vcap_history_q20(jiffies_to_nsecs(elapsed));
	return (old * keep + power * (BIT(20) - keep) + BIT(19)) >> 20;
}

/*
 * Arbitrary-CPU-count proportional-fair capacity solver sized dynamically
 * to nr_cpu_ids at init (zero runtime allocations in scheduler tick).
 */
struct vcap_slot {
	const struct cpumask *mask;
	u32 weight, pid, target;
	int cpu;
	u16 perf;
};

struct vcap_solver {
	struct vcap_slot *slots;
	u64 *bid;	/* nr_cpu_ids * nr_cpu_ids */
	u32 *alloc;	/* nr_cpu_ids * nr_cpu_ids */
	u32 *rate;	/* nr_cpu_ids */
	unsigned int cap;
};

static struct vcap_solver vcap_solver_state;

static int __init vcap_init(void)
{
	unsigned int n = nr_cpu_ids;

#ifdef CONFIG_DEBUG_FS
	debugfs_create_file("vcap_stats", 0444, NULL, NULL, &vcap_stats_fops);
#endif
	vcap_solver_state.slots = kcalloc(n, sizeof(*vcap_solver_state.slots), GFP_KERNEL);
	vcap_solver_state.bid = kcalloc((size_t)n * n, sizeof(*vcap_solver_state.bid), GFP_KERNEL);
	vcap_solver_state.alloc = kcalloc((size_t)n * n, sizeof(*vcap_solver_state.alloc), GFP_KERNEL);
	vcap_solver_state.rate = kcalloc(n, sizeof(*vcap_solver_state.rate), GFP_KERNEL);
	if (vcap_solver_state.slots && vcap_solver_state.bid &&
	    vcap_solver_state.alloc && vcap_solver_state.rate)
		WRITE_ONCE(vcap_solver_state.cap, n);
	return 0;
}
late_initcall(vcap_init);

static void vcap_sample_slot(struct vcap_slot *slots, unsigned int *nr,
			     unsigned int cap, int cpu, unsigned long perf)
{
	struct rq *rq = cpu_rq(cpu);
	struct task_struct *p = rcu_dereference(rq->curr);
	const struct cpumask *mask = READ_ONCE(p->cpus_ptr);
	u32 curr_weight, rq_weight;
	struct vcap_slot *slot;

	if (!perf || *nr >= cap || READ_ONCE(p->sched_class) != &fair_sched_class ||
	    task_has_idle_policy(p) || READ_ONCE(p->policy) == SCHED_BATCH ||
	    mask != &p->cpus_mask || READ_ONCE(p->migration_disabled) ||
	    !cpumask_test_cpu(cpu, mask))
		return;
	slot = &slots[*nr];
	slot->mask = mask;
	slot->cpu = cpu;
	slot->pid = task_pid_nr(p);
	slot->perf = perf;
	curr_weight = max_t(u32, scale_load_down(READ_ONCE(p->se.load.weight)), 1);
	rq_weight = scale_load_down(READ_ONCE(rq->cfs.load.weight));
	slot->weight = max(curr_weight, rq_weight);
	(*nr)++;
}

/*
 * Solve proportional fairness max sum w_i log r_i over arbitrary CPU counts
 * and affinity masks via Eisenberg-Gale proportional response in O(K * nr^2),
 * with an O(nr) fast path when all sampled slots share one affinity mask.
 */
static void vcap_split(struct vcap_solver *s, unsigned int nr)
{
	struct vcap_slot *slots = s->slots;
	bool uniform = true;
	unsigned int i, c, iter;

	for (i = 1; i < nr; i++) {
		if (!cpumask_equal(slots[i].mask, slots[0].mask)) {
			uniform = false;
			break;
		}
	}

	if (uniform) {
		u64 total_perf = 0, total_w = 0;
		u32 assigned = 0;

		for (i = 0; i < nr; i++) {
			total_perf += slots[i].perf;
			total_w += slots[i].weight;
		}
		for (i = 0; i < nr; i++) {
			slots[i].target = div64_u64(total_perf * slots[i].weight, total_w);
			assigned += slots[i].target;
		}
		while (assigned < total_perf) {
			u64 best_rem = 0;
			unsigned int best_i = 0;

			for (i = 0; i < nr; i++) {
				u64 prod = total_perf * slots[i].weight;
				u64 rem = prod - (u64)slots[i].target * total_w;

				if (!i || rem > best_rem) {
					best_rem = rem;
					best_i = i;
				}
			}
			slots[best_i].target++;
			assigned++;
		}
		for (i = 0; i < nr; i++)
			slots[i].target = min_t(u32, slots[i].target, (1U << 11) - 1);
		return;
	}

	{
		unsigned int max_iter = min_t(unsigned int, nr * 2, 16U);

		for (i = 0; i < nr; i++) {
			slots[i].target = 0;
			for (c = 0; c < nr; c++)
				s->bid[i * nr + c] = cpumask_test_cpu(slots[c].cpu, slots[i].mask) ?
						     ((u64)slots[i].weight << 8) : 0;
		}

		for (iter = 0; iter < max_iter; iter++) {
			bool changed = false;

			memset(s->alloc, 0, (size_t)nr * nr * sizeof(*s->alloc));
			memset(s->rate, 0, nr * sizeof(*s->rate));

			for (c = 0; c < nr; c++) {
				u64 denom = 0;
				u32 rem_cap = slots[c].perf;

				for (i = 0; i < nr; i++)
					denom += s->bid[i * nr + c];
				if (!denom) {
					s->alloc[c * nr + c] = slots[c].perf;
					s->rate[c] += slots[c].perf;
					continue;
				}
				for (i = 0; i < nr; i++) {
					u64 b = s->bid[i * nr + c];
					u32 share;

					if (!b)
						continue;
					share = div64_u64((u64)slots[c].perf * b, denom);
					s->alloc[i * nr + c] = share;
					s->rate[i] += share;
					rem_cap -= share;
				}
				while (rem_cap) {
					u64 best_rem = 0;
					unsigned int best_i = nr;

					for (i = 0; i < nr; i++) {
						u64 b = s->bid[i * nr + c];
						u64 prod, used, rem;

						if (!b)
							continue;
						prod = (u64)slots[c].perf * b;
						used = (u64)s->alloc[i * nr + c] * denom;
						rem = prod > used ? prod - used : 0;
						if (best_i == nr || rem > best_rem) {
							best_rem = rem;
							best_i = i;
						}
					}
					if (best_i == nr)
						break;
					s->alloc[best_i * nr + c]++;
					s->rate[best_i]++;
					rem_cap--;
				}
			}

			for (i = 0; i < nr; i++) {
				if (s->rate[i] != slots[i].target) {
					slots[i].target = s->rate[i];
					changed = true;
				}
			}
			if (!changed || iter + 1 == max_iter)
				break;

			for (i = 0; i < nr; i++) {
				u32 ri = max(s->rate[i], 1U);

				for (c = 0; c < nr; c++) {
					if (!s->bid[i * nr + c])
						continue;
					s->bid[i * nr + c] = max_t(u64, 1,
						div64_u64(((u64)slots[i].weight << 8) *
							  s->alloc[i * nr + c], ri));
				}
			}
		}

		for (i = 0; i < nr; i++)
			slots[i].target = min_t(u32, slots[i].target, (1U << 11) - 1);
	}
}

static void vcap_publish_slots(struct vcap_solver *s, unsigned int nr,
			       unsigned long now)
{
	struct vcap_slot *slots = s->slots;
	unsigned int i, target_sum = 0, perf_sum = 0;

	for (i = 0; i < nr_cpu_ids; i++)
		WRITE_ONCE(per_cpu(vcap_rates, i), 0);
	if (nr)
		vcap_split(s, nr);
	for (i = 0; i < nr; i++) {
		union vcap_rate rate = {};

		target_sum += slots[i].target;
		perf_sum += slots[i].perf;
		if (slots[i].target != slots[i].perf) {
			rate.pid = slots[i].pid;
			rate.stamp = now;
			rate.actual = slots[i].perf;
			rate.target = slots[i].target;
		}
		WRITE_ONCE(per_cpu(vcap_rates, slots[i].cpu), rate.value);
	}
	if (target_sum != perf_sum)
		vcap_count(lag_conservation);
}

/* No new timer. Sample at most once per jiffy outside the rq lock. */
void vcap_update_power(void)
{
	static DEFINE_RAW_SPINLOCK(sample_lock);
	static unsigned long last = INITIAL_JIFFIES - 1;
	struct vcap_solver *solver = &vcap_solver_state;
	unsigned int cap_slots = READ_ONCE(solver->cap);
	unsigned long now = jiffies;
	unsigned long smallest = ULONG_MAX;
	unsigned int nr_slots = 0, nr_em = 0;
	u64 nominal = 0, power = 0, ref = 0, budget, sample;
	int cpu;

	if (READ_ONCE(last) == now || !READ_ONCE(sysctl_sched_vcap) ||
	    !sched_energy_enabled() || !raw_spin_trylock(&sample_lock))
		return;
	if (time_before_eq(now, last))
		goto out;

	rcu_read_lock();
	for_each_online_cpu(cpu) {
		struct em_perf_domain *pd = em_cpu_get(cpu);
		struct em_perf_table *table;
		unsigned long cap, util, freq_cap, perf;
		const struct em_perf_state *ps;
		u64 max_power;
		int idx, nom_idx;

		if (!pd || !pd->nr_perf_states)
			continue;
		table = rcu_dereference(pd->em_table);
		if (!table)
			continue;

		cap = arch_scale_cpu_capacity(cpu);
		max_power = table->state[pd->nr_perf_states - 1].power;
		nom_idx = em_pd_get_efficient_state(table->state, pd,
						    max(cap >> 1, 1UL));
		nominal += table->state[nom_idx].power;
		nr_em++;
		if (cap < smallest) {
			smallest = cap;
			ref = max_power;
		}

		freq_cap = cap_scale(cap, arch_scale_freq_capacity(cpu));
		if (cap_slots)
			vcap_sample_slot(solver->slots, &nr_slots, cap_slots,
					 cpu, freq_cap);
		util = effective_cpu_util(cpu, cpu_util_cfs(cpu), NULL, NULL);
		if (!util)
			continue;

		idx = em_pd_get_efficient_state(table->state, pd, freq_cap);
		ps = &table->state[idx];
		perf = max(ps->performance, 1UL);
		power += div64_u64((u64)ps->power * min(util, perf), perf);
	}
	if (cap_slots)
		vcap_publish_slots(solver, nr_slots, now);
	rcu_read_unlock();

	if (!ref)
		goto out;
	if (nr_em)
		WRITE_ONCE(vcap_rt_ref,
			   min_t(u64, div64_u64(nominal, nr_em), EM_MAX_POWER));
	static_assert(BIT(VCAP_STAMP_SHIFT - VCAP_REF_SHIFT) > EM_MAX_POWER);
	budget = venergy_p_budget(nominal, ref);
#ifdef CONFIG_DEBUG_FS
	WRITE_ONCE(vcap_last_power, power);
	WRITE_ONCE(vcap_last_budget, budget);
#endif
	if (READ_ONCE(vcap_power_sample))
		power = vcap_filter_power(vcap_avg_power, power, now - last);
	WRITE_ONCE(vcap_avg_power, power);
	WRITE_ONCE(last, now);
	sample = power <= budget ? 256 : div64_u64(budget << 8, power);
	sample |= ref << VCAP_REF_SHIFT;
	WRITE_ONCE(vcap_power_sample, sample | ((u64)now << VCAP_STAMP_SHIFT));
out:
	raw_spin_unlock(&sample_lock);
}

/*
 * Virtual task demand and pricing state prepared once per wakeup/fork so
 * the selection main path operates directly on virtual variables
 * (vutil, vwork, vprice) without inline conversion noise.
 */
struct vcap_task {
	struct task_struct *p;
	struct task_struct *aff;
	struct venergy_model model;
	u64 vutil;		/* Virtual utilization (physical demand + lag) */
	u64 work;		/* Physical normalized burst work (us) */
	u64 vwork;		/* Virtual work due this activation (us) */
	u64 burst;		/* Observed burst duration (us) */
	u64 weight;		/* Fair-share weight */
	unsigned long uclamp_min;
	unsigned long rt_demand;
	u32 beta;		/* Memory-stall fraction (Q20) */
	u32 urgency;		/* Delay urgency (Q8) */
	u32 vprice;		/* Marginal delay price in EM power units */
	u32 debt;		/* EEVDF service debt (Q8) */
	int prev_cpu;
	int this_cpu;
	bool is_rt;
	bool is_fork;
	bool is_ttwu;
	bool sync;
};

/* Candidate CPU's virtual capacity and contention snapshot. */
struct vcap_cpu {
	int cpu;
	u64 vcap;		/* Virtual capacity available to task */
	u64 load;		/* Resident CFS weight excluding task/sync waker */
	unsigned long actual_cap;
	int tier;		/* 2=uclamp_ok & vutil<=vcap, 1=unsustainable, 0=uclamp_short */
	bool is_idle;
	bool sync_this;
};

/* Performance-domain baseline snapshot (lazy-loaded once per viable PD). */
struct vcap_domain {
	struct perf_domain *pd;
	struct em_perf_table *table;
	const struct cpumask *span;
	struct venergy_peak peak;
	unsigned long actual_cap;
	u64 base_pwr;
	u64 base_perf;
};

static inline unsigned long vcap_rt_actual_cap(int cpu)
{
	unsigned long cap = arch_scale_cpu_capacity(cpu);
	unsigned long pressure = max(hw_load_avg(cpu_rq(cpu)),
				     cpufreq_get_pressure(cpu));

	return (cap > pressure) ? (cap - pressure) : 1UL;
}

static inline void vcap_prepare_task(struct vcap_task *vt,
				     struct task_struct *p,
				     struct task_struct *exec_ctx,
				     int prev_cpu, int wake_flags, bool is_rt)
{
	u64 slice_us = max_t(u64, div_u64(READ_ONCE(p->se.slice), NSEC_PER_USEC), 1);

	*vt = (struct vcap_task){
		.p		= p,
		.aff		= exec_ctx ? exec_ctx : p,
		.model		= venergy_read_model(),
		.burst		= READ_ONCE(p->se.burst_avg_us) ?: slice_us,
		.work		= READ_ONCE(p->se.vcap_work_us) ?: slice_us,
		.weight		= 1,
		.prev_cpu	= prev_cpu,
		.this_cpu	= smp_processor_id(),
		.is_rt		= is_rt,
		.is_fork	= !!(wake_flags & WF_FORK),
		.is_ttwu	= is_rt || !!(wake_flags & WF_TTWU),
		.sync		= (wake_flags & WF_SYNC) && !(current->flags & PF_EXITING),
	};
	vt->beta = vt->is_fork ? 0 : vcap_task_beta(&p->se, vt->burst);

	if (is_rt) {
		u32 rt_ref = READ_ONCE(vcap_rt_ref) ?: vt->model.ref;
		u32 energy, delay;

		vcap_count(rt_wakes);
		venergy_weights(&energy, &delay);
		vt->uclamp_min = uclamp_is_used() ? uclamp_eff_value(p, UCLAMP_MIN) : 0;
		vt->rt_demand = READ_ONCE(p->se.vcap_demand);
		vt->vutil = max_t(u64, vt->rt_demand, vt->uclamp_min);
		vt->vwork = vt->work;
		vt->urgency = 256;
		/* RT tasks are non-elastic: exempt from CFS power-budget deflation. */
		vt->vprice = div_u64((u64)rt_ref * delay, energy);
		return;
	}

	vt->uclamp_min = uclamp_is_used() ? uclamp_eff_value(p, UCLAMP_MIN) : 0;
	vt->weight = max_t(u64, scale_load_down(READ_ONCE(p->se.load.weight)), 1);

	if (vt->is_fork) {
		unsigned long init_u = 0;

		if (normal_policy(p->policy) && !(p->flags & PF_KTHREAD) &&
		    normal_policy(current->policy))
			init_u = task_util(current) >> 1;
		vt->vutil = max_t(u64, init_u, vt->uclamp_min);
		vt->vwork = vt->work;
		vt->urgency = venergy_task_urgency_q8(p);
		if (normal_policy(p->policy))
			vt->urgency = max(vt->urgency,
					  venergy_util_urgency_q8(vt->vutil));
	} else {
		vt->vutil = max_t(u64, vcap_task_vutil(p), vt->uclamp_min);
		vt->vwork = vcap_virtual_work(vt->work, READ_ONCE(p->se.vcap_lag));
		vt->debt = vcap_service_debt_q8(p, READ_ONCE(p->se.vlag));
		vt->urgency = max(venergy_task_urgency_q8(p), vt->debt);
	}
	vt->vprice = venergy_price(&vt->model, vt->urgency);
}

static inline bool vcap_init_domain(struct vcap_domain *dom,
				    struct perf_domain *pd,
				    const struct cpumask *allowed, bool is_rt)
{
	const struct cpumask *span = perf_domain_span(pd);
	struct em_perf_table *table;
	unsigned long cap;
	int first_cpu;

	if (!pd->em_pd || pd->em_pd->nr_perf_states <= 0 ||
	    !cpumask_intersects(span, allowed))
		return false;
	table = rcu_dereference(pd->em_pd->em_table);
	if (!table)
		return false;
	first_cpu = cpumask_first_and(span, allowed);
	cap = is_rt ? vcap_rt_actual_cap(first_cpu) :
		      get_actual_cpu_capacity(first_cpu);
	if (!cap)
		return false;

	*dom = (struct vcap_domain){
		.pd		= pd,
		.table		= table,
		.span		= span,
		.actual_cap	= cap,
	};
	return true;
}

static inline void vcap_probe_cpu(struct vcap_cpu *vc,
				  const struct vcap_task *vt,
				  const struct vcap_domain *dom, int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	bool sync_this = vt->sync && cpu == vt->this_cpu && rq->nr_running == 1;
	bool is_idle = sync_this || available_idle_cpu(cpu);

	*vc = (struct vcap_cpu){
		.cpu		= cpu,
		.vcap		= dom->actual_cap,
		.actual_cap	= dom->actual_cap,
		.tier		= 2,
		.is_idle	= is_idle,
		.sync_this	= sync_this,
	};

	if (vt->is_rt) {
		bool uclamp_ok, sustains;

		vc->actual_cap = vcap_rt_actual_cap(cpu);
		vc->vcap = vc->actual_cap;
		uclamp_ok = vt->uclamp_min <= vc->actual_cap;
		sustains = map_util_perf(vt->rt_demand) <= vc->vcap;
		vc->tier = uclamp_ok ? (sustains ? 2 : 1) : 0;
		return;
	}

	{
		unsigned long lo = vt->uclamp_min;
		unsigned long cap_left = max(capacity_of(cpu), 1UL);
		u64 load = 0;
		bool uclamp_ok, sustains;

		if (!sync_this && uclamp_is_used() && !uclamp_rq_is_idle(rq))
			lo = max(lo, uclamp_rq_get(rq, UCLAMP_MIN));
		uclamp_ok = (lo <= dom->actual_cap);

		if (!sync_this) {
			load = scale_load_down(READ_ONCE(rq->cfs.load.weight));
			if (!vt->is_fork && cpu == task_cpu(vt->p) &&
			    task_on_rq_queued(vt->p))
				load -= min(load, vt->weight);
		}
		vc->load = load;
		/* Virtual capacity share available to this task on @cpu. */
		vc->vcap = div64_u64((u64)cap_left * vt->weight, load + vt->weight);

		sustains = !vt->urgency ||
			   (map_util_perf(vt->vutil) <= vc->vcap &&
			    (is_idle ||
			     map_util_perf(cpu_util(cpu, vt->is_fork ? NULL : vt->p,
						    -1, 0) + vt->vutil) <= cap_left));
		vc->tier = uclamp_ok ? (sustains ? 2 : 1) : 0;
	}
}

static inline void vcap_load_domain_baseline(struct vcap_domain *dom,
					     const struct vcap_task *vt,
					     int sample_cpu)
{
	const struct em_perf_state *base;
	unsigned long req;
	int c, idx;

	if ((vt->is_rt || vt->is_fork ||
	     (!cpumask_test_cpu(task_cpu(vt->p), dom->span) &&
	      !task_on_rq_queued(vt->p) && current != vt->p)) &&
	    scvx_domain_snapshot(sample_cpu, dom->span, dom->table, &dom->peak))
		goto ready;

	vcap_count(domain_scans);
	scvx_domain_begin(&dom->peak, sample_cpu, dom->span);

	for_each_cpu_and(c, dom->span, cpu_online_mask) {
		unsigned long bg_u = (vt->is_rt || vt->is_fork) ?
			cpu_util_cfs(c) : cpu_util(c, vt->p, -1, 0);
		unsigned long rec_u = vt->is_rt ?
			cpu_util_cfs_boost(c) :
			cpu_util(c, vt->is_fork ? NULL : vt->p, -1, 1);

		venergy_background_cpu(&dom->peak, c, bg_u);
		venergy_record(&dom->peak, c, rec_u);
	}
ready:
	req = venergy_baseline(&dom->peak);
	idx = em_pd_get_efficient_state(dom->table->state, dom->pd->em_pd,
					min(req, dom->actual_cap));
	base = &dom->table->state[idx];
	dom->base_perf = clamp(base->performance, 1UL, dom->actual_cap);
	dom->base_pwr = base->power;
}

/*
 * Unified VEnergy marginal cost evaluator shared by CFS and RT placement.
 * Minimizes: domain_delta + active_energy + mig_cost + wake_cost +
 *            victim_externality + vprice * response_time + overload_penalty.
 */
static inline s64 vcap_eval_cpu(const struct vcap_task *vt,
				const struct vcap_domain *dom,
				const struct vcap_cpu *vc,
				bool *rt_interfered)
{
	struct rq *rq = cpu_rq(vc->cpu);
	unsigned long base_util, eff_old, new_util, req, rt_add = 0;
	u64 perf, power, service, delay, higher, queue = 0, resp;
	int idx;
	s64 cost;

	/* Keep base_util matching dom->peak so scvx_domain_perf cancels it cleanly. */
	if (vt->is_rt) {
		rt_add = (vc->cpu == vt->prev_cpu) ?
			vt->rt_demand - min(vt->rt_demand, cpu_util_rt(rq)) :
			vt->rt_demand;
		base_util = cpu_util_cfs_boost(vc->cpu);
		eff_old = base_util;
		if (vc->sync_this && !rt_task(current))
			lsub_positive(&eff_old, task_util(current));
		new_util = eff_old + rt_add;
	} else {
		base_util = cpu_util(vc->cpu, vt->is_fork ? NULL : vt->p, -1, 1);
		eff_old = base_util;
		if (vc->sync_this && !rt_task(current))
			lsub_positive(&eff_old, task_util(current));
		new_util = eff_old + vt->vutil;
	}

	req = venergy_predict(&dom->peak, vc->cpu, vt->p, new_util, base_util);
	idx = em_pd_get_efficient_state(dom->table->state, dom->pd->em_pd,
					min(req, vc->actual_cap));
	perf = clamp_t(u64, dom->table->state[idx].performance, 1, vc->actual_cap);
	power = dom->table->state[idx].power;

	service = venergy_service_us(vt->work, vt->burst, vt->beta, perf);
	delay = (vt->is_rt || vt->vwork == vt->work) ? service :
		venergy_service_us(vt->vwork, vt->burst, vt->beta, perf);

	cost = venergy_domain_delta(&dom->peak.bg, vt->burst, power, perf,
				    dom->base_pwr, dom->base_perf);
	cost += power * service;
	if (vt->is_ttwu && vc->cpu != vt->prev_cpu)
		cost += venergy_mig_cost(vt->model.ref, vt->vprice,
					 vc->cpu, vt->prev_cpu, vt->aff);

	if (vc->is_idle) {
		if (!vc->sync_this)
			cost += venergy_wake_cost(rq, dom->table->state[0].power,
						  vt->vprice);
	} else {
		u32 victim = venergy_price(&vt->model,
					   venergy_cpu_agg_urgency_q8(rq));

		if (vt->is_rt) {
			cost += victim * service;
		} else {
			queue = min_t(u64,
				      mul_u64_u64_div_u64(delay, vc->load, vt->weight),
				      U32_MAX);
			if (vc->load)
				cost += victim * service;
		}
	}

	higher = vt->is_rt ?
		 (cpu_util_dl(rq) +
		  (READ_ONCE(rq->rt.rt_nr_running) ? cpu_util_rt(rq) : 0)) :
		 (cpu_util_rt(rq) + cpu_util_dl(rq));
	resp = venergy_response_us(delay + queue, perf, cpu_util_irq(rq), higher);
	cost += (u64)vt->vprice * resp;

	if (vt->is_rt) {
		unsigned long u_cpu = effective_cpu_util(vc->cpu, cpu_util_cfs(vc->cpu),
							 NULL, NULL);

		if (vc->sync_this && !rt_task(current))
			lsub_positive(&u_cpu, task_util(current));
		if (u_cpu + rt_add > vc->vcap)
			cost += div64_u64((u64)vt->vprice * service *
					  (u_cpu + rt_add - vc->vcap),
					  vc->vcap);
		if (rt_interfered)
			*rt_interfered = resp > service;
	} else if (vt->vutil > vc->vcap) {
		cost += div64_u64((u64)vt->vprice * resp * (vt->vutil - vc->vcap),
				  max(vc->vcap, 1ULL));
	}

	return cost;
}

/*
 * Unified single-pass VCAP CPU selector shared by CFS and RT tasks.
 * Operates directly on virtual demand (vutil, vwork, vprice) against each
 * candidate CPU's virtual capacity (vcap) across @allowed active CPUs.
 */
static int vcap_select_cpu(struct task_struct *p, struct task_struct *exec_ctx,
			   int prev_cpu, int wake_flags,
			   const struct cpumask *allowed, bool is_rt)
{
	struct perf_domain *pd_head, *pd;
	struct vcap_task vt;
	s64 best_cost = S64_MAX;
	unsigned long best_actual_cap = 0;
	int best_tier = -1, best_cpu = -1;
	bool rt_interfered = false;
	int first = cpumask_first(allowed);

	if (first >= nr_cpu_ids)
		return -1;
	if (cpumask_next(first, allowed) >= nr_cpu_ids)
		return first;

	pd_head = rcu_dereference(cpu_rq(first)->rd->pd);
	if (!pd_head)
		return -1;

	vcap_prepare_task(&vt, p, exec_ctx, prev_cpu, wake_flags, is_rt);

	for (pd = pd_head; pd; pd = pd->next) {
		struct vcap_domain dom;
		int cpu;

		if (!vcap_init_domain(&dom, pd, allowed, is_rt))
			continue;

		for_each_cpu_and(cpu, dom.span, allowed) {
			struct vcap_cpu vc;
			bool interfered = false;
			s64 cost;

			vcap_probe_cpu(&vc, &vt, &dom, cpu);
			if (vc.tier < best_tier ||
			    (vc.tier == 0 && best_tier == 0 &&
			     dom.actual_cap < best_actual_cap))
				continue;

			if (!dom.base_perf)
				vcap_load_domain_baseline(&dom, &vt, cpu);

			cost = vcap_eval_cpu(&vt, &dom, &vc, &interfered);

			if ((vc.tier > best_tier) ||
			    (vc.tier == best_tier && vc.tier >= 1 &&
			     (cost < best_cost || (cost == best_cost && cpu == prev_cpu))) ||
			    (vc.tier == 0 && best_tier == 0 &&
			     (dom.actual_cap > best_actual_cap ||
			      (dom.actual_cap == best_actual_cap &&
			       (cost < best_cost || (cost == best_cost && cpu == prev_cpu)))))) {
				best_tier = vc.tier;
				best_cost = cost;
				best_actual_cap = dom.actual_cap;
				best_cpu = cpu;
				rt_interfered = interfered;
			}
		}
	}

	if (is_rt) {
		if (rt_interfered)
			vcap_count(rt_interference);
	} else {
		vcap_count(fair_wakes);
		if (vt.vwork > vt.work)
			vcap_count(behind);
		else if (vt.vwork < vt.work)
			vcap_count(ahead);
		if (vt.debt)
			vcap_count(fair_owed);
		if (best_tier == 1)
			vcap_count(overload);
	}
	return best_cpu;
}

static int vcap_select_task_rq_fair(struct task_struct *p, int prev_cpu,
				    int wake_flags)
{
	int sync = (wake_flags & WF_SYNC) && !(current->flags & PF_EXITING);
	bool is_fork = !!(wake_flags & WF_FORK);
	bool is_ttwu = !!(wake_flags & WF_TTWU);
	int this_cpu = smp_processor_id();
	struct cpumask *allowed = this_cpu_cpumask_var_ptr(select_rq_mask);
	int cpu;

	/* Don't migrate on exec before the new image's demand is observed. */
	if (wake_flags & WF_EXEC)
		return prev_cpu;

	if (unlikely(!cpumask_intersects(p->cpus_ptr, cpu_active_mask)))
		return cpumask_first(p->cpus_ptr);

	if (is_ttwu) {
		record_wakee(p);
		if (normal_policy(p->policy) && !(p->flags & PF_KTHREAD) &&
		    !p->se.custom_slice) {
			u32 wu = vcap_waker_urgency_q8(current, sync);

			if (wu > READ_ONCE(p->se.wakeup_urgency))
				WRITE_ONCE(p->se.wakeup_urgency, wu);
		}

		if ((wake_flags & WF_CURRENT_CPU) &&
		    cpumask_test_cpu(this_cpu, p->cpus_ptr))
			return this_cpu;
	}

	if (!is_fork)
		sync_entity_load_avg(&p->se);

	if (is_ttwu && !vcap_task_vutil(p) &&
	    (!uclamp_is_used() || !uclamp_eff_value(p, UCLAMP_MIN)) &&
	    cpu_active(prev_cpu) && available_idle_cpu(prev_cpu) &&
	    cpumask_test_cpu(prev_cpu, p->cpus_ptr)) {
		struct cpuidle_state *idle;

		rcu_read_lock();
		idle = idle_get_state(cpu_rq(prev_cpu));
		if (!idle || !idle->exit_latency_ns) {
			rcu_read_unlock();
			return prev_cpu;
		}
		rcu_read_unlock();
	}

	cpumask_and(allowed, p->cpus_ptr, cpu_active_mask);
	rcu_read_lock();
	cpu = vcap_select_cpu(p, NULL, prev_cpu, wake_flags, allowed, false);
	rcu_read_unlock();
	return cpu;
}

static int vcap_fair_select_task_rq(struct task_struct *p, int prev_cpu,
				    int wake_flags)
{
	if (sched_vcap_enabled() && sched_energy_enabled()) {
		int target = -1;
		int sd_flag = wake_flags & 0xF;

		if (trace_android_rvh_select_task_rq_fair_enabled() &&
		    !(sd_flag & SD_BALANCE_FORK))
			sync_entity_load_avg(&p->se);
		trace_android_rvh_select_task_rq_fair(p, prev_cpu, sd_flag,
						      wake_flags, &target);
		if (target >= 0)
			return target;

		lockdep_assert_held(&p->pi_lock);
		target = vcap_select_task_rq_fair(p, prev_cpu, wake_flags);
		if (target >= 0)
			return target;
	}
	return select_task_rq_fair(p, prev_cpu, wake_flags);
}

int vcap_find_lowest_rt_cpu(struct task_struct *p,
			    struct task_struct *exec_ctx,
			    const struct cpumask *lowest_mask)
{
	struct task_struct *aff_task = exec_ctx ? exec_ctx : p;
	int cpu;

	rcu_read_lock();
	cpu = vcap_select_cpu(p, exec_ctx, task_cpu(aff_task), WF_TTWU,
			      lowest_mask, true);
	rcu_read_unlock();
	return cpu;
}

int vcap_select_task_rq_rt(struct task_struct *p, int prev_cpu, int wake_flags)
{
	struct cpumask *allowed = this_cpu_cpumask_var_ptr(select_rq_mask);
	int cpu;

	if (!(wake_flags & (WF_TTWU | WF_FORK)))
		return prev_cpu;

	if (unlikely(!cpumask_intersects(p->cpus_ptr, cpu_active_mask)))
		return cpumask_first(p->cpus_ptr);

	rcu_read_lock();
	/* Preserve POSIX RT priority invariants via cpupri_find(). */
	if (!cpupri_find(&task_rq(p)->rd->cpupri, p, p, allowed) ||
	    !cpumask_and(allowed, allowed, cpu_active_mask))
		cpumask_and(allowed, p->cpus_ptr, cpu_active_mask);

	cpu = vcap_select_cpu(p, p, prev_cpu, wake_flags, allowed, true);
	rcu_read_unlock();
	return cpu;
}

static unsigned long vcap_task_deficit(struct task_struct *p, int cpu, int dst, u64 avg)
{
	unsigned long util, runnable, queue_lag, cap, vutil, cap_lag, weight, owed;
	struct cfs_rq *cfs;
	s64 lag, service;

	if (task_has_idle_policy(p) || p->policy == SCHED_BATCH)
		return 0;

	util = task_util(p);
	runnable = READ_ONCE(p->se.avg.runnable_avg);
	queue_lag = (runnable > util) ? (runnable - util) : 0;
	cap = capacity_of(cpu);
	vutil = vcap_task_vutil(p);
	if (uclamp_is_used())
		vutil = clamp(vutil, uclamp_eff_value(p, UCLAMP_MIN),
			      uclamp_eff_value(p, UCLAMP_MAX));
	cap_lag = (vutil > cap) ? (vutil - cap) : 0;
	cfs = &cpu_rq(cpu)->cfs;
	weight = scale_load_down(p->se.load.weight);
	service = READ_ONCE(p->se.vcap_lag);

	/* detach_tasks() holds the source lock. Stored vlag refers to the
	 * preceding dequeue and is stale for a queued entity.
	 */
	lockdep_assert_rq_held(cpu_rq(cpu));
	lag = entity_lag(cfs, &p->se, avg);
	/* A full burst of debt represents this task's demand. */
	owed = (vutil * vcap_service_debt_q8(p, lag)) >> 8;

	/* A move to a faster CPU can repay debt. A move to a slower CPU
	 * can return advance service. Do not add overlapping deficits.
	 */
	if (service) {
		long gain = (long)capacity_of(dst) - (long)cap;
		s64 correction = div64_s64(service * gain, p->se.slice + TICK_NSEC);

		if (correction > 0)
			owed = max_t(unsigned long, owed, correction);
	}
	return venergy_weighted_deficit(max(queue_lag, owed) + cap_lag, weight);
}

/*
 * Virtual-capacity deficit compensation: before falling back to FIFO
 * tail selection in detach_tasks(), scan a bounded window of runnable tasks
 * and pull the migratable task with the deepest positive deficit.
 */
static int vcap_detach_deficit(struct lb_env *env)
{
	struct list_head *tasks = &env->src_rq->cfs_tasks;
	struct task_struct *p, *best_p = NULL;
	unsigned long best_def = 0;
	unsigned int scan = 0, limit = min(env->loop_max, env->loop_break);
	u64 avg;

	if (env->migration_type == migrate_load || env->src_rq->nr_running < 2)
		return 0;

	avg = avg_vruntime(&env->src_rq->cfs);
	list_for_each_entry_reverse(p, tasks, se.group_node) {
		unsigned long def;

		if (++scan > limit)
			break;
		if (task_on_cpu(env->src_rq, p) ||
		    task_current_donor(env->src_rq, p) ||
		    !cpumask_test_cpu(env->dst_cpu, p->cpus_ptr))
			continue;
		if (p->se.sched_delayed)
			continue;
		def = vcap_task_deficit(p, env->src_cpu, env->dst_cpu, avg);
		if (def <= best_def)
			continue;
		if (env->migration_type == migrate_misfit &&
		    fair_task_fits_cpu(p, env->src_cpu))
			continue;
		if (env->migration_type == migrate_util &&
		    shr_bound(vcap_task_vutil(p), env->sd->nr_balance_failed) > env->imbalance)
			continue;
		if (!can_migrate_task(p, env))
			continue;

		best_def = def;
		best_p = p;
	}

	if (!best_p)
		return 0;

	switch (env->migration_type) {
	case migrate_util:
		env->imbalance -= vcap_task_vutil(best_p);
		break;
	case migrate_task:
		env->imbalance--;
		break;
	case migrate_misfit:
		env->imbalance = 0;
		break;
	default:
		break;
	}

	detach_task(best_p, env);
	list_add(&best_p->se.group_node, &env->tasks);
	return 1;
}

#endif /* CONFIG_SCHED_VCAP */
