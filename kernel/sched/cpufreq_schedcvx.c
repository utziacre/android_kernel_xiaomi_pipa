// SPDX-License-Identifier: GPL-2.0
/*
 * schedcvx: minimize energy + delay price * time over feasible EM states.
 * CPUFreq and EAS share the solver and its per-CPU result cache.
 */
#include <linux/energy_model.h>
#include <linux/math64.h>
#include <uapi/linux/sched/types.h>
#include <trace/hooks/sched.h>
#include "sched.h"
#include "venergy.h"

#define SCVX_IOWAIT_BOOST_MIN	(SCHED_CAPACITY_SCALE / 8)
#define SCVX_DELAY_W_DEFAULT	256U /* Q8 delay price multiplier */
#define SCVX_DELAY_W_MAX	2048U

struct scvx_coeff {
	unsigned long freq;
	u32 inv_freq_q32;
	u32 min_power;
	u64 min_energy;
};

struct scvx_key {
	u32 price, mem_q20;
	u32 fmin, fmax;
	int first, last;
	u32 skip;
};

struct scvx_cache {
	seqcount_t seq;
	struct scvx_key key;
	unsigned long floor, hi, best;
};

struct scvx_tunables {
	struct gov_attr_set	attr_set;
	unsigned int		rate_limit_us;
	unsigned int		delay_weight;
};

#ifdef CONFIG_SCHED_VCAP
struct scvx_domain {
	struct venergy_peak peak;
	unsigned long stamp;
	u64 sample;
	u32 min_freq, max_freq, weight, price, mem_weight;
	bool valid;
};
#endif

struct scvx_policy {
	struct cpufreq_policy	*policy;

	struct scvx_tunables	*tunables;
	struct list_head	tunables_hook;

	raw_spinlock_t		update_lock;
	u64			last_eval_time;
	s64			freq_update_delay_ns;
	unsigned int		next_freq;
	unsigned int		cached_raw_freq;
	u32			delay_weight;

	/* Only used when fast_switch is unavailable */
	struct irq_work		irq_work;
	struct kthread_work	work;
	struct mutex		work_lock;
	struct kthread_worker	worker;
	struct task_struct	*thread;
	bool			work_in_progress;

	bool			limits_changed;
	bool			need_freq_update;
#ifdef CONFIG_SCHED_VCAP
	seqcount_t		domain_seq;
	struct scvx_domain	domain;
#endif
	struct em_perf_table	*pinned;
	unsigned int		nr_coeff;
	struct scvx_coeff	*coeff;
	struct irq_work		pin_irq_work;
	struct work_struct	pin_work;
};

struct scvx_cpu {
	struct update_util_data	update_util;
	struct scvx_policy	*sc_policy;
	unsigned int		cpu;

	bool			iowait_boost_pending;
	unsigned int		iowait_boost;
	u64			last_update;

	struct scvx_cache	cache;
	unsigned long		util;
	unsigned long		bw_min;
#ifdef CONFIG_SCHED_VCAP
	u32			urgency_avg;
	u32			mem_avg;
	u64			state_ts;
#endif
};

static DEFINE_PER_CPU(struct scvx_cpu, scvx_cpu);
/* Placement and update_util readers have independent publication points. */
static DEFINE_PER_CPU(struct scvx_policy __rcu *, scvx_eas_policy);

static u32 scvx_inv_freq(unsigned long khz)
{
	return min_t(u64, DIV_ROUND_CLOSEST_ULL(1000ULL << 32, khz), U32_MAX);
}

/*
 * T = 1/f_MHz + M. Drop price * M, constant across candidate states.
 * EM power <= 64M, price <= 64M * 5/3 * 8 and M is unsigned Q20.
 * Reserve 26 bits for power and one for the sum. All candidates in
 * one solve must use the same shift, including across powers of two.
 */
static unsigned int scvx_time_shift(u32 mem_q20)
{
	return max(fls(mem_q20) + 12 - (64 - 26 - 1), 0);
}

static u64 scvx_score(const struct em_perf_state *ps, const struct scvx_coeff *c,
		      u64 mem, u32 price, unsigned int shift)
{
	u32 inv = c && c->freq == ps->frequency ?
		  c->inv_freq_q32 : scvx_inv_freq(ps->frequency);

	return ((u64)ps->power + price) * (inv >> shift) + ps->power * mem;
}

/*
 * Lower bound for every remaining OPP, including non-monotone power
 * tables. All three terms have nonnegative coefficients. Constraints
 * can only remove states, so the unrestricted suffix bound stays safe.
 */
static void scvx_prepare_coeff(struct scvx_coeff *coeff,
			       const struct em_perf_state *states, int nr)
{
	u64 energy = U64_MAX;
	u32 power = U32_MAX;
	int i;

	for (i = nr - 1; i >= 0; i--) {
		const struct em_perf_state *ps = &states[i];
		struct scvx_coeff *c = &coeff[i];

		c->freq = ps->frequency;
		c->inv_freq_q32 = c->freq ? scvx_inv_freq(c->freq) : 0;
		power = min_t(u32, power, ps->power);
		energy = min_t(u64, energy, (u64)ps->power * c->inv_freq_q32);
		c->min_power = power;
		c->min_energy = energy;
	}
}

static inline u64 scvx_lower_bound(const struct scvx_coeff *c, u64 mem, u64 delay)
{
	return c->min_energy + c->min_power * mem + delay;
}

/*
 * Restricting the feasible interval preserves a minimum still inside it.
 * Expanding either end can admit a cheaper state and requires a new scan.
 * Never spin behind a remote update_util writer from a wakeup path.
 */
static bool scvx_cached(struct scvx_cache *cache, const struct scvx_key *key,
			unsigned long floor, unsigned long hi, unsigned long *best)
{
	unsigned int seq = raw_read_seqcount(&cache->seq);

	if (seq & 1)
		return false;
	*best = READ_ONCE(cache->best);
	if (!*best || *best < floor || *best > hi ||
	    floor < READ_ONCE(cache->floor) || hi > READ_ONCE(cache->hi))
		return false;
	/* A concurrent key copy is discarded on sequence mismatch. */
	if (data_race(memcmp(&cache->key, key, sizeof(*key))))
		return false;

	return !read_seqcount_retry(&cache->seq, seq);
}

static unsigned long scvx_optimize(int cpu, struct scvx_cpu *sc_cpu,
				   struct scvx_policy *sc_policy, unsigned long floor,
				   unsigned long hi, u32 price, u32 mem_q20, bool publish)
{
	struct em_perf_domain *pd = em_cpu_get(cpu);
	struct scvx_cache *cache = &sc_cpu->cache;
	struct em_perf_table *table;
	struct scvx_key key = { .price = price, .mem_q20 = mem_q20 };
	u64 best_cost = U64_MAX, cur_cost = U64_MAX, mem, delay = 0;
	unsigned int cur_freq = publish ? sc_policy->next_freq : 0;
	unsigned long best, cur_perf = 0;
	unsigned int shift;
	bool cacheable, bounded;
	int i;

	if (!pd || !pd->nr_perf_states || floor == hi)
		return floor;

	table = rcu_dereference_raw(pd->em_table);
	if (!table)
		return floor;

	key.fmin = READ_ONCE(sc_policy->policy->min);
	key.fmax = READ_ONCE(sc_policy->policy->max);
	key.first = READ_ONCE(pd->min_perf_state);
	key.last = min(READ_ONCE(pd->max_perf_state), pd->nr_perf_states - 1);
	key.skip = READ_ONCE(pd->flags) & EM_PERF_DOMAIN_SKIP_INEFFICIENCIES;

	cacheable = table == smp_load_acquire(&sc_policy->pinned);
	if (unlikely(!cacheable && system_state == SYSTEM_RUNNING))
		irq_work_queue(&sc_policy->pin_irq_work);
	if (!publish && cacheable && scvx_cached(cache, &key, floor, hi, &best)) {
#ifdef CONFIG_SCHED_VCAP
		vcap_count(opp_hits);
#endif
		return best;
	}
#ifdef CONFIG_SCHED_VCAP
	vcap_count(opp_scans);
#endif

	shift = scvx_time_shift(key.mem_q20);
	mem = (u64)key.mem_q20 << (12 - shift);
	/* Shifting reciprocals changes rounding. Scan those cases exactly. */
	bounded = cacheable && !shift && key.first <= key.last;
	if (bounded)
		delay = (u64)price * sc_policy->coeff[key.last].inv_freq_q32;
	best = floor;
	for (i = key.first; i <= key.last; i++) {
		const struct em_perf_state *ps = &table->state[i];
		const struct scvx_coeff *c = cacheable ? &sc_policy->coeff[i] : NULL;
		u64 cost;

		if (ps->performance > hi || ps->frequency > key.fmax)
			break;
		if (ps->performance < floor || ps->frequency < key.fmin ||
		    !ps->frequency || !ps->power)
			continue;
		if (key.skip && (ps->flags & EM_PERF_STATE_INEFFICIENT))
			continue;

		if (bounded && (!cur_freq || ps->frequency > cur_freq) &&
		    scvx_lower_bound(c, mem, delay) >= best_cost)
			break;
		cost = scvx_score(ps, c, mem, key.price, shift);
		if (cur_freq && ps->frequency == cur_freq) {
			cur_cost = cost;
			cur_perf = ps->performance;
		}
		if (cost < best_cost) {
			best_cost = cost;
			best = ps->performance;
		}
	}
	if (publish && cacheable && best_cost != U64_MAX) {
		write_seqcount_begin(&cache->seq);
		cache->key = key;
		cache->floor = floor;
		cache->hi = hi;
		cache->best = best;
		write_seqcount_end(&cache->seq);
	}
	/*
	 * Near the flat bottom of the convex cost curve, avoid downward DVFS
	 * chatter across inter-frame gaps when staying at the current feasible
	 * OPP is within 3% (1/32) of the unconstrained optimum. Never delay
	 * upward ramp-up on bursts or app launches.
	 */
	if (publish && cur_cost != U64_MAX && cur_perf > best &&
	    cur_cost <= best_cost + (best_cost >> 5))
		return cur_perf;
	return best;
}

#ifdef CONFIG_SCHED_VCAP
/*
 * Smooth per-CPU delay urgency and memory stall on the same PELT
 * half-life (vcap_history_q20) as util_avg, preventing periodic tasks
 * from collapsing to zero urgency/stall across inter-frame sleep gaps.
 */
static u32 scvx_decayed_signal(u32 old, u64 prev_ts, u64 now)
{
	if (!old || !prev_ts || now <= prev_ts)
		return old;
	return ((u64)old * vcap_history_q20(now - prev_ts) + BIT(19)) >> 20;
}

static void scvx_update_signal(struct scvx_cpu *sc_cpu)
{
	int cpu = sc_cpu->cpu;
	struct rq *rq = cpu_rq(cpu);
	u64 now, prev_ts;
	u32 inst_u, inst_m, keep, urg, mem;

	if (!READ_ONCE(sysctl_sched_vcap))
		return;

	now = ktime_get_ns();
	prev_ts = READ_ONCE(sc_cpu->state_ts);
	keep = (prev_ts && now > prev_ts) ? vcap_history_q20(now - prev_ts) : BIT(20);

	inst_u = vcap_policy_urgency(rq, venergy_cpu_agg_urgency_q8(rq));
	urg = max(inst_u, (u32)(((u64)READ_ONCE(sc_cpu->urgency_avg) * keep + BIT(19)) >> 20));

	inst_m = qcom_aio_cpu_mem_stall_q20(cpu);
	mem = READ_ONCE(sc_cpu->mem_avg);
	if (inst_m)
		mem = mem ? vcap_blend(mem, inst_m, keep) : inst_m;
	else
		mem = ((u64)mem * keep + BIT(19)) >> 20;

	WRITE_ONCE(sc_cpu->urgency_avg, urg);
	WRITE_ONCE(sc_cpu->mem_avg, mem);
	WRITE_ONCE(sc_cpu->state_ts, now);
}
#endif

static u32 scvx_price(struct scvx_policy *sc_policy, int cpu, struct task_struct *tsk,
		      unsigned long actual, unsigned long cap, u32 *mem)
{
	u32 weight, price;

	weight = READ_ONCE(sc_policy->delay_weight);
	*mem = qcom_aio_cpu_mem_stall_q20(cpu);
#ifdef CONFIG_SCHED_VCAP
	if (READ_ONCE(sysctl_sched_vcap)) {
		struct scvx_cpu *sc_cpu = &per_cpu(scvx_cpu, cpu);
		struct venergy_model model = venergy_read_model();
		u64 now = ktime_get_ns();
		u64 ts = READ_ONCE(sc_cpu->state_ts);
		u32 urgency = vcap_policy_urgency(cpu_rq(cpu),
						  venergy_cpu_agg_urgency_q8(cpu_rq(cpu)));
		u32 mem_avg = scvx_decayed_signal(READ_ONCE(sc_cpu->mem_avg), ts, now);

		urgency = max(urgency,
			      scvx_decayed_signal(READ_ONCE(sc_cpu->urgency_avg), ts, now));
		if (tsk)
			urgency = max(urgency, venergy_wake_urgency_q8(tsk));
		if (mem_avg)
			*mem = mem_avg;
		price = venergy_price(&model, urgency);
		*mem = venergy_scale_mem(*mem);
	} else
#endif
	{
		struct em_perf_domain *pd = em_cpu_get(cpu);
		struct em_perf_table *table = pd ? rcu_dereference_raw(pd->em_table) : NULL;

		if (!table || !pd->nr_perf_states)
			return 0;
		price = div64_u64((u64)table->state[0].power * min(actual, cap), cap);
	}
	return ((u64)price * weight) >> 8;
}

static unsigned long scvx_floor(int cpu, unsigned long actual, unsigned long cap,
				unsigned long lo, unsigned long hi)
{
	unsigned long cur = cap_scale(cap, arch_scale_freq_capacity(cpu));

	/* Match schedutil PELT headroom; saturated counters cannot report above cur. */
	return clamp(map_util_perf(actual) + (cur && actual >= cur), lo, hi);
}

static unsigned long scvx_solve_perf(int cpu, struct task_struct *tsk,
				     struct scvx_cpu *sc_cpu, struct scvx_policy *sc_policy,
				     unsigned long actual, unsigned long min, unsigned long max,
				     bool publish)
{
	unsigned long cap = arch_scale_cpu_capacity(cpu);
	unsigned long lo = min(min, cap), hi = max(lo, min(max, cap));
	unsigned long floor;
	u32 price, mem;

	if (!actual || !cap)
		return lo;
	floor = scvx_floor(cpu, actual, cap, lo, hi);
	if (floor == hi)
		return floor;
	price = scvx_price(sc_policy, cpu, tsk, actual, cap, &mem);
	return scvx_optimize(cpu, sc_cpu, sc_policy, floor, hi, price, mem, publish);
}

#ifdef CONFIG_SCHED_VCAP
static inline bool scvx_span_matches(const struct cpumask *pd_span,
				     const struct cpumask *pol_cpus)
{
	int cpu;

	if (!cpumask_subset(pol_cpus, pd_span))
		return false;
	for_each_cpu_and(cpu, pd_span, cpu_online_mask)
		if (!cpumask_test_cpu(cpu, pol_cpus))
			return false;
	return true;
}

void scvx_domain_begin(struct venergy_peak *peak, int cpu, const struct cpumask *span)
{
	struct scvx_policy *sc = rcu_dereference_raw(per_cpu(scvx_eas_policy, cpu));

	if (sc && !scx_switched_all() && policy_is_shared(sc->policy) &&
	    scvx_span_matches(span, sc->policy->cpus)) {
		peak->policy = sc;
		peak->sample_cpu = cpu;
	}
}

void scvx_vote(struct scvx_policy *sc, struct scvx_vote *vote, int cpu,
	       struct task_struct *p, unsigned long util, unsigned long lo, unsigned long hi)
{
	unsigned long cap = arch_scale_cpu_capacity(cpu);

	lo = min(lo, cap);
	hi = clamp(hi, lo, cap);
	vote->cpu = cpu;
	vote->floor = util ? scvx_floor(cpu, util, cap, lo, hi) : lo;
	vote->hi = util ? hi : lo;
	vote->work = min(util, cap);
	vote->mem = 0;
	vote->price = vote->work ? scvx_price(sc, cpu, p, util, cap, &vote->mem) : 0;
}

/*
 * Combine shared-policy votes in O(1) for any cluster width:
 * - peak delay price prevents low-urgency/background siblings from diluting
 *   an active foreground task's instantaneous delay sensitivity;
 * - work-weighted average mem preserves the domain's true stall power cost.
 */
unsigned long scvx_domain_perf(const struct venergy_peak *peak,
			       const struct scvx_vote *old_vote,
			       const struct scvx_vote *new_vote, bool publish)
{
	u32 work = peak->sum_work;
	u64 mem = peak->sum_mem;
	u32 price = peak->price_first;
	u16 floor = peak->floor_first;
	u16 hi = peak->hi_first;
	u32 avg_mem = 0;
	int cpu = peak->sample_cpu;

	if (new_vote) {
		if (old_vote) {
			u64 old_m = (u64)old_vote->work * old_vote->mem;

			work -= min(work, (u32)old_vote->work);
			mem -= min(mem, old_m);
		}
		work += new_vote->work;
		mem += (u64)new_vote->work * new_vote->mem;
		price = max(new_vote->price,
			    peak->price_cpu == new_vote->cpu ?
			    peak->price_second : peak->price_first);
		floor = max(new_vote->floor,
			    peak->floor_cpu == new_vote->cpu ?
			    peak->floor_second : peak->floor_first);
		hi = max(new_vote->hi,
			 peak->hi_cpu == new_vote->cpu ?
			 peak->hi_second : peak->hi_first);
	}
	if (work)
		avg_mem = div_u64(mem + work / 2, work);
	else
		price = 0;
	return scvx_optimize(cpu, &per_cpu(scvx_cpu, cpu), peak->policy, floor,
			     hi, price, avg_mem, publish);
}
#endif

bool scvx_try_effective_cpu_perf(int cpu, struct task_struct *tsk,
				 unsigned long actual,
				 unsigned long min, unsigned long max,
				 unsigned long *out)
{
	struct scvx_cpu *sc_cpu = &per_cpu(scvx_cpu, cpu);
	struct scvx_policy *sc_policy = rcu_dereference_raw(per_cpu(scvx_eas_policy, cpu));

	if (unlikely(!sc_policy))
		return false;

	*out = scvx_solve_perf(cpu, tsk, sc_cpu, sc_policy, actual, min, max, false);
	return true;
}

/************************ Governor internals ***********************/

static bool scvx_should_update_freq(struct scvx_policy *sc_policy, u64 time)
{
	s64 delta_ns;

	if (!cpufreq_this_cpu_can_update(sc_policy->policy))
		return false;

	if (unlikely(READ_ONCE(sc_policy->limits_changed))) {
		WRITE_ONCE(sc_policy->limits_changed, false);
		sc_policy->need_freq_update = true;
		/* Order Store(limits_changed) before Load(policy limits) */
		smp_mb();
		return true;
	} else if (sc_policy->need_freq_update) {
		return true;
	}

	delta_ns = time - sc_policy->last_eval_time;
	if (delta_ns < sc_policy->freq_update_delay_ns)
		return false;

	sc_policy->last_eval_time = time;
	return true;
}

static bool scvx_update_next_freq(struct scvx_policy *sc_policy, u64 time,
				  unsigned int next_freq)
{
	if (!sc_policy->need_freq_update && sc_policy->next_freq == next_freq)
		return false;

	sc_policy->need_freq_update = false;
	sc_policy->next_freq = next_freq;
	sc_policy->last_eval_time = time;
	return true;
}

static void scvx_deferred_update(struct scvx_policy *sc_policy)
{
	if (!sc_policy->work_in_progress) {
		sc_policy->work_in_progress = true;
		irq_work_queue(&sc_policy->irq_work);
	}
}

static __always_inline
unsigned long scvx_capacity_ref_freq(struct cpufreq_policy *policy)
{
	unsigned int freq = arch_scale_freq_ref(policy->cpu);

	if (freq)
		return freq;

	if (arch_scale_freq_invariant())
		return policy->cpuinfo.max_freq;

	return policy->cur;
}

static unsigned int scvx_get_next_freq(struct scvx_policy *sc_policy,
				       unsigned long util, unsigned long max)
{
	struct cpufreq_policy *policy = sc_policy->policy;
	unsigned int freq;

	freq = scvx_capacity_ref_freq(policy);
	freq = map_util_freq(util, freq, max);

	if (freq == sc_policy->cached_raw_freq && !sc_policy->need_freq_update)
		return sc_policy->next_freq;

	sc_policy->cached_raw_freq = freq;
	return cpufreq_driver_resolve_freq(policy, freq);
}

struct scvx_vote;

static void scvx_get_util(struct scvx_cpu *sc_cpu, unsigned long boost,
			  struct scvx_vote *vote)
{
	unsigned long min, max, util = scx_cpuperf_target(sc_cpu->cpu);

	if (!scx_switched_all())
		util += cpu_util_cfs_boost(sc_cpu->cpu);
	util = effective_cpu_util(sc_cpu->cpu, util, &min, &max);
	util = max(util, boost);
	sc_cpu->bw_min = min;
#ifdef CONFIG_SCHED_VCAP
	if (vote) {
		scvx_vote(sc_cpu->sc_policy, vote, sc_cpu->cpu, NULL, util, min, max);
		return;
	}
#endif
	sc_cpu->util = scvx_solve_perf(sc_cpu->cpu, NULL, sc_cpu,
				       sc_cpu->sc_policy, util, min, max, true);
}

static bool scvx_iowait_reset(struct scvx_cpu *sc_cpu, u64 time,
			      bool set_iowait_boost)
{
	s64 delta_ns = time - sc_cpu->last_update;

	if (delta_ns <= TICK_NSEC)
		return false;

	sc_cpu->iowait_boost = set_iowait_boost ? SCVX_IOWAIT_BOOST_MIN : 0;
	sc_cpu->iowait_boost_pending = set_iowait_boost;
	return true;
}

static void scvx_iowait_boost(struct scvx_cpu *sc_cpu, u64 time,
			      unsigned int flags)
{
	bool set_iowait_boost = flags & SCHED_CPUFREQ_IOWAIT;

	if (sc_cpu->iowait_boost &&
	    scvx_iowait_reset(sc_cpu, time, set_iowait_boost))
		return;

	if (!set_iowait_boost)
		return;

	if (sc_cpu->iowait_boost_pending)
		return;
	sc_cpu->iowait_boost_pending = true;

	if (sc_cpu->iowait_boost) {
		sc_cpu->iowait_boost =
			min_t(unsigned int, sc_cpu->iowait_boost << 1,
			      SCHED_CAPACITY_SCALE);
		return;
	}

	sc_cpu->iowait_boost = SCVX_IOWAIT_BOOST_MIN;
}

static unsigned long scvx_iowait_apply(struct scvx_cpu *sc_cpu, u64 time,
				       unsigned long max_cap)
{
	if (!sc_cpu->iowait_boost)
		return 0;

	if (scvx_iowait_reset(sc_cpu, time, false))
		return 0;

	if (!sc_cpu->iowait_boost_pending) {
		sc_cpu->iowait_boost >>= 1;
		if (sc_cpu->iowait_boost < SCVX_IOWAIT_BOOST_MIN) {
			sc_cpu->iowait_boost = 0;
			return 0;
		}
	}

	sc_cpu->iowait_boost_pending = false;
	return (sc_cpu->iowait_boost * max_cap) >> SCHED_CAPACITY_SHIFT;
}

static inline void scvx_ignore_dl_rate_limit(struct scvx_cpu *sc_cpu)
{
	if (cpu_bw_dl(cpu_rq(sc_cpu->cpu)) > sc_cpu->bw_min)
		sc_cpu->sc_policy->need_freq_update = true;
}

static inline bool scvx_update_single_common(struct scvx_cpu *sc_cpu,
					     u64 time, unsigned long max_cap,
					     unsigned int flags)
{
	unsigned long boost;

	scvx_iowait_boost(sc_cpu, time, flags);
	sc_cpu->last_update = time;
#ifdef CONFIG_SCHED_VCAP
	scvx_update_signal(sc_cpu);
#endif
	scvx_ignore_dl_rate_limit(sc_cpu);

	if (!scvx_should_update_freq(sc_cpu->sc_policy, time))
		return false;

	boost = scvx_iowait_apply(sc_cpu, time, max_cap);
	scvx_get_util(sc_cpu, boost, NULL);
	return true;
}

static void scvx_update_single_freq(struct update_util_data *hook, u64 time,
				    unsigned int flags)
{
	struct scvx_cpu *sc_cpu = container_of(hook, struct scvx_cpu, update_util);
	struct scvx_policy *sc_policy = sc_cpu->sc_policy;
	unsigned long max_cap = arch_scale_cpu_capacity(sc_cpu->cpu);
	unsigned int next_f;

	if (!scvx_update_single_common(sc_cpu, time, max_cap, flags))
		return;

	next_f = scvx_get_next_freq(sc_policy, sc_cpu->util, max_cap);

	if (!scvx_update_next_freq(sc_policy, time, next_f))
		return;

	if (sc_policy->policy->fast_switch_enabled) {
		cpufreq_driver_fast_switch(sc_policy->policy, next_f);
	} else {
		raw_spin_lock(&sc_policy->update_lock);
		scvx_deferred_update(sc_policy);
		raw_spin_unlock(&sc_policy->update_lock);
	}
}

static void scvx_update_single_perf(struct update_util_data *hook, u64 time,
				    unsigned int flags)
{
	struct scvx_cpu *sc_cpu = container_of(hook, struct scvx_cpu, update_util);
	unsigned long max_cap;

	if (!arch_scale_freq_invariant()) {
		scvx_update_single_freq(hook, time, flags);
		return;
	}

	max_cap = arch_scale_cpu_capacity(sc_cpu->cpu);

	if (!scvx_update_single_common(sc_cpu, time, max_cap, flags))
		return;

	cpufreq_driver_adjust_perf(sc_cpu->sc_policy->policy, sc_cpu->bw_min,
				   sc_cpu->util, max_cap, max_cap);
	sc_cpu->sc_policy->need_freq_update = false;
	sc_cpu->sc_policy->last_eval_time = time;
}

#ifdef CONFIG_SCHED_VCAP
/* Called under RCU. Never wait for a writer while selecting a CPU. */
bool scvx_domain_snapshot(int cpu, const struct cpumask *span,
			  struct em_perf_table *table, struct venergy_peak *peak)
{
	struct scvx_policy *sc = rcu_dereference_raw(per_cpu(scvx_eas_policy, cpu));
	struct scvx_domain d;
	unsigned int seq;

	if (!sc)
		return false;
	if (unlikely(smp_load_acquire(&sc->pinned) != table)) {
		if (system_state == SYSTEM_RUNNING)
			irq_work_queue(&sc->pin_irq_work);
		return false;
	}
	seq = raw_read_seqcount(&sc->domain_seq);
	if (seq & 1)
		return false;
	/* A concurrent replacement is detected by the sequence check. */
	d = data_race(sc->domain);
	if (read_seqcount_retry(&sc->domain_seq, seq) || !d.valid ||
	    time_after(jiffies, d.stamp) || READ_ONCE(sc->limits_changed) ||
	    d.min_freq != READ_ONCE(sc->policy->min) ||
	    d.max_freq != READ_ONCE(sc->policy->max) ||
	    d.weight != READ_ONCE(sc->delay_weight) ||
	    d.mem_weight != READ_ONCE(sysctl_sched_venergy_mem_weight) ||
	    d.sample != READ_ONCE(vcap_power_sample) ||
	    d.price != venergy_read_model().price ||
	    !scvx_span_matches(span, sc->policy->cpus))
		return false;
	vcap_count(domain_hits);
	*peak = d.peak;
	return true;
}
#endif

static unsigned int scvx_next_freq_shared(struct scvx_cpu *sc_cpu, u64 time)
{
	struct scvx_policy *sc_policy = sc_cpu->sc_policy;
	struct cpufreq_policy *policy = sc_policy->policy;
	unsigned long util = 0, max_cap = arch_scale_cpu_capacity(sc_cpu->cpu);
	unsigned int j;
#ifdef CONFIG_SCHED_VCAP
	struct scvx_domain d = {
		.valid = READ_ONCE(sysctl_sched_vcap) && !scx_switched_all(),
		.stamp = jiffies,
		.sample = READ_ONCE(vcap_power_sample),
		.min_freq = READ_ONCE(policy->min),
		.max_freq = READ_ONCE(policy->max),
		.weight = READ_ONCE(sc_policy->delay_weight),
		.price = venergy_read_model().price,
		.mem_weight = READ_ONCE(sysctl_sched_venergy_mem_weight),
	};

	if (d.valid) {
		d.peak.policy = sc_policy;
		d.peak.sample_cpu = sc_cpu->cpu;
	}
#endif

	for_each_cpu(j, policy->cpus) {
		struct scvx_cpu *j_sc_cpu = &per_cpu(scvx_cpu, j);
		unsigned long boost = scvx_iowait_apply(j_sc_cpu, time, max_cap);
#ifdef CONFIG_SCHED_VCAP
		struct scvx_vote vote;
		struct scvx_vote *vp = d.peak.policy ? &vote : NULL;

		scvx_get_util(j_sc_cpu, boost, vp);
		if (vp)
			scvx_peak_add(&d.peak, vp);
		else
			util = max(j_sc_cpu->util, util);
		/* IO boost and sched_ext requests are not part of the EAS baseline. */
		if (boost || scx_cpuperf_target(j))
			d.valid = false;
		if (d.valid)
			venergy_background_cpu(&d.peak, j, cpu_util_cfs(j));
#else
		scvx_get_util(j_sc_cpu, boost, NULL);
		util = max(j_sc_cpu->util, util);
#endif
	}
#ifdef CONFIG_SCHED_VCAP
	if (d.peak.policy)
		util = scvx_domain_perf(&d.peak, NULL, NULL, true);
	write_seqcount_begin(&sc_policy->domain_seq);
	sc_policy->domain = d;
	write_seqcount_end(&sc_policy->domain_seq);
#endif
	return scvx_get_next_freq(sc_policy, util, max_cap);
}

static void scvx_update_shared(struct update_util_data *hook, u64 time,
			       unsigned int flags)
{
	struct scvx_cpu *sc_cpu = container_of(hook, struct scvx_cpu, update_util);
	struct scvx_policy *sc_policy = sc_cpu->sc_policy;
	unsigned int next_f;

	raw_spin_lock(&sc_policy->update_lock);

	scvx_iowait_boost(sc_cpu, time, flags);
	sc_cpu->last_update = time;
#ifdef CONFIG_SCHED_VCAP
	scvx_update_signal(sc_cpu);
#endif
	scvx_ignore_dl_rate_limit(sc_cpu);

	if (scvx_should_update_freq(sc_policy, time)) {
		next_f = scvx_next_freq_shared(sc_cpu, time);

		if (!scvx_update_next_freq(sc_policy, time, next_f))
			goto unlock;

		if (sc_policy->policy->fast_switch_enabled)
			cpufreq_driver_fast_switch(sc_policy->policy, next_f);
		else
			scvx_deferred_update(sc_policy);
	}
unlock:
	raw_spin_unlock(&sc_policy->update_lock);
}

static void scvx_work(struct kthread_work *work)
{
	struct scvx_policy *sc_policy = container_of(work, struct scvx_policy, work);
	unsigned int freq;
	unsigned long flags;

	raw_spin_lock_irqsave(&sc_policy->update_lock, flags);
	freq = sc_policy->next_freq;
	sc_policy->work_in_progress = false;
	raw_spin_unlock_irqrestore(&sc_policy->update_lock, flags);

	mutex_lock(&sc_policy->work_lock);
	__cpufreq_driver_target(sc_policy->policy, freq, CPUFREQ_RELATION_L);
	mutex_unlock(&sc_policy->work_lock);
}

static void scvx_irq_work(struct irq_work *irq_work)
{
	struct scvx_policy *sc_policy = container_of(irq_work, struct scvx_policy, irq_work);

	kthread_queue_work(&sc_policy->worker, &sc_policy->work);
}

/************************** sysfs interface ************************/

static struct scvx_tunables *scvx_global_tunables;
static DEFINE_MUTEX(scvx_global_tunables_lock);

static inline struct scvx_tunables *to_scvx_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct scvx_tunables, attr_set);
}

static ssize_t scvx_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	struct scvx_tunables *tunables = to_scvx_tunables(attr_set);

	return sysfs_emit(buf, "%u\n", tunables->rate_limit_us);
}

static ssize_t scvx_delay_weight_show(struct gov_attr_set *attr_set, char *buf)
{
	struct scvx_tunables *tunables = to_scvx_tunables(attr_set);

	return sysfs_emit(buf, "%u\n", READ_ONCE(tunables->delay_weight));
}

static ssize_t scvx_delay_weight_store(struct gov_attr_set *attr_set,
				       const char *buf, size_t count)
{
	struct scvx_tunables *tunables = to_scvx_tunables(attr_set);
	struct scvx_policy *sc_policy;
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > SCVX_DELAY_W_MAX)
		return -EINVAL;

	WRITE_ONCE(tunables->delay_weight, val);
	list_for_each_entry(sc_policy, &attr_set->policy_list, tunables_hook)
		WRITE_ONCE(sc_policy->delay_weight, val);
	return count;
}

static struct governor_attr scvx_rate_limit_us =
	__ATTR(rate_limit_us, 0444, scvx_rate_limit_us_show, NULL);
static struct governor_attr scvx_delay_weight =
	__ATTR(delay_weight, 0644, scvx_delay_weight_show, scvx_delay_weight_store);

static struct attribute *scvx_attrs[] = {
	&scvx_rate_limit_us.attr,
	&scvx_delay_weight.attr,
	NULL
};
ATTRIBUTE_GROUPS(scvx);

static void scvx_tunables_free(struct kobject *kobj)
{
	struct gov_attr_set *attr_set = to_gov_attr_set(kobj);

	kfree(to_scvx_tunables(attr_set));
}

static const struct kobj_type scvx_tunables_ktype = {
	.default_groups = scvx_groups,
	.sysfs_ops = &governor_sysfs_ops,
	.release = &scvx_tunables_free,
};

/********************** cpufreq governor interface *********************/

static struct cpufreq_governor schedcvx_gov;

static void scvx_prepare_policy(struct scvx_policy *sc);

static void scvx_pin_work_fn(struct work_struct *work)
{
	struct scvx_policy *sc = container_of(work, struct scvx_policy, pin_work);

	scvx_prepare_policy(sc);
}

static void scvx_pin_irq_work(struct irq_work *irq_work)
{
	struct scvx_policy *sc = container_of(irq_work, struct scvx_policy, pin_irq_work);

	queue_work(system_wq, &sc->pin_work);
}

static struct scvx_policy *scvx_policy_alloc(struct cpufreq_policy *policy)
{
	struct scvx_policy *sc_policy;

	sc_policy = kzalloc(sizeof(*sc_policy), GFP_KERNEL);
	if (!sc_policy)
		return NULL;

	sc_policy->policy = policy;
	raw_spin_lock_init(&sc_policy->update_lock);
	init_irq_work(&sc_policy->pin_irq_work, scvx_pin_irq_work);
	INIT_WORK(&sc_policy->pin_work, scvx_pin_work_fn);
	return sc_policy;
}

/* Publish immutable coefficients and their EM identity once EM is ready or updated. */
static void scvx_prepare_policy(struct scvx_policy *sc)
{
	struct em_perf_domain *pd = em_cpu_get(sc->policy->cpu);
	struct em_perf_table *table, *old_table = NULL;
	struct scvx_coeff *coeff, *old_coeff = NULL;
	unsigned int n;

	if (!pd || !pd->nr_perf_states)
		return;

	rcu_read_lock();
	table = rcu_dereference(pd->em_table);
	if (!table || table == sc->pinned || !kref_get_unless_zero(&table->kref))
		table = NULL;
	rcu_read_unlock();
	if (!table)
		return;

	n = pd->nr_perf_states;
	coeff = kcalloc(n, sizeof(*coeff), GFP_KERNEL);
	if (!coeff) {
		em_table_free(table);
		return;
	}

	scvx_prepare_coeff(coeff, table->state, n);
	old_table = sc->pinned;
	old_coeff = sc->coeff;
	sc->coeff = coeff;
	sc->nr_coeff = n;
	smp_store_release(&sc->pinned, table);

	if (old_table || old_coeff) {
		synchronize_rcu();
		if (old_table)
			em_table_free(old_table);
		kfree(old_coeff);
	}
}

static int scvx_kthread_create(struct scvx_policy *sc_policy)
{
	struct task_struct *thread;
	struct sched_attr attr = {
		.size		= sizeof(struct sched_attr),
		.sched_policy	= SCHED_DEADLINE,
		.sched_flags	= SCHED_FLAG_SUGOV,
		.sched_runtime	= NSEC_PER_MSEC,
		.sched_deadline	= 10 * NSEC_PER_MSEC,
		.sched_period	= 10 * NSEC_PER_MSEC,
	};
	struct cpufreq_policy *policy = sc_policy->policy;
	int ret;

	if (policy->fast_switch_enabled)
		return 0;

	kthread_init_work(&sc_policy->work, scvx_work);
	kthread_init_worker(&sc_policy->worker);
	thread = kthread_create(kthread_worker_fn, &sc_policy->worker,
				"schedcvx:%d", cpumask_first(policy->related_cpus));
	if (IS_ERR(thread))
		return PTR_ERR(thread);

	ret = sched_setattr_nocheck(thread, &attr);
	if (ret) {
		kthread_stop(thread);
		return ret;
	}

	sc_policy->thread = thread;
	if (policy->dvfs_possible_from_any_cpu)
		set_cpus_allowed_ptr(thread, policy->related_cpus);
	else
		kthread_bind_mask(thread, policy->related_cpus);

	init_irq_work(&sc_policy->irq_work, scvx_irq_work);
	mutex_init(&sc_policy->work_lock);
	wake_up_process(thread);
	return 0;
}

static void scvx_kthread_stop(struct scvx_policy *sc_policy)
{
	if (sc_policy->policy->fast_switch_enabled)
		return;

	kthread_flush_worker(&sc_policy->worker);
	kthread_stop(sc_policy->thread);
	mutex_destroy(&sc_policy->work_lock);
}

static struct scvx_tunables *scvx_tunables_alloc(struct scvx_policy *sc_policy)
{
	struct scvx_tunables *tunables = kzalloc(sizeof(*tunables), GFP_KERNEL);

	if (tunables) {
		gov_attr_set_init(&tunables->attr_set, &sc_policy->tunables_hook);
		if (!have_governor_per_policy())
			scvx_global_tunables = tunables;
	}
	return tunables;
}

static int scvx_init(struct cpufreq_policy *policy)
{
	struct scvx_policy *sc_policy;
	struct scvx_tunables *tunables;
	int ret = 0;

	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	sc_policy = scvx_policy_alloc(policy);
	if (!sc_policy) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}

	ret = scvx_kthread_create(sc_policy);
	if (ret)
		goto free_sc_policy;

	mutex_lock(&scvx_global_tunables_lock);

	if (scvx_global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto stop_kthread;
		}
		policy->governor_data = sc_policy;
		sc_policy->tunables = scvx_global_tunables;
		WRITE_ONCE(sc_policy->delay_weight,
			   READ_ONCE(scvx_global_tunables->delay_weight));
		gov_attr_set_get(&scvx_global_tunables->attr_set,
				 &sc_policy->tunables_hook);
		goto out;
	}

	tunables = scvx_tunables_alloc(sc_policy);
	if (!tunables) {
		ret = -ENOMEM;
		goto stop_kthread;
	}

	/* The core may supply a pacing default when no transition was measured. */
	tunables->rate_limit_us = cpufreq_policy_transition_delay_us(policy);
	tunables->delay_weight = SCVX_DELAY_W_DEFAULT;

	policy->governor_data = sc_policy;
	sc_policy->tunables = tunables;
	WRITE_ONCE(sc_policy->delay_weight, tunables->delay_weight);

	ret = kobject_init_and_add(&tunables->attr_set.kobj, &scvx_tunables_ktype,
				   get_governor_parent_kobj(policy), "%s",
				   schedcvx_gov.name);
	if (ret)
		goto fail;

out:
	em_rebuild_sched_domains();
	mutex_unlock(&scvx_global_tunables_lock);
	return 0;

fail:
	kobject_put(&tunables->attr_set.kobj);
	policy->governor_data = NULL;
	if (!have_governor_per_policy())
		scvx_global_tunables = NULL;

stop_kthread:
	scvx_kthread_stop(sc_policy);
	mutex_unlock(&scvx_global_tunables_lock);

free_sc_policy:
	kfree(sc_policy);

disable_fast_switch:
	cpufreq_disable_fast_switch(policy);
	pr_err("schedcvx: initialization failed (error %d)\n", ret);
	return ret;
}

static void scvx_exit(struct cpufreq_policy *policy)
{
	struct scvx_policy *sc_policy = policy->governor_data;
	struct scvx_tunables *tunables = sc_policy->tunables;
	unsigned int count;

	mutex_lock(&scvx_global_tunables_lock);
	count = gov_attr_set_put(&tunables->attr_set, &sc_policy->tunables_hook);
	policy->governor_data = NULL;
	if (!count && !have_governor_per_policy())
		scvx_global_tunables = NULL;
	mutex_unlock(&scvx_global_tunables_lock);

	scvx_kthread_stop(sc_policy);
	kfree(sc_policy);
	cpufreq_disable_fast_switch(policy);
	em_rebuild_sched_domains();
}

static int scvx_start(struct cpufreq_policy *policy)
{
	struct scvx_policy *sc_policy = policy->governor_data;
	void (*uu)(struct update_util_data *data, u64 time, unsigned int flags);
	unsigned int cpu;

	sc_policy->freq_update_delay_ns = sc_policy->tunables->rate_limit_us * NSEC_PER_USEC;
	WRITE_ONCE(sc_policy->delay_weight, READ_ONCE(sc_policy->tunables->delay_weight));
	scvx_prepare_policy(sc_policy);
	sc_policy->last_eval_time = 0;
	sc_policy->next_freq = 0;
	sc_policy->work_in_progress = false;
	sc_policy->limits_changed = false;
	sc_policy->cached_raw_freq = 0;
	sc_policy->need_freq_update = cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS);

#ifdef CONFIG_SCHED_VCAP
	seqcount_init(&sc_policy->domain_seq);
	sc_policy->domain.valid = false;
#endif
	if (policy_is_shared(policy))
		uu = scvx_update_shared;
	else if (policy->fast_switch_enabled && cpufreq_driver_has_adjust_perf())
		uu = scvx_update_single_perf;
	else
		uu = scvx_update_single_freq;

	for_each_cpu(cpu, policy->cpus) {
		struct scvx_cpu *sc_cpu = &per_cpu(scvx_cpu, cpu);

		memset(sc_cpu, 0, sizeof(*sc_cpu));
		seqcount_init(&sc_cpu->cache.seq);
		sc_cpu->cpu = cpu;
		sc_cpu->sc_policy = sc_policy;
	}

	/* The very first callback can already walk all policy siblings. */
	for_each_cpu(cpu, policy->cpus) {
		struct scvx_cpu *sc_cpu = &per_cpu(scvx_cpu, cpu);

		rcu_assign_pointer(per_cpu(scvx_eas_policy, cpu), sc_policy);
		cpufreq_add_update_util_hook(cpu, &sc_cpu->update_util, uu);
	}
	return 0;
}

static void scvx_stop(struct cpufreq_policy *policy)
{
	struct scvx_policy *sc_policy = policy->governor_data;
	unsigned int cpu;

	for_each_cpu(cpu, policy->cpus) {
		cpufreq_remove_update_util_hook(cpu);
		rcu_assign_pointer(per_cpu(scvx_eas_policy, cpu), NULL);
	}

	/* Drain both reader classes before cancelling any queued EM pin work. */
	synchronize_rcu();
	irq_work_sync(&sc_policy->pin_irq_work);
	cancel_work_sync(&sc_policy->pin_work);
	if (sc_policy->pinned) {
		em_table_free(sc_policy->pinned);
		sc_policy->pinned = NULL;
	}
	kfree(sc_policy->coeff);
	sc_policy->coeff = NULL;
	sc_policy->nr_coeff = 0;
	for_each_cpu(cpu, policy->cpus)
		per_cpu(scvx_cpu, cpu).sc_policy = NULL;

	if (!policy->fast_switch_enabled) {
		irq_work_sync(&sc_policy->irq_work);
		kthread_cancel_work_sync(&sc_policy->work);
	}
}

static void scvx_limits(struct cpufreq_policy *policy)
{
	struct scvx_policy *sc_policy = policy->governor_data;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&sc_policy->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&sc_policy->work_lock);
	}

	smp_wmb();
	WRITE_ONCE(sc_policy->limits_changed, true);
}

static struct cpufreq_governor schedcvx_gov = {
	.name		= "schedcvx",
	.owner		= THIS_MODULE,
	.flags		= CPUFREQ_GOV_DYNAMIC_SWITCHING,
	.init		= scvx_init,
	.exit		= scvx_exit,
	.start		= scvx_start,
	.stop		= scvx_stop,
	.limits		= scvx_limits,
};

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_SCHEDCVX
struct cpufreq_governor *cpufreq_default_governor(void)
{
	return &schedcvx_gov;
}
#endif

bool scvx_is_governor(struct cpufreq_policy *policy)
{
	return policy->governor == &schedcvx_gov;
}

cpufreq_governor_init(schedcvx_gov);
