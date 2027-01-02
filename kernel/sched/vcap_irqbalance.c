// SPDX-License-Identifier: GPL-2.0
/*
 * VCAP-coupled in-kernel IRQ balancer.
 *
 * Applies the same Virtual-Capacity / Virtual-Delay social potential used by
 * CONFIG_SCHED_VCAP task placement (kernel/sched/vcap.h) to migratable hardware
 * IRQs. Measure handler time per CPU and make placement decisions in workqueue
 * context.
 *
 * Compare average EM power over a sampling interval, including idle
 * exit, preempted service and the observed cost of changing affinity.
 */
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/cpu.h>
#include <linux/debugfs.h>
#include <linux/energy_model.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/irqnr.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/rcupdate.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/sysctl.h>
#include <linux/workqueue.h>

#include "sched.h"
#include "pelt.h"
#include "venergy.h"

#if defined(CONFIG_SMP) && defined(CONFIG_SCHED_VCAP_IRQBALANCE)

#define VCAP_IRQ_MAX_SLOTS		512
#define VCAP_IRQ_INTERVAL_ACTIVE_MS	500U
#define VCAP_IRQ_INTERVAL_IDLE_MS	2000U
#define VCAP_IRQ_INTERVAL_QUIESCENT_MS	4000U
#define VCAP_IRQ_BOOT_DELAY_MS		5000U

struct vcap_irq_slot {
	unsigned int		irq;
	u32			prev_cnt;
	u64			prev_work_ns;
	u32			rate;	/* IRQs/sec */
	u32			est_util;	/* scheduler capacity units, Q10 */
	u64			move_ns;	/* last successful affinity change */
	int			cur_cpu;
	cpumask_t		allowed;
	char			name[32];
	bool			seen;
	bool			is_chained;
	bool			pinned;
};

struct vcap_irq_cpu_snap {
	unsigned long		cap;
	unsigned long		actual_cap;
	unsigned long		util_irq;
	unsigned long		util_tot;
	u32			urgency_q8;
	bool			is_idle;
	bool			is_smallest_pd;
	u64			exit_lat_us;
	struct em_perf_domain	*em_pd;
	struct em_perf_table	*em_table;
	u64			min_pwr;
	int			pd_id;
};

struct vcap_irq_pd_snap {
	unsigned long		max_util;
	unsigned int		nr_cpus;
	unsigned long		sum_util;
	unsigned long		actual_cap;
	struct em_perf_domain	*em_pd;
};

static unsigned int sysctl_sched_vcap_irqbalance __read_mostly = 1;
static unsigned int sysctl_sched_vcap_irqbalance_pin_gfx __read_mostly = 1;
static unsigned int sysctl_sched_vcap_irqbalance_chained __read_mostly = 1;

static DEFINE_MUTEX(vcap_irq_lock);
static struct vcap_irq_slot vcap_irq_slots[VCAP_IRQ_MAX_SLOTS];
static unsigned int vcap_irq_nr_slots;
static struct vcap_irq_cpu_snap *vcap_irq_csnap;
static struct vcap_irq_pd_snap *vcap_irq_pdsnap;
static u32 *vcap_irq_live_cnt;
static DEFINE_PER_CPU(atomic_t, vcap_irq_init_cnt);
static struct delayed_work vcap_irq_work;
static unsigned long vcap_irq_last_sample_jiffies;
static unsigned int vcap_irq_cur_interval_ms = VCAP_IRQ_INTERVAL_ACTIVE_MS;
static bool vcap_irq_boot_spread_done;

/* Lightweight telemetry counters */
static atomic64_t vcap_irq_stat_init_placed = ATOMIC64_INIT(0);
static u64 vcap_irq_stat_passes;
static u64 vcap_irq_stat_moves;
static u64 vcap_irq_stat_boot_spreads;
static u64 vcap_irq_stat_returns;

static u32 vcap_irq_cpu_urgency_q8(struct rq *rq)
{
#ifdef CONFIG_SCHED_VCAP
	if (READ_ONCE(sysctl_sched_vcap))
		return venergy_cpu_agg_urgency_q8(rq);
#endif
	if (READ_ONCE(rq->rt.rt_nr_running) || READ_ONCE(rq->dl.dl_nr_running))
		return 256;
	return min(READ_ONCE(rq->cfs.avg.runnable_avg), SCHED_CAPACITY_SCALE) >>
	       (SCHED_CAPACITY_SHIFT - 8);
}

/*
 * Lockless, atomic-safe initial CPU selector called from irq_setup_affinity()
 * with desc->lock and mask_lock held (IRQs disabled).
 *
 * Prevents GICv3 / MSI-redirect chips from defaulting every newly activated
 * IRQ (including chained parent IRQs and dynamically requested driver IRQs)
 * onto CPU0, while keeping initial placement strictly inside the smallest
 * online capacity tier present in @mask so idle big/prime cores are never
 * woken by brand-new or low-rate interrupts.
 */
int vcap_irq_select_initial_cpu(const struct cpumask *mask)
{
	unsigned long min_cap = ULONG_MAX;
	unsigned long best_count = ULONG_MAX, best_util = ULONG_MAX;
	int cpu, first_cpu = -1, best_cpu = -1;
	unsigned int online_cnt = 0;

	if (!READ_ONCE(sysctl_sched_vcap_irqbalance))
		return -1;

	for_each_cpu_and(cpu, mask, cpu_online_mask) {
		unsigned long cap = arch_scale_cpu_capacity(cpu);

		if (first_cpu < 0)
			first_cpu = cpu;
		online_cnt++;
		if (cap < min_cap)
			min_cap = cap;
	}

	if (online_cnt == 0)
		return -1;

	/*
	 * Pre-SMP early boot (only CPU0 online) or single-CPU mask: account
	 * the assignment so subsequent post-SMP IRQs spread away from CPU0.
	 */
	if (online_cnt == 1) {
		atomic_inc(per_cpu_ptr(&vcap_irq_init_cnt, first_cpu));
		return -1;
	}

	for_each_cpu_and(cpu, mask, cpu_online_mask) {
		unsigned long count, util;

		if (arch_scale_cpu_capacity(cpu) != min_cap)
			continue;

		/* No runtime samples yet. Spread by count, breaking ties by load. */
		count = max(atomic_read(per_cpu_ptr(&vcap_irq_init_cnt, cpu)), 0);
		util = effective_cpu_util(cpu, cpu_util_cfs(cpu), NULL, NULL);
		if (count < best_count || (count == best_count && util < best_util)) {
			best_count = count;
			best_util = util;
			best_cpu = cpu;
		}
	}

	if (best_cpu >= 0) {
		atomic_inc(per_cpu_ptr(&vcap_irq_init_cnt, best_cpu));
		atomic64_inc(&vcap_irq_stat_init_placed);
	}

	return best_cpu;
}

static struct vcap_irq_slot *vcap_irq_find_or_alloc(unsigned int irq)
{
	unsigned int i;

	for (i = 0; i < vcap_irq_nr_slots; i++) {
		if (vcap_irq_slots[i].irq == irq)
			return &vcap_irq_slots[i];
	}

	if (vcap_irq_nr_slots >= VCAP_IRQ_MAX_SLOTS)
		return NULL;

	i = vcap_irq_nr_slots++;
	memset(&vcap_irq_slots[i], 0, sizeof(vcap_irq_slots[i]));
	vcap_irq_slots[i].irq = irq;
	vcap_irq_slots[i].cur_cpu = -1;
	return &vcap_irq_slots[i];
}

static void vcap_irq_prune_unseen(void)
{
	unsigned int i = 0;

	while (i < vcap_irq_nr_slots) {
		if (!vcap_irq_slots[i].seen) {
			vcap_irq_nr_slots--;
			if (i < vcap_irq_nr_slots)
				vcap_irq_slots[i] = vcap_irq_slots[vcap_irq_nr_slots];
			continue;
		}
		i++;
	}
}

static bool vcap_irq_is_gfx_pinned(const char *name)
{
	return !strcmp(name, "kgsl_3d0_irq") ||
	       !strncmp(name, "msm_mdss", 8) ||
	       !strcmp(name, "msm_drm");
}

static void vcap_irq_read_stats(struct irq_desc *desc, u32 *count, u64 *ns)
{
	int cpu;

	for_each_possible_cpu(cpu) {
		struct irqstat *st = per_cpu_ptr(desc->kstat_irqs, cpu);

		*count += irq_desc_kstat_cpu(desc, cpu);
		*ns += READ_ONCE(st->handler_work_ns);
	}
}

/*
 * Snapshot all active, non-percpu, non-managed, balanceable IRQs (including
 * chained parent SPIs when enabled, and pinned GFX/display IRQs tracked for
 * co-location avoidance without migrating them).
 * Called in sleepable context (NOT inside rcu_read_lock) because
 * irq_lock_sparse() acquires a mutex.
 */
static void vcap_irq_sample_irqs(unsigned int dt_ms)
{
	bool balance_chained = !!READ_ONCE(sysctl_sched_vcap_irqbalance_chained);
	bool pin_gfx = !!READ_ONCE(sysctl_sched_vcap_irqbalance_pin_gfx);
	unsigned int i, irq;
	int cpu;

	for (i = 0; i < vcap_irq_nr_slots; i++)
		vcap_irq_slots[i].seen = false;
	memset(vcap_irq_live_cnt, 0, sizeof(*vcap_irq_live_cnt) * nr_cpu_ids);

	irq_lock_sparse();
	for_each_active_irq(irq) {
		struct irq_desc *desc = irq_to_desc(irq);
		struct irq_data *data;
		const struct cpumask *eff, *hint;
		struct vcap_irq_slot *slot;
		unsigned long flags;
		int eff_cpu;
		u32 cnt = 0;
		u64 ns = 0;
		bool can_balance, is_chained = false, is_edge = false, eligible = false;
		cpumask_t allowed;
		irq_flow_handler_t flow_fn = NULL;
		char name_buf[32] = "";

		if (!desc)
			continue;

		can_balance = !irq_balancing_disabled(irq);

		raw_spin_lock_irqsave(&desc->lock, flags);
		data = irq_desc_get_irq_data(desc);
		if (desc->action && data->chip &&
		    irqd_is_activated(data) && !irqd_irq_disabled(data) &&
		    !irqd_is_per_cpu(data)) {
			eff = irq_data_get_effective_affinity_mask(data);
			eff_cpu = eff ? cpumask_first_and(eff, cpu_online_mask) :
					nr_cpu_ids;
			if (eff_cpu < nr_cpu_ids) {
				/* Count all active SPIs (incl. chained/managed) */
				vcap_irq_live_cnt[eff_cpu]++;

				is_chained = (!desc->action->name && desc->handle_irq);
				if (can_balance && !irqd_affinity_was_set(data) &&
				    !irqd_is_setaffinity_pending(data) &&
				    (desc->action->name ||
				     (is_chained && balance_chained)) &&
				    desc->kstat_irqs &&
				    data->chip->irq_set_affinity &&
				    !irqd_affinity_is_managed(data)) {
					cpumask_and(&allowed, irq_default_affinity,
						    cpu_online_mask);
					hint = desc->affinity_hint;
					if (hint && !cpumask_empty(hint))
						cpumask_and(&allowed, &allowed, hint);

					if (cpumask_weight(&allowed) >= 2) {
						vcap_irq_read_stats(desc, &cnt, &ns);
						if (desc->action->name)
							strscpy(name_buf,
								desc->action->name,
								sizeof(name_buf));
						else if (is_chained)
							flow_fn = desc->handle_irq;
						is_edge = !irqd_is_level_type(data);
						eligible = true;
					}
				}
			}
		}
		raw_spin_unlock_irqrestore(&desc->lock, flags);

		if (!eligible)
			continue;

		if (!name_buf[0]) {
			if (flow_fn)
				snprintf(name_buf, sizeof(name_buf), "%ps", flow_fn);
			else
				snprintf(name_buf, sizeof(name_buf), "irq%u", irq);
		}

		slot = vcap_irq_find_or_alloc(irq);
		if (!slot)
			continue;

		if (slot->cur_cpu != eff_cpu || ns < slot->prev_work_ns ||
		    strcmp(slot->name, name_buf)) {
			/* First observation or IRQ reallocation: seed without spike */
			slot->prev_cnt = cnt;
			slot->est_util = 0;
			slot->rate = 0;
			slot->move_ns = 0;
			strscpy(slot->name, name_buf, sizeof(slot->name));
		} else {
			u32 delta = cnt - slot->prev_cnt;
			u64 period = (u64)dt_ms * NSEC_PER_MSEC;
			u64 work = min(ns - slot->prev_work_ns, period);

			slot->prev_cnt = cnt;
			/* Retain sub-unit service instead of rounding every active
			 * IRQ up to a full scheduler capacity unit.
			 */
			slot->est_util = period ? mul_u64_u64_div_u64(work,
					SCHED_CAPACITY_SCALE * SCHED_CAPACITY_SCALE, period) : 0;
			slot->rate = dt_ms ? min_t(u64, div_u64((u64)delta * MSEC_PER_SEC,
							       dt_ms), U32_MAX) : 0;
		}

		slot->prev_work_ns = ns;
		slot->cur_cpu = eff_cpu;
		slot->is_chained = is_chained;
		slot->pinned = is_edge ||
			       (pin_gfx && vcap_irq_is_gfx_pinned(slot->name));
		cpumask_copy(&slot->allowed, &allowed);
		slot->seen = true;
	}
	irq_unlock_sparse();

	/* Resync lockless initial-placement counters to live ground truth */
	for_each_online_cpu(cpu)
		atomic_set(per_cpu_ptr(&vcap_irq_init_cnt, cpu),
			   vcap_irq_live_cnt[cpu]);

	vcap_irq_prune_unseen();
}

static void vcap_irq_snapshot_cpus(struct vcap_irq_cpu_snap *csnap,
				   struct vcap_irq_pd_snap *pdsnap,
				   u64 *p_ref_out)
{
	unsigned long min_cap = ULONG_MAX;
	unsigned int nr_pds = 0;
	u64 p_ref = 0;
	int cpu;

	memset(csnap, 0, sizeof(*csnap) * nr_cpu_ids);
	memset(pdsnap, 0, sizeof(*pdsnap) * nr_cpu_ids);

	for_each_online_cpu(cpu) {
		struct rq *rq = cpu_rq(cpu);
		struct em_perf_domain *em_pd = em_cpu_get(cpu);
		struct em_perf_table *em_table = NULL;
		struct vcap_irq_cpu_snap *cs = &csnap[cpu];
		unsigned long cap = arch_scale_cpu_capacity(cpu);
		unsigned long pressure = max(hw_load_avg(rq), cpufreq_get_pressure(cpu));
		unsigned long u_irq = cpu_util_irq(rq);
		int pd_id = -1;
		unsigned int p;

		u64 max_pwr = 0;

		/* Keep load and capacity in Q10 up to the EM lookup. */
		cs->cap = cap << SCHED_CAPACITY_SHIFT;
		cs->actual_cap = (cap > pressure ? cap - pressure : 1) << SCHED_CAPACITY_SHIFT;
		cs->util_irq = u_irq << SCHED_CAPACITY_SHIFT;
		cs->util_tot = effective_cpu_util(cpu, cpu_util_cfs(cpu), NULL, NULL)
			       << SCHED_CAPACITY_SHIFT;
		cs->is_idle = available_idle_cpu(cpu);
		cs->urgency_q8 = cs->is_idle ? 0U : vcap_irq_cpu_urgency_q8(rq);

		if (cs->is_idle) {
			struct cpuidle_state *idle = idle_get_state(rq);

			if (idle)
				cs->exit_lat_us = DIV_ROUND_UP_ULL(idle->exit_latency_ns,
								   NSEC_PER_USEC);
		}

		if (em_pd && em_pd->nr_perf_states > 0) {
			em_table = rcu_dereference(em_pd->em_table);
			if (em_table) {
				cs->em_pd = em_pd;
				cs->em_table = em_table;
				cs->min_pwr = em_table->state[0].power;
				max_pwr = em_table->state[em_pd->nr_perf_states - 1].power;
			}
		}

		if (cap < min_cap) {
			min_cap = cap;
			if (max_pwr)
				p_ref = max_pwr;
		}

		for (p = 0; p < nr_pds; p++) {
			if ((em_pd && pdsnap[p].em_pd == em_pd) ||
			    (!em_pd && !pdsnap[p].em_pd &&
			     pdsnap[p].actual_cap == cs->actual_cap)) {
				pd_id = p;
				break;
			}
		}
		/* At most one new domain per online CPU. */
		if (pd_id < 0) {
			pd_id = nr_pds++;
			pdsnap[pd_id].em_pd = em_pd;
			pdsnap[pd_id].actual_cap = cs->actual_cap;
		}
		cs->pd_id = pd_id;
		pdsnap[pd_id].nr_cpus++;
	}

	for_each_online_cpu(cpu)
		csnap[cpu].is_smallest_pd = csnap[cpu].cap == (min_cap << SCHED_CAPACITY_SHIFT);
	*p_ref_out = p_ref;
}

/* Exclude the source IRQ from both the sum and the shared OPP peak.
 * Each IRQ is compared against the same observed system snapshot.
 */
static void vcap_irq_baseline(struct vcap_irq_cpu_snap *csnap,
			      struct vcap_irq_pd_snap *pdsnap)
{
	int cpu;

	for_each_online_cpu(cpu) {
		struct vcap_irq_pd_snap *pd = &pdsnap[csnap[cpu].pd_id];

		pd->sum_util = 0;
		pd->max_util = 0;
	}
	for_each_online_cpu(cpu) {
		struct vcap_irq_pd_snap *pd = &pdsnap[csnap[cpu].pd_id];

		pd->sum_util += csnap[cpu].util_tot;
		pd->max_util = max(pd->max_util, csnap[cpu].util_tot);
	}
}

static s64 vcap_irq_eval_cpu(const struct vcap_irq_slot *slot, int cpu,
			     const struct vcap_irq_cpu_snap *csnap,
			     const struct vcap_irq_pd_snap *pdsnap,
			     u64 price)
{
	const struct vcap_irq_cpu_snap *cs = &csnap[cpu];
	const struct vcap_irq_pd_snap *pd = &pdsnap[cs->pd_id];
	struct em_perf_state *states, *base, *next;
	unsigned long u = cs->util_tot + slot->est_util;
	unsigned long peak = max(pd->max_util, u);
	unsigned long before = min(pd->max_util, cs->actual_cap);
	unsigned long after = min(peak, cs->actual_cap);
	u64 perf, base_perf, busy, wake_us;
	s64 cost;

	if (!cs->em_table)
		return S64_MAX;
	states = cs->em_table->state;
	before = DIV_ROUND_UP(before, SCHED_CAPACITY_SCALE);
	after = DIV_ROUND_UP(after, SCHED_CAPACITY_SCALE);
	base = &states[em_pd_get_efficient_state(states, cs->em_pd, before)];
	next = &states[em_pd_get_efficient_state(states, cs->em_pd, after)];
	perf = max(next->performance, 1UL) << SCHED_CAPACITY_SHIFT;
	base_perf = max(base->performance, 1UL) << SCHED_CAPACITY_SHIFT;
	busy = min_t(u64, pd->sum_util, min(perf, base_perf) * pd->nr_cpus);

	/* Work per second times the cost per unit of service gives power. */
	cost = div64_u64((u64)next->power * (busy + slot->est_util), perf);
	cost -= (s64)div64_u64((u64)base->power * busy, base_perf);
	cost += div64_u64(((price * cs->urgency_q8) >> 8) * slot->est_util, perf);
	if (u > cs->actual_cap)
		cost += div64_u64(price * (u - max(cs->actual_cap, cs->util_tot)),
				  cs->actual_cap);
	if (cs->is_idle) {
		wake_us = min_t(u64, cs->exit_lat_us * slot->rate, USEC_PER_SEC);
		cost += div64_u64((cs->min_pwr + price) * wake_us, USEC_PER_SEC);
	}
	return cost;
}

/* Charge only the affinity operation, excluding our accounting. */
static bool vcap_irq_move(struct vcap_irq_slot *slot, int target)
{
	u64 start = ktime_get_ns();

	if (irq_vcap_move(slot->irq, slot->cur_cpu, target))
		return false;
	slot->move_ns = ktime_get_ns() - start;
	slot->cur_cpu = target;
	return true;
}

/*
 * One-time boot spread: shed any excess balanceable IRQs still piled on the
 * primary boot CPU (e.g. initialized pre-SMP before secondary CPUs came online)
 * onto the least-loaded CPUs in the smallest performance domain.
 */
static void vcap_irq_do_boot_spread(const struct vcap_irq_cpu_snap *csnap)
{
	cpumask_t little_mask;
	int boot_cpu, cpu;
	unsigned int i;

	cpumask_clear(&little_mask);
	for_each_online_cpu(cpu) {
		if (csnap[cpu].is_smallest_pd)
			cpumask_set_cpu(cpu, &little_mask);
	}
	if (cpumask_weight(&little_mask) < 2)
		return;

	boot_cpu = cpumask_first(&little_mask);

	for (i = 0; i < vcap_irq_nr_slots; i++) {
		struct vcap_irq_slot *slot = &vcap_irq_slots[i];
		cpumask_t cand_mask;
		int target = -1, boot_cnt, best_cnt = INT_MAX;

		/* Only shed excess non-pinned IRQs sitting on the primary boot CPU */
		if (slot->cur_cpu != boot_cpu || slot->pinned)
			continue;

		cpumask_and(&cand_mask, &little_mask, &slot->allowed);
		if (cpumask_weight(&cand_mask) < 2)
			continue;

		boot_cnt = atomic_read(per_cpu_ptr(&vcap_irq_init_cnt, boot_cpu));
		for_each_cpu(cpu, &cand_mask) {
			int c;

			if (cpu == boot_cpu)
				continue;
			c = atomic_read(per_cpu_ptr(&vcap_irq_init_cnt, cpu));
			if (c < best_cnt) {
				best_cnt = c;
				target = cpu;
			}
		}

		if (target < 0 || boot_cnt <= best_cnt + 1)
			continue;

		if (vcap_irq_move(slot, target)) {
			atomic_dec_if_positive(per_cpu_ptr(&vcap_irq_init_cnt,
							   boot_cpu));
			atomic_inc(per_cpu_ptr(&vcap_irq_init_cnt, target));
			vcap_irq_stat_boot_spreads++;
		}
	}
}

static void vcap_irq_balance_work_fn(struct work_struct *work)
{
	struct vcap_irq_slot *move = NULL;
	s64 best_gain = 0;
	int target = -1;
	struct vcap_irq_cpu_snap *csnap = vcap_irq_csnap;
	struct vcap_irq_pd_snap *pdsnap = vcap_irq_pdsnap;
	unsigned long now = jiffies;
	unsigned int dt_ms, i, nr_hot = 0;
	u64 p_ref, price;

	if (!READ_ONCE(sysctl_sched_vcap_irqbalance)) {
		queue_delayed_work(system_freezable_wq, &vcap_irq_work,
				   msecs_to_jiffies(VCAP_IRQ_INTERVAL_QUIESCENT_MS));
		return;
	}

	mutex_lock(&vcap_irq_lock);
	cpus_read_lock();

	dt_ms = vcap_irq_last_sample_jiffies ?
		jiffies_to_msecs(now - vcap_irq_last_sample_jiffies) : 0U;
	vcap_irq_last_sample_jiffies = now;

	/* Step 1 (sleepable): sample active balanceable IRQs under sparse_irq_lock */
	vcap_irq_sample_irqs(dt_ms);

	/* Step 2 (RCU): snapshot CPUs/EM and compute VCAP social potential */
	rcu_read_lock();
	vcap_irq_snapshot_cpus(csnap, pdsnap, &p_ref);
	price = p_ref;
#ifdef CONFIG_SCHED_VCAP
	if (READ_ONCE(sysctl_sched_vcap)) {
		struct venergy_model model = venergy_read_model();

		if (model.ref)
			price = model.price;
	}
#endif

	/* First pass after boot settles: spread boot-CPU pileup across little PD */
	if (!vcap_irq_boot_spread_done && vcap_irq_nr_slots > 0) {
		rcu_read_unlock();
		vcap_irq_do_boot_spread(csnap);
		vcap_irq_boot_spread_done = true;
		vcap_irq_stat_passes++;
		cpus_read_unlock();
		vcap_irq_cur_interval_ms = VCAP_IRQ_INTERVAL_ACTIVE_MS;
		mutex_unlock(&vcap_irq_lock);
		queue_delayed_work(system_freezable_wq, &vcap_irq_work,
				   msecs_to_jiffies(vcap_irq_cur_interval_ms));
		return;
	}

	/* Rate predicts wakeups. Only measured service creates runnable load. */
	for (i = 0; i < vcap_irq_nr_slots; i++) {
		struct vcap_irq_slot *slot = &vcap_irq_slots[i];
		int cur = slot->cur_cpu;
		int cpu;
		unsigned long removed;
		s64 stay_cost, move_cost;

		if (slot->pinned || cur < 0 || cur >= nr_cpu_ids || !cpu_online(cur) ||
		    !slot->est_util || !dt_ms || !csnap[cur].em_table)
			continue;
		nr_hot++;

		slot->est_util = min_t(unsigned long, slot->est_util, csnap[cur].cap);
		removed = min_t(unsigned long, slot->est_util, csnap[cur].util_irq);
		removed = min(removed, csnap[cur].util_tot);
		csnap[cur].util_tot -= removed;
		vcap_irq_baseline(csnap, pdsnap);
		stay_cost = vcap_irq_eval_cpu(slot, cur, csnap, pdsnap, price);
		move_cost = mul_u64_u64_div_u64(p_ref + price, slot->move_ns,
						(u64)dt_ms * NSEC_PER_MSEC);
		for_each_cpu_and(cpu, &slot->allowed, cpu_online_mask) {
			s64 cost, gain;

			if (cpu == cur || !csnap[cpu].em_table)
				continue;

			cost = vcap_irq_eval_cpu(slot, cpu, csnap, pdsnap, price);
			gain = stay_cost - cost - move_cost;
			if (gain > best_gain) {
				best_gain = gain;
				move = slot;
				target = cpu;
			}
		}
		csnap[cur].util_tot += removed;
	}
	rcu_read_unlock();

	/* Commit the largest positive saving, independent of IRQ number.
	 * Re-evaluate the remaining candidates after observing the new
	 * affinity, domain frequency and idle states in the next sample.
	 */
	if (move) {
		int old_cpu = move->cur_cpu;

		if (vcap_irq_move(move, target)) {
			atomic_dec_if_positive(per_cpu_ptr(&vcap_irq_init_cnt, old_cpu));
			atomic_inc(per_cpu_ptr(&vcap_irq_init_cnt, target));
			vcap_irq_stat_moves++;
			if (!csnap[old_cpu].is_smallest_pd && csnap[target].is_smallest_pd)
				vcap_irq_stat_returns++;
		}
	}

	vcap_irq_stat_passes++;
	cpus_read_unlock();

	/* Adaptive deferrable cadence: back off exponentially when idle */
	if (nr_hot > 0) {
		vcap_irq_cur_interval_ms = VCAP_IRQ_INTERVAL_ACTIVE_MS;
	} else {
		vcap_irq_cur_interval_ms = min_t(unsigned int,
						 vcap_irq_cur_interval_ms << 1,
						 VCAP_IRQ_INTERVAL_IDLE_MS);
	}

	mutex_unlock(&vcap_irq_lock);

	queue_delayed_work(system_freezable_wq, &vcap_irq_work,
			   msecs_to_jiffies(vcap_irq_cur_interval_ms));
}

#ifdef CONFIG_SYSCTL
static const struct ctl_table vcap_irqbalance_sysctls[] = {
	{
		.procname	= "sched_vcap_irqbalance",
		.data		= &sysctl_sched_vcap_irqbalance,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
	{
		.procname	= "sched_vcap_irqbalance_pin_gfx",
		.data		= &sysctl_sched_vcap_irqbalance_pin_gfx,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
	{
		.procname	= "sched_vcap_irqbalance_chained",
		.data		= &sysctl_sched_vcap_irqbalance_chained,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
};
#endif

#ifdef CONFIG_DEBUG_FS
static int vcap_irqbalance_debug_show(struct seq_file *m, void *v)
{
	u32 gamma_q8 = vcap_read_global_gamma();
	unsigned int i;
	int cpu;

	mutex_lock(&vcap_irq_lock);
	seq_printf(m, "enabled=%u pin_gfx=%u chained=%u vcap=%u gamma_q8=%u interval_ms=%u\n",
		   READ_ONCE(sysctl_sched_vcap_irqbalance),
		   READ_ONCE(sysctl_sched_vcap_irqbalance_pin_gfx),
		   READ_ONCE(sysctl_sched_vcap_irqbalance_chained),
#ifdef CONFIG_SCHED_VCAP
		   READ_ONCE(sysctl_sched_vcap),
#else
		   0U,
#endif
		   gamma_q8, vcap_irq_cur_interval_ms);
	seq_printf(m, "init_placed=%lld passes=%llu moves=%llu boot_spreads=%llu returns=%llu tracked=%u\n",
		   (long long)atomic64_read(&vcap_irq_stat_init_placed),
		   vcap_irq_stat_passes, vcap_irq_stat_moves,
		   vcap_irq_stat_boot_spreads, vcap_irq_stat_returns,
		   vcap_irq_nr_slots);
	seq_puts(m, "per_cpu_irqs:");
	for_each_online_cpu(cpu)
		seq_printf(m, " cpu%d=%d", cpu,
			   atomic_read(per_cpu_ptr(&vcap_irq_init_cnt, cpu)));
	seq_putc(m, '\n');
	seq_puts(m, "IRQ   CPU   RATE/s  UTIL_Q10 MOVE_NS  FLG  NAME\n");
	for (i = 0; i < vcap_irq_nr_slots; i++) {
		const struct vcap_irq_slot *s = &vcap_irq_slots[i];

		if (!s->pinned && !s->is_chained &&
		    s->rate == 0 && s->est_util == 0)
			continue;
		seq_printf(m, "%-5u %-5d %-7u %-8u %-7llu %c%c   %s\n",
			   s->irq, s->cur_cpu, s->rate,
			   s->est_util, s->move_ns,
			   s->pinned ? 'P' : '-',
			   s->is_chained ? 'C' : '-',
			   s->name);
	}
	mutex_unlock(&vcap_irq_lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vcap_irqbalance_debug);
#endif

static int __init vcap_irqbalance_init(void)
{
	vcap_irq_csnap = kcalloc(nr_cpu_ids, sizeof(*vcap_irq_csnap), GFP_KERNEL);
	vcap_irq_pdsnap = kcalloc(nr_cpu_ids, sizeof(*vcap_irq_pdsnap), GFP_KERNEL);
	vcap_irq_live_cnt = kcalloc(nr_cpu_ids, sizeof(*vcap_irq_live_cnt), GFP_KERNEL);
	if (!vcap_irq_csnap || !vcap_irq_pdsnap || !vcap_irq_live_cnt) {
		kfree(vcap_irq_csnap);
		kfree(vcap_irq_pdsnap);
		kfree(vcap_irq_live_cnt);
		vcap_irq_csnap = NULL;
		vcap_irq_pdsnap = NULL;
		vcap_irq_live_cnt = NULL;
		return -ENOMEM;
	}

#ifdef CONFIG_SYSCTL
	register_sysctl_init("kernel", vcap_irqbalance_sysctls);
#endif
#ifdef CONFIG_DEBUG_FS
	debugfs_create_file("vcap_irqbalance", 0444, NULL, NULL,
			    &vcap_irqbalance_debug_fops);
#endif
	INIT_DEFERRABLE_WORK(&vcap_irq_work, vcap_irq_balance_work_fn);
	queue_delayed_work(system_freezable_wq, &vcap_irq_work,
			   msecs_to_jiffies(VCAP_IRQ_BOOT_DELAY_MS));
	return 0;
}
late_initcall(vcap_irqbalance_init);

#endif /* CONFIG_SMP && CONFIG_SCHED_VCAP_IRQBALANCE */
