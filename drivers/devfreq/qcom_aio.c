// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm All-In-One (AIO) PMU-driven Memory/Bus DEVFREQ Driver.
 *
 * Manages Qualcomm RPMh/ICC memory and cache interconnect domains (DDR/MC0,
 * LLCC/SH0, EPSS/OSM L3) as native Linux devfreq devices under an immutable,
 * event-driven "qcom_aio" governor:
 *
 *  - Domain OPP tables come directly from standard operating-points-v2
 *    bindings (reusing SoC llcc_bwmon_opp_table / cpu_bwmon_opp_table / l3
 *    OPPs with zero hardcoded per-SoC frequency arrays).
 *  - Per-CPU ARMv8 PMUv3 snapshots are collected locally. A short per-CPU
 *    critical section makes the counter set and its baseline indivisible.
 *    Publish memory stalls only from STALL_BACKEND_MEM. Otherwise
 *    map the measured CPU rate through the original CPU bus OPPs.
 *  - Keep the DDR latency vote separate from the refill bandwidth floor.
 *    Use the lowest bus tier satisfying each constraint.
 *  - Lockless all-CPU idle-task tracking quiesces active-only ICC votes to 0
 *    and parks the voter thread with zero polling timers when idle.
 */

#include <linux/atomic.h>
#include <linux/cpufreq.h>
#include <linux/cpuhotplug.h>
#include <linux/cpumask.h>
#include <linux/devfreq.h>
#include <linux/device.h>
#include <linux/freezer.h>
#include <linux/interconnect.h>
#include <linux/irq_work.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/perf/arm_pmuv3.h>
#include <linux/perf_event.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/reboot.h>
#include <linux/sched.h>
#include <linux/sched/topology.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qcom_aoss.h>
#include <linux/sort.h>
#include <linux/static_key.h>
#include <linux/swait.h>
#include <linux/units.h>
#include <linux/workqueue.h>
#include <asm/arch_timer.h>
#include <asm/sysreg.h>
#include <trace/hooks/sched.h>
#include <linux/devfreq-governor.h>

#define DEVFREQ_GOV_QCOM_AIO		"qcom_aio"

/* Minimum CNTPCT window for reliable cycle/stall ratios */
#define QCOM_AIO_MIN_SAMPLE_US		50

#define QCOM_AIO_CACHELINE_BYTES	64ULL

/* Architectural PMUv3 event IDs */
#define QCOM_AIO_EVT_CPU_CYCLES		ARMV8_PMUV3_PERFCTR_CPU_CYCLES
#define QCOM_AIO_EVT_L3D_REFILL		ARMV8_PMUV3_PERFCTR_L3D_CACHE_REFILL
#define QCOM_AIO_EVT_STALL_BACKEND_MEM	ARMV8_AMU_PERFCTR_STALL_BACKEND_MEM

enum qcom_aio_role {
	AIO_DOM_L3,
	AIO_DOM_LLCC,
	AIO_DOM_DDR,
	AIO_DOM_MAX
};

enum qcom_aio_pmu_slot {
	PMU_CPU_CYC,
	PMU_MEM_STALL,
	PMU_L3_REFILL,
	PMU_SLOT_MAX
};

struct pmu_stat {
	u64 cntpct;
	u64 cpu_cyc;
	u64 stall_cyc; /* STALL_BACKEND_MEM when available */
	u64 l3_refill;
};

struct aio_bus_vote {
	u32 cpu_khz;
	u32 ddr_kbps;
	u32 llcc_kbps;
	u32 l3_kbps;
	u32 floor_kbps;
};

/* Result of one PMU interval, before aggregation and user constraints. */
struct aio_cpu_vote {
	unsigned long l3;
	int ddr_idx;
	u32 ddr_kbps;
	u32 llcc_kbps;
	u32 refill_kbps;
	u32 cpu_khz;
	u32 mem_pct;
	u32 beta_q20;
	u32 mem_q20;
};

struct aio_cpu_pmu {
	struct aio_bus_vote *votes;
	unsigned int nr_votes;
	raw_spinlock_t lock;
	struct pmu_stat prev;
	struct pmu_stat sample;
	bool valid;
	bool ready;
	bool cached;
	u32 generation;
	struct aio_cpu_vote vote;

	struct perf_event *pev[PMU_SLOT_MAX];
	bool has_mem_stall;
	bool active;
};

struct qcom_aio_domain {
	struct device *dev;
	struct devfreq_dev_profile profile;
	struct devfreq *df;
	struct icc_path *path;
	enum qcom_aio_role role;

	/* Ascending frequency/bandwidth OPP tables */
	unsigned long *tbl;	/* devfreq units (Hz if opp-hz, else kBps) */
	u32 *kbps;		/* exact ICC peak_bw in kBps for each tier */
	u32 nr_freqs;

	/* Current active state */
	u32 cur_idx;
	unsigned long cur_val;
	u32 cur_kbps;
	bool voted;

	/* Userspace devfreq min/max limits (indices into tbl[]) */
	atomic_t user_min_idx;
	atomic_t user_max_idx;
};

struct opp_pair {
	unsigned long val;
	u32 kbps;
};

static struct qcom_aio_domain *aio_doms[AIO_DOM_MAX];
static unsigned int aio_expected_mask;
static struct device *aio_root_dev;
static struct task_struct *aio_thread;

static DEFINE_PER_CPU(struct aio_cpu_pmu, aio_pmu);
DEFINE_PER_CPU(u32, qcom_aio_beta_q20);
DEFINE_PER_CPU(u32, qcom_aio_mem_q20);
EXPORT_PER_CPU_SYMBOL_GPL(qcom_aio_mem_q20);
static unsigned int aio_max_cpu_khz;

static DEFINE_STATIC_KEY_FALSE(aio_ready);
static DECLARE_SWAIT_QUEUE_HEAD(aio_waitq);
static struct irq_work aio_kick_work;
static int aio_cpuhp_state;

/* Lockless CPU tracking bitmasks (mobile ARM64 <= 32 CPUs) */
static atomic_t busy_cpus = ATOMIC_INIT(0);
static_assert(NR_CPUS <= sizeof(atomic_t) * BITS_PER_BYTE);

static atomic_long_t last_tick = ATOMIC_LONG_INIT(0);
static atomic_t aio_pending = ATOMIC_INIT(0);
static bool aio_quiescent = true;

/* Lossless CNTPCT <-> ns conversion constants */
static u64 cntpct_rate __read_mostly;
static u64 cntpct_mult __read_mostly;
static u64 cntpct_div __read_mostly;
static u64 min_sample_cntpct __read_mostly;

/* Auto-calibrated L3 frequency ratio (Hz per L3 unit), like tensor_aio DSU */
static u64 l3_scale_num __read_mostly;
static u64 l3_scale_den __read_mostly;

/* Diagnostics */
static u64 aio_eval_count;
static u64 aio_quiesce_count;
static u32 aio_last_bw_kbps;

/* Optional AOSS QMP channel for DDR perfmode latency state (async worker) */
static struct qmp *aio_qmp;
static DEFINE_MUTEX(aio_qmp_lock);
static bool aio_perfmode_on;
static bool aio_perfmode_broken;
static atomic_t aio_perfmode_want = ATOMIC_INIT(0);
static void qcom_aio_qmp_work_fn(struct work_struct *work);
static DECLARE_WORK(aio_qmp_work, qcom_aio_qmp_work_fn);

/* ---- CNTPCT arithmetic helpers ---- */

static inline u64 cntpct_to_ns(u64 cntpct)
{
	return div64_u64(cntpct * cntpct_mult, cntpct_div);
}

static inline u64 ns_to_cntpct(u64 ns)
{
	return DIV64_U64_ROUND_UP(ns * cntpct_div, cntpct_mult);
}

static inline u64 cyc_per_cntpct_to_hz(u64 cyc, u64 cntpct)
{
	return mult_frac(cyc, cntpct_rate, cntpct);
}

static void calc_cntpct_arith(void)
{
	int cd;

	cntpct_rate = arch_timer_get_rate();
	cntpct_mult = NSEC_PER_SEC;
	cntpct_div = cntpct_rate;
	for (cd = 10; cd > 1; cd--) {
		while (!(cntpct_mult % cd) && !(cntpct_div % cd)) {
			cntpct_div /= cd;
			cntpct_mult /= cd;
		}
	}

	min_sample_cntpct = max_t(u64, 1,
				  ns_to_cntpct(QCOM_AIO_MIN_SAMPLE_US * NSEC_PER_USEC));
}

static void aio_clear_stall(int cpu)
{
	WRITE_ONCE(per_cpu(qcom_aio_beta_q20, cpu), 0);
	WRITE_ONCE(per_cpu(qcom_aio_mem_q20, cpu), 0);
}

/* Caller holds pmu->lock. An in-flight worker may still be solving an
 * interval from before this idle edge, counter failure or hotplug event.
 */
static void aio_invalidate_sample(struct aio_cpu_pmu *pmu, int cpu)
{
	pmu->generation++;
	pmu->valid = false;
	pmu->cached = false;
	pmu->ready = false;
	aio_clear_stall(cpu);
}

/* Local producer, interrupts disabled. Discard the entire interval on a
 * pinned-event failure, including its baseline, before subtracting counters.
 */
static void pmu_sample_cpu(int cpu, bool reset)
{
	struct aio_cpu_pmu *pmu = &per_cpu(aio_pmu, cpu);
	struct pmu_stat s = { .cntpct = __arch_counter_get_cntpct() };
	bool ok;

	/* Pair with event publication in qcom_aio_cpuhp_up(). */
	if (!smp_load_acquire(&pmu->active))
		return;

	ok = !perf_event_read_local(pmu->pev[PMU_CPU_CYC], &s.cpu_cyc, NULL, NULL);
	if (ok && pmu->pev[PMU_MEM_STALL])
		ok = !perf_event_read_local(pmu->pev[PMU_MEM_STALL], &s.stall_cyc,
					     NULL, NULL);
	if (ok && pmu->pev[PMU_L3_REFILL])
		ok = !perf_event_read_local(pmu->pev[PMU_L3_REFILL], &s.l3_refill, NULL, NULL);

	raw_spin_lock(&pmu->lock);
	if (!ok || reset || !pmu->valid || s.cntpct < pmu->sample.cntpct ||
	    s.cpu_cyc < pmu->sample.cpu_cyc ||
	    s.stall_cyc < pmu->sample.stall_cyc || s.l3_refill < pmu->sample.l3_refill) {
		pmu->prev = s;
		aio_invalidate_sample(pmu, cpu);
	} else if (s.cntpct - pmu->prev.cntpct >= min_sample_cntpct) {
		pmu->ready = true;
	}
	pmu->sample = s;
	pmu->valid = ok;
	raw_spin_unlock(&pmu->lock);
}

static inline bool is_aio_idle_task(struct task_struct *t)
{
	return is_idle_task(t) || t == aio_thread;
}

static void qcom_aio_kick_irq_work(struct irq_work *work)
{
	swake_up_one(&aio_waitq);
}

/* Wakeups are coalesced. Only the consumer clears pending, even when an
 * idle request has already been superseded by a wakeup on a different CPU.
 */
static void aio_request_update(void)
{
	if (!atomic_xchg(&aio_pending, 1))
		irq_work_queue(&aio_kick_work);
}

static void qcom_aio_tick_entry(void *data, struct rq *rq)
{
	int cpu = raw_smp_processor_id();
	unsigned long now = jiffies;

	if (!static_branch_unlikely(&aio_ready) || !cpu_active(cpu) ||
	    is_aio_idle_task(current))
		return;

	atomic_or(BIT(cpu), &busy_cpus);
	pmu_sample_cpu(cpu, false);
	if (atomic_long_xchg(&last_tick, now) != now)
		aio_request_update();
}

static void qcom_aio_schedule(void *data, struct task_struct *prev,
			      struct task_struct *next, struct rq *rq)
{
	int cpu = raw_smp_processor_id();

	if (!static_branch_unlikely(&aio_ready) || !cpu_active(cpu))
		return;

	/* Preempting the last client to run the voter is not an idle edge.
	 * Preserve the busy bit across client -> voter -> client, and clear
	 * it only on a real switch to the idle task.
	 */
	if (next == aio_thread)
		return;
	if (is_idle_task(next)) {
		struct aio_cpu_pmu *pmu = &per_cpu(aio_pmu, cpu);

		raw_spin_lock(&pmu->lock);
		aio_invalidate_sample(pmu, cpu);
		raw_spin_unlock(&pmu->lock);
		/* Wake immediately only on full-system quiescence (1 -> 0). */
		if (atomic_fetch_andnot(BIT(cpu), &busy_cpus) == BIT(cpu))
			aio_request_update();
	} else if (is_aio_idle_task(prev) && !(atomic_read(&busy_cpus) & BIT(cpu))) {
		/* Exclude WFI time. Wake immediately only when leaving full quiescence (0 -> 1). */
		pmu_sample_cpu(cpu, true);
		if (!atomic_fetch_or(BIT(cpu), &busy_cpus))
			aio_request_update();
	}
}

/* ---- CPU hotplug PMU lifecycle ---- */

static void release_cpu_pevs(struct aio_cpu_pmu *pmu)
{
	int i;

	for (i = PMU_SLOT_MAX - 1; i >= 0; i--) {
		if (pmu->pev[i]) {
			perf_event_release_kernel(pmu->pev[i]);
			pmu->pev[i] = NULL;
		}
	}
}

static bool cpu_supports_stall_backend_mem(void)
{
	u64 pmceid0 = read_sysreg(pmceid0_el0);
	u32 ext_id = QCOM_AIO_EVT_STALL_BACKEND_MEM - 0x4000;

	return !!(pmceid0 & BIT_ULL(32 + ext_id));
}

static int create_cpu_pevs(unsigned int cpu, struct aio_cpu_pmu *pmu)
{
	struct perf_event_attr attr = {
		.type = PERF_TYPE_RAW,
		.size = sizeof(attr),
		.pinned = 1,
		.config1 = 0x1, /* request 64-bit counter */
	};
	struct perf_event *pev;

	attr.config = QCOM_AIO_EVT_CPU_CYCLES;
	pev = perf_event_create_kernel_counter(&attr, cpu, NULL, NULL, NULL);
	if (IS_ERR(pev))
		return PTR_ERR(pev);
	pmu->pev[PMU_CPU_CYC] = pev;

	/* Use native STALL_BACKEND_MEM (0x4005) only if hardware implements it */
	pmu->has_mem_stall = false;
	if (cpu_supports_stall_backend_mem()) {
		attr.config = QCOM_AIO_EVT_STALL_BACKEND_MEM;
		pev = perf_event_create_kernel_counter(&attr, cpu, NULL,
						       NULL, NULL);
		if (!IS_ERR(pev)) {
			pmu->pev[PMU_MEM_STALL] = pev;
			pmu->has_mem_stall = true;
		}
	}

	/* Generic backend stalls also include non-memory dependencies. */
	attr.config = QCOM_AIO_EVT_L3D_REFILL;
	pev = perf_event_create_kernel_counter(&attr, cpu, NULL, NULL, NULL);
	if (IS_ERR(pev)) {
		release_cpu_pevs(pmu);
		return PTR_ERR(pev);
	}
	pmu->pev[PMU_L3_REFILL] = pev;

	return 0;
}

static int qcom_aio_cpuhp_up(unsigned int cpu)
{
	struct aio_cpu_pmu *pmu = &per_cpu(aio_pmu, cpu);
	int ret;

	ret = create_cpu_pevs(cpu, pmu);
	if (ret) {
		pr_warn("qcom_aio: CPU%u PMU unavailable (%d), using DT votes\n", cpu, ret);
		return 0;
	}
	/* Publish all event pointers before enabling local sampling. */
	smp_store_release(&pmu->active, true);
	return 0;
}

static int qcom_aio_cpuhp_down(unsigned int cpu)
{
	struct aio_cpu_pmu *pmu = &per_cpu(aio_pmu, cpu);
	unsigned long flags;

	raw_spin_lock_irqsave(&pmu->lock, flags);
	WRITE_ONCE(pmu->active, false);
	aio_invalidate_sample(pmu, cpu);
	raw_spin_unlock_irqrestore(&pmu->lock, flags);
	if ((atomic_fetch_andnot(BIT(cpu), &busy_cpus) & BIT(cpu)) &&
	    static_branch_unlikely(&aio_ready))
		aio_request_update();
	release_cpu_pevs(pmu);
	return 0;
}

/* ---- OPP table lookup & domain voting helpers ---- */

static u32 find_kbps_ceil_idx(const struct qcom_aio_domain *dom, u32 target_kbps)
{
	u32 i;

	for (i = 0; i < dom->nr_freqs; i++) {
		if (dom->kbps[i] >= target_kbps)
			return i;
	}
	return dom->nr_freqs - 1;
}

static u32 find_val_ceil_idx(const struct qcom_aio_domain *dom, unsigned long val)
{
	u32 i;

	for (i = 0; i < dom->nr_freqs; i++) {
		if (dom->tbl[i] >= val)
			return i;
	}
	return dom->nr_freqs - 1;
}

static u32 find_val_floor_idx(const struct qcom_aio_domain *dom, unsigned long val)
{
	int i;

	for (i = (int)dom->nr_freqs - 1; i >= 0; i--) {
		if (dom->tbl[i] <= val)
			return (u32)i;
	}
	return 0;
}

static void qcom_aio_apply_domain(struct qcom_aio_domain *dom,
				  u32 idx, bool active)
{
	u32 umin, umax, target_idx, target_kbps;
	unsigned long target_val;

	if (!dom)
		return;

	umin = atomic_read(&dom->user_min_idx);
	umax = atomic_read(&dom->user_max_idx);
	if (umin > umax)
		umin = umax;

	if (active) {
		target_idx = clamp(idx, umin, umax);
		target_kbps = dom->kbps[target_idx];
	} else {
		target_idx = umin;
		/* Release active-only ICC vote unless userspace pinned min_freq */
		target_kbps = umin ? dom->kbps[umin] : 0;
	}

	target_val = dom->tbl[target_idx];

	if (target_kbps != dom->cur_kbps || target_idx != dom->cur_idx ||
	    dom->voted != active) {
		if (target_kbps != dom->cur_kbps) {
			if (icc_set_bw(dom->path, 0, target_kbps))
				return;
		}
		dom->cur_idx = target_idx;
		dom->voted = active;
		WRITE_ONCE(dom->cur_kbps, target_kbps);
		WRITE_ONCE(dom->cur_val, target_val);

		if (dom->df) {
			mutex_lock(&dom->df->lock);
			if (dom->df->previous_freq != target_val) {
				devfreq_update_status(dom->df, target_val);
				dom->df->previous_freq = target_val;
			}
			mutex_unlock(&dom->df->lock);
		}
	}
}

static void qcom_aio_qmp_sync_locked(bool on)
{
	int ret;

	if (!aio_qmp || aio_perfmode_broken || aio_perfmode_on == on)
		return;

	ret = qmp_send(aio_qmp, "{class: ddr, perfmode: %s}",
		       on ? "on" : "off");
	if (ret) {
		dev_warn(aio_root_dev,
			 "DDR perfmode %s QMP failed (%d), disabling\n",
			 on ? "on" : "off", ret);
		WRITE_ONCE(aio_perfmode_broken, true);
	} else {
		WRITE_ONCE(aio_perfmode_on, on);
	}
}

static void qcom_aio_qmp_work_fn(struct work_struct *work)
{
	mutex_lock(&aio_qmp_lock);
	qcom_aio_qmp_sync_locked(atomic_read(&aio_perfmode_want));
	mutex_unlock(&aio_qmp_lock);
}

static void qcom_aio_set_perfmode(bool on)
{
	if (!READ_ONCE(aio_qmp) || READ_ONCE(aio_perfmode_broken))
		return;

	/* A request can reverse while qmp_send() is still in flight. */
	if (atomic_xchg(&aio_perfmode_want, on) != on)
		queue_work(system_dfl_wq, &aio_qmp_work);
}

static void qcom_aio_quiesce(void)
{
	int i, cpu;

	qcom_aio_set_perfmode(false);

	for (i = 0; i < AIO_DOM_MAX; i++)
		qcom_aio_apply_domain(aio_doms[i], 0, false);

	for_each_possible_cpu(cpu)
		aio_clear_stall(cpu);

	WRITE_ONCE(aio_quiescent, true);
	aio_quiesce_count++;
}

/* ---- CPU work projection and bus voting ---- */

/*
 * At the CPU policy rate f, preserve the service observed at f0 and B0:
 *
 *   (1 - beta) * f0 / f + beta * B0 / B <= 1
 *
 * The minimum feasible B is a ceiling lookup. If computation alone
 * consumes the budget, use the firmware map instead of maxing DDR.
 */
static int aio_ddr_service_vote(const struct qcom_aio_domain *ddr, u32 cur,
				u32 f0, u32 f, u32 beta)
{
	u64 budget = (u64)f << 20;
	u64 compute = (u64)f0 * (BIT(20) - beta);
	u64 available, required;

	if (!beta || budget <= compute)
		return -1;

	available = div64_u64(budget - compute, f);
	if (!available)
		return -1;
	required = DIV_ROUND_UP_ULL((u64)ddr->kbps[cur] * beta, available);
	return find_kbps_ceil_idx(ddr, min_t(u64, required, U32_MAX));
}

static int ddr_cpu_vote(struct qcom_aio_domain *ddr,
			struct aio_cpu_vote *result,
			const struct pmu_stat *delta,
			int cpu, u32 cur)
{
	struct cpufreq_policy *pol __free(put_cpufreq_policy) = cpufreq_cpu_get(cpu);
	u64 cpu_hz, mem_hz, c_khz, m_khz, rem_khz, q20;
	u32 target = pol ? READ_ONCE(pol->cur) : 0;
	int idx;

	cpu_hz = cyc_per_cntpct_to_hz(delta->cpu_cyc, delta->cntpct);
	c_khz = div_u64(cpu_hz, HZ_PER_KHZ);
	result->cpu_khz = target ?: c_khz;
	mem_hz = min(cpu_hz, cyc_per_cntpct_to_hz(delta->stall_cyc, delta->cntpct));
	if (!mem_hz || !c_khz)
		return -1;

	/* Publish the measured interval, independent of the next CPU OPP. */
	result->mem_pct = div64_u64(mem_hz * 100ULL, cpu_hz);
	result->beta_q20 = div64_u64(mem_hz << 20, cpu_hz);
	m_khz = div_u64(mem_hz, HZ_PER_KHZ);
	rem_khz = max_t(u64, c_khz - m_khz, 1);
	q20 = div64_u64((m_khz * 1000ULL) << 20, rem_khz * c_khz);
	result->mem_q20 = min_t(u64, q20, U32_MAX);

	/* Cache hits alone provide no evidence for a DDR latency vote. */
	if (!delta->l3_refill || !target || !pol->freq_table)
		return -1;

	/* Quantize the baseline to avoid stepping up on counter rounding. */
	idx = cpufreq_frequency_table_target(pol, c_khz, pol->cpuinfo.min_freq,
					     pol->cpuinfo.max_freq, CPUFREQ_RELATION_C);
	if (idx < 0)
		return -1;
	return aio_ddr_service_vote(ddr, cur, pol->freq_table[idx].frequency,
				    target, result->beta_q20);
}

/* The two Kona frequency groups have different ceiling breakpoints.
 * Rows contain CPU kHz and four ICC peak requests in kB/s.
 */
static int aio_load_bus_map(struct device *dev, struct aio_cpu_pmu *pmu,
			    unsigned int domain)
{
	struct device_node *map __free(device_node) =
		of_parse_phandle(dev->of_node, "qcom,cpu-bus-maps", domain);
	const __be32 *data;
	int len, i;

	if (!map)
		return -EINVAL;
	data = of_get_property(map, "qcom,core-dev-table", &len);
	if (!data || len <= 0 || len % (5 * sizeof(*data)))
		return -EINVAL;

	pmu->nr_votes = len / (5 * sizeof(*data));
	pmu->votes = devm_kcalloc(dev, pmu->nr_votes, sizeof(*pmu->votes), GFP_KERNEL);
	if (!pmu->votes)
		return -ENOMEM;

	for (i = 0; i < pmu->nr_votes; i++, data += 5) {
		struct aio_bus_vote *v = &pmu->votes[i];

		v->cpu_khz = be32_to_cpu(data[0]);
		v->ddr_kbps = be32_to_cpu(data[1]);
		v->llcc_kbps = be32_to_cpu(data[2]);
		v->l3_kbps = be32_to_cpu(data[3]);
		v->floor_kbps = be32_to_cpu(data[4]);
		if (!v->cpu_khz || !v->ddr_kbps || !v->llcc_kbps || !v->l3_kbps ||
		    v->floor_kbps > v->ddr_kbps || (i && v->cpu_khz <= v[-1].cpu_khz))
			return -EINVAL;
	}
	return 0;
}

static int aio_init_bus_votes(struct device *dev, int cpu)
{
	struct aio_cpu_pmu *pmu = &per_cpu(aio_pmu, cpu);
	struct device_node *np __free(device_node) = of_cpu_device_node_get(cpu);
	struct device_node *table __free(device_node) = NULL;
	bool mapped = of_property_present(dev->of_node, "qcom,cpu-bus-maps");
	unsigned int count, domain;

	if (!mapped && !of_property_present(dev->of_node, "qcom,fallback-opps"))
		return 0;
	if (of_property_read_u32_index(np, "qcom,freq-domain", 1, &domain))
		return -EINVAL;
	if (mapped)
		return aio_load_bus_map(dev, pmu, domain);

	/* Compatibility with DTs carrying only the original CPU OPP pairs. */
	table = of_parse_phandle(dev->of_node, "qcom,fallback-opps", domain);
	if (!table)
		return -EINVAL;
	count = of_get_available_child_count(table);
	pmu->votes = devm_kcalloc(dev, count, sizeof(*pmu->votes), GFP_KERNEL);
	if (!pmu->votes)
		return -ENOMEM;
	pmu->nr_votes = 0;
	for_each_available_child_of_node_scoped(table, opp) {
		struct aio_bus_vote *v = &pmu->votes[pmu->nr_votes];
		u32 bw[2];
		u64 hz;

		if (of_property_read_u64(opp, "opp-hz", &hz) ||
		    of_property_read_u32_array(opp, "opp-peak-kBps", bw, 2))
			continue;
		v->cpu_khz = div_u64(hz, HZ_PER_KHZ);
		v->ddr_kbps = bw[0];
		v->llcc_kbps = bw[0];
		v->l3_kbps = bw[1];
		pmu->nr_votes++;
	}
	return pmu->nr_votes ? 0 : -EINVAL;
}

static const struct aio_bus_vote *aio_bus_vote(const struct aio_cpu_pmu *pmu,
					       unsigned int khz)
{
	const struct aio_bus_vote *best = NULL;
	unsigned int i;

	/* Ceiling lookup, saturating at the highest firmware tier. */
	for (i = 0; i < pmu->nr_votes; i++) {
		const struct aio_bus_vote *v = &pmu->votes[i];

		if (!best || (best->cpu_khz < khz && v->cpu_khz > best->cpu_khz) ||
		    (v->cpu_khz >= khz && v->cpu_khz < best->cpu_khz))
			best = v;
	}
	return best;
}

static void aio_map_vote(const struct aio_cpu_pmu *pmu, struct aio_cpu_vote *v,
			 bool cold, bool refill, bool native)
{
	const struct aio_bus_vote *bus = aio_bus_vote(pmu, v->cpu_khz);
	struct qcom_aio_domain *l3 = aio_doms[AIO_DOM_L3];

	if (!bus) {
		if (l3 && l3_scale_den)
			v->l3 = div64_u64((u64)v->cpu_khz * HZ_PER_KHZ * l3_scale_num,
					  l3_scale_den);
		return;
	}

	if (l3)
		v->l3 = l3->tbl[find_kbps_ceil_idx(l3, bus->l3_kbps)];

	/* Cache-resident work still has a compute floor. */
	v->ddr_kbps = bus->floor_kbps;
	if (cold || refill) {
		v->llcc_kbps = bus->llcc_kbps;
		if (cold || !native)
			v->ddr_kbps = bus->ddr_kbps;
	}
}

/* Ticks on different CPUs and QoS changes can trigger multiple passes
 * between samples. Reuse a completed vote, never reproject the same delta
 * against a different DDR OPP. Only the voter thread consumes samples.
 */
static bool aio_cpu_vote(int cpu, struct qcom_aio_domain *ddr,
			 struct aio_cpu_vote *v)
{
	struct aio_cpu_pmu *pmu = &per_cpu(aio_pmu, cpu);
	struct pmu_stat delta;
	unsigned long flags;
	u32 generation;
	bool native;
	u64 ns;

	raw_spin_lock_irqsave(&pmu->lock, flags);
	if (!pmu->ready) {
		if (pmu->cached) {
			*v = pmu->vote;
			raw_spin_unlock_irqrestore(&pmu->lock, flags);
			return true;
		}
		raw_spin_unlock_irqrestore(&pmu->lock, flags);
		goto cold;
	}

	generation = pmu->generation;
	native = pmu->has_mem_stall;
	delta.cntpct = pmu->sample.cntpct - pmu->prev.cntpct;
	delta.cpu_cyc = pmu->sample.cpu_cyc - pmu->prev.cpu_cyc;
	delta.stall_cyc = pmu->sample.stall_cyc - pmu->prev.stall_cyc;
	delta.l3_refill = pmu->sample.l3_refill - pmu->prev.l3_refill;
	pmu->prev = pmu->sample;
	pmu->ready = false;
	if (!delta.cpu_cyc || !delta.cntpct) {
		pmu->cached = false;
		aio_clear_stall(cpu);
		raw_spin_unlock_irqrestore(&pmu->lock, flags);
		goto cold;
	}
	raw_spin_unlock_irqrestore(&pmu->lock, flags);

	*v = (struct aio_cpu_vote){};
	v->ddr_idx = ddr_cpu_vote(ddr, v, &delta, cpu, ddr->cur_idx);
	aio_map_vote(pmu, v, false, delta.l3_refill, native && (!v->beta_q20 || v->ddr_idx >= 0));
	ns = cntpct_to_ns(delta.cntpct);
	if (delta.l3_refill && ns)
		v->refill_kbps = min_t(u64, U32_MAX,
			mul_u64_u64_div_u64(delta.l3_refill,
					    QCOM_AIO_CACHELINE_BYTES * 1000000ULL, ns));

	raw_spin_lock_irqsave(&pmu->lock, flags);
	if (generation != pmu->generation) {
		raw_spin_unlock_irqrestore(&pmu->lock, flags);
		goto cold;
	}
	pmu->vote = *v;
	pmu->cached = true;
	WRITE_ONCE(per_cpu(qcom_aio_beta_q20, cpu), v->beta_q20);
	WRITE_ONCE(per_cpu(qcom_aio_mem_q20, cpu), v->mem_q20);
	raw_spin_unlock_irqrestore(&pmu->lock, flags);
	return true;

cold:
	if (!(atomic_read(&busy_cpus) & BIT(cpu)))
		return false;
	*v = (struct aio_cpu_vote){ .cpu_khz = cpufreq_quick_get(cpu), .ddr_idx = -1 };
	aio_map_vote(pmu, v, true, false, false);
	return true;
}

static void qcom_aio_work(void)
{
	struct qcom_aio_domain *ddr = aio_doms[AIO_DOM_DDR];
	struct qcom_aio_domain *llcc = aio_doms[AIO_DOM_LLCC];
	struct qcom_aio_domain *l3 = aio_doms[AIO_DOM_L3];
	unsigned long cpus, l3_req_val = 0;
	u64 total_refill_kbps = 0;
	int ddr_vote = -1;
	u32 ddr_kbps = 0, llcc_kbps = 0, channel_kbps;
	bool latency_vote = false;
	int cpu;

	/* Fast path: all non-aio CPUs went idle */
	cpus = (unsigned int)atomic_read(&busy_cpus);
	if (!cpus) {
		WRITE_ONCE(aio_last_bw_kbps, 0);
		qcom_aio_quiesce();
		return;
	}

	WRITE_ONCE(aio_quiescent, false);
	for_each_cpu(cpu, to_cpumask(&cpus)) {
		struct aio_cpu_vote v;

		if (!aio_cpu_vote(cpu, ddr, &v))
			continue;
		ddr_vote = max(ddr_vote, v.ddr_idx);
		latency_vote |= v.ddr_idx > 0;
		ddr_kbps = max(ddr_kbps, v.ddr_kbps);
		llcc_kbps = max(llcc_kbps, v.llcc_kbps);
		l3_req_val = max(l3_req_val, v.l3);
		total_refill_kbps += v.refill_kbps;
	}

	/*
	 * L3 refills measure aggregate traffic to LLCC, including LLCC hits.
	 * Both SM8250 RPMh paths have four channels. Peak votes use the
	 * per-channel width, while EPSS L3 has one 32-byte interface.
	 * Without an LLCC miss counter, use refill traffic as an upper
	 * estimate of read bandwidth reaching DDR.
	 */
	WRITE_ONCE(aio_last_bw_kbps, (u32)min_t(u64, total_refill_kbps, U32_MAX));
	channel_kbps = min_t(u64, DIV_ROUND_UP_ULL(total_refill_kbps, 4), U32_MAX);
	ddr_kbps = max(ddr_kbps, channel_kbps);
	llcc_kbps = max(llcc_kbps, channel_kbps);
	if (ddr_kbps)
		ddr_vote = max_t(int, ddr_vote, find_kbps_ceil_idx(ddr, ddr_kbps));

	if (l3) {
		int l3_vote = -1;

		if (l3_req_val)
			l3_vote = find_val_ceil_idx(l3, l3_req_val);
		if (total_refill_kbps) {
			u32 target = min_t(u64, total_refill_kbps, U32_MAX);

			l3_vote = max_t(int, l3_vote, find_kbps_ceil_idx(l3, target));
		}

		if (l3_vote >= 0)
			qcom_aio_apply_domain(l3, (u32)l3_vote, true);
		else
			qcom_aio_apply_domain(l3, 0, false);
	}

	/* Each domain has its own latency map and bandwidth constraint. */
	if (llcc)
		qcom_aio_apply_domain(llcc, find_kbps_ceil_idx(llcc, llcc_kbps),
				      llcc_kbps != 0);
	qcom_aio_apply_domain(ddr, max(ddr_vote, 0), ddr_vote >= 0);
	qcom_aio_set_perfmode(latency_vote && ddr->voted);

	aio_eval_count++;
}

static int qcom_aio_init_runtime(void)
{
	int ret, cpu;

	for_each_possible_cpu(cpu)
		raw_spin_lock_init(&per_cpu(aio_pmu, cpu).lock);
	calc_cntpct_arith();
	init_irq_work(&aio_kick_work, qcom_aio_kick_irq_work);

	ret = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "devfreq/qcom_aio:online",
				qcom_aio_cpuhp_up, qcom_aio_cpuhp_down);
	if (ret < 0)
		return ret;
	aio_cpuhp_state = ret;

	ret = register_trace_android_rvh_tick_entry(qcom_aio_tick_entry, NULL);
	if (ret)
		goto err_cpuhp;

	ret = register_trace_android_rvh_schedule(qcom_aio_schedule, NULL);
	if (ret)
		goto err_cpuhp;

	static_branch_enable(&aio_ready);
	return 0;

err_cpuhp:
	cpuhp_remove_state(aio_cpuhp_state);
	aio_cpuhp_state = 0;
	return ret;
}

static void qcom_aio_pin_efficiency_cpus(void)
{
	cpumask_t eff_mask;
	unsigned long min_cap = ULONG_MAX;
	int cpu;

	for_each_possible_cpu(cpu) {
		unsigned long cap = arch_scale_cpu_capacity(cpu);

		if (cap && cap < min_cap)
			min_cap = cap;
	}

	if (min_cap == ULONG_MAX)
		return;

	cpumask_clear(&eff_mask);
	for_each_possible_cpu(cpu) {
		if (arch_scale_cpu_capacity(cpu) == min_cap)
			cpumask_set_cpu(cpu, &eff_mask);
	}

	if (!cpumask_empty(&eff_mask) &&
	    !cpumask_equal(&eff_mask, cpu_possible_mask))
		set_cpus_allowed_ptr(current, &eff_mask);
}

static int qcom_aio_thread_fn(void *data)
{
	sched_set_fifo_low(current);
	qcom_aio_pin_efficiency_cpus();
	set_freezable();

	while (!kthread_should_stop()) {
		DECLARE_SWAITQUEUE(wait);

		while (!kthread_should_stop()) {
			prepare_to_swait_exclusive(&aio_waitq, &wait,
						   TASK_IDLE | TASK_FREEZABLE);
			if (kthread_should_stop() || atomic_xchg(&aio_pending, 0))
				break;
			schedule();
		}
		finish_swait(&aio_waitq, &wait);

		if (kthread_should_stop())
			break;

		qcom_aio_work();
	}

	qcom_aio_quiesce();
	return 0;
}

/* ---- Devfreq governor & callbacks ---- */

static int qcom_aio_df_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct qcom_aio_domain *dom = dev_get_drvdata(dev);

	*freq = READ_ONCE(dom->cur_val);
	return 0;
}

static int qcom_aio_df_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct qcom_aio_domain *dom = dev_get_drvdata(dev);
	struct devfreq *df = dom->df;
	unsigned long min_v, max_v;
	s32 qos_min, qos_max;
	u32 min_idx, max_idx;

	if (unlikely(!df))
		return 0;

	qos_min = dev_pm_qos_read_value(dev, DEV_PM_QOS_MIN_FREQUENCY);
	min_v = (unsigned long)qos_min * HZ_PER_KHZ;
	min_idx = find_val_ceil_idx(dom, min_v);

	qos_max = dev_pm_qos_read_value(dev, DEV_PM_QOS_MAX_FREQUENCY);
	if (qos_max == PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE)
		max_idx = dom->nr_freqs - 1;
	else {
		max_v = (unsigned long)qos_max * HZ_PER_KHZ;
		max_idx = find_val_floor_idx(dom, max_v);
	}

	if (min_idx > max_idx)
		min_idx = max_idx;

	atomic_set(&dom->user_min_idx, min_idx);
	atomic_set(&dom->user_max_idx, max_idx);

	*freq = clamp(READ_ONCE(dom->cur_val), dom->tbl[min_idx], dom->tbl[max_idx]);
	if (static_branch_likely(&aio_ready))
		aio_request_update();
	return 0;
}

static int devfreq_qcom_aio_target(struct devfreq *df, unsigned long *freq)
{
	*freq = DEVFREQ_MIN_FREQ;
	return 0;
}

static int devfreq_qcom_aio_handler(struct devfreq *df, unsigned int event,
				    void *data)
{
	return 0;
}

static struct devfreq_governor devfreq_qcom_aio = {
	.name = DEVFREQ_GOV_QCOM_AIO,
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE | DEVFREQ_GOV_FLAG_IRQ_DRIVEN,
	.get_target_freq = devfreq_qcom_aio_target,
	.event_handler = devfreq_qcom_aio_handler,
};

/* ---- Root sysfs diagnostics ---- */

static const char *role_name(enum qcom_aio_role role)
{
	switch (role) {
	case AIO_DOM_L3:
		return "l3";
	case AIO_DOM_LLCC:
		return "llcc";
	case AIO_DOM_DDR:
		return "ddr";
	default:
		return "unknown";
	}
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	int len = 0, i, cpu;

	len += sysfs_emit_at(buf, len,
			     "quiescent=%d busy_cpus=0x%x bw_kbps=%u perfmode=%d evals=%llu quiesces=%llu\n",
			     READ_ONCE(aio_quiescent), atomic_read(&busy_cpus),
			     READ_ONCE(aio_last_bw_kbps),
			     READ_ONCE(aio_perfmode_on),
			     aio_eval_count, aio_quiesce_count);

	for (i = 0; i < AIO_DOM_MAX; i++) {
		struct qcom_aio_domain *dom = aio_doms[i];

		if (!dom)
			continue;
		len += sysfs_emit_at(buf, len,
				     "%s: voted=%d val=%lu kbps=%u idx=%u/%u\n",
				     role_name(dom->role), dom->voted,
				     READ_ONCE(dom->cur_val),
				     READ_ONCE(dom->cur_kbps),
				     dom->cur_idx, dom->nr_freqs - 1);
	}

	for_each_possible_cpu(cpu) {
		struct aio_cpu_pmu *pmu = &per_cpu(aio_pmu, cpu);

		len += sysfs_emit_at(buf, len,
				     "cpu%d: active=%d mode=%s khz=%u mem_pct=%u cached=%d\n",
				     cpu, READ_ONCE(pmu->active),
				     !READ_ONCE(pmu->active) ? "dt" :
				     pmu->has_mem_stall ? "mem_stall" : "l3_refill",
				     READ_ONCE(pmu->vote.cpu_khz), READ_ONCE(pmu->vote.mem_pct),
				     READ_ONCE(pmu->cached));
	}

	return len;
}
static DEVICE_ATTR_RO(status);

static struct attribute *qcom_aio_root_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(qcom_aio_root);

/* ---- OPP table parsing (standard operating-points-v2) ---- */

static int cmp_opp_pair(const void *a, const void *b)
{
	const struct opp_pair *pa = a;
	const struct opp_pair *pb = b;

	if (pa->val < pb->val)
		return -1;
	if (pa->val > pb->val)
		return 1;
	return 0;
}

static int parse_opp_table(struct device *dev, struct qcom_aio_domain *dom)
{
	struct device_node *opp_np, *child;
	struct opp_pair *pairs;
	u32 cnt = 0, i;

	opp_np = of_parse_phandle(dev->of_node, "operating-points-v2", 0);
	if (!opp_np) {
		dev_err(dev, "missing operating-points-v2\n");
		return -EINVAL;
	}

	for_each_available_child_of_node(opp_np, child) {
		if (of_property_present(child, "opp-peak-kBps"))
			cnt++;
	}

	if (cnt < 2) {
		of_node_put(opp_np);
		dev_err(dev, "need at least 2 OPP entries with opp-peak-kBps\n");
		return -EINVAL;
	}

	pairs = kcalloc(cnt, sizeof(*pairs), GFP_KERNEL);
	if (!pairs) {
		of_node_put(opp_np);
		return -ENOMEM;
	}

	i = 0;
	for_each_available_child_of_node(opp_np, child) {
		u32 kbps;
		u64 hz;

		if (of_property_read_u32(child, "opp-peak-kBps", &kbps))
			continue;

		if (!of_property_read_u64(child, "opp-hz", &hz))
			pairs[i].val = (unsigned long)hz;
		else
			pairs[i].val = (unsigned long)kbps;
		pairs[i].kbps = kbps;
		i++;
	}
	of_node_put(opp_np);

	sort(pairs, cnt, sizeof(*pairs), cmp_opp_pair, NULL);

	dom->tbl = devm_kcalloc(dev, cnt, sizeof(*dom->tbl), GFP_KERNEL);
	dom->kbps = devm_kcalloc(dev, cnt, sizeof(*dom->kbps), GFP_KERNEL);
	if (!dom->tbl || !dom->kbps) {
		kfree(pairs);
		return -ENOMEM;
	}

	for (i = 0; i < cnt; i++) {
		dom->tbl[i] = pairs[i].val;
		dom->kbps[i] = pairs[i].kbps;
		if (!dom->kbps[i] || (i && dom->kbps[i] < dom->kbps[i - 1])) {
			kfree(pairs);
			return -EINVAL;
		}
	}
	for (i = 0; i < cnt; i++)
		dev_pm_opp_add(dev, dom->tbl[i], 0);
	dom->nr_freqs = cnt;
	kfree(pairs);
	return 0;
}

static bool aio_cpu_policies_ready(void)
{
	unsigned int cpu, highest = 0;

	if (aio_max_cpu_khz)
		return true;
	for_each_possible_cpu(cpu) {
		struct cpufreq_policy *pol __free(put_cpufreq_policy) = cpufreq_cpu_get(cpu);

		if (!pol || !pol->freq_table)
			return false;
		highest = max(highest, pol->cpuinfo.max_freq);
	}
	aio_max_cpu_khz = highest;
	return highest != 0;
}

static void calibrate_l3_scale(void)
{
	struct qcom_aio_domain *l3 = aio_doms[AIO_DOM_L3];
	unsigned long l3_ref;

	if (!l3 || l3->nr_freqs < 2)
		return;

	/*
	 * Map highest CPU frequency to the top L3 OPP so full load reaches
	 * max L3 bandwidth while lower CPU frequencies scale proportionally.
	 */
	l3_ref = l3->tbl[l3->nr_freqs - 1];
	l3_scale_num = l3_ref;
	l3_scale_den = (u64)aio_max_cpu_khz * HZ_PER_KHZ;
}

static int parse_role(struct device_node *np, enum qcom_aio_role *role)
{
	const char *str;

	if (of_property_read_string(np, "qcom-aio,domain", &str))
		return -EINVAL;

	if (!strcmp(str, "l3"))
		*role = AIO_DOM_L3;
	else if (!strcmp(str, "llcc"))
		*role = AIO_DOM_LLCC;
	else if (!strcmp(str, "ddr"))
		*role = AIO_DOM_DDR;
	else
		return -EINVAL;

	return 0;
}

static int qcom_aio_domain_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_aio_domain *dom;
	enum qcom_aio_role role;
	int ret;

	if (!aio_cpu_policies_ready())
		return -EPROBE_DEFER;

	ret = parse_role(dev->of_node, &role);
	if (ret) {
		dev_err(dev, "invalid or missing qcom-aio,domain\n");
		return ret;
	}

	if (aio_doms[role])
		return -EBUSY;

	/* DDR starts the voter thread, so defer until sibling domains are ready */
	if (role == AIO_DOM_DDR) {
		if ((aio_expected_mask & BIT(AIO_DOM_L3)) && !aio_doms[AIO_DOM_L3])
			return -EPROBE_DEFER;
		if ((aio_expected_mask & BIT(AIO_DOM_LLCC)) && !aio_doms[AIO_DOM_LLCC])
			return -EPROBE_DEFER;
	}

	dom = devm_kzalloc(dev, sizeof(*dom), GFP_KERNEL);
	if (!dom)
		return -ENOMEM;

	dom->dev = dev;
	dom->role = role;

	dom->path = devm_of_icc_get(dev, NULL);
	if (IS_ERR(dom->path))
		return dev_err_probe(dev, PTR_ERR(dom->path),
				     "failed to get interconnect path\n");

	ret = parse_opp_table(dev, dom);
	if (ret)
		return ret;

	dom->cur_idx = 0;
	dom->cur_val = dom->tbl[0];
	dom->cur_kbps = 0;
	dom->voted = false;
	atomic_set(&dom->user_min_idx, 0);
	atomic_set(&dom->user_max_idx, dom->nr_freqs - 1);

	dom->profile.initial_freq = dom->tbl[0];
	dom->profile.freq_table = dom->tbl;
	dom->profile.max_state = dom->nr_freqs;
	dom->profile.get_cur_freq = qcom_aio_df_get_cur_freq;
	dom->profile.target = qcom_aio_df_target;

	platform_set_drvdata(pdev, dom);

	dom->df = devfreq_add_device(dev, &dom->profile,
				     DEVFREQ_GOV_QCOM_AIO, NULL);
	if (IS_ERR(dom->df)) {
		ret = PTR_ERR(dom->df);
		dom->df = NULL;
		dev_err(dev, "failed to register devfreq (%d)\n", ret);
		return ret;
	}

	aio_doms[role] = dom;

	if (role == AIO_DOM_DDR) {
		calibrate_l3_scale();

		aio_thread = kthread_create(qcom_aio_thread_fn, NULL, "qcom-aio");
		if (IS_ERR(aio_thread)) {
			ret = PTR_ERR(aio_thread);
			aio_thread = NULL;
			aio_doms[role] = NULL;
			devfreq_remove_device(dom->df);
			return ret;
		}

		ret = qcom_aio_init_runtime();
		if (ret) {
			kthread_stop(aio_thread);
			aio_thread = NULL;
			aio_doms[role] = NULL;
			devfreq_remove_device(dom->df);
			return (ret == -ENOENT || ret == -ENODEV) ?
			       -EPROBE_DEFER : ret;
		}

		wake_up_process(aio_thread);
		dev_info(aio_root_dev ?: dev,
			 "initialized (domains mask=0x%x, mode=%s)\n",
			 aio_expected_mask,
			 per_cpu(aio_pmu, 0).has_mem_stall ?
			 "stall_backend_mem" : "refill_and_dt");
	}

	return 0;
}

static const struct of_device_id qcom_aio_domain_match[] = {
	{ .compatible = "qcom-aio-domain" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_aio_domain_match);

static struct platform_driver qcom_aio_domain_driver = {
	.probe = qcom_aio_domain_probe,
	.driver = {
		.name = "qcom-aio-domain",
		.of_match_table = qcom_aio_domain_match,
		.suppress_bind_attrs = true,
	},
};

static void qcom_aio_put_qmp(void *data)
{
	cancel_work_sync(&aio_qmp_work);
	mutex_lock(&aio_qmp_lock);
	qcom_aio_qmp_sync_locked(false);
	WRITE_ONCE(aio_qmp, NULL);
	mutex_unlock(&aio_qmp_lock);
	qmp_put(data);
}

static int qcom_aio_root_probe(struct platform_device *pdev)
{
	struct device_node *child;
	struct qmp *qmp;
	int ret, cpu;

	for_each_possible_cpu(cpu) {
		ret = aio_init_bus_votes(&pdev->dev, cpu);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "invalid CPU%d bus votes\n", cpu);
	}

	aio_root_dev = &pdev->dev;
	aio_expected_mask = 0;

	for_each_available_child_of_node(pdev->dev.of_node, child) {
		enum qcom_aio_role role;

		if (!parse_role(child, &role))
			aio_expected_mask |= BIT(role);
	}

	if (!(aio_expected_mask & BIT(AIO_DOM_DDR))) {
		dev_err(&pdev->dev, "no ddr child domain defined\n");
		return -ENODEV;
	}

	qmp = qmp_get(&pdev->dev);
	if (IS_ERR(qmp)) {
		if (PTR_ERR(qmp) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		if (PTR_ERR(qmp) != -ENODEV)
			dev_warn(&pdev->dev, "AOSS QMP unavailable (%ld), skipping perfmode\n",
				 PTR_ERR(qmp));
	} else {
		mutex_lock(&aio_qmp_lock);
		WRITE_ONCE(aio_qmp, qmp);
		mutex_unlock(&aio_qmp_lock);
		ret = devm_add_action_or_reset(&pdev->dev, qcom_aio_put_qmp, qmp);
		if (ret)
			return ret;
	}

	return of_platform_populate(pdev->dev.of_node, NULL, NULL, &pdev->dev);
}

static const struct of_device_id qcom_aio_root_match[] = {
	{ .compatible = "qcom-aio" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_aio_root_match);

static struct platform_driver qcom_aio_root_driver = {
	.probe = qcom_aio_root_probe,
	.driver = {
		.name = "qcom-aio",
		.of_match_table = qcom_aio_root_match,
		.dev_groups = qcom_aio_root_groups,
		.suppress_bind_attrs = true,
	},
};

static int qcom_aio_reboot(struct notifier_block *nb, unsigned long action,
			   void *data)
{
	static_branch_disable(&aio_ready);
	kick_all_cpus_sync();
	irq_work_sync(&aio_kick_work);
	if (aio_cpuhp_state > 0) {
		cpuhp_remove_state_nocalls(aio_cpuhp_state);
		aio_cpuhp_state = 0;
	}
	if (aio_thread) {
		kthread_stop(aio_thread);
		aio_thread = NULL;
	}
	cancel_work_sync(&aio_qmp_work);
	mutex_lock(&aio_qmp_lock);
	qcom_aio_qmp_sync_locked(false);
	mutex_unlock(&aio_qmp_lock);
	return NOTIFY_OK;
}

static struct notifier_block qcom_aio_reboot_nb = {
	.notifier_call = qcom_aio_reboot,
	.priority = INT_MAX,
};

static int __init qcom_aio_init(void)
{
	int ret;

	ret = devfreq_add_governor(&devfreq_qcom_aio);
	if (ret)
		return ret;

	ret = platform_driver_register(&qcom_aio_domain_driver);
	if (ret)
		goto err_gov;

	ret = platform_driver_register(&qcom_aio_root_driver);
	if (ret)
		goto err_dom;

	ret = register_reboot_notifier(&qcom_aio_reboot_nb);
	if (ret)
		goto err_root;

	return 0;

err_root:
	platform_driver_unregister(&qcom_aio_root_driver);
err_dom:
	platform_driver_unregister(&qcom_aio_domain_driver);
err_gov:
	devfreq_remove_governor(&devfreq_qcom_aio);
	return ret;
}
late_initcall(qcom_aio_init);

MODULE_DESCRIPTION("Qualcomm All-In-One (AIO) PMU-driven Memory/Bus DEVFREQ Driver");
MODULE_LICENSE("GPL");
