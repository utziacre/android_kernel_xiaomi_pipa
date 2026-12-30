// SPDX-License-Identifier: GPL-2.0-only
/*
 * Millet frozen-app wakeup monitor (PREEMPT_RT-safe rewrite).
 *
 * Preserves binary UAPI compatibility with NETLINK_MILLET (protocol 31),
 * /proc/millet/{millet_stat,version}, and millet_core module parameters,
 * while eliminating atomic-context netlink allocations/sends, sleeping locks
 * inside signal/netfilter/binder hooks, pointer leaks to userspace, and
 * runtime mutation of cgroup_subsys callbacks.
 *
 * Supports both Rust Binder (via include/linux/millet_binder.h) and
 * C Binder (via 6.18 Android vendor hooks).
 */

#define pr_fmt(fmt) "millet: " fmt

#include <linux/atomic.h>
#include <linux/cgroup.h>
#include <linux/cred.h>
#include <linux/freezer.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/millet_binder.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/netfilter.h>
#include <linux/netfilter_ipv4.h>
#include <linux/netfilter_ipv6.h>
#include <linux/netlink.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <net/ipv6.h>
#include <net/net_namespace.h>
#include <net/sock.h>
#include <trace/hooks/signal.h>

#ifdef CONFIG_ANDROID_BINDER_IPC
#include <trace/hooks/binder.h>
#include "../../android/binder_internal.h"
#endif

#include "uapi/millet.h"

#define MILLET_TX_RING_SIZE	128U
#define MILLET_TX_RING_MASK	(MILLET_TX_RING_SIZE - 1U)
#define MILLET_MAX_REC_UID	64U
#define MILLET_WARN_AHEAD_SPACE	(1UL << 17)

static unsigned int millet_debug;
static unsigned int frozen_uid_min = UID_MIN_VALUE;
static unsigned long binder_warn_ahead_space = MILLET_WARN_AHEAD_SPACE;
static int millet_freeze_switch;

module_param(millet_debug, uint, 0644);
module_param(frozen_uid_min, uint, 0644);
module_param(binder_warn_ahead_space, ulong, 0644);
module_param(millet_freeze_switch, int, 0660);

static const char * const millet_type_names[MILLET_TYPES_NUM] = {
	[O_TYPE]		= "NULL",
	[SIG_TYPE]		= "SIG",
	[BINDER_TYPE]		= "BINDER",
	[BINDER_ST_TYPE]	= "BINDER_STAT",
	[MEM_TYPE]		= "MEM",
	[PKG_TYPE]		= "PKG",
	[HANDSHK_TYPE]		= "HANDSHK",
};

static const enum MILLET_TYPE millet_monitor_map[MILLET_TYPES_NUM] = {
	[O_TYPE]		= O_TYPE,
	[SIG_TYPE]		= SIG_TYPE,
	[BINDER_TYPE]		= BINDER_TYPE,
	[BINDER_ST_TYPE]	= BINDER_TYPE,
	[MEM_TYPE]		= MEM_TYPE,
	[PKG_TYPE]		= PKG_TYPE,
	[HANDSHK_TYPE]		= SIG_TYPE,
};

struct millet_tx_entry {
	u32			port;
	struct millet_data	data;
};

struct millet_mod_stat {
	atomic64_t		send_suc;
	atomic64_t		send_fail;
	atomic64_t		dropped;
};

static struct {
	atomic_t		ready;
	struct sock		*sock;
	atomic_t		port[MILLET_TYPES_NUM];
	struct millet_mod_stat	stat[MILLET_TYPES_NUM];

	raw_spinlock_t		tx_lock;
	unsigned int		tx_head;
	unsigned int		tx_tail;
	struct millet_tx_entry	tx_ring[MILLET_TX_RING_SIZE];
	struct work_struct	tx_work;

	atomic_t		last_sig_tgid;
	atomic_t		pkg_uids[MILLET_MAX_REC_UID];

	millet_binder_query_fn	query_uid_busy;
#ifdef CONFIG_ANDROID_BINDER_IPC
	struct hlist_head	*c_binder_procs;
	struct mutex		*c_binder_lock;
#endif
} millet = {
	.tx_lock = __RAW_SPIN_LOCK_UNLOCKED(millet.tx_lock),
};

static inline bool millet_task_frozen(struct task_struct *task)
{
	return task && (freezing(task) || frozen(task) ||
			cgroup_task_frozen(task));
}

static inline enum MILLET_TYPE millet_resolve_monitor(enum MILLET_TYPE owner)
{
	enum MILLET_TYPE mon = millet_monitor_map[owner];

	return TYPE_VALID(mon) ? mon : owner;
}

static inline u32 millet_get_port(enum MILLET_TYPE owner)
{
	if (!atomic_read(&millet.ready) || !TYPE_VALID(owner))
		return 0;

	return (u32)atomic_read(&millet.port[millet_resolve_monitor(owner)]);
}

static void millet_fill_header(struct millet_data *data,
			       enum MILLET_TYPE monitor)
{
	struct timespec64 ts;

	data->src_port = MILLET_KERNEL_ID;
	data->dst_port = MILLET_USER_ID;
	data->monitor = monitor;
	ktime_get_ts64(&ts);
	data->tm.sec = ts.tv_sec;
	data->tm.nsec = ts.tv_nsec;
}

static void millet_deliver_entry(const struct millet_data *data, u32 port)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;
	int ret;

	if (unlikely(!millet.sock || !port))
		return;

	skb = nlmsg_new(sizeof(struct millet_data), GFP_KERNEL);
	if (!skb) {
		atomic64_inc(&millet.stat[data->owner].send_fail);
		return;
	}

	nlh = nlmsg_put(skb, 0, 0, 0, sizeof(struct millet_data), 0);
	if (!nlh) {
		kfree_skb(skb);
		atomic64_inc(&millet.stat[data->owner].send_fail);
		return;
	}

	memcpy(nlmsg_data(nlh), data, sizeof(struct millet_data));

	if (READ_ONCE(millet_debug))
		pr_info("tx owner=%s msg=%d uid=%d port=%u\n",
			millet_type_names[data->owner],
			data->msg_type, data->uid, port);

	ret = nlmsg_unicast(millet.sock, skb, port);
	if (ret < 0)
		atomic64_inc(&millet.stat[data->owner].send_fail);
	else
		atomic64_inc(&millet.stat[data->owner].send_suc);
}

/*
 * Direct process-context send for netlink request/reply handlers
 * (LOOPBACK_MSG, HANDSHK_TYPE, BINDER_ST_TYPE). Must only be called from
 * sleepable process context.
 */
static void millet_send_sync(struct millet_data *data, u32 explicit_port)
{
	enum MILLET_TYPE owner = data->owner;
	enum MILLET_TYPE monitor;
	u32 port;

	if (!atomic_read(&millet.ready) || !TYPE_VALID(owner) ||
	    !MSG_VALID(data->msg_type))
		return;

	monitor = millet_resolve_monitor(owner);
	port = explicit_port ? explicit_port :
			       (u32)atomic_read(&millet.port[monitor]);
	if (!port)
		return;

	millet_fill_header(data, monitor);
	millet_deliver_entry(data, port);
}

/*
 * Safe from ANY context (hardirq, raw_spinlock, sighand->siglock, Netfilter
 * softirq, Binder locks, and PREEMPT_RT): no allocation, no sleeping lock,
 * no netlink socket access. Schedules process-context delivery outside tx_lock.
 */
static void millet_enqueue(struct millet_data *data, u32 explicit_port)
{
	enum MILLET_TYPE owner = data->owner;
	enum MILLET_TYPE monitor;
	unsigned long flags;
	bool queued = false;
	u32 port;

	if (!atomic_read(&millet.ready) || !TYPE_VALID(owner) ||
	    !MSG_VALID(data->msg_type))
		return;

	monitor = millet_resolve_monitor(owner);
	port = explicit_port ? explicit_port :
			       (u32)atomic_read(&millet.port[monitor]);
	if (!port)
		return;

	millet_fill_header(data, monitor);

	raw_spin_lock_irqsave(&millet.tx_lock, flags);
	if ((millet.tx_head - millet.tx_tail) < MILLET_TX_RING_SIZE) {
		unsigned int slot = millet.tx_head & MILLET_TX_RING_MASK;

		millet.tx_ring[slot].port = port;
		millet.tx_ring[slot].data = *data;
		millet.tx_head++;
		queued = true;
	}
	raw_spin_unlock_irqrestore(&millet.tx_lock, flags);

	if (queued)
		schedule_work(&millet.tx_work);
	else
		atomic64_inc(&millet.stat[owner].dropped);
}

static void millet_tx_work_fn(struct work_struct *work)
{
	struct millet_tx_entry entry;
	unsigned long flags;

	for (;;) {
		raw_spin_lock_irqsave(&millet.tx_lock, flags);
		if (millet.tx_head == millet.tx_tail) {
			raw_spin_unlock_irqrestore(&millet.tx_lock, flags);
			break;
		}
		entry = millet.tx_ring[millet.tx_tail & MILLET_TX_RING_MASK];
		millet.tx_tail++;
		raw_spin_unlock_irqrestore(&millet.tx_lock, flags);

		if (unlikely(!millet.sock))
			break;

		millet_deliver_entry(&entry.data, entry.port);
	}
}

/* --------------------- Binder Monitor (Rust + C) --------------------- */

static void millet_binder_emit(enum BINDER_EXTRA_MSG kind,
			       struct task_struct *dst,
			       struct task_struct *src,
			       int caller_tid, bool oneway, u32 code)
{
	struct millet_data data;
	u32 dst_uid, src_uid;

	if (!dst || !src || !millet_get_port(BINDER_TYPE))
		return;
	if (!millet_task_frozen(dst))
		return;

	dst_uid = from_kuid_munged(&init_user_ns, task_uid(dst));
	if (dst_uid < READ_ONCE(frozen_uid_min))
		return;
	if (kind != BINDER_BUFF_WARN && task_tgid_nr(dst) == task_tgid_nr(src))
		return;

	src_uid = from_kuid_munged(&init_user_ns, task_uid(src));

	memset(&data, 0, sizeof(data));
	data.owner = BINDER_TYPE;
	data.msg_type = MSG_TO_USER;
	data.uid = (int)dst_uid;
	data.pri[0] = (unsigned long)kind;
	data.mod.k_priv.binder.trans.caller_uid = (int)src_uid;
	data.mod.k_priv.binder.trans.caller_pid = task_tgid_nr(src);
	data.mod.k_priv.binder.trans.caller_tid = caller_tid;
	data.mod.k_priv.binder.trans.dst_pid = task_tgid_nr(dst);
	data.mod.k_priv.binder.trans.tf_oneway = oneway;
	data.mod.k_priv.binder.trans.code = code;

	millet_enqueue(&data, 0);
}

void millet_binder_notify_trans(struct task_struct *dst,
				struct task_struct *src,
				int caller_tid, bool oneway, u32 code)
{
	millet_binder_emit(BINDER_TRANS, dst, src, caller_tid, oneway, code);
}
EXPORT_SYMBOL_GPL(millet_binder_notify_trans);

void millet_binder_notify_reply(struct task_struct *dst,
				struct task_struct *src,
				int caller_tid, bool oneway, u32 code)
{
	millet_binder_emit(BINDER_REPLY, dst, src, caller_tid, oneway, code);
}
EXPORT_SYMBOL_GPL(millet_binder_notify_reply);

void millet_binder_notify_wait4(struct task_struct *dst,
				struct task_struct *src,
				int caller_tid, bool oneway, u32 code)
{
	millet_binder_emit(BINDER_THREAD_HAS_WORK, dst, src, caller_tid,
			   oneway, code);
}
EXPORT_SYMBOL_GPL(millet_binder_notify_wait4);

void millet_binder_notify_buf_warn(struct task_struct *dst,
				   struct task_struct *src,
				   int caller_tid, bool oneway, u32 code)
{
	millet_binder_emit(BINDER_BUFF_WARN, dst, src, caller_tid,
			   oneway, code);
}
EXPORT_SYMBOL_GPL(millet_binder_notify_buf_warn);

void millet_binder_register_query(millet_binder_query_fn fn)
{
	WRITE_ONCE(millet.query_uid_busy, fn);
}
EXPORT_SYMBOL_GPL(millet_binder_register_query);

#ifdef CONFIG_ANDROID_BINDER_IPC
static bool millet_c_binder_proc_busy(struct binder_proc *proc)
{
	struct rb_node *n;
	bool busy = false;

	spin_lock(&proc->inner_lock);
	if (!list_empty(&proc->todo)) {
		busy = true;
		goto out;
	}

	for (n = rb_first(&proc->threads); n; n = rb_next(n)) {
		struct binder_thread *th = rb_entry(n, struct binder_thread,
						    rb_node);
		struct binder_transaction *tx;

		if (!th->task)
			continue;
		if (!list_empty(&th->todo)) {
			busy = true;
			goto out;
		}
		tx = th->transaction_stack;
		if (tx) {
			spin_lock(&tx->lock);
			if (tx->to_thread == th)
				busy = true;
			spin_unlock(&tx->lock);
			if (busy)
				goto out;
		}
	}

out:
	spin_unlock(&proc->inner_lock);
	return busy;
}

static bool millet_c_binder_query_uid(u32 uid)
{
	struct hlist_head *hhead = READ_ONCE(millet.c_binder_procs);
	struct mutex *lock = READ_ONCE(millet.c_binder_lock);
	struct binder_proc *proc;
	bool busy = false;

	if (!hhead || !lock)
		return false;

	mutex_lock(lock);
	hlist_for_each_entry(proc, hhead, proc_node) {
		if (proc->tsk &&
		    from_kuid_munged(&init_user_ns, task_uid(proc->tsk)) == uid) {
			if (millet_c_binder_proc_busy(proc)) {
				busy = true;
				break;
			}
		}
	}
	mutex_unlock(lock);
	return busy;
}

static void millet_vh_binder_preset(void *unused, struct hlist_head *hhead,
				    struct mutex *lock,
				    struct binder_proc *proc)
{
	if (hhead && !READ_ONCE(millet.c_binder_procs))
		WRITE_ONCE(millet.c_binder_procs, hhead);
	if (lock && !READ_ONCE(millet.c_binder_lock))
		WRITE_ONCE(millet.c_binder_lock, lock);
}

static void millet_vh_binder_trans(void *unused,
				   struct binder_proc *target_proc,
				   struct binder_proc *proc,
				   struct binder_thread *thread,
				   struct binder_transaction_data *tr)
{
	if (target_proc && target_proc->tsk && proc && proc->tsk && thread && tr)
		millet_binder_notify_trans(target_proc->tsk, proc->tsk,
					   thread->pid,
					   !!(tr->flags & TF_ONE_WAY),
					   tr->code);
}

static void millet_vh_binder_reply(void *unused,
				   struct binder_proc *target_proc,
				   struct binder_proc *proc,
				   struct binder_thread *thread,
				   struct binder_transaction_data *tr)
{
	if (target_proc && target_proc->tsk && proc && proc->tsk && thread && tr)
		millet_binder_notify_reply(target_proc->tsk, proc->tsk,
					   thread->pid,
					   !!(tr->flags & TF_ONE_WAY),
					   tr->code);
}

static void millet_vh_binder_wait4(void *unused, bool do_proc_work,
				   struct binder_thread *thread,
				   struct binder_proc *proc)
{
	struct binder_transaction *tx;
	struct task_struct *dst = NULL;
	unsigned int flags = 0, code = 0;

	if (!thread || !proc || !proc->tsk || thread->is_dead)
		return;

	tx = thread->transaction_stack;
	if (!tx)
		return;

	spin_lock(&tx->lock);
	if (tx->to_proc && tx->to_proc->tsk) {
		dst = tx->to_proc->tsk;
		flags = tx->flags;
		code = tx->code;
		millet_binder_notify_wait4(dst, proc->tsk, thread->pid,
					   !!(flags & TF_ONE_WAY), code);
	}
	spin_unlock(&tx->lock);
}
#endif /* CONFIG_ANDROID_BINDER_IPC */

static void millet_handle_binder_query(int uid)
{
	millet_binder_query_fn query_fn = READ_ONCE(millet.query_uid_busy);
	struct millet_data data;
	bool busy = false;

	if (query_fn)
		busy = query_fn((u32)uid);
#ifdef CONFIG_ANDROID_BINDER_IPC
	else
		busy = millet_c_binder_query_uid((u32)uid);
#endif

	memset(&data, 0, sizeof(data));
	data.owner = BINDER_ST_TYPE;
	data.msg_type = MSG_TO_USER;
	data.uid = uid;
	data.mod.k_priv.binder.stat.pid = task_tgid_nr(current);
	data.mod.k_priv.binder.stat.tid = 0;
	data.mod.k_priv.binder.stat.reason = busy ? BINDER_IN_BUSY :
						    BINDER_IN_IDLE;

	millet_send_sync(&data, 0);
}

/* --------------------- Signal Monitor --------------------- */

static void millet_vh_send_sig(void *unused, int sig,
			       struct task_struct *killer,
			       struct task_struct *dst)
{
	struct millet_data data;
	int tgid;

	if (sig != SIGKILL && sig != SIGTERM &&
	    sig != SIGABRT && sig != SIGQUIT)
		return;
	if (!dst || !millet_get_port(SIG_TYPE))
		return;
	if (!millet_task_frozen(dst))
		return;

	tgid = task_tgid_nr(dst);
	if (atomic_xchg(&millet.last_sig_tgid, tgid) == tgid)
		return;

	memset(&data, 0, sizeof(data));
	data.owner = SIG_TYPE;
	data.msg_type = MSG_TO_USER;
	data.uid = (int)from_kuid_munged(&init_user_ns, task_uid(dst));
	data.mod.k_priv.sig.killed_pid = tgid;
	data.mod.k_priv.sig.reason = KILLED_BY_PRO;

	millet_enqueue(&data, 0);
}

/* --------------------- TCP RX Packet Monitor --------------------- */

static void millet_pkg_add_uid(u32 uid)
{
	unsigned int i, empty = MILLET_MAX_REC_UID;

	if (uid < UID_MIN_VALUE)
		return;

	for (i = 0; i < MILLET_MAX_REC_UID; i++) {
		u32 cur = (u32)atomic_read(&millet.pkg_uids[i]);

		if (cur == uid)
			return;
		if (cur == 0 && empty == MILLET_MAX_REC_UID)
			empty = i;
	}

	if (empty < MILLET_MAX_REC_UID)
		atomic_cmpxchg(&millet.pkg_uids[empty], 0, (int)uid);
}

static void millet_pkg_del_uid(u32 uid)
{
	unsigned int i;

	if (!uid)
		return;

	for (i = 0; i < MILLET_MAX_REC_UID; i++) {
		if ((u32)atomic_read(&millet.pkg_uids[i]) == uid) {
			atomic_cmpxchg(&millet.pkg_uids[i], (int)uid, 0);
			return;
		}
	}
}

static void millet_pkg_clear_all(void)
{
	unsigned int i;

	for (i = 0; i < MILLET_MAX_REC_UID; i++)
		atomic_set(&millet.pkg_uids[i], 0);
}

static bool millet_pkg_pop_uid(u32 uid)
{
	unsigned int i;

	for (i = 0; i < MILLET_MAX_REC_UID; i++) {
		if (unlikely((u32)atomic_read(&millet.pkg_uids[i]) == uid)) {
			if (atomic_cmpxchg(&millet.pkg_uids[i], (int)uid, 0) == (int)uid)
				return true;
			return false;
		}
	}
	return false;
}

static void millet_pkg_report_skb(struct sk_buff *skb)
{
	struct millet_data data;
	struct sock *sk;
	u32 uid;

	if (!millet_get_port(PKG_TYPE))
		return;

	sk = skb_to_full_sk(skb);
	if (!sk || !sk_fullsock(sk))
		return;

	uid = from_kuid_munged(&init_user_ns, sk_uid(sk));
	if (uid < UID_MIN_VALUE || !millet_pkg_pop_uid(uid))
		return;

	memset(&data, 0, sizeof(data));
	data.owner = PKG_TYPE;
	data.msg_type = MSG_TO_USER;
	data.uid = (int)uid;
	data.mod.k_priv.pkg.pkg_owner = (int)uid;
	data.mod.k_priv.pkg.owner_pid = 0;

	millet_enqueue(&data, 0);
}

static unsigned int millet_pkg_ip4_in(void *priv, struct sk_buff *skb,
				      const struct nf_hook_state *state)
{
	if (ip_hdr(skb)->protocol == IPPROTO_TCP)
		millet_pkg_report_skb(skb);
	return NF_ACCEPT;
}

static unsigned int millet_pkg_ip6_in(void *priv, struct sk_buff *skb,
				      const struct nf_hook_state *state)
{
	unsigned int thoff = 0;
	unsigned short frag_off = 0;

	if (ipv6_find_hdr(skb, &thoff, -1, &frag_off, NULL) == IPPROTO_TCP)
		millet_pkg_report_skb(skb);
	return NF_ACCEPT;
}

static const struct nf_hook_ops millet_nf_ops[] = {
	{
		.hook		= millet_pkg_ip4_in,
		.pf		= NFPROTO_IPV4,
		.hooknum	= NF_INET_LOCAL_IN,
		.priority	= NF_IP_PRI_SELINUX_LAST + 1,
	},
	{
		.hook		= millet_pkg_ip6_in,
		.pf		= NFPROTO_IPV6,
		.hooknum	= NF_INET_LOCAL_IN,
		.priority	= NF_IP6_PRI_SELINUX_LAST + 1,
	},
};

/* --------------------- Netlink RX Handler --------------------- */

static void millet_nl_recv(struct sk_buff *skb)
{
	struct millet_userconf *payload;
	struct nlmsghdr *nlh;
	u32 uid, from;

	if (unlikely(!skb || skb->len < NLMSG_SPACE(sizeof(*payload))))
		return;

	uid = from_kuid_munged(&init_user_ns, NETLINK_CREDS(skb)->uid);
	if (uid > 1000U)
		return;

	nlh = nlmsg_hdr(skb);
	if (nlh->nlmsg_len < NLMSG_SPACE(sizeof(*payload)))
		return;

	payload = nlmsg_data(nlh);
	if (payload->src_port != MILLET_USER_ID ||
	    payload->dst_port != MILLET_KERNEL_ID ||
	    !TYPE_VALID(payload->owner))
		return;

	from = nlh->nlmsg_pid ? nlh->nlmsg_pid : NETLINK_CB(skb).portid;

	if (READ_ONCE(millet_debug))
		pr_info("rx owner=%s msg=%d from=%u\n",
			millet_type_names[payload->owner],
			payload->msg_type, from);

	switch (payload->msg_type) {
	case LOOPBACK_MSG: {
		struct millet_data reply;

		atomic_set(&millet.port[payload->owner], (int)from);
		memset(&reply, 0, sizeof(reply));
		reply.owner = payload->owner;
		reply.msg_type = LOOPBACK_MSG;
		millet_send_sync(&reply, from);
		break;
	}
	case MSG_TO_KERN:
		switch (payload->owner) {
		case PKG_TYPE:
			switch (payload->mod.u_priv.pkg.cmd) {
			case ADD_UID:
				millet_pkg_add_uid((u32)payload->mod.u_priv.pkg.uid);
				break;
			case DEL_UID:
				millet_pkg_del_uid((u32)payload->mod.u_priv.pkg.uid);
				break;
			case CLEAR_ALL_UID:
				millet_pkg_clear_all();
				break;
			default:
				break;
			}
			break;
		case BINDER_ST_TYPE:
			millet_handle_binder_query(payload->mod.u_priv.binder_st.uid);
			break;
		case HANDSHK_TYPE: {
			struct millet_data hs;
			u32 port = millet_get_port(HANDSHK_TYPE);

			memset(&hs, 0, sizeof(hs));
			hs.owner = HANDSHK_TYPE;
			hs.msg_type = MSG_TO_USER;
			millet_send_sync(&hs, port ? port : from);
			break;
		}
		default:
			break;
		}
		break;
	default:
		break;
	}
}

/* --------------------- /proc/millet Interface --------------------- */

static int millet_stat_show(struct seq_file *m, void *v)
{
	u64 tot_suc = 0, tot_fail = 0, tot_drop = 0;
	int i;

	seq_puts(m, "-----------------------------\n\n");
	for (i = O_TYPE + 1; i < MILLET_TYPES_NUM; i++) {
		u64 suc = atomic64_read(&millet.stat[i].send_suc);
		u64 fail = atomic64_read(&millet.stat[i].send_fail);
		u64 drop = atomic64_read(&millet.stat[i].dropped);

		if (!suc && !fail && !drop)
			continue;

		tot_suc += suc;
		tot_fail += fail;
		tot_drop += drop;

		seq_printf(m, "name: %s mod id %d:\n", millet_type_names[i], i);
		seq_printf(m, "send suc: %llu\n", suc);
		seq_printf(m, "send fail: %llu\n", fail);
		seq_printf(m, "dropped: %llu\n\n", drop);
	}

	seq_puts(m, "---------total info--------------------\n");
	seq_printf(m, "send_suc: %llu\n", tot_suc);
	seq_printf(m, "send_fail: %llu\n", tot_fail);
	seq_printf(m, "dropped: %llu\n", tot_drop);
	return 0;
}

static int millet_stat_open(struct inode *inode, struct file *file)
{
	return single_open(file, millet_stat_show, NULL);
}

static ssize_t millet_stat_write(struct file *file, const char __user *buf,
				 size_t count, loff_t *ppos)
{
	int val = 0, i;

	if (kstrtoint_from_user(buf, count, 10, &val) == 0 && val == 1) {
		for (i = O_TYPE + 1; i < MILLET_TYPES_NUM; i++) {
			atomic64_set(&millet.stat[i].send_suc, 0);
			atomic64_set(&millet.stat[i].send_fail, 0);
			atomic64_set(&millet.stat[i].dropped, 0);
		}
	}
	return count;
}

static const struct proc_ops millet_stat_proc_ops = {
	.proc_open	= millet_stat_open,
	.proc_read	= seq_read,
	.proc_write	= millet_stat_write,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int millet_version_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", VERSION_1_0);
	return 0;
}

static int millet_version_open(struct inode *inode, struct file *file)
{
	return single_open(file, millet_version_show, NULL);
}

static const struct proc_ops millet_version_proc_ops = {
	.proc_open	= millet_version_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* --------------------- Init --------------------- */

static int __init millet_init(void)
{
	struct netlink_kernel_cfg cfg = {
		.input = millet_nl_recv,
	};
	struct proc_dir_entry *root;
	int ret;

	INIT_WORK(&millet.tx_work, millet_tx_work_fn);

	millet.sock = netlink_kernel_create(&init_net, NETLINK_MILLET, &cfg);
	if (!millet.sock) {
		pr_err("failed to create NETLINK_MILLET (%d) socket\n",
		       NETLINK_MILLET);
		return -ENOMEM;
	}

	ret = nf_register_net_hooks(&init_net, millet_nf_ops,
				    ARRAY_SIZE(millet_nf_ops));
	if (ret) {
		pr_err("failed to register netfilter hooks: %d\n", ret);
		netlink_kernel_release(millet.sock);
		millet.sock = NULL;
		return ret;
	}

	register_trace_android_vh_do_send_sig_info(millet_vh_send_sig, NULL);

#ifdef CONFIG_ANDROID_BINDER_IPC
	register_trace_android_vh_binder_preset(millet_vh_binder_preset, NULL);
	register_trace_android_vh_binder_trans(millet_vh_binder_trans, NULL);
	register_trace_android_vh_binder_reply(millet_vh_binder_reply, NULL);
	register_trace_android_vh_binder_wait_for_work(millet_vh_binder_wait4, NULL);
#endif

	root = proc_mkdir("millet", NULL);
	if (root) {
		proc_create("millet_stat", 0644, root, &millet_stat_proc_ops);
		proc_create("version", 0444, root, &millet_version_proc_ops);
	}

	atomic_set(&millet.ready, 1);
	pr_info("initialized (netlink=%d, rt-safe)\n", NETLINK_MILLET);
	return 0;
}

late_initcall(millet_init);
MODULE_LICENSE("GPL");
