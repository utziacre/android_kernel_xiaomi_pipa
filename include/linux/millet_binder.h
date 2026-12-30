/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MILLET_BINDER_H
#define _LINUX_MILLET_BINDER_H

#include <linux/types.h>

struct task_struct;

typedef bool (*millet_binder_query_fn)(u32 uid);

#if IS_ENABLED(CONFIG_MILLET)
void millet_binder_notify_trans(struct task_struct *dst,
				struct task_struct *src,
				int caller_tid, bool oneway, u32 code);
void millet_binder_notify_reply(struct task_struct *dst,
				struct task_struct *src,
				int caller_tid, bool oneway, u32 code);
void millet_binder_notify_wait4(struct task_struct *dst,
				struct task_struct *src,
				int caller_tid, bool oneway, u32 code);
void millet_binder_notify_buf_warn(struct task_struct *dst,
				   struct task_struct *src,
				   int caller_tid, bool oneway, u32 code);
void millet_binder_register_query(millet_binder_query_fn fn);
#else
static inline void millet_binder_notify_trans(struct task_struct *dst,
					      struct task_struct *src,
					      int caller_tid, bool oneway,
					      u32 code) {}
static inline void millet_binder_notify_reply(struct task_struct *dst,
					      struct task_struct *src,
					      int caller_tid, bool oneway,
					      u32 code) {}
static inline void millet_binder_notify_wait4(struct task_struct *dst,
					      struct task_struct *src,
					      int caller_tid, bool oneway,
					      u32 code) {}
static inline void millet_binder_notify_buf_warn(struct task_struct *dst,
						 struct task_struct *src,
						 int caller_tid, bool oneway,
						 u32 code) {}
static inline void millet_binder_register_query(millet_binder_query_fn fn) {}
#endif

#endif /* _LINUX_MILLET_BINDER_H */
