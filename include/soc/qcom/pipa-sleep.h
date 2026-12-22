/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_QCOM_PIPA_SLEEP_H
#define __SOC_QCOM_PIPA_SLEEP_H

#include <linux/kconfig.h>
#include <linux/types.h>

enum pipa_field {
	PIPA_MHI, PIPA_LATE, PIPA_RP, PIPA_EP, PIPA_HANDOFF,
	PIPA_GATE, PIPA_RESTORE, PIPA_RECLAIM, PIPA_EARLY,
	PIPA_FAST, PIPA_MHI_RET, PIPA_WOW_FLAGS, PIPA_STA_UP, PIPA_DTIM,
	PIPA_BEACON, PIPA_WOW_RET, PIPA_WOW_US, PIPA_WOW_REASON,
	PIPA_WOW_EARLY, PIPA_WOW_INITIAL, PIPA_CE2, PIPA_CE3,
	PIPA_RDDM_COUNT, PIPA_FIELDS
};

struct tcs_request;
#if defined(CONFIG_PIPA_PCIE_DRV) && defined(CONFIG_QCOM_STATS) && defined(CONFIG_TRACEPOINTS)
void pipa_sleep_note(enum pipa_field field, int value);
void pipa_sleep_vote(const struct tcs_request *msg);
void pipa_sleep_flush(int ret);
u32 pipa_sleep_clocks(void);
#else
static inline void pipa_sleep_note(enum pipa_field field, int value) {}
static inline void pipa_sleep_vote(const struct tcs_request *msg) {}
static inline void pipa_sleep_flush(int ret) {}
#endif
#endif
