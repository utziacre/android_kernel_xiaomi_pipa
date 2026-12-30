/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * TI BQ25970 / Southchip SC8551 / NuVolta NU2105 2:1 charge pump interface
 * for Xiaomi Pad 6 (pipa).
 */

#ifndef __BQ2597X_PIPA_H__
#define __BQ2597X_PIPA_H__

#include <linux/types.h>

struct bq2597x_pipa;

struct bq2597x_telemetry {
	int vbus_mv;
	int vac_mv;
	int vbat_mv;
	int ibus_ma;
	int tdie_dc;		/* deci-degrees Celsius */
	bool charging;
	bool switching;
	bool vbus_err_lo;
	bool vbus_err_hi;
	u32 fault_mask;
};

#if IS_ENABLED(CONFIG_CHARGER_BQ2597X_PIPA)
struct bq2597x_pipa *bq2597x_pipa_get(void);
void bq2597x_pipa_put(struct bq2597x_pipa *cp);
const char *bq2597x_pipa_vendor_name(struct bq2597x_pipa *cp);
int bq2597x_pipa_get_telemetry(struct bq2597x_pipa *cp,
			       struct bq2597x_telemetry *t);
int bq2597x_pipa_set_enable(struct bq2597x_pipa *cp, bool enable);
int bq2597x_pipa_kick_wdt(struct bq2597x_pipa *cp);
void bq2597x_pipa_clear_faults(struct bq2597x_pipa *cp);
#else
static inline struct bq2597x_pipa *bq2597x_pipa_get(void)
{
	return NULL;
}
static inline void bq2597x_pipa_put(struct bq2597x_pipa *cp)
{
}
static inline const char *bq2597x_pipa_vendor_name(struct bq2597x_pipa *cp)
{
	return "none";
}
static inline int bq2597x_pipa_get_telemetry(struct bq2597x_pipa *cp,
					     struct bq2597x_telemetry *t)
{
	return -ENODEV;
}
static inline int bq2597x_pipa_set_enable(struct bq2597x_pipa *cp, bool enable)
{
	return -ENODEV;
}
static inline int bq2597x_pipa_kick_wdt(struct bq2597x_pipa *cp)
{
	return -ENODEV;
}
static inline void bq2597x_pipa_clear_faults(struct bq2597x_pipa *cp)
{
}
#endif

#endif /* __BQ2597X_PIPA_H__ */
