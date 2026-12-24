/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_QCOM_PIPA_PCIE_H
#define __SOC_QCOM_PIPA_PCIE_H

#include <linux/errno.h>
#include <linux/types.h>

struct mhi_controller;
struct pci_dev;
struct pci_host_bridge;
struct phy;
struct clk_bulk_data;

struct pipa_l0_guard {
	struct pci_dev *root;
	void __iomem *parf;
	u16 l1;
	u32 inhibit;
};

#ifdef CONFIG_PIPA_PCIE_DRV
bool pipa_mhi_fast_suspended(struct mhi_controller *ctrl);
bool pipa_pcie_drv_ready(void);
int pipa_mhi_fast_suspend(struct mhi_controller *ctrl);
int pipa_mhi_fast_resume_get(struct mhi_controller *ctrl);
void pipa_mhi_fast_resume_put(struct mhi_controller *ctrl);
int pipa_pcie_hold_l0(struct pci_dev *pdev, struct pipa_l0_guard *guard);
void pipa_pcie_release_l0(struct pipa_l0_guard *guard);
bool pipa_pcie_gate_allowed(struct pci_host_bridge *bridge);
bool pipa_pcie_phy_clocks(struct phy *phy, struct clk_bulk_data *clks);
struct clk_hw;

int pipa_pcie_handoff(struct pci_dev *pdev);
int pipa_pcie_reclaim(void);
struct clk_hw *pipa_pcie_xo_parent(void);
bool pipa_pcie_only_xo_user(struct clk_hw *xo);
u32 pipa_pcie_sleep_xo(void);
#else
static inline bool pipa_mhi_fast_suspended(struct mhi_controller *ctrl) { return false; }
static inline bool pipa_pcie_drv_ready(void) { return false; }
static inline int pipa_mhi_fast_suspend(struct mhi_controller *ctrl) { return -EOPNOTSUPP; }
static inline int pipa_mhi_fast_resume_get(struct mhi_controller *ctrl) { return -EOPNOTSUPP; }
static inline void pipa_mhi_fast_resume_put(struct mhi_controller *ctrl) {}
static inline int pipa_pcie_handoff(struct pci_dev *pdev) { return -EOPNOTSUPP; }
static inline int pipa_pcie_reclaim(void) { return 0; }
static inline int pipa_pcie_hold_l0(struct pci_dev *pdev, struct pipa_l0_guard *guard)
{
	return 0;
}
static inline void pipa_pcie_release_l0(struct pipa_l0_guard *guard) {}
static inline u32 pipa_pcie_sleep_xo(void) { return 0; }
#endif
#endif
