// SPDX-License-Identifier: GPL-2.0-only
/* Xiaomi Pad 6, RC0. Wire format from MiCode pipa-t-oss pci-msm.c. */
#include <linux/completion.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/rpmsg.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>
#include <soc/qcom/cmd-db.h>
#include <soc/qcom/pipa-pcie.h>
#include <soc/qcom/pipa-sleep.h>

#define DRV_CMD		0xc
#define DRV_ACK		0xa
#define DRV_ENABLE	0xc0000000
#define DRV_DISABLE	0xc0000001

struct drv_header {
	__le16 major, minor, id, seq, reply_seq, size;
	__le32 rc;
	u8 reserved[8];
};

struct drv_command {
	struct drv_header hdr;
	__le32 op, rc, timeout_ms, reserved;
};

struct drv_reply {
	struct drv_header hdr;
	__le32 status;
};

static DEFINE_MUTEX(channel_lock);
static DEFINE_SPINLOCK(reply_lock);
static DECLARE_COMPLETION(ack);
static struct rpmsg_device *channel;
static u16 seq;
static bool pending;
static int result;
static bool handed_off;
static bool blocked;
static struct clk_hw *xo;
static u32 xo_addr;
static bool allow_handoff;
module_param(allow_handoff, bool, 0600);
MODULE_PARM_DESC(allow_handoff, "Allow Pipa Wi-Fi PCIe suspend handoff to ADSP (experimental on bi_tcxo_ao)");

static int pipa_drv_reply(struct rpmsg_device *rpdev, void *data, int len,
			  void *priv, u32 src)
{
	const struct drv_reply *r = data;
	unsigned long flags;

	if (len < sizeof(*r) || r->hdr.id != cpu_to_le16(DRV_ACK) ||
	    r->hdr.rc || r->hdr.size != cpu_to_le16(sizeof(r->status)))
		return -EINVAL;

	spin_lock_irqsave(&reply_lock, flags);
	if (pending && r->hdr.reply_seq == cpu_to_le16(seq)) {
		result = r->status ? -EREMOTEIO : 0;
		pending = false;
		complete(&ack);
	}
	spin_unlock_irqrestore(&reply_lock, flags);
	return 0;
}

static int pipa_drv_send(bool enable)
{
	struct drv_command msg = {
		.hdr.major = cpu_to_le16(1),
		.hdr.id = cpu_to_le16(DRV_CMD),
		.hdr.size = cpu_to_le16(16),
		.op = cpu_to_le32(enable ? DRV_ENABLE : DRV_DISABLE),
		.timeout_ms = cpu_to_le32(enable ? 10 : 0),
	};
	unsigned long flags;
	int ret;

	lockdep_assert_held(&channel_lock);
	spin_lock_irqsave(&reply_lock, flags);
	if (++seq == U16_MAX)
		seq = 0;
	msg.hdr.seq = cpu_to_le16(seq);
	reinit_completion(&ack);
	result = -ETIMEDOUT;
	pending = true;
	spin_unlock_irqrestore(&reply_lock, flags);

	ret = rpmsg_trysend(channel->ept, &msg, sizeof(msg));
	if (!ret)
		wait_for_completion_timeout(&ack, msecs_to_jiffies(250));

	spin_lock_irqsave(&reply_lock, flags);
	pending = false;
	if (!ret)
		ret = result;
	spin_unlock_irqrestore(&reply_lock, flags);
	return ret;
}

static bool gate_clocks = true;
module_param(gate_clocks, bool, 0600);
MODULE_PARM_DESC(gate_clocks, "Drop PCIe clock votes during ADSP handoff");
static struct pci_host_bridge *gate_bridge;

static bool pipa_l1ss_enabled(struct pci_dev *dev, u32 *ctl)
{
	u16 link;
	u32 mask = PCI_L1SS_CTL1_ASPM_L1_1 | PCI_L1SS_CTL1_ASPM_L1_2;

	if (!dev || !dev->l1ss ||
	    pcie_capability_read_word(dev, PCI_EXP_LNKCTL, &link) ||
	    pci_read_config_dword(dev, dev->l1ss + PCI_L1SS_CTL1, ctl) ||
	    link == U16_MAX || *ctl == U32_MAX)
		return false;

	return (link & PCI_EXP_LNKCTL_ASPM_L1) && (*ctl & mask) == mask;
}

bool pipa_pcie_gate_allowed(struct pci_host_bridge *bridge)
{
	return smp_load_acquire(&handed_off) && READ_ONCE(gate_bridge) == bridge;
}

bool pipa_pcie_drv_ready(void)
{
	bool ready;

	if (!READ_ONCE(allow_handoff) || pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return false;

	mutex_lock(&channel_lock);
	ready = channel && !blocked && !handed_off && pipa_pcie_xo_parent();
	mutex_unlock(&channel_lock);
	return ready;
}

int pipa_pcie_handoff(struct pci_dev *pdev)
{
	int ret;

	if (!READ_ONCE(allow_handoff) || pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return -EOPNOTSUPP;

	mutex_lock(&channel_lock);
	if (!channel || blocked || handed_off) {
		ret = !channel ? -ENODEV : blocked ? -ESHUTDOWN : -EALREADY;
		pipa_sleep_note(PIPA_HANDOFF, ret);
		goto out;
	}

	xo = pipa_pcie_xo_parent();
	if (!xo) {
		ret = -ENOENT;
		pipa_sleep_note(PIPA_HANDOFF, ret);
		goto out;
	}

	/* No config reads once the ADSP takes ownership. */
	WRITE_ONCE(gate_bridge, NULL);
	if (READ_ONCE(gate_clocks)) {
		u32 ep = 0, rp = 0;
		bool ep_ok = pipa_l1ss_enabled(pdev, &ep);
		bool rp_ok = pipa_l1ss_enabled(pci_upstream_bridge(pdev), &rp);

		dev_info_once(&pdev->dev, "pipa-aspm: L1SS_CTL1 RP=%#x EP=%#x\n", rp, ep);
		pipa_sleep_note(PIPA_RP, rp_ok ? rp & 15 : -1);
		pipa_sleep_note(PIPA_EP, ep_ok ? ep & 15 : -1);
		if (ep_ok && rp_ok)
			WRITE_ONCE(gate_bridge, pci_find_host_bridge(pdev->bus));
		else
			dev_warn_once(&pdev->dev, "pipa-aspm: L1SS unavailable, keeping clocks\n");
	}

	ret = pipa_drv_send(true);
	pipa_sleep_note(PIPA_HANDOFF, ret);
	if (ret) {
		/* An ACK may have been lost after the remote took ownership. */
		if (ret == -ETIMEDOUT)
			dev_warn(&channel->dev, "pipa-pcie: cancel result %d\n",
				 pipa_drv_send(false));
		blocked = true;
		dev_warn(&channel->dev, "pipa-pcie: handoff failed %d, retaining XO\n", ret);
		goto out;
	}
	smp_store_release(&handed_off, true);
	dev_info_once(&channel->dev, "pipa-pcie: DRV handoff acknowledged\n");
out:
	mutex_unlock(&channel_lock);
	return ret;
}

int pipa_pcie_reclaim(void)
{
	int ret = 0;

	mutex_lock(&channel_lock);
	if (handed_off) {
		WRITE_ONCE(handed_off, false);
		ret = pipa_drv_send(false);
		pipa_sleep_note(PIPA_RECLAIM, ret);
		if (ret) {
			blocked = true;
			dev_err(&channel->dev, "pipa-pcie: DRV reclaim failed %d\n", ret);
		} else {
			dev_info_once(&channel->dev, "pipa-pcie: DRV reclaimed\n");
		}
	}
	mutex_unlock(&channel_lock);
	return ret;
}

/* Last CPU, after tick_freeze(). Never change the running clock tree. */
u32 pipa_pcie_sleep_xo(void)
{
	if (READ_ONCE(timekeeping_suspended) && smp_load_acquire(&handed_off) &&
	    pipa_pcie_only_xo_user(xo))
		return xo_addr;
	return 0;
}

static int pipa_drv_probe(struct rpmsg_device *rpdev)
{
	int ret = 0;

	mutex_lock(&channel_lock);
	if (channel) {
		ret = -EBUSY;
		goto out;
	}
	xo_addr = cmd_db_read_addr("xo.lvl");
	if (!xo_addr) {
		ret = -ENODEV;
		goto out;
	}
	blocked = false;
	channel = rpdev;
	dev_info(&rpdev->dev, "pipa-pcie: DRV ready, XO %#x\n", xo_addr);
out:
	mutex_unlock(&channel_lock);
	return ret;
}

static void pipa_drv_remove(struct rpmsg_device *rpdev)
{
	mutex_lock(&channel_lock);
	WRITE_ONCE(handed_off, false);
	channel = NULL;
	mutex_unlock(&channel_lock);
}

static const struct rpmsg_device_id pipa_drv_ids[] = {
	{ .name = "pcie_drv" },
	{}
};

static struct rpmsg_driver pipa_drv = {
	.drv.name = "pipa-pcie",
	.id_table = pipa_drv_ids,
	.probe = pipa_drv_probe,
	.callback = pipa_drv_reply,
	.remove = pipa_drv_remove,
};

static int __init pipa_drv_init(void)
{
	if (!of_machine_is_compatible("xiaomi,pipa"))
		return 0;
	return register_rpmsg_driver(&pipa_drv);
}
device_initcall(pipa_drv_init);
