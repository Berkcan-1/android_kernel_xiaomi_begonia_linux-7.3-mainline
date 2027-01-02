// SPDX-License-Identifier: GPL-2.0-only
/* Begonia MT6785. Use LK's rails and PHY. Enable dedicated infra gates only.
 * References: Suzaku ufs-mtk.c, clk-mt6785.c and NetizenCore begonia/ufs.rs.
 */
#include <linux/arm-smccc.h>
#include <linux/seq_file.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <ufs/ufshcd.h>
#include <ufs/unipro.h>
#include "ufshcd-pltfrm.h"
#include <linux/begonia-io.h>
#include <linux/begonia-pm.h>

/* Built-in, single non-unbindable host. WLUN PM owns both transitions. */
static struct ufs_hba *bg_host;

bool bg_ufs_asleep(void)
{
	struct ufs_hba *h = READ_ONCE(bg_host);

	return h && ufshcd_is_link_hibern8(h) && ufshcd_is_ufs_dev_sleep(h) &&
	       !READ_ONCE(h->outstanding_tasks) && !READ_ONCE(h->outstanding_reqs) &&
	       !ufshcd_readl(h, REG_UTP_TRANSFER_REQ_DOOR_BELL) &&
	       !ufshcd_readl(h, REG_UTP_TASK_REQ_DOOR_BELL);
}

/* MT6785 UFS only. VA09 supplies the M-PHY, not storage VCC/VCCQ.
 * Match mt6785/ufs-mtk-platform.c and mt6785/mtk_clkbuf_hw.c.
 * System suspend only. Requalify after a clean HCI return. */
#define VA09_CTL 0x1c3a
#define VA09_MON 0x1c3c
#define XO_CTL 0x79e
#define MP_PLL 0x8c
#define MP_CDR 0xb044
#define MP_SQ 0xa0ac
#define MP_DIFZ 0xa09c
#define UFS_XO_ST 0x144
#define UNIPRO_LPM UIC_ARG_MIB(0xd0a8)

static void __iomem *mp;
static bool isolated, spent, xo_off, rail_off, passed_h8;
static int start_rc = -EAGAIN, restore_rc = -EAGAIN;
static int id, va, mon, xo;
static u32 before[4];
static unsigned int down_count, up_count, hce_restarts, context_checks;
static bool lost_context, bad_context;

/* Legacy (non-MCQ) UFSHCI. Compare to the DMA mappings owned by
 * ufshcd, never replay a saved physical address into a new queue. */
static bool queues_match(struct ufs_hba *h)
{
	return ufshcd_readl(h, REG_UTP_TRANSFER_REQ_LIST_BASE_L) == lower_32_bits(h->utrdl_dma_addr) &&
	       ufshcd_readl(h, REG_UTP_TRANSFER_REQ_LIST_BASE_H) == upper_32_bits(h->utrdl_dma_addr) &&
	       ufshcd_readl(h, REG_UTP_TASK_REQ_LIST_BASE_L) == lower_32_bits(h->utmrdl_dma_addr) &&
	       ufshcd_readl(h, REG_UTP_TASK_REQ_LIST_BASE_H) == upper_32_bits(h->utmrdl_dma_addr) &&
	       ufshcd_readl(h, REG_UTP_TRANSFER_REQ_LIST_RUN_STOP) == 1 &&
	       ufshcd_readl(h, REG_UTP_TASK_REQ_LIST_RUN_STOP) == 1;
}

bool bg_ufs_context_ok(void)
{
	struct ufs_hba *h = READ_ONCE(bg_host);

	return h && !bad_context && context_checks >= 2 && bg_ufs_gated() &&
	       bg_ufs_asleep() && ufshcd_is_hba_active(h) && queues_match(h);
}

static void mp_init(struct device *dev)
{
	struct device_node *np;
	struct resource r;
	u32 mode;

	np = of_find_node_by_path("/pmic_clock_buffer_ctrl");
	if (!np || !of_device_is_available(np) ||
	    of_property_read_u32_index(np, "mediatek,clkbuf-config", 6, &mode) || mode != 1) {
		of_node_put(np);
		return;
	}
	of_node_put(np);
	np = of_find_node_by_path("/ufs_mphy@11fa0000");
	if (np && of_device_is_available(np) &&
	    of_device_is_compatible(np, "mediatek,ufs_mphy") &&
	    !of_address_to_resource(np, 0, &r) && r.start == 0x11fa0000 &&
	    resource_size(&r) == 0xc000) {
		mp = devm_ioremap_resource(dev, &r);
		if (IS_ERR(mp))
			mp = NULL;
	}
	of_node_put(np);
}

/* Only read M-PHY while H8 is established and reference power is on. */
static int mp_check(void)
{
	int i;

	if (!mp || !bg_ufs_asleep() || isolated)
		return -ENODEV;
	id = bg_pmic_read(8);
	va = bg_pmic_read(VA09_CTL);
	mon = bg_pmic_read(VA09_MON);
	xo = bg_pmic_read(XO_CTL);
	if (id < 0x5900 || id >= 0x5930 || va < 0 || mon < 0 || xo < 0 ||
	    !(va & mon & BIT(0)) || (xo & GENMASK(14, 12)) != BIT(14))
		return -EPERM;
	before[0] = readl(mp + MP_PLL);
	before[1] = readl(mp + MP_CDR);
	before[2] = readl(mp + MP_SQ);
	before[3] = readl(mp + MP_DIFZ);
	for (i = 0; i < ARRAY_SIZE(before); i++)
		if (before[i] == U32_MAX)
			return -EIO;
	if ((before[0] & (BIT(8) | BIT(10))) || (before[1] & (BIT(17) | BIT(19))) ||
	    (before[2] & BIT(0)) || (before[3] & BIT(18)))
		return -EBUSY;
	return 0;
}

static void mp_bit(u32 offset, u32 mask, bool set)
{
	u32 val = readl(mp + offset);

	writel(set ? val | mask : val & ~mask, mp + offset);
}

static int mp_sip(bool on)
{
	struct arm_smccc_res res;

	arm_smccc_smc(0xc2000276, 1, on, 0, 0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static int mp_power(bool on)
{
	int i, ret, status;

	ret = bg_pmic_update(VA09_CTL, BIT(0), on ? BIT(0) : 0);
	if (ret)
		return ret;
	if (on)
		usleep_range(240, 300);
	for (i = 0; i < 20; i++) {
		status = bg_pmic_read(VA09_MON);
		if (status >= 0 && !!(status & BIT(0)) == on)
			return 0;
		usleep_range(50, 100);
	}
	return -ETIMEDOUT;
}

static int mp_restore(struct ufs_hba *h)
{
	int ret, i;

	for (i = 0; i < 3; i++) {
		ret = bg_ufs_xo(true);
		if (!ret)
			break;
	}
	ufshcd_writel(h, 0, UFS_XO_ST);
	for (i = 0; i < 3; i++)
		if (!mp_power(true))
			break;
	if (i == 3 || ret)
		return -EIO;
	rail_off = xo_off = false;
	ret = mp_sip(true);
	mp_bit(MP_PLL, BIT(11), true);
	mp_bit(MP_PLL, BIT(10), false);
	mp_bit(MP_PLL, BIT(9), false);
	mp_bit(MP_PLL, BIT(8), false);
	mp_bit(MP_CDR, BIT(18), true);
	mp_bit(MP_CDR, BIT(17), false);
	mp_bit(MP_CDR, BIT(20), false);
	mp_bit(MP_CDR, BIT(19), false);
	mp_bit(MP_SQ, BIT(1), true);
	mp_bit(MP_SQ, BIT(0), false);
	udelay(1);
	mp_bit(MP_DIFZ, BIT(18), false);
	readl(mp + MP_DIFZ);
	isolated = false;
	/* Restore UIC interrupts via the core HCE path if INFRA lost
	 * controller context. Leave an intact Hibern8 controller alone. */
	lost_context = !ufshcd_is_hba_active(h) || !queues_match(h);
	if (lost_context) {
		int err = ufshcd_hba_enable(h);

		if (err)
			return err;
		hce_restarts++;
		/* HCE set software state OFF. The device is still in H8. */
		ufshcd_set_link_hibern8(h);
	}
	if (ufshcd_dme_set(h, UNIPRO_LPM, 0))
		return -EIO;
	return ret;
}

static int mp_suspend(struct ufs_hba *h, enum ufs_pm_op op,
		      enum ufs_notify_change_status stage)
{
	u32 attr;
	int ret;

	if (op != UFS_SYSTEM_PM || stage != POST_CHANGE || spent)
		return 0;
	start_rc = mp_check();
	if (!bg_ufs_trial()) {
		passed_h8 = !start_rc;
		return 0;
	}
	spent = true;
	if (start_rc || !passed_h8)
		return -EBUSY;
	ret = ufshcd_dme_get(h, UNIPRO_LPM, &attr);
	if (ret || attr)
		return start_rc = ret ?: -EBUSY;
	ret = ufshcd_dme_set(h, UNIPRO_LPM, 1);
	if (ret) {
		ufshcd_dme_set(h, UNIPRO_LPM, 0);
		return start_rc = ret;
	}
	isolated = true;
	mp_bit(MP_DIFZ, BIT(18), true);
	mp_bit(MP_SQ, BIT(0), true);
	mp_bit(MP_SQ, BIT(1), false);
	mp_bit(MP_CDR, BIT(19), true);
	mp_bit(MP_CDR, BIT(20), true);
	mp_bit(MP_CDR, BIT(17), true);
	mp_bit(MP_CDR, BIT(18), false);
	mp_bit(MP_PLL, BIT(8), true);
	mp_bit(MP_PLL, BIT(9), true);
	mp_bit(MP_PLL, BIT(10), true);
	mp_bit(MP_PLL, BIT(11), false);
	if ((readl(mp + MP_PLL) & GENMASK(11, 8)) != 0x700 ||
	    (readl(mp + MP_CDR) & GENMASK(20, 17)) != 0x1a0000 ||
	    (readl(mp + MP_SQ) & 3) != 1 || !(readl(mp + MP_DIFZ) & BIT(18))) {
		ret = -EIO;
		goto undo;
	}
	ret = mp_sip(false);
	if (ret)
		goto undo;
	msleep(15);
	ret = bg_ufs_xo(false);
	if (ret)
		goto undo;
	xo_off = true;
	ufshcd_writel(h, 0, UFS_XO_ST);
	ret = mp_power(false);
	if (ret)
		goto undo;
	rail_off = true;
	down_count++;
	dev_info(h->dev, "M-PHY isolated, XO7 and VA09 verified off\n");
	return 0;
undo:
	start_rc = ret;
	restore_rc = mp_restore(h);
	if (restore_rc)
		dev_err(h->dev, "M-PHY rollback error %d\n", restore_rc);
	return ret;
}

static int mp_resume(struct ufs_hba *h, enum ufs_pm_op op)
{
	if (!isolated)
		return 0;
	restore_rc = mp_restore(h);
	if (!restore_rc)
		restore_rc = ufshcd_uic_hibern8_exit(h);
	if (!restore_rc) {
		ufshcd_set_link_active(h);
		restore_rc = ufshcd_make_hba_operational(h);
	}
	if (!restore_rc && (!queues_match(h) || !ufshcd_is_hba_active(h) ||
			    !(ufshcd_readl(h, REG_CONTROLLER_STATUS) & UIC_COMMAND_READY)))
		restore_rc = -EIO;
	if (restore_rc) {
		bad_context = true;
		dev_err(h->dev, "M-PHY resume error %d\n", restore_rc);
		return ufshcd_link_recovery(h);
	}
	context_checks++;
	up_count++;
	mon = bg_pmic_read(VA09_MON);
	xo = bg_pmic_read(XO_CTL);
	/* Only a fully recovered link may arm another rail transition. */
	if (up_count == down_count && ufshcd_is_link_active(h) &&
	    (ufshcd_readl(h, REG_CONTROLLER_ENABLE) & CONTROLLER_ENABLE) &&
	    mon >= 0 && (mon & BIT(0)) &&
	    xo >= 0 && (xo & BIT(14)))
		spent = false;
	dev_info(h->dev, "M-PHY restored, HCI operational\n");
	return 0;
}

bool bg_ufs_can_test(void)
{
	return passed_h8 && !spent && !isolated;
}

bool bg_ufs_gated(void)
{
	return isolated && rail_off && xo_off;
}

void bg_ufs_show(struct seq_file *m)
{
	seq_printf(m, "hci checks=%u restarts=%u lost=%d bad=%d\n",
		   context_checks, hce_restarts, lost_context, bad_context);
	seq_printf(m, "mp_map %d\nmp_ready %d\nmp_spent %d\nmp_cmd %d %d\n",
		   !!mp, bg_ufs_can_test(), spent, start_rc, restore_rc);
	seq_printf(m, "mp_pmic %#x %#x %#x %#x\nmp_regs %#x %#x %#x %#x\n",
		   id, va, mon, xo, before[0], before[1], before[2], before[3]);
	seq_printf(m, "mp_off %d %d\nmp_cycles %u %u\n", xo_off, rail_off,
		   down_count, up_count);
}

static int mt6785_dma(struct ufs_hba *hba)
{
	/* MT6785 UFSHCI CAP[24] (0x3587071f) advertises 64-bit addressing;
	 * 32-bit mask overflows on >4 GiB RAM with swiotlb=noforce.
	 */
	if (hba->capabilities & MASK_64_ADDRESSING_SUPPORT) {
		if (!dma_set_mask_and_coherent(hba->dev, DMA_BIT_MASK(64)))
			return 0;
	}
	return dma_set_mask_and_coherent(hba->dev, DMA_BIT_MASK(32));
}

static int mt6785_init(struct ufs_hba *hba)
{
	/*
	 * MT6785 UFS HCI v2.0 leaves CAP[29] (LSDB_SUPPORT) set even though it
	 * only supports legacy single-doorbell mode (upstream ufs-mediatek.c
	 * sets UFSHCD_QUIRK_BROKEN_LSDBS_CAP for non-MCQ hosts).
	 */
	hba->quirks |= UFSHCD_QUIRK_BROKEN_AUTO_HIBERN8 |
		       UFSHCD_QUIRK_BROKEN_LSDBS_CAP |
		       UFSHCI_QUIRK_SKIP_MANUAL_WB_FLUSH_CTRL;
	hba->lanes_per_direction = 1;
	hba->rpm_lvl = UFS_PM_LVL_0;
	/* Match mediatek,spm-level on begonia. No runtime gating. */
	hba->spm_lvl = UFS_PM_LVL_3;
	return 0;
}

static int mt6785_hce(struct ufs_hba *hba, enum ufs_notify_change_status stage)
{
	if (stage == PRE_CHANGE) {
		hba->vps->hba_enable_delay_us = 600;
	} else {
		/* MT6785 does not use HCI-driven XO request (Suzaku XOUFS_ST). */
		ufshcd_writel(hba, 0, 0x144);
		dev_info(hba->dev, "U03 HCE enabled\n");
	}
	return 0;
}

static int mt6785_link(struct ufs_hba *hba, enum ufs_notify_change_status stage)
{
	u32 val;
	int ret;

	if (stage == POST_CHANGE) {
		ret = ufshcd_dme_set(hba, UIC_ARG_MIB(PA_LOCAL_TX_LCC_ENABLE), 0);
		dev_info(hba->dev, "U05 link up, local TX LCC result %d\n", ret);
		return 0; /* Nonfatal in Suzaku. */
	}
	dev_info(hba->dev, "U04 UniPro startup\n");
	ufshcd_writel(hba, 0, REG_AUTO_HIBERNATE_IDLE_TIMER);
	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(0xd0a8), &val);
	if (ret)
		return ret;
	if (val == 1) {
		ret = ufshcd_dme_set(hba, UIC_ARG_MIB(0xd0a8), 0);
		if (ret)
			return ret;
	}
	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(0xd0a6), &val);
	if (ret)
		return ret;
	/* No deep stall or scrambling during first bring-up. */
	ret = ufshcd_dme_set(hba, UIC_ARG_MIB(0xd0a6), val & ~BIT(6));
	if (ret)
		return ret;
	return ufshcd_dme_set(hba, UIC_ARG_MIB(0x1585), 0);
}

/* Match stock MT6785 /proc/ufs_debug: HS-G3 Rate B, FAST_MODE, 1 lane.
 * LK already leaves VA09/M-PHY calibrated; fall back to PWM-G4 if needed.
 */
static int mt6785_negotiate(struct ufs_hba *hba,
			    const struct ufs_pa_layer_attr *max,
			    struct ufs_pa_layer_attr *out)
{
	struct ufs_host_params p;
	int ret;

	ufshcd_init_host_params(&p);
	p.rx_lanes = p.tx_lanes = 1;
	p.rx_pwr_hs = p.tx_pwr_hs = FAST_MODE;
	p.hs_rx_gear = p.hs_tx_gear = UFS_HS_G3;
	p.hs_rate = PA_HS_MODE_B;
	p.pwm_rx_gear = p.pwm_tx_gear = UFS_PWM_G4;
	if (max->pwr_rx == SLOW_MODE || max->pwr_tx == SLOW_MODE)
		p.desired_working_mode = UFS_PWM_MODE;
	else
		p.desired_working_mode = UFS_HS_MODE;
	ret = ufshcd_negotiate_pwr_params(&p, max, out);
	if (!ret)
		dev_info(hba->dev, "U06 negotiate pwr=%u/%u gear=%u/%u lane=%u/%u rate=%u\n",
			 out->pwr_rx, out->pwr_tx, out->gear_rx, out->gear_tx,
			 out->lane_rx, out->lane_tx, out->hs_rate);
	return ret;
}

static const struct ufs_hba_variant_ops mt6785_ops = {
	.name = "mt6785-lk",
	.init = mt6785_init,
	.suspend = mp_suspend,
	.resume = mp_resume,
	.negotiate_pwr_mode = mt6785_negotiate,
	.set_dma_mask = mt6785_dma,
	.hce_enable_notify = mt6785_hce,
	.link_startup_notify = mt6785_link,
};

static int mt6785_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	
	struct resource *res;
	struct ufs_hba *hba;
	void __iomem *io, *infra, *top;
	u32 lanes, version;
	int irq, ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!of_machine_is_compatible("mediatek,MT6785") ||
	    !res || res->start != 0x11270000 || resource_size(res) != 0x2300 ||
	    of_property_read_u32(dev->of_node, "lanes-per-direction", &lanes) ||
	    lanes != 1)
		return -ENODEV;
	/* Clock source lives in CK_CFG_11. Do not retune a PLL or
	 * power a cold PHY. LK must have left the UFS supply and XO on.
	 */
	top = bg_top();
	infra = bg_infra();
	if (!top || !infra) {
		if (top)
			iounmap(top);
		if (infra)
			iounmap(infra);
		return -ENODEV;
	}
	ret = -EHOSTDOWN;
	if (!(readl(top + 0xd0) & BIT(7))) {
		ret = bg_enable(infra, 0xc8, BIT(5));
		if (!ret)
			ret = bg_enable(infra, 0xac, 0x50003800);
	}
	iounmap(infra);
	iounmap(top);
	if (ret)
		return dev_err_probe(dev, ret, "U01 AXI or UniPro clock unavailable\n");
	usleep_range(100, 150);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	io = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(io))
		return PTR_ERR(io);
	version = readl(io + REG_UFS_VERSION);
	if (version != 0x200 && version != 0x210 &&
	    version != 0x300 && version != 0x310)
		return dev_err_probe(dev, -ENODEV, "U02 unknown HCI %x\n", version);
	if (readl(io + REG_UTP_TRANSFER_REQ_DOOR_BELL) ||
	    readl(io + REG_UTP_TASK_REQ_DOOR_BELL))
		return dev_err_probe(dev, -EBUSY, "U02 LK transfers pending\n");
	dev_info(dev, "U02 HCI %x CAP %#x, IRQ %d, LK handoff\n",
		 version, readl(io + REG_CONTROLLER_CAPABILITIES), irq);
	/* Vendor clock IDs and vcc-supply cannot use generic DT parsing yet. */
	ret = ufshcd_alloc_host(dev, &hba);
	if (ret)
		return ret;
	hba->vops = &mt6785_ops;
	ret = ufshcd_init(hba, io, irq);
	if (ret)
		return dev_err_probe(dev, ret, "UFS host init failed\n");
	pm_runtime_set_active(dev);
	pm_runtime_forbid(dev);
	pm_runtime_enable(dev);
	mp_init(dev);
	WRITE_ONCE(bg_host, hba);
	return 0;
}

static const struct of_device_id mt6785_match[] = {
	{ .compatible = "mediatek,ufshci" }, {}
};
static struct platform_driver mt6785_driver = {
	.probe = mt6785_probe,
	.remove = ufshcd_pltfrm_remove,
	.driver = {
		.name = "ufs-mt6785-lk",
		.of_match_table = mt6785_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6785_driver);
