// SPDX-License-Identifier: GPL-2.0-only
/* Begonia MT6785. Use LK's rails and PHY. Enable dedicated infra gates only.
 * References: Suzaku ufs-mtk.c, clk-mt6785.c and NetizenCore begonia/ufs.rs.
 */
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <ufs/ufshcd.h>
#include <ufs/unipro.h>
#include "ufshcd-pltfrm.h"
#include <linux/begonia-io.h>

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
	hba->spm_lvl = UFS_PM_LVL_0;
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
