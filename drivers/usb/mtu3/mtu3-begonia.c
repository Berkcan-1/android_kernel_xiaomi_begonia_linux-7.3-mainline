// SPDX-License-Identifier: GPL-2.0-only
/* MT6785 USB2 peripheral bring-up for Begonia (MTU3 + MT_PHY_V2 T-PHY).
 * Initializes usbphy0@11e40000 out of LK savecurrent/UART state and resets
 * IPPC@11203e00 so /sys/class/udc/musb-hdrc comes up reliably on both normal
 * and fastboot-originated boots. Never enables OTG VBUS boost.
 * References: Suzaku phy-mtk-mt6785.c, phy-mtk-ssusb-reg.h, mtu3_plat_v2.c.
 */
#include <linux/begonia-io.h>
#include <linux/begonia-pm.h>
#include <linux/dma-mapping.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pm_runtime.h>
#include <linux/unaligned.h>
#include "mtu3.h"
#include "mtu3_dr.h"
#include "mtu3_debug.h"

/* MT_PHY_V2 sub-block offsets inside usbphy0@11e40000 */
#define U2PHY_COM_OFF		0x300
#define U3PHYA_OFF		0xb00

#define U2_USBPHYACR1		(U2PHY_COM_OFF + 0x04)
#define U2_USBPHYACR6		(U2PHY_COM_OFF + 0x18)
#define U2_U2PHYACR4		(U2PHY_COM_OFF + 0x20)
#define U2_U2PHYDTM0		(U2PHY_COM_OFF + 0x68)
#define U2_U2PHYDTM1		(U2PHY_COM_OFF + 0x6c)
#define U3_PHYA_REG1		(U3PHYA_OFF + 0x04)

#define RG_USB20_INTR_CAL_MSK	GENMASK(23, 19)
#define RG_USB20_VRT_SEL_MSK	GENMASK(14, 12)
#define RG_USB20_TERM_SEL_MSK	GENMASK(10, 8)

#define RG_USB20_PHY_REV_6_MSK	GENMASK(31, 30)
#define RG_USB20_BC11_SW_EN	BIT(23)
#define RG_USB20_OTG_VBUSCMP_EN	BIT(20)
#define RG_USB20_DISCTH_MSK	GENMASK(7, 4)

#define RG_USB20_DP_100K_MODE	BIT(18)
#define RG_USB20_DM_100K_EN	BIT(17)
#define USB20_DP_100K_EN	BIT(16)
#define RG_USB20_GPIO_CTL	BIT(9)
#define USB20_GPIO_MODE		BIT(8)

#define DTM0_CLEAR_MASK		(GENMASK(31, 30) | BIT(26) | BIT(23) | \
				 BIT(21) | BIT(20) | BIT(19) | BIT(18) | \
				 BIT(17) | GENMASK(13, 10) | BIT(7) | \
				 BIT(6) | GENMASK(5, 4) | BIT(2))

#define DTM1_CLEAR_MASK		(BIT(16) | BIT(4))
#define DTM1_DEV_SET_MASK	(BIT(13) | BIT(12) | BIT(10) | BIT(5) | BIT(2))

#define RG_SSUSB_VUSB10_ON	BIT(29)

static void phy_rmw(void __iomem *base, u32 off, u32 clr, u32 set)
{
	u32 v = readl(base + off);

	writel((v & ~clr) | set, base + off);
}

static void __iomem *bc_phy;

static int begonia_u2phy_init(struct device *dev)
{
	struct device_node *np, *tune;
	struct resource r;
	void __iomem *phy;
	const u8 *devinfo;
	u32 vrt = 4, term = 4, enh = 1;
	int len;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-phy");
	if (!np)
		return -ENODEV;
	if (of_address_to_resource(np, 0, &r) ||
	    r.start != 0x11e40000 || resource_size(&r) != 0x10000) {
		of_node_put(np);
		return -ENODEV;
	}
	tune = of_get_compatible_child(np, "mediatek,phy_tuning");
	if (tune) {
		of_property_read_u32(tune, "u2_vrt_ref", &vrt);
		of_property_read_u32(tune, "u2_term_ref", &term);
		of_property_read_u32(tune, "u2_enhance", &enh);
		of_node_put(tune);
	}
	of_node_put(np);

	phy = ioremap(r.start, resource_size(&r));
	if (!phy)
		return -ENOMEM;

	/* Follow Suzaku phy_init_soc() + phy_recover() for U2 device mode. */
	phy_rmw(phy, U3_PHYA_REG1, 0, RG_SSUSB_VUSB10_ON);
	phy_rmw(phy, U2_U2PHYDTM0, DTM0_CLEAR_MASK, 0);
	phy_rmw(phy, U2_U2PHYDTM1, DTM1_CLEAR_MASK, 0);
	phy_rmw(phy, U2_U2PHYACR4,
		RG_USB20_GPIO_CTL | USB20_GPIO_MODE |
		USB20_DP_100K_EN | RG_USB20_DM_100K_EN,
		RG_USB20_DP_100K_MODE);
	phy_rmw(phy, U2_USBPHYACR6,
		RG_USB20_BC11_SW_EN | RG_USB20_OTG_VBUSCMP_EN, 0);
	udelay(800);

	/* Force peripheral session valid without touching OTG VBUS boost. */
	phy_rmw(phy, U2_U2PHYDTM1, DTM1_CLEAR_MASK, DTM1_DEV_SET_MASK);

	/* Apply efuse U2 current calibration from LK atag,devinfo[108]. */
	if (of_chosen) {
		devinfo = of_get_property(of_chosen, "atag,devinfo", &len);
		if (devinfo && len >= 110 * 4 &&
		    get_unaligned_le32(devinfo) == (u32)(len / 4 - 1)) {
			u32 cal = get_unaligned_le32(devinfo + 109 * 4) & 0x1f;

			if (cal)
				phy_rmw(phy, U2_USBPHYACR1,
					RG_USB20_INTR_CAL_MSK, cal << 19);
		}
	}

	if (vrt <= 7)
		phy_rmw(phy, U2_USBPHYACR1, RG_USB20_VRT_SEL_MSK, vrt << 12);
	if (term <= 7)
		phy_rmw(phy, U2_USBPHYACR1, RG_USB20_TERM_SEL_MSK, term << 8);
	if (enh <= 3)
		phy_rmw(phy, U2_USBPHYACR6, RG_USB20_PHY_REV_6_MSK, enh << 30);
	phy_rmw(phy, U2_USBPHYACR6, RG_USB20_DISCTH_MSK, 0xf << 4);

	bc_phy = phy;
	dev_info(dev, "MT6785 USB2 T-PHY ready (vrt=%u term=%u enh=%u)\n",
		 vrt, term, enh);
	return 0;
}

static unsigned int begonia_usb_saving;
static ssize_t saving_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	return sysfs_emit(buf, "%u\n", begonia_usb_saving);
}
static ssize_t saving_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	begonia_usb_saving = !!val;
	return count;
}
static DEVICE_ATTR_RW(saving);

static struct ssusb_mtk *begonia_ssusb;

bool bg_usb_ready(void)
{
	return begonia_ssusb && begonia_ssusb->u3d &&
	       begonia_ssusb->u3d->g.state == USB_STATE_CONFIGURED;
}

int bg_usb_info(int *softconn, int *active)
{
	if (!begonia_ssusb || !begonia_ssusb->u3d) {
		if (softconn)
			*softconn = -1;
		if (active)
			*active = -1;
		return -1;
	}
	if (softconn)
		*softconn = begonia_ssusb->u3d->softconnect;
	if (active)
		*active = begonia_ssusb->u3d->is_active;
	return begonia_ssusb->u3d->g.state;
}

static int begonia_usb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *mac, *ippc;
	struct ssusb_mtk *ss;
	void __iomem *infra, *ip;
	u32 hw;
	int ret;

	mac = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mac");
	ippc = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ippc");
	if (!of_machine_is_compatible("mediatek,MT6785") || !mac || !ippc ||
	    mac->start != 0x11201000 || resource_size(mac) != 0x3000 ||
	    ippc->start != 0x11203e00 || resource_size(ippc) != 0x100)
		return -ENODEV;
	infra = bg_infra();
	if (!infra)
		return -ENODEV;
	ret = bg_enable(infra, 0xac, BIT(31) | BIT(1));
	iounmap(infra);
	if (ret)
		return dev_err_probe(dev, ret, "USB clocks unavailable\n");
	udelay(250);

	/* Map only the nested IPPC window; ssusb_gadget_init() claims MAC. */
	ip = devm_ioremap(dev, ippc->start, resource_size(ippc));
	if (!ip)
		return -ENOMEM;
	hw = readl(ip + U3D_SSUSB_HW_ID);
	if (!hw || hw == U32_MAX)
		return dev_err_probe(dev, -ENODEV, "SSUSB IPPC unreachable\n");

	ret = begonia_u2phy_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "USB2 PHY init failed\n");

	/* Clean SW reset clears any stale LK fastboot endpoint/QMU state. */
	mtu3_setbits(ip, U3D_SSUSB_IP_PW_CTRL0, SSUSB_IP_SW_RST);
	udelay(50);
	mtu3_clrbits(ip, U3D_SSUSB_IP_PW_CTRL0, SSUSB_IP_SW_RST);
	udelay(50);

	ss = devm_kzalloc(dev, sizeof(*ss), GFP_KERNEL);
	if (!ss)
		return -ENOMEM;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ss->dev = dev;
	ss->ippc_base = ip;
	ss->dr_mode = USB_DR_MODE_PERIPHERAL;
	ss->u3p_dis_msk = BIT(0);
	platform_set_drvdata(pdev, ss);
	ssusb_debugfs_create_root(ss);
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	ret = ssusb_gadget_init(ss);
	if (ret) {
		pm_runtime_disable(dev);
		pm_runtime_put_noidle(dev);
		ssusb_debugfs_remove_root(ss);
		return dev_err_probe(dev, ret, "MTU3 gadget initialization failed\n");
	}
	if (device_create_file(dev, &dev_attr_saving))
		dev_warn(dev, "could not create saving sysfs attr\n");
	begonia_ssusb = ss;
	dev_info(dev, "MT6785 USB2 UDC ready for Android configfs (hw 0x%x)\n", hw);
	return 0;
}

static void begonia_usb_remove(struct platform_device *pdev)
{
	struct ssusb_mtk *ss = platform_get_drvdata(pdev);

	begonia_ssusb = NULL;
	device_remove_file(&pdev->dev, &dev_attr_saving);
	ssusb_gadget_exit(ss);
	pm_runtime_disable(&pdev->dev);
	pm_runtime_put_noidle(&pdev->dev);
	ssusb_debugfs_remove_root(ss);
}

/* MT6785 U2 savecurrent. CHRDET on the PMIC is the cable wake source.
 * A gadget can retain CONFIGURED after physical disconnect, so use the
 * PMIC latch, not the software state. Keep the controller clocks mapped.
 */
static DEFINE_MUTEX(bg_phy_lock);
static bool phy_saved, phy_skip;
static u32 dtm0, dtm1;

bool bg_usb_asleep(void)
{
	return READ_ONCE(phy_saved) && !READ_ONCE(phy_skip);
}

#define U2_FORCE_LINES (BIT(23) | BIT(21) | BIT(20) | BIT(19) | BIT(17))
#define U2_LINE_DATA (GENMASK(13, 10) | GENMASK(7, 4) | BIT(2))
#define U2_SUSPEND (BIT(18) | BIT(3))
#define U2_SESSION (BIT(5) | BIT(4) | BIT(2))

static int bg_usb_restore(struct device *dev)
{
	struct ssusb_mtk *ss = dev_get_drvdata(dev);

	guard(mutex)(&bg_phy_lock);
	if (!phy_saved)
		return 0;
	phy_rmw(bc_phy, U2_U2PHYDTM0, U2_FORCE_LINES | U2_LINE_DATA | U2_SUSPEND, dtm0);
	usleep_range(800, 950);
	phy_rmw(bc_phy, U2_U2PHYDTM1, U2_SESSION, dtm1);
	phy_saved = false;
	if ((readl(bc_phy + U2_U2PHYDTM1) & U2_SESSION) != dtm1) {
		phy_skip = true;
		dev_warn(dev, "USB session restore mismatch\n");
	}
	return ssusb_gadget_resume(ss, PMSG_RESUME);
}

static int bg_usb_save(struct device *dev)
{
	struct ssusb_mtk *ss = dev_get_drvdata(dev);
	u32 v;
	int ext, ret;

	guard(mutex)(&bg_phy_lock);
	if (!bg_gfx_trial() || !bc_phy || phy_skip || !ss || !ss->u3d ||
	    !ss->u3d->is_active || !ss->u3d->gadget_driver ||
	    (readl(bc_phy + U2_USBPHYACR6) & RG_USB20_BC11_SW_EN))
		return 0;
	ext = bg_pmic_read(0xa88);
	if (ext < 0 || (ext & 1))
		return 0;
	dtm0 = readl(bc_phy + U2_U2PHYDTM0);
	if (dtm0 & DTM0_CLEAR_MASK)
		return 0;
	dtm0 &= U2_SUSPEND;
	dtm1 = readl(bc_phy + U2_U2PHYDTM1) & U2_SESSION;
	if (dtm1 != (BIT(5) | BIT(2)))
		return 0;
	ret = ssusb_gadget_suspend(ss, PMSG_SUSPEND);
	if (ret)
		return ret;
	ret = readl_poll_timeout(ss->ippc_base + U3D_SSUSB_IP_PW_STS1, v,
				 v & SSUSB_IP_SLEEP_STS, 100, 100000);
	ext = bg_pmic_read(0xa88);
	if (ret || ext < 0 || (ext & 1)) {
		if (ret) {
			phy_skip = true;
			dev_warn(dev, "USB sleep ACK absent, retaining PHY\n");
		}
		return ssusb_gadget_resume(ss, PMSG_RESUME);
	}
	phy_rmw(bc_phy, U2_U2PHYDTM0, 0, U2_SUSPEND);
	usleep_range(2000, 2200);
	phy_rmw(bc_phy, U2_U2PHYDTM0, U2_LINE_DATA,
		BIT(7) | BIT(6) | BIT(4) | BIT(2) | U2_FORCE_LINES);
	usleep_range(800, 950);
	phy_rmw(bc_phy, U2_U2PHYDTM0, BIT(3), 0);
	udelay(1);
	phy_rmw(bc_phy, U2_U2PHYDTM1, U2_SESSION, BIT(4));
	udelay(10);
	phy_saved = true;
	dev_info_once(dev, "U2 savecurrent entered\n");
	return 0;
}

static const struct dev_pm_ops bg_usb_pm = {
	.suspend_late = bg_usb_save,
	.resume_early = bg_usb_restore,
};

static const struct of_device_id begonia_usb_ids[] = {
	{ .compatible = "mediatek,mt6785-mtu3" }, {}
};
static struct platform_driver begonia_usb_driver = {
	.probe = begonia_usb_probe,
	.remove = begonia_usb_remove,
	.driver = {
		.name = "mt6785-mtu3-peripheral",
		.of_match_table = begonia_usb_ids,
		.pm = &bg_usb_pm,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(begonia_usb_driver);

/* LK forces the USB2 session bits, so the controller may miss a
 * physical unplug. The charger worker already sampled CHRDET low.
 * Confirm it twice more before notifying the gadget of a lost host.
 * Do not touch the pull-up or change BC1.2 permission on a live cable.
 */
bool bg_usb_confirm_detach(void)
{
	struct mtu3 *mtu;
	unsigned long flags;
	bool notified = false;
	int ext;

	if (!bg_usb_ready())
		return false;
	msleep(30);
	guard(mutex)(&bg_phy_lock);
	if (phy_saved || !begonia_ssusb || !begonia_ssusb->u3d)
		return false;
	mtu = begonia_ssusb->u3d;
	ext = bg_pmic_read(0xa88);
	if (ext < 0 || (ext & 1))
		return false;
	usleep_range(5000, 6000);
	ext = bg_pmic_read(0xa88);
	if (ext < 0 || (ext & 1))
		return false;
	spin_lock_irqsave(&mtu->lock, flags);
	if (mtu->is_active && mtu->g.state == USB_STATE_CONFIGURED) {
		mtu3_gadget_disconnect(mtu);
		notified = true;
	}
	spin_unlock_irqrestore(&mtu->lock, flags);
	return notified;
}

/* Disconnect the USB2 pull-up only for a fresh cable detection.
 * Keep the gadget's requested softconnect state intact. */
int bg_usb_bc12(bool detect)
{
	struct mtu3 *mtu;
	unsigned long flags;

	guard(mutex)(&bg_phy_lock);
	if (phy_saved)
		return -EBUSY;
	if (!bc_phy || !begonia_ssusb || !begonia_ssusb->u3d)
		return -ENODEV;
	mtu = begonia_ssusb->u3d;
	spin_lock_irqsave(&mtu->lock, flags);
	if (detect && (!mtu->is_active || mtu->g.state == USB_STATE_CONFIGURED)) {
		spin_unlock_irqrestore(&mtu->lock, flags);
		return -EBUSY;
	}
	if (detect && mtu->softconnect)
		mtu3_dev_on_off(mtu, 0);
	phy_rmw(bc_phy, U2_USBPHYACR6, RG_USB20_BC11_SW_EN,
		detect ? RG_USB20_BC11_SW_EN : 0);
	if (!detect && mtu->softconnect && mtu->is_active)
		mtu3_dev_on_off(mtu, 1);
	spin_unlock_irqrestore(&mtu->lock, flags);
	return 0;
}
