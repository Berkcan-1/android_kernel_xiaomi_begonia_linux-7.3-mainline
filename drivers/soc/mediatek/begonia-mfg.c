// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 Mali-G76 MC4 (MFG) power & clock bring-up for Begonia on Linux 7.3.10.
 *
 * Implements the exact Suzaku MT6785 power-on sequence:
 *   1. MT6359 VPU (VSRAM_GPU = 0.85V) & VGPU11 (VGPU = 0.80V) via begonia-pwrap.
 *   2. APMIXEDSYS MFGPLL (~400 MHz, POSDIV=4, VCO=1600 MHz) & TOPCKGEN TOP_MUX_MFG.
 *   3. SPM MTCMOS MFG0..MFG5 + INFRACFG_AO MFG1 bus protect release.
 *   4. MFGCFG BG3D clock gate clear, HWCG DCM setup, and timestamp enable.
 */
#define pr_fmt(fmt) "begonia-mfg: " fmt

#include <linux/begonia-io.h>
#include <linux/begonia-pm.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/of.h>

/* MT6359 PMIC registers (Suzaku include/linux/mfd/mt6359/registers.h) */
#define MT6359_BUCK_VPU_CON0		0x1488
#define MT6359_BUCK_VPU_DBG1		0x14a8
#define MT6359_BUCK_VPU_ELR0		0x14ac
#define MT6359_BUCK_VGPU11_CON0		0x1588
#define MT6359_BUCK_VGPU11_DBG1		0x15a8
#define MT6359_BUCK_VGPU11_ELR0		0x15ac

/* APMIXEDSYS @ 0x1000c000 */
#define MFGPLL_CON0			0x0250
#define MFGPLL_CON1			0x0254
#define MFGPLL_PWR_CON0			0x025c
#define PLL_EN				BIT(0)
#define PLL_PWR_ON			BIT(0)
#define PLL_ISO_EN			BIT(1)
/* 728 MHz = (26 MHz * 0x0e0000 / 2^14) / 2 (POSDIV=1, VCO=1456 MHz) */
#define MFGPLL_728MHZ_CON1		0x810e0000U

/* TOPCKGEN @ 0x10000000 */
#define CLK_CFG_UPDATE			0x0004
#define CK_CFG_3_SET			0x0054
#define CK_CFG_3_CLR			0x0058

/* INFRACFG_AO @ 0x10001000 */
#define INFRA_TOPAXI_PROTECTEN_CLR	0x02a4
#define INFRA_TOPAXI_PROTECTEN_1_CLR	0x02ac
#define MFG1_PROT_STEP1_0_MASK		(BIT(19) | BIT(20) | BIT(21))
#define MFG1_PROT_STEP2_0_MASK		(BIT(21) | BIT(22))

/* SPM @ 0x10006000 */
#define SPM_POWERON_CONFIG_EN		0x0000
#define SPM_PROJECT_CODE_EN		0x0b160001U
#define SPM_PWR_STATUS			0x0160
#define SPM_PWR_STATUS_2ND		0x0164
#define MFG0_PWR_CON			0x0328
#define MFG1_PWR_CON			0x032c
#define MFG2_PWR_CON			0x0330
#define MFG3_PWR_CON			0x0334
#define MFG4_PWR_CON			0x0338
#define MFG5_PWR_CON			0x0350

#define PWR_RST_B			BIT(0)
#define PWR_ISO				BIT(1)
#define PWR_ON				BIT(2)
#define PWR_ON_2ND			BIT(3)
#define PWR_CLK_DIS			BIT(4)

struct mfg_domain {
	const char *name;
	u32 con_ofs;
	u32 sta_mask;
	u32 sram_bits; /* number of SRAM PDN bits (0, 1, or 2) */
	bool release_prot;
};

static const struct mfg_domain mfg_domains[] = {
	{ "MFG0", MFG0_PWR_CON, BIT(4),  0, false },
	{ "MFG1", MFG1_PWR_CON, BIT(7),  2, true  },
	{ "MFG2", MFG2_PWR_CON, BIT(20), 1, false },
	{ "MFG3", MFG3_PWR_CON, BIT(22), 1, false },
	{ "MFG4", MFG4_PWR_CON, BIT(23), 1, false },
	{ "MFG5", MFG5_PWR_CON, BIT(13), 1, false },
};

static DEFINE_MUTEX(mfg_lock);
static bool mfg_on;
static bool mfg_idle;
static void __iomem *g_spm, *g_infra, *g_top, *g_apmixed, *g_mfgcfg;

static int mfg_domain_on(const struct mfg_domain *d)
{
	void __iomem *con = g_spm + d->con_ofs;
	u32 v;
	int ret;

	writel(readl(con) | PWR_ON, con);
	writel(readl(con) | PWR_ON_2ND, con);

	ret = readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS, v,
					(v & d->sta_mask) == d->sta_mask,
					5, 5000);
	if (ret) {
		pr_err("%s PWR_STATUS timeout (%#x)\n", d->name, v);
		return ret;
	}
	ret = readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS_2ND, v,
					(v & d->sta_mask) == d->sta_mask,
					5, 5000);
	if (ret) {
		pr_err("%s PWR_STATUS_2ND timeout (%#x)\n", d->name, v);
		return ret;
	}

	writel(readl(con) & ~PWR_CLK_DIS, con);
	writel(readl(con) & ~PWR_ISO, con);
	writel(readl(con) | PWR_RST_B, con);

	if (d->sram_bits >= 1) {
		writel(readl(con) & ~BIT(8), con);
		ret = readl_poll_timeout_atomic(con, v, !(v & BIT(12)), 5, 5000);
		if (ret) {
			pr_err("%s SRAM0 ack timeout (%#x)\n", d->name, v);
			return ret;
		}
	}
	if (d->sram_bits >= 2) {
		writel(readl(con) & ~BIT(9), con);
		ret = readl_poll_timeout_atomic(con, v, !(v & BIT(13)), 5, 5000);
		if (ret) {
			pr_err("%s SRAM1 ack timeout (%#x)\n", d->name, v);
			return ret;
		}
	}

	if (d->release_prot) {
		writel(MFG1_PROT_STEP2_0_MASK, g_infra + INFRA_TOPAXI_PROTECTEN_CLR);
		writel(MFG1_PROT_STEP1_0_MASK, g_infra + INFRA_TOPAXI_PROTECTEN_1_CLR);
	}
	return 0;
}

int begonia_mfg_power_on(void)
{
	int ret, i;
	u32 val;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	guard(mutex)(&mfg_lock);
	if (mfg_on)
		return 0;

	if (!g_spm)
		g_spm = bg_bank("/sleep@10006000", "mediatek,sleep", 0x10006000);
	if (!g_infra)
		g_infra = bg_infra();
	if (!g_top)
		g_top = bg_top();
	if (!g_apmixed)
		g_apmixed = bg_bank("/apmixed@1000c000", "mediatek,apmixed", 0x1000c000);
	if (!g_mfgcfg)
		g_mfgcfg = bg_bank("/mfgcfg@13fbf000", "mediatek,mfgcfg", 0x13fbf000);

	if (!g_spm || !g_infra || !g_top || !g_apmixed || !g_mfgcfg) {
		pr_err("missing MMIO bank spm=%d infra=%d top=%d apm=%d mfg=%d\n",
		       !!g_spm, !!g_infra, !!g_top, !!g_apmixed, !!g_mfgcfg);
		return -ENODEV;
	}

	/* 1. Power on VSRAM_GPU (VPU = 0.85V) first, then VGPU (VGPU11 = 0.80V). */
	ret = bg_pmic_update(MT6359_BUCK_VPU_ELR0, 0x7f, 0x48); /* 400 + 72*6.25 = 850mV */
	if (ret) {
		pr_err("VSRAM_GPU voltage set failed (%d)\n", ret);
		return ret;
	}
	ret = bg_pmic_update(MT6359_BUCK_VPU_CON0, BIT(0), BIT(0));
	if (ret) {
		pr_err("VSRAM_GPU enable failed (%d)\n", ret);
		return ret;
	}
	usleep_range(300, 500);

	ret = bg_pmic_update(MT6359_BUCK_VGPU11_ELR0, 0x7f, 0x40); /* 400 + 64*6.25 = 800mV */
	if (ret) {
		pr_err("VGPU11 voltage set failed (%d)\n", ret);
		return ret;
	}
	ret = bg_pmic_update(MT6359_BUCK_VGPU11_CON0, BIT(0), BIT(0));
	if (ret) {
		pr_err("VGPU11 enable failed (%d)\n", ret);
		return ret;
	}
	usleep_range(300, 500);

	/* 2. Enable MFGPLL @ 400 MHz and switch TOP_MUX_MFG to mfgpll_ck (parent 1). */
	writel(readl(g_apmixed + MFGPLL_PWR_CON0) | PLL_PWR_ON, g_apmixed + MFGPLL_PWR_CON0);
	udelay(2);
	writel(readl(g_apmixed + MFGPLL_PWR_CON0) & ~PLL_ISO_EN, g_apmixed + MFGPLL_PWR_CON0);
	udelay(2);
	writel(MFGPLL_728MHZ_CON1, g_apmixed + MFGPLL_CON1);
	writel(readl(g_apmixed + MFGPLL_CON0) | PLL_EN, g_apmixed + MFGPLL_CON0);
	udelay(30);

	writel(BIT(23) | (3U << 16), g_top + CK_CFG_3_CLR);
	writel(1U << 16, g_top + CK_CFG_3_SET);
	writel(BIT(14), g_top + CLK_CFG_UPDATE);
	udelay(5);

	/* 3. Enable SPM register writes and power on MFG0..MFG5 MTCMOS domains. */
	writel(SPM_PROJECT_CODE_EN, g_spm + SPM_POWERON_CONFIG_EN);
	for (i = 0; i < ARRAY_SIZE(mfg_domains); i++) {
		ret = mfg_domain_on(&mfg_domains[i]);
		if (ret)
			return ret;
	}

	/* 4. Ungate BG3D clock, set MFG HWCG DCM, enable timestamp register. */
	writel(BIT(0), g_mfgcfg + 0x08);
	val = readl(g_mfgcfg + 0xb0);
	val &= ~(BIT(8) | BIT(10));
	writel(val, g_mfgcfg + 0xb0);
	val = readl(g_mfgcfg + 0x20);
	val |= BIT(23) | BIT(25);
	writel(val, g_mfgcfg + 0x20);
	writel(readl(g_mfgcfg + 0x24) | BIT(0), g_mfgcfg + 0x24);
	writel(BIT(0), g_mfgcfg + 0x130);

	mfg_on = true;
	pr_info("MFG0..5 + MFGPLL(400MHz) + VGPU(0.80V)/VSRAM(0.85V) powered on (vpu_en=%d vgpu_en=%d cg=%#x)\n",
		bg_pmic_read(MT6359_BUCK_VPU_DBG1) & 1,
		bg_pmic_read(MT6359_BUCK_VGPU11_DBG1) & 1,
		readl(g_mfgcfg + 0x00));
	return 0;
}

void begonia_mfg_set_idle(bool idle)
{
	if (!mfg_on || !g_top)
		return;

	guard(mutex)(&mfg_lock);
	if (!mfg_on || !g_top || mfg_idle == idle)
		return;

	if (idle) {
		/* Park TOP_MUX_MFG on clk26m (26 MHz), power down MFGPLL,
		 * and lower VGPU11/VSRAM_GPU to 0.65V / 0.75V.
		 */
		writel(BIT(23) | (3U << 16), g_top + CK_CFG_3_CLR);
		writel(BIT(14), g_top + CLK_CFG_UPDATE);
		udelay(5);
		if (g_apmixed) {
			writel(readl(g_apmixed + MFGPLL_CON0) & ~PLL_EN,
			       g_apmixed + MFGPLL_CON0);
			udelay(1);
			writel(readl(g_apmixed + MFGPLL_PWR_CON0) | PLL_ISO_EN,
			       g_apmixed + MFGPLL_PWR_CON0);
			udelay(1);
			writel(readl(g_apmixed + MFGPLL_PWR_CON0) & ~PLL_PWR_ON,
			       g_apmixed + MFGPLL_PWR_CON0);
		}
		bg_pmic_update(MT6359_BUCK_VGPU11_ELR0, 0x7f, 0x28); /* 650mV */
		udelay(30);
		bg_pmic_update(MT6359_BUCK_VPU_ELR0, 0x7f, 0x38);    /* 750mV */
		mfg_idle = true;
	} else {
		bg_pmic_update(MT6359_BUCK_VPU_ELR0, 0x7f, 0x48);    /* 850mV */
		udelay(80);
		bg_pmic_update(MT6359_BUCK_VGPU11_ELR0, 0x7f, 0x40); /* 800mV */
		udelay(80);
		if (g_apmixed) {
			writel(readl(g_apmixed + MFGPLL_PWR_CON0) | PLL_PWR_ON,
			       g_apmixed + MFGPLL_PWR_CON0);
			udelay(2);
			writel(readl(g_apmixed + MFGPLL_PWR_CON0) & ~PLL_ISO_EN,
			       g_apmixed + MFGPLL_PWR_CON0);
			udelay(2);
			writel(MFGPLL_728MHZ_CON1, g_apmixed + MFGPLL_CON1);
			writel(readl(g_apmixed + MFGPLL_CON0) | PLL_EN,
			       g_apmixed + MFGPLL_CON0);
			udelay(30);
		}
		writel(BIT(23) | (3U << 16), g_top + CK_CFG_3_CLR);
		writel(1U << 16, g_top + CK_CFG_3_SET);
		writel(BIT(14), g_top + CLK_CFG_UPDATE);
		udelay(5);
		mfg_idle = false;
	}
}
EXPORT_SYMBOL(begonia_mfg_set_idle);

/* Only the Mali power-off callback knows when all jobs have drained.
 * Blanking the panel can race the final frame or a background GPU user.
 */
void begonia_mfg_power_off(void)
{
	begonia_mfg_set_idle(true);
}

static int mfg_domain_off(const struct mfg_domain *d)
{
	void __iomem *con = g_spm + d->con_ofs;
	u32 mask = (1U << d->sram_bits) - 1, v, ack;
	int ret;

	if (d->release_prot) {
		ack = MFG1_PROT_STEP1_0_MASK;
		writel(ack, g_infra + 0x2a8);
		ret = readl_poll_timeout_atomic(g_infra + 0x258, v,
						(v & ack) == ack, 5, 5000);
		if (ret)
			return ret;
		ack = MFG1_PROT_STEP2_0_MASK;
		writel(ack, g_infra + 0x2a0);
		ret = readl_poll_timeout_atomic(g_infra + 0x228, v,
						(v & ack) == ack, 5, 5000);
		if (ret)
			return ret;
	}
	if (mask) {
		writel(readl(con) | (mask << 8), con);
		ack = mask << 12;
		ret = readl_poll_timeout_atomic(con, v, (v & ack) == ack, 5, 5000);
		if (ret)
			return ret;
	}
	writel(readl(con) | PWR_ISO, con);
	writel(readl(con) | PWR_CLK_DIS, con);
	writel(readl(con) & ~PWR_RST_B, con);
	writel(readl(con) & ~PWR_ON, con);
	writel(readl(con) & ~PWR_ON_2ND, con);
	ret = readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS, v,
					!(v & d->sta_mask), 5, 5000);
	if (ret)
		return ret;
	return readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS_2ND, v,
					!(v & d->sta_mask), 5, 5000);
}

int bg_mfg_suspend_domains(void)
{
	int i, ret;

	guard(mutex)(&mfg_lock);
	if (!mfg_on || !mfg_idle || !bg_gfx_trial())
		return -EBUSY;
	writel(SPM_PROJECT_CODE_EN, g_spm + SPM_POWERON_CONFIG_EN);
	for (i = ARRAY_SIZE(mfg_domains) - 1; i >= 0; i--) {
		ret = mfg_domain_off(&mfg_domains[i]);
		if (ret) {
			pr_err("MFG%d suspend timeout, rolling back\n", i);
			for (; i < ARRAY_SIZE(mfg_domains); i++)
				if (mfg_domain_on(&mfg_domains[i]))
					break;
			break;
		}
	}
	/* On partial rollback the GPU context is lost too. */
	mfg_on = false;
	mfg_idle = false;
	pr_info("MFG suspend result %d status=%x/%x\n", ret,
		readl(g_spm + SPM_PWR_STATUS), readl(g_spm + SPM_PWR_STATUS_2ND));
	return ret;
}
