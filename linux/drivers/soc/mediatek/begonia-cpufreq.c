// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 (Begonia) CPUFreq driver for Linux 7.3.10.
 *
 * Scales Little cluster (CPU 0..5, ARMPLL_LL + VPROC2/VSRAM_PROC2) and
 * Big cluster (CPU 6..7, ARMPLL_L + VPROC1/VSRAM_PROC1) using glitchless
 * DDS updates (fixed POSDIV=2, CKDIV1=1) and safe MT6359 voltage stepping.
 */
#define pr_fmt(fmt) "begonia-cpufreq: " fmt

#include <linux/begonia-io.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>

extern int bg_pmic_read(u16 addr);
extern int bg_pmic_update(u16 addr, u16 mask, u16 val);

/* APMIXEDSYS @ 0x1000c000 */
#define ARMPLL_LL_CON1			0x204U
#define ARMPLL_L_CON1			0x214U
#define PLL_PCW_CHG			BIT(31)
#define PLL_POSDIV_SHIFT		24
#define PLL_POSDIV_MASK			(0x7U << PLL_POSDIV_SHIFT)
#define PLL_DDS_MASK			0x3fffffU

/* MCUCFG @ 0x0c530000 */
#define CKDIV1_LL_CFG			0xa2a0U
#define CKDIV1_L_CFG			0xa2a4U
#define CKDIV1_SHIFT			17
#define CKDIV1_MASK			(0x1fU << CKDIV1_SHIFT)
#define CKDIV1_DIV1			8U
#define CKDIV1_DIV2			10U /* freq * 2 / 4 (glitchless /2) */

/* MT6359 PMIC registers */
#define MT6359_BUCK_VPROC1_ELR0		0x172eU /* Big cluster (cpu6-7) */
#define MT6359_BUCK_VPROC2_ELR0		0x17b2U /* Little cluster (cpu0-5) */
#define MT6359_LDO_VSRAM_PROC1_ELR	0x1b40U
#define MT6359_LDO_VSRAM_PROC2_ELR	0x1b42U

struct bg_opp {
	unsigned int freq_khz;
	unsigned int vproc_uv;
	unsigned int vsram_uv;
};

/*
 * All frequencies keep VCO = freq * 2 in [1600, 3700] MHz (POSDIV=2, CKDIV1=1)
 * so PLL DDS updates are completely glitchless without touching POSDIV.
 */
static const struct bg_opp bg_ll_opps[] = {
	{  800000,  725000,  850000 },
	{ 1000000,  762500,  862500 },
	{ 1200000,  800000,  900000 },
	{ 1400000,  850000,  950000 },
	{ 1600000,  900000, 1000000 },
	{ 1733000,  950000, 1050000 },
	{ 1850000, 1000000, 1100000 },
};

static const struct bg_opp bg_bl_opps[] = {
	{  835000,  750000,  850000 },
	{ 1085000,  800000,  900000 },
	{ 1308000,  862500,  962500 },
	{ 1530000,  925000, 1025000 },
	{ 1733000, 1000000, 1100000 },
	{ 1850000, 1050000, 1150000 },
};

struct bg_cluster {
	const char *name;
	u32 pll_off;
	u32 div_off;
	u16 vproc_reg;
	u16 vsram_reg;
	const struct bg_opp *opps;
	unsigned int nr_opps;
	unsigned int cur_idx;
	struct cpufreq_frequency_table *freq_tbl;
	struct mutex lock;
};

static void __iomem *bg_apmixed;
static void __iomem *bg_mcucfg;
static atomic_t bg_cpufreq_screen_off = ATOMIC_INIT(0);

static struct bg_cluster bg_clusters[2] = {
	[0] = {
		.name = "little",
		.pll_off = ARMPLL_LL_CON1,
		.div_off = CKDIV1_LL_CFG,
		.vproc_reg = MT6359_BUCK_VPROC2_ELR0,
		.vsram_reg = MT6359_LDO_VSRAM_PROC2_ELR,
		.opps = bg_ll_opps,
		.nr_opps = ARRAY_SIZE(bg_ll_opps),
	},
	[1] = {
		.name = "big",
		.pll_off = ARMPLL_L_CON1,
		.div_off = CKDIV1_L_CFG,
		.vproc_reg = MT6359_BUCK_VPROC1_ELR0,
		.vsram_reg = MT6359_LDO_VSRAM_PROC1_ELR,
		.opps = bg_bl_opps,
		.nr_opps = ARRAY_SIZE(bg_bl_opps),
	},
};

static u16 vproc_uv_to_reg(unsigned int uv)
{
	if (uv < 400000)
		uv = 400000;
	return (u16)clamp((uv - 400000 + 6249) / 6250, 0U, 0x7fU);
}

static u16 vsram_uv_to_reg(unsigned int uv)
{
	if (uv < 500000)
		uv = 500000;
	return (u16)clamp((uv - 500000 + 6249) / 6250, 0U, 0x7fU);
}

static unsigned int bg_read_cluster_khz(struct bg_cluster *c)
{
	u32 con1 = readl(bg_apmixed + c->pll_off);
	u32 dds = con1 & PLL_DDS_MASK;
	u32 pos_sel = (con1 & PLL_POSDIV_MASK) >> PLL_POSDIV_SHIFT;
	u32 posdiv = 1U << pos_sel;
	u64 vco_khz = div_u64((u64)dds * 26000ULL, 16384ULL);

	if (posdiv == 0)
		posdiv = 1;
	return (unsigned int)div_u64(vco_khz, posdiv);
}

static int bg_set_volt(struct bg_cluster *c, unsigned int vproc_uv,
		       unsigned int vsram_uv, bool up)
{
	u16 vp = vproc_uv_to_reg(vproc_uv);
	u16 vs = vsram_uv_to_reg(vsram_uv);
	int ret;

	if (up) {
		ret = bg_pmic_update(c->vsram_reg, 0x7f, vs);
		if (ret)
			return ret;
		udelay(15);
		ret = bg_pmic_update(c->vproc_reg, 0x7f, vp);
		if (ret)
			return ret;
		udelay(25);
	} else {
		ret = bg_pmic_update(c->vproc_reg, 0x7f, vp);
		if (ret)
			return ret;
		udelay(15);
		ret = bg_pmic_update(c->vsram_reg, 0x7f, vs);
		if (ret)
			return ret;
		udelay(15);
	}
	return 0;
}

static void bg_set_ckdiv1(struct bg_cluster *c, u32 div_val)
{
	u32 div_cfg;

	if (!bg_mcucfg)
		return;
	div_cfg = readl(bg_mcucfg + c->div_off);
	if (((div_cfg & CKDIV1_MASK) >> CKDIV1_SHIFT) != div_val) {
		div_cfg = (div_cfg & ~CKDIV1_MASK) | (div_val << CKDIV1_SHIFT);
		writel(div_cfg, bg_mcucfg + c->div_off);
		udelay(5);
	}
}

static void bg_set_pll_khz(struct bg_cluster *c, unsigned int freq_khz)
{
	u32 con1, dds;

	/* Ensure CKDIV1 = /1 */
	bg_set_ckdiv1(c, CKDIV1_DIV1);

	/* Fixed POSDIV=2 (sel=1): VCO = freq_khz * 2 */
	dds = (u32)div_u64((u64)freq_khz * 2ULL * 16384ULL, 26000ULL) & PLL_DDS_MASK;
	con1 = readl(bg_apmixed + c->pll_off);
	con1 &= ~(PLL_POSDIV_MASK | PLL_DDS_MASK);
	con1 |= (1U << PLL_POSDIV_SHIFT) | dds | PLL_PCW_CHG;
	writel(con1, bg_apmixed + c->pll_off);
	udelay(20);
}

void begonia_cpufreq_set_screen(bool on)
{
	int ci;

	if (!bg_apmixed)
		return;

	if (!on) {
		atomic_set(&bg_cpufreq_screen_off, 1);
		for (ci = 0; ci < 2; ci++) {
			struct bg_cluster *c = &bg_clusters[ci];

			mutex_lock(&c->lock);
			/* Drop to lowest PLL (800/835 MHz), engage glitchless
			 * CKDIV1=/2 (400/417 MHz), then lower VPROC to 0.65V
			 * (keeping VSRAM at 0.85V floor).
			 */
			bg_set_pll_khz(c, c->opps[0].freq_khz);
			bg_set_ckdiv1(c, CKDIV1_DIV2);
			bg_set_volt(c, 650000, 850000, false);
			c->cur_idx = 0;
			mutex_unlock(&c->lock);
		}
	} else {
		for (ci = 0; ci < 2; ci++) {
			struct bg_cluster *c = &bg_clusters[ci];
			const struct bg_opp *opp;

			mutex_lock(&c->lock);
			opp = &c->opps[c->cur_idx];
			bg_set_volt(c, opp->vproc_uv, opp->vsram_uv, true);
			bg_set_ckdiv1(c, CKDIV1_DIV1);
			bg_set_pll_khz(c, opp->freq_khz);
			mutex_unlock(&c->lock);
		}
		atomic_set(&bg_cpufreq_screen_off, 0);
	}
}
EXPORT_SYMBOL(begonia_cpufreq_set_screen);

static struct bg_cluster *cpu_to_cluster(unsigned int cpu)
{
	return (cpu < 6) ? &bg_clusters[0] : &bg_clusters[1];
}

static int bg_cpufreq_target_index(struct cpufreq_policy *policy,
				   unsigned int index)
{
	struct bg_cluster *c = cpu_to_cluster(policy->cpu);
	const struct bg_opp *old_opp, *new_opp;
	int ret = 0;

	if (index >= c->nr_opps)
		return -EINVAL;
	if (atomic_read(&bg_cpufreq_screen_off))
		return 0;

	mutex_lock(&c->lock);
	if (atomic_read(&bg_cpufreq_screen_off)) {
		mutex_unlock(&c->lock);
		return 0;
	}
	old_opp = &c->opps[c->cur_idx];
	new_opp = &c->opps[index];

	if (new_opp->freq_khz >= old_opp->freq_khz) {
		ret = bg_set_volt(c, new_opp->vproc_uv, new_opp->vsram_uv, true);
		if (!ret)
			bg_set_pll_khz(c, new_opp->freq_khz);
	} else {
		bg_set_pll_khz(c, new_opp->freq_khz);
		ret = bg_set_volt(c, new_opp->vproc_uv, new_opp->vsram_uv, false);
	}
	if (!ret)
		c->cur_idx = index;
	mutex_unlock(&c->lock);
	return ret;
}

static unsigned int bg_cpufreq_get(unsigned int cpu)
{
	struct bg_cluster *c = cpu_to_cluster(cpu);

	return c->opps[c->cur_idx].freq_khz;
}

static int bg_cpufreq_init(struct cpufreq_policy *policy)
{
	struct bg_cluster *c = cpu_to_cluster(policy->cpu);
	unsigned int i, boot_khz, best = 0;

	cpumask_clear(policy->cpus);
	if (policy->cpu < 6) {
		for (i = 0; i < 6; i++)
			if (cpu_online(i))
				cpumask_set_cpu(i, policy->cpus);
	} else {
		for (i = 6; i < 8; i++)
			if (cpu_online(i))
				cpumask_set_cpu(i, policy->cpus);
	}

	boot_khz = bg_read_cluster_khz(c);
	for (i = 0; i < c->nr_opps; i++) {
		if (c->opps[i].freq_khz <= boot_khz)
			best = i;
	}
	c->cur_idx = best;

	policy->freq_table = c->freq_tbl;
	policy->cpuinfo.transition_latency = 200000; /* 200 us for snappy schedutil */

	pr_info("cluster %s (cpu%u): boot=%u kHz -> init opp=%u kHz (range %u..%u kHz)\n",
		c->name, policy->cpu, boot_khz, c->opps[best].freq_khz,
		c->opps[0].freq_khz, c->opps[c->nr_opps - 1].freq_khz);
	return 0;
}

static struct cpufreq_driver bg_cpufreq_driver = {
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= bg_cpufreq_target_index,
	.get		= bg_cpufreq_get,
	.init		= bg_cpufreq_init,
	.name		= "begonia-cpufreq",
};

static int __init begonia_cpufreq_init(void)
{
	int ci, i, ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	bg_apmixed = bg_bank("/apmixed@1000c000", "mediatek,apmixed", 0x1000c000);
	if (!bg_apmixed) {
		pr_warn("apmixed unavailable; cpufreq disabled\n");
		return -ENODEV;
	}
	bg_mcucfg = ioremap(0x0c530000, 0x10000);

	for (ci = 0; ci < 2; ci++) {
		struct bg_cluster *c = &bg_clusters[ci];

		mutex_init(&c->lock);
		c->freq_tbl = kcalloc(c->nr_opps + 1, sizeof(*c->freq_tbl), GFP_KERNEL);
		if (!c->freq_tbl)
			return -ENOMEM;
		for (i = 0; i < (int)c->nr_opps; i++) {
			c->freq_tbl[i].driver_data = i;
			c->freq_tbl[i].frequency = c->opps[i].freq_khz;
		}
		c->freq_tbl[c->nr_opps].frequency = CPUFREQ_TABLE_END;
	}

	ret = cpufreq_register_driver(&bg_cpufreq_driver);
	if (ret)
		pr_err("cpufreq_register_driver failed (%d)\n", ret);
	else
		pr_info("registered MT6785 CPUFreq (little 800..1850MHz, big 835..1850MHz)\n");
	return ret;
}
late_initcall(begonia_cpufreq_init);
