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
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/energy_model.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/topology.h>
#include "begonia-sleep.h"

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
	unsigned int pll_khz;
	u8 div;
	unsigned int vproc_uv;
	unsigned int vsram_uv;
};

/*
 * All PLL frequencies keep VCO = pll_khz * 2 in [1600, 3700] MHz (POSDIV=2)
 * so PLL DDS updates are glitchless; lower OPPs use glitchless MCUCFG CKDIV1=/2.
 */
static const struct bg_opp bg_ll_opps[] = {
	{  400000,  800000, CKDIV1_DIV2,  650000,  850000 },
	{  500000, 1000000, CKDIV1_DIV2,  662500,  850000 },
	{  600000, 1200000, CKDIV1_DIV2,  687500,  850000 },
	{  800000,  800000, CKDIV1_DIV1,  725000,  850000 },
	{ 1000000, 1000000, CKDIV1_DIV1,  762500,  862500 },
	{ 1200000, 1200000, CKDIV1_DIV1,  800000,  900000 },
	{ 1400000, 1400000, CKDIV1_DIV1,  850000,  950000 },
	{ 1600000, 1600000, CKDIV1_DIV1,  900000, 1000000 },
	{ 1733000, 1733000, CKDIV1_DIV1,  950000, 1050000 },
	{ 1850000, 1850000, CKDIV1_DIV1, 1000000, 1100000 },
};

static const struct bg_opp bg_bl_opps[] = {
	{  417000,  835000, CKDIV1_DIV2,  650000,  850000 },
	{  542000, 1085000, CKDIV1_DIV2,  687500,  850000 },
	{  835000,  835000, CKDIV1_DIV1,  750000,  850000 },
	{ 1085000, 1085000, CKDIV1_DIV1,  800000,  900000 },
	{ 1308000, 1308000, CKDIV1_DIV1,  862500,  962500 },
	{ 1530000, 1530000, CKDIV1_DIV1,  925000, 1025000 },
	{ 1733000, 1733000, CKDIV1_DIV1, 1000000, 1100000 },
	{ 1850000, 1850000, CKDIV1_DIV1, 1050000, 1150000 },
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
	struct freq_qos_request screen_max;
};

static void __iomem *bg_apmixed;
static void __iomem *bg_mcucfg;
static DEFINE_MUTEX(bg_limits_lock);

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
	u32 div = (readl(bg_mcucfg + c->div_off) & CKDIV1_MASK) >> CKDIV1_SHIFT;

	/* Account for the post-PLL divider on policy reinitialization. */
	if (div == CKDIV1_DIV2)
		posdiv *= 2;
	return DIV_ROUND_CLOSEST_ULL(vco_khz, posdiv);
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

static void bg_set_opp_clk(struct bg_cluster *c, const struct bg_opp *opp)
{
	u32 con1, dds;

	/* Engage /2 divider before changing PLL when targeting a /2 OPP */
	if (opp->div == CKDIV1_DIV2)
		bg_set_ckdiv1(c, CKDIV1_DIV2);

	/* Fixed POSDIV=2 (sel=1): VCO = pll_khz * 2 */
	dds = (u32)div_u64((u64)opp->pll_khz * 2ULL * 16384ULL, 26000ULL) & PLL_DDS_MASK;
	con1 = readl(bg_apmixed + c->pll_off);
	con1 &= ~(PLL_POSDIV_MASK | PLL_DDS_MASK);
	con1 |= (1U << PLL_POSDIV_SHIFT) | dds | PLL_PCW_CHG;
	writel(con1, bg_apmixed + c->pll_off);
	udelay(20);

	if (opp->div == CKDIV1_DIV1)
		bg_set_ckdiv1(c, CKDIV1_DIV1);
}

/* Let schedutil own policy->cur and the actual transitions. A black
 * screen can still mean audio, modem or resume work. Allow the first /1
 * OPP for that work, and request the minimum when the governor suspends.
 */
/* Protected by bg_limits_lock, including policy reinitialization. */
static bool battery_saver;
static unsigned int thermal_big_cap_khz = FREQ_QOS_MAX_DEFAULT_VALUE;
static unsigned int thermal_little_cap_khz = FREQ_QOS_MAX_DEFAULT_VALUE;

static void bg_report_hw_pressure(struct bg_cluster *c, s32 limit_khz)
{
	struct cpumask mask;
	unsigned int max_khz = c->opps[c->nr_opps - 1].freq_khz;
	unsigned long cap_khz;
	int cpu;

	cpumask_clear(&mask);
	if (c == &bg_clusters[0]) {
		for (cpu = 0; cpu < 6; cpu++)
			if (cpu_possible(cpu))
				cpumask_set_cpu(cpu, &mask);
	} else {
		for (cpu = 6; cpu < 8; cpu++)
			if (cpu_possible(cpu))
				cpumask_set_cpu(cpu, &mask);
	}
	cap_khz = (limit_khz > 0 && (unsigned int)limit_khz < max_khz)
			? (unsigned long)limit_khz : (unsigned long)max_khz;
	arch_update_hw_pressure(&mask, cap_khz);
}

static s32 screen_limit(struct bg_cluster *c, bool on)
{
	unsigned int i;
	s32 limit = FREQ_QOS_MAX_DEFAULT_VALUE;
	unsigned int tcap = (c == &bg_clusters[0]) ? thermal_little_cap_khz
						   : thermal_big_cap_khz;

	if (!on)
		for (i = 0; i < c->nr_opps; i++)
			if (c->opps[i].div == CKDIV1_DIV1)
				return c->opps[i].freq_khz;
	/* Keep the existing, stricter screen-off caps. Use only OPPs
	 * already present in the PM54 tables, without changing voltages. */
	if (battery_saver)
		limit = c == &bg_clusters[0] ? 1400000 : 1308000;
	if (tcap < (unsigned int)limit)
		limit = (s32)tcap;
	return limit;
}

static int bg_apply_limits(bool on)
{
	int i, ret = 0;

	for (i = 0; i < ARRAY_SIZE(bg_clusters); i++) {
		struct bg_cluster *c = &bg_clusters[i];
		s32 lim = screen_limit(c, on);

		if (freq_qos_request_active(&c->screen_max) &&
		    freq_qos_update_request(&c->screen_max, lim) < 0) {
			pr_warn_ratelimited("%s: screen limit failed\n", c->name);
			ret = -EIO;
		} else {
			bg_report_hw_pressure(c, lim);
		}
	}
	return ret;
}

void begonia_cpufreq_set_screen(bool on)
{
	guard(mutex)(&bg_limits_lock);
	bg_apply_limits(on);
}
EXPORT_SYMBOL(begonia_cpufreq_set_screen);

/* Smooth multi-step thermal cap & scheduler hardware-pressure reporting. */
void begonia_cpufreq_update_thermal(int peak_mc)
{
	unsigned int new_big = FREQ_QOS_MAX_DEFAULT_VALUE;
	unsigned int new_little = FREQ_QOS_MAX_DEFAULT_VALUE;

	if (peak_mc >= 76000) {
		new_big = 1085000;
		new_little = 1200000;
	} else if (peak_mc >= 68000) {
		new_big = 1308000;
		new_little = 1600000;
	} else if (peak_mc >= 60000) {
		new_big = 1530000;
		new_little = FREQ_QOS_MAX_DEFAULT_VALUE;
	} else if (peak_mc >= 56000) {
		return;
	}

	guard(mutex)(&bg_limits_lock);
	if (new_big == thermal_big_cap_khz && new_little == thermal_little_cap_khz)
		return;
	thermal_big_cap_khz = new_big;
	thermal_little_cap_khz = new_little;
	bg_apply_limits(bg_screen_is_on());
}
EXPORT_SYMBOL(begonia_cpufreq_update_thermal);

static ssize_t begonia_saver_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	guard(mutex)(&bg_limits_lock);
	return sysfs_emit(buf, "%u\n", battery_saver);
}

static ssize_t begonia_saver_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	bool enabled, old;
	int ret = kstrtobool(buf, &enabled);

	if (ret)
		return ret;
	guard(mutex)(&bg_limits_lock);
	old = battery_saver;
	battery_saver = enabled;
	ret = bg_apply_limits(bg_screen_is_on());
	if (ret) {
		battery_saver = old;
		bg_apply_limits(bg_screen_is_on());
		return ret;
	}
	return count;
}
static DEVICE_ATTR_RW(begonia_saver);

static struct bg_cluster *cpu_to_cluster(unsigned int cpu)
{
	return (cpu < 6) ? &bg_clusters[0] : &bg_clusters[1];
}

static int bg_get_active_power(struct device *dev, unsigned long *power,
			       unsigned long *freq)
{
	struct bg_cluster *c = cpu_to_cluster(dev->id);
	unsigned int i, dyn = (dev->id < 6) ? 95U : 420U;
	const struct bg_opp *opp = NULL;

	for (i = 0; i < c->nr_opps; i++) {
		if (c->opps[i].freq_khz > *freq) {
			opp = &c->opps[i];
			break;
		}
	}
	if (!opp)
		return -EINVAL;

	*freq = opp->freq_khz;
	{
		u64 v_mv = opp->vproc_uv / 1000U;
		u64 f_mhz = opp->freq_khz / 1000U;
		u64 p_mw = div_u64((u64)dyn * v_mv * v_mv * f_mhz, 1000000000ULL);

		*power = max_t(unsigned long, (unsigned long)p_mw, 1UL);
	}
	return 0;
}

static int bg_cpufreq_target_index(struct cpufreq_policy *policy,
				   unsigned int index)
{
	struct bg_cluster *c = cpu_to_cluster(policy->cpu);
	const struct bg_opp *old_opp, *new_opp;
	int ret = 0;

	if (index >= c->nr_opps)
		return -EINVAL;

	mutex_lock(&c->lock);
	old_opp = &c->opps[c->cur_idx];
	new_opp = &c->opps[index];

	if (new_opp->freq_khz >= old_opp->freq_khz) {
		ret = bg_set_volt(c, new_opp->vproc_uv, new_opp->vsram_uv, true);
		if (!ret)
			bg_set_opp_clk(c, new_opp);
	} else {
		bg_set_opp_clk(c, new_opp);
		/* The clock has already changed. Reporting the old, higher
		 * OPP on a PMIC error would let the next increase skip the
		 * voltage raise. Keep the actual index and report the error.
		 */
		if (bg_set_volt(c, new_opp->vproc_uv, new_opp->vsram_uv, false))
			pr_warn_ratelimited("%s: voltage reduction failed at %u kHz\n",
					    c->name, new_opp->freq_khz);
	}
	if (!ret)
		WRITE_ONCE(c->cur_idx, index);
	mutex_unlock(&c->lock);
	return ret;
}

static unsigned int bg_cpufreq_get(unsigned int cpu)
{
	struct bg_cluster *c = cpu_to_cluster(cpu);

	return c->opps[READ_ONCE(c->cur_idx)].freq_khz;
}

static int bg_cpufreq_init(struct cpufreq_policy *policy)
{
	struct bg_cluster *c = cpu_to_cluster(policy->cpu);
	unsigned int i, boot_khz, best = 0;
	int ret;

	cpumask_clear(policy->cpus);
	if (policy->cpu < 6) {
		for (i = 0; i < 6; i++)
			if (cpu_possible(i))
				cpumask_set_cpu(i, policy->cpus);
	} else {
		for (i = 6; i < 8; i++)
			if (cpu_possible(i))
				cpumask_set_cpu(i, policy->cpus);
	}

	boot_khz = bg_read_cluster_khz(c);
	for (i = 0; i < c->nr_opps; i++) {
		if (c->opps[i].freq_khz <= boot_khz + 2)
			best = i;
	}
	c->cur_idx = best;

	policy->freq_table = c->freq_tbl;
	policy->suspend_freq = c->opps[0].freq_khz;

	guard(mutex)(&bg_limits_lock);
	ret = freq_qos_add_request(&policy->constraints, &c->screen_max, FREQ_QOS_MAX,
				   screen_limit(c, bg_screen_is_on()));
	if (ret < 0)
		return ret;
	policy->cpuinfo.transition_latency = 100000; /* 100 us for ultra-snappy schedutil */

	{
		struct device *cpu_dev = get_cpu_device(policy->cpu);
		struct em_data_callback em_cb = EM_DATA_CB(bg_get_active_power);

		if (cpu_dev && IS_ENABLED(CONFIG_ENERGY_MODEL)) {
			int em_ret = em_dev_register_perf_domain(cpu_dev, c->nr_opps,
								 &em_cb, policy->cpus,
								 false);
			if (em_ret)
				pr_warn("%s: EM register failed (%d)\n", c->name, em_ret);
			else
				pr_info("%s: EAS energy model registered (%u states)\n",
					c->name, c->nr_opps);
		}
	}

	pr_info("cluster %s (cpu%u): boot=%u kHz -> init opp=%u kHz (range %u..%u kHz)\n",
		c->name, policy->cpu, boot_khz, c->opps[best].freq_khz,
		c->opps[0].freq_khz, c->opps[c->nr_opps - 1].freq_khz);
	return 0;
}

static void bg_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct bg_cluster *c = cpu_to_cluster(policy->cpu);

	guard(mutex)(&bg_limits_lock);
	if (freq_qos_request_active(&c->screen_max))
		freq_qos_remove_request(&c->screen_max);
}

static struct cpufreq_driver bg_cpufreq_driver = {
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= bg_cpufreq_target_index,
	.get		= bg_cpufreq_get,
	.init		= bg_cpufreq_init,
	.exit		= bg_cpufreq_exit,
	.suspend	= cpufreq_generic_suspend,
	.name		= "begonia-cpufreq",
};

static int __init begonia_cpufreq_init(void)
{
	struct device *root;
	int ci, i, ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	bg_apmixed = bg_bank("/apmixed@1000c000", "mediatek,apmixed", 0x1000c000);
	if (!bg_apmixed) {
		pr_warn("apmixed unavailable; cpufreq disabled\n");
		return -ENODEV;
	}
	bg_mcucfg = ioremap(0x0c530000, 0x10000);
	if (!bg_mcucfg)
		return -ENOMEM;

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

	for (i = 0; i < 8; i++) {
		if (cpu_possible(i))
			topology_set_cpu_scale(i, i < 6 ? 420UL : 1024UL);
	}

	ret = cpufreq_register_driver(&bg_cpufreq_driver);
	if (ret)
		pr_err("cpufreq_register_driver failed (%d)\n", ret);
	else {
		root = bus_get_dev_root(&cpu_subsys);
		if (root) {
			if (device_create_file(root, &dev_attr_begonia_saver))
				pr_warn("battery saver switch unavailable\n");
			put_device(root);
		}
		pr_info("registered MT6785 CPUFreq (little 400..1850MHz cap=420, big 417..1850MHz cap=1024)\n");
	}
	return ret;
}
late_initcall(begonia_cpufreq_init);
