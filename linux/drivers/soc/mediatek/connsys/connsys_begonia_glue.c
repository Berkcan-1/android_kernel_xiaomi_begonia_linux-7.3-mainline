// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 (Begonia) CONSYS hardware glue for Linux 7.3.10.
 *
 * Bridges MT6359 PMIC VCN18 / VCN33_1 / VCN33_2 LDOs and DCXO XO_WCN
 * (EXTBUF2) via begonia-pwrap's bg_pmic_update(), plus INFRACFG_AO
 * BTIF/AP_DMA clock gates.
 */
#define pr_fmt(fmt) "begonia-connsys: " fmt

#include <linux/begonia-io.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include "mtk_clkbuf_ctl.h"
#include "upmu_common.h"
#include "mtk_pmic_api_buck.h"

extern int bg_pmic_read(u16 addr);
extern int bg_pmic_update(u16 addr, u16 mask, u16 val);

/* MT6359 register offsets (from Suzaku include/linux/mfd/mt6359/registers.h) */
#define BG_MT6359_DCXO_CW00		0x0788U
#define BG_MT6359_DCXO_CW00_SET		0x078aU
#define BG_MT6359_DCXO_CW00_CLR		0x078cU
#define BG_MT6359_LDO_VCN33_1_CON0	0x1bd8U
#define BG_MT6359_LDO_VCN33_1_MON	0x1bdaU
#define BG_MT6359_LDO_VCN33_1_OP_EN	0x1bdcU
#define BG_MT6359_LDO_VCN33_1_OP_EN_SET	0x1bdeU
#define BG_MT6359_LDO_VCN33_1_OP_EN_CLR	0x1be0U
#define BG_MT6359_LDO_VCN33_2_CON0	0x1c08U
#define BG_MT6359_LDO_VCN33_2_MON	0x1c0aU
#define BG_MT6359_LDO_VCN33_2_OP_EN	0x1c0cU
#define BG_MT6359_LDO_VCN33_2_OP_EN_SET	0x1c0eU
#define BG_MT6359_LDO_VCN33_2_OP_EN_CLR	0x1c10U
#define BG_MT6359_LDO_VCN18_CON0	0x1c2aU
#define BG_MT6359_LDO_VCN18_MON		0x1c2cU
#define BG_MT6359_LDO_VCN18_OP_EN	0x1c2eU
#define BG_MT6359_LDO_VCN18_OP_EN_SET	0x1c30U
#define BG_MT6359_LDO_VCN18_OP_EN_CLR	0x1c32U

void bg_consys_vcn18_ctrl(int enable)
{
	if (enable) {
		/* BIT(15) = SW_OP_EN; clear HW0 (BIT(0) = MD1 SRCLKEN0) */
		bg_pmic_update(BG_MT6359_LDO_VCN18_OP_EN_SET, 0xffffU, BIT(15));
		bg_pmic_update(BG_MT6359_LDO_VCN18_OP_EN_CLR, 0xffffU, BIT(0));
		bg_pmic_update(BG_MT6359_LDO_VCN18_CON0, BIT(0) | BIT(1), BIT(0));
		udelay(200);
		pr_info("VCN18 ON: con0=%#x op_en=%#x mon=%#x\n",
			bg_pmic_read(BG_MT6359_LDO_VCN18_CON0),
			bg_pmic_read(BG_MT6359_LDO_VCN18_OP_EN),
			bg_pmic_read(BG_MT6359_LDO_VCN18_MON));
	} else {
		bg_pmic_update(BG_MT6359_LDO_VCN18_CON0, BIT(0), 0);
	}
}
EXPORT_SYMBOL(bg_consys_vcn18_ctrl);

void bg_consys_vcn33_1_ctrl(int enable)
{
	if (enable) {
		/* BIT(15) = SW_OP_EN; clear HW0 (BIT(0) = MD1 SRCLKEN0) so MD1 sleep never kills 3.3V RF rail */
		bg_pmic_update(BG_MT6359_LDO_VCN33_1_OP_EN_SET, 0xffffU, BIT(15));
		bg_pmic_update(BG_MT6359_LDO_VCN33_1_OP_EN_CLR, 0xffffU, BIT(0));
		bg_pmic_update(BG_MT6359_LDO_VCN33_1_CON0, BIT(0) | BIT(1), BIT(0));
		udelay(200);
		pr_info("VCN33_1 ON: con0=%#x op_en=%#x mon=%#x\n",
			bg_pmic_read(BG_MT6359_LDO_VCN33_1_CON0),
			bg_pmic_read(BG_MT6359_LDO_VCN33_1_OP_EN),
			bg_pmic_read(BG_MT6359_LDO_VCN33_1_MON));
	} else {
		bg_pmic_update(BG_MT6359_LDO_VCN33_1_CON0, BIT(0), 0);
	}
}
EXPORT_SYMBOL(bg_consys_vcn33_1_ctrl);

void bg_consys_vcn33_2_ctrl(int enable)
{
	if (enable) {
		bg_pmic_update(BG_MT6359_LDO_VCN33_2_OP_EN_SET, 0xffffU, BIT(15));
		bg_pmic_update(BG_MT6359_LDO_VCN33_2_OP_EN_CLR, 0xffffU, BIT(0));
		bg_pmic_update(BG_MT6359_LDO_VCN33_2_CON0, BIT(0) | BIT(1), BIT(0));
	} else {
		bg_pmic_update(BG_MT6359_LDO_VCN33_2_CON0, BIT(0), 0);
	}
}
EXPORT_SYMBOL(bg_consys_vcn33_2_ctrl);

bool clk_buf_ctrl(enum clk_buf_id id, bool onoff)
{
	if (id == CLK_BUF_CONN) {
		/*
		 * XO_EXTBUF2 (XO_WCN): MODE[4:3]=0x0 (BUF_MAN_M = SW manual;
		 * 0x1 is EN_BB_M which lets MD1 gate XO_WCN off during sleep!),
		 * EN_M[5]=onoff. Use atomic SET/CLR regs to avoid RMW races
		 * with MD1 on XO_EXTBUF4 (XO_CEL) in the same DCXO_CW00 reg.
		 */
		bg_pmic_update(BG_MT6359_DCXO_CW00_CLR, 0xffffU, (0x3U << 3));
		if (onoff)
			bg_pmic_update(BG_MT6359_DCXO_CW00_SET, 0xffffU, BIT(5));
		else
			bg_pmic_update(BG_MT6359_DCXO_CW00_CLR, 0xffffU, BIT(5));
		udelay(200);
		pr_info("clk_buf_ctrl(CONN, %d) -> DCXO_CW00=%#x\n",
			onoff, bg_pmic_read(BG_MT6359_DCXO_CW00));
	}
	return true;
}
EXPORT_SYMBOL(clk_buf_ctrl);

bool is_clk_buf_from_pmic(void)
{
	return true;
}
EXPORT_SYMBOL(is_clk_buf_from_pmic);

void clk_buf_dump_clkbuf_log(void)
{
	pr_info("DCXO_CW00=%#x VCN18=%#x VCN33_1=%#x\n",
		bg_pmic_read(BG_MT6359_DCXO_CW00),
		bg_pmic_read(BG_MT6359_LDO_VCN18_CON0),
		bg_pmic_read(BG_MT6359_LDO_VCN33_1_CON0));
}
EXPORT_SYMBOL(clk_buf_dump_clkbuf_log);

unsigned int pmic_set_register_value(unsigned int flagname, unsigned int val)
{
	bg_pmic_update((u16)flagname, BIT(1), val ? BIT(1) : 0);
	return 0;
}
EXPORT_SYMBOL(pmic_set_register_value);

unsigned int pmic_get_register_value(unsigned int flagname)
{
	int v = bg_pmic_read((u16)flagname);

	return v < 0 ? 0 : (unsigned int)v;
}
EXPORT_SYMBOL(pmic_get_register_value);

unsigned int pmic_config_interface(unsigned int RegNum, unsigned int val,
				   unsigned int MASK, unsigned int SHIFT)
{
	bg_pmic_update((u16)RegNum, (u16)(MASK << SHIFT), (u16)((val & MASK) << SHIFT));
	return 0;
}
EXPORT_SYMBOL(pmic_config_interface);

unsigned int pmic_read_interface(unsigned int RegNum, unsigned int *val,
				 unsigned int MASK, unsigned int SHIFT)
{
	int v = bg_pmic_read((u16)RegNum);

	if (val)
		*val = v < 0 ? 0 : (((unsigned int)v >> SHIFT) & MASK);
	return 0;
}
EXPORT_SYMBOL(pmic_read_interface);

/* Ensure INFRACFG_AO BTIF (INFRA0 bit 31) and AP_DMA (INFRA1 bit 18) clocks are unmasked. */
#include <linux/proc_fs.h>
#include <linux/uaccess.h>

extern int bg_btif_init_entry(void);
extern int bg_wmt_detect_init_entry(void);
extern int bg_wlan_init_entry(void);

static int bg_connsys_state;

static int begonia_connsys_unmask_clks(void)
{
	void __iomem *infra;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return -ENODEV;
	infra = bg_infra();
	if (!infra)
		return -ENODEV;
	writel(BIT(31), infra + 0x84); /* MODULE_SW_CG_0_CLR: INFRA_BTIF */
	writel(BIT(18), infra + 0x8c); /* MODULE_SW_CG_1_CLR: INFRA_AP_DMA */
	iounmap(infra);
	pr_info("unmasked INFRA_BTIF + INFRA_AP_DMA clock gates\n");
	bg_connsys_state |= BIT(0);
	return 0;
}

static ssize_t bg_connsys_proc_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	char buf[32];
	size_t n = min(count, sizeof(buf) - 1);
	int ret = 0;

	if (copy_from_user(buf, ubuf, n))
		return -EFAULT;
	buf[n] = '\0';
	strim(buf);

	if (!strcmp(buf, "clks")) {
		ret = begonia_connsys_unmask_clks();
	} else if (!strcmp(buf, "btif")) {
		if (!(bg_connsys_state & BIT(0)))
			begonia_connsys_unmask_clks();
		ret = bg_btif_init_entry();
		if (!ret)
			bg_connsys_state |= BIT(1);
	} else if (!strcmp(buf, "wmt")) {
		ret = bg_wmt_detect_init_entry();
		if (!ret)
			bg_connsys_state |= BIT(2);
	} else if (!strcmp(buf, "wlan")) {
		ret = bg_wlan_init_entry();
		if (!ret)
			bg_connsys_state |= BIT(3);
	} else if (!strcmp(buf, "all")) {
		ret = begonia_connsys_unmask_clks();
		if (!ret && !(bg_connsys_state & BIT(1))) {
			ret = bg_btif_init_entry();
			if (!ret)
				bg_connsys_state |= BIT(1);
		}
		if (!ret && !(bg_connsys_state & BIT(2))) {
			ret = bg_wmt_detect_init_entry();
			if (!ret)
				bg_connsys_state |= BIT(2);
		}
		if (!ret && !(bg_connsys_state & BIT(3))) {
			ret = bg_wlan_init_entry();
			if (!ret)
				bg_connsys_state |= BIT(3);
		}
	} else {
		return -EINVAL;
	}
	pr_info("cmd '%s' -> ret=%d state=%#x\n", buf, ret, bg_connsys_state);
	return ret ? ret : count;
}

static ssize_t bg_connsys_proc_read(struct file *file, char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	char buf[64];
	int len = scnprintf(buf, sizeof(buf), "state=%#x (clks=1 btif=2 wmt=4 wlan=8)\n",
			    bg_connsys_state);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct proc_ops bg_connsys_proc_ops = {
	.proc_read = bg_connsys_proc_read,
	.proc_write = bg_connsys_proc_write,
};

static int bg_connsys_step;
static void bg_connsys_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(bg_connsys_work, bg_connsys_work_fn);

static void bg_connsys_work_fn(struct work_struct *work)
{
	int ret = 0;

	switch (bg_connsys_step) {
	case 0:
		pr_notice("STEP 1: clks start\n");
		ret = begonia_connsys_unmask_clks();
		bg_diag_log("connsys S1 clks ret=%d\n", ret);
		pr_notice("STEP 1: clks done ret=%d\n", ret);
		bg_connsys_step = 1;
		schedule_delayed_work(&bg_connsys_work, msecs_to_jiffies(2000));
		break;
	case 1:
		pr_notice("STEP 2: btif start\n");
		ret = bg_btif_init_entry();
		if (!ret)
			bg_connsys_state |= BIT(1);
		bg_diag_log("connsys S2 btif ret=%d state=%#x\n", ret, bg_connsys_state);
		pr_notice("STEP 2: btif done ret=%d state=%#x\n", ret, bg_connsys_state);
		bg_connsys_step = 2;
		schedule_delayed_work(&bg_connsys_work, msecs_to_jiffies(2000));
		break;
	case 2:
		pr_notice("STEP 3: wmt_detect start\n");
		ret = bg_wmt_detect_init_entry();
		if (!ret)
			bg_connsys_state |= BIT(2);
		bg_diag_log("connsys S3 wmt_detect ret=%d state=%#x\n", ret, bg_connsys_state);
		pr_notice("STEP 3: wmt_detect done ret=%d state=%#x\n", ret, bg_connsys_state);
		bg_connsys_step = 3;
		schedule_delayed_work(&bg_connsys_work, msecs_to_jiffies(2000));
		break;
	case 3:
		pr_notice("STEP 4: wlan start\n");
		ret = bg_wlan_init_entry();
		if (!ret)
			bg_connsys_state |= BIT(3);
		bg_diag_log("connsys S4 wlan ret=%d state=%#x\n", ret, bg_connsys_state);
		pr_notice("STEP 4: wlan done ret=%d state=%#x\n", ret, bg_connsys_state);
		bg_connsys_step = 4;
		break;
	default:
		break;
	}
}

static int __init begonia_connsys_clks_init(void)
{
	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;
	proc_create("begonia_connsys", 0600, NULL, &bg_connsys_proc_ops);
	schedule_delayed_work(&bg_connsys_work, msecs_to_jiffies(10000));
	pr_notice("staged bringup scheduled (t=10s..16s) + /proc/begonia_connsys\n");
	return 0;
}
late_initcall(begonia_connsys_clks_init);

/* Exact MT6785 SPM CONN MTCMOS power-on/off sequence from Suzaku clk-mt6785-pg.c */
int bg_spm_mtcmos_ctrl_conn(int enable)
{
	void __iomem *spm = bg_bank("/sleep@10006000", "mediatek,sleep", 0x10006000);
	void __iomem *infra = bg_infra();
	int i;

	if (!spm || !infra) {
		if (spm)
			iounmap(spm);
		if (infra)
			iounmap(infra);
		bg_diag_log("SPM CONN unavailable spm=%d infra=%d\n", !!spm, !!infra);
		return -ENODEV;
	}

	writel(0x0b160001U, spm + 0x000);

	if (enable) {
		writel(readl(spm + 0x320) | BIT(2), spm + 0x320); /* PWR_ON */
		writel(readl(spm + 0x320) | BIT(3), spm + 0x320); /* PWR_ON_2ND */
		for (i = 0; i < 1000; i++) {
			if ((readl(spm + 0x160) & BIT(1)) && (readl(spm + 0x164) & BIT(1)))
				break;
			udelay(10);
		}
		writel(readl(spm + 0x320) & ~BIT(4), spm + 0x320); /* PWR_CLK_DIS=0 */
		writel(readl(spm + 0x320) & ~BIT(1), spm + 0x320); /* PWR_ISO=0 */
		writel(readl(spm + 0x320) | BIT(0), spm + 0x320);  /* PWR_RST_B=1 */
		writel(BIT(14), infra + 0x2a4);                    /* PROTECTEN_CLR step2_0 */
		writel(BIT(10), infra + 0x2ac);                    /* PROTECTEN_1_CLR step2_1 */
		writel(BIT(13) | BIT(18), infra + 0x2a4);          /* PROTECTEN_CLR step1_0 */
		pr_info("SPM CONN MTCMOS powered ON (pwr_con=%#x sta=%#x)\n",
			readl(spm + 0x320), readl(spm + 0x160));
		bg_diag_log("SPM CONN ON pwr_con=%#x sta=%#x sta2=%#x\n",
			    readl(spm + 0x320), readl(spm + 0x160), readl(spm + 0x164));
	} else {
		writel(BIT(13) | BIT(18), infra + 0x2a0);
		for (i = 0; i < 1000 && ((readl(infra + 0x228) & (BIT(13) | BIT(18))) != (BIT(13) | BIT(18))); i++)
			udelay(10);
		writel(BIT(14), infra + 0x2a0);
		for (i = 0; i < 1000 && !(readl(infra + 0x228) & BIT(14)); i++)
			udelay(10);
		writel(BIT(10), infra + 0x2a8);
		for (i = 0; i < 1000 && !(readl(infra + 0x258) & BIT(10)); i++)
			udelay(10);
		writel(readl(spm + 0x320) | BIT(1), spm + 0x320);  /* PWR_ISO=1 */
		writel(readl(spm + 0x320) | BIT(4), spm + 0x320);  /* PWR_CLK_DIS=1 */
		writel(readl(spm + 0x320) & ~BIT(0), spm + 0x320); /* PWR_RST_B=0 */
		writel(readl(spm + 0x320) & ~BIT(2), spm + 0x320); /* PWR_ON=0 */
		writel(readl(spm + 0x320) & ~BIT(3), spm + 0x320); /* PWR_ON_2ND=0 */
	}
	iounmap(infra);
	iounmap(spm);
	return 0;
}
EXPORT_SYMBOL(bg_spm_mtcmos_ctrl_conn);
