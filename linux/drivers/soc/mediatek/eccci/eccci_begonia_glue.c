// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 Begonia ECCCI Modem Glue for Linux 7.3:
 *   - Bare-metal SPM MD1 MTCMOS power-on/off (exact clk-mt6785-pg.c sequence)
 *   - Stubs for legacy MediaTek platform hooks (AEE, PBM, DVFSRC, MET, EMI)
 */
#define pr_fmt(fmt) "begonia-eccci: " fmt

#include <linux/begonia-io.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/skbuff.h>
#include "port/port_t.h"

#define SPM_POWERON_CONFIG_EN		0x0000
#define SPM_PROJECT_CODE_EN		0x0b160001U
#define SPM_PWR_STATUS			0x0160
#define SPM_MD1_PWR_CON			0x0318
#define SPM_MD_EXT_BUCK_ISO_CON		0x03b0
#define MD1_PWR_STA_MASK		BIT(0)
#define PWR_RST_B			BIT(0)
#define PWR_ON				BIT(2)

#define INFRA_TOPAXI_PROTECTEN_SET	0x02a0
#define INFRA_TOPAXI_PROTECTEN_CLR	0x02a4
#define INFRA_TOPAXI_PROTECTEN_STA1	0x0228
#define INFRA_TOPAXI_PROTECTEN_1_SET	0x02a8
#define INFRA_TOPAXI_PROTECTEN_1_CLR	0x02ac
#define INFRA_TOPAXI_PROTECTEN_STA1_1	0x0258

#define MD1_PROT_STEP1_0_MASK		BIT(7)
#define MD1_PROT_STEP2_0_MASK		(BIT(3) | BIT(4))
#define MD1_PROT_STEP2_1_MASK		BIT(6)

static void __iomem *g_md_spm;
static void __iomem *g_md_infra;
static struct wakeup_source *g_eccci_ws;

#undef __pm_stay_awake
#undef __pm_relax
#undef __pm_wakeup_event

static struct wakeup_source *bg_eccci_get_ws(void)
{
	if (!g_eccci_ws)
		g_eccci_ws = wakeup_source_register(NULL, "begonia_eccci");
	return g_eccci_ws;
}

void bg_eccci_pm_stay_awake(void)
{
	struct wakeup_source *ws = bg_eccci_get_ws();

	if (ws)
		__pm_wakeup_event(ws, 5000);
}

void bg_eccci_pm_relax(void)
{
	/* timed wakeup_event auto-relaxes */
}

void bg_eccci_pm_wakeup_event(unsigned int msec)
{
	struct wakeup_source *ws = bg_eccci_get_ws();

	if (ws)
		__pm_wakeup_event(ws, msec);
}

void bg_eccci_ungate_clks(void)
{
	if (!g_md_infra)
		g_md_infra = bg_infra();
	if (!g_md_infra)
		return;
	/* Ungate INFRA1 CCIF/CCIF1 and INFRA3 CCIF2/3/4 + DPMAIF clocks */
	writel(BIT(12) | BIT(13) | BIT(23) | BIT(26), g_md_infra + 0x8c);
	writel(BIT(16) | BIT(17) | BIT(18) | BIT(19) | BIT(26) | BIT(28) | BIT(29),
	       g_md_infra + 0xc4);
}
EXPORT_SYMBOL(bg_eccci_ungate_clks);

int bg_spm_mtcmos_ctrl_md1(int enable)
{
	u32 v;
	int ret;

	if (!g_md_spm)
		g_md_spm = bg_bank("/sleep@10006000", "mediatek,sleep", 0x10006000);
	if (!g_md_infra)
		g_md_infra = bg_infra();
	if (!g_md_spm || !g_md_infra)
		return -ENODEV;

	writel(SPM_PROJECT_CODE_EN, g_md_spm + SPM_POWERON_CONFIG_EN);

	if (enable) {
		writel(readl(g_md_spm + SPM_MD_EXT_BUCK_ISO_CON) & ~(BIT(0) | BIT(1)),
		       g_md_spm + SPM_MD_EXT_BUCK_ISO_CON);
		writel(readl(g_md_spm + SPM_MD1_PWR_CON) | PWR_RST_B,
		       g_md_spm + SPM_MD1_PWR_CON);
		writel(readl(g_md_spm + SPM_MD1_PWR_CON) | PWR_ON,
		       g_md_spm + SPM_MD1_PWR_CON);
		ret = readl_poll_timeout_atomic(g_md_spm + SPM_PWR_STATUS, v,
						(v & MD1_PWR_STA_MASK) == MD1_PWR_STA_MASK,
						10, 50000);
		if (ret) {
			pr_err("MD1 PWR_STATUS timeout (%#x)\n", v);
			return ret;
		}
		writel(MD1_PROT_STEP2_0_MASK, g_md_infra + INFRA_TOPAXI_PROTECTEN_CLR);
		writel(MD1_PROT_STEP2_1_MASK, g_md_infra + INFRA_TOPAXI_PROTECTEN_1_CLR);
		writel(MD1_PROT_STEP1_0_MASK, g_md_infra + INFRA_TOPAXI_PROTECTEN_CLR);
		bg_eccci_ungate_clks();
		pr_info("MD1 MTCMOS powered ON (pwr_sta=%#x pwr_con=%#x iso=%#x)\n",
			readl(g_md_spm + SPM_PWR_STATUS),
			readl(g_md_spm + SPM_MD1_PWR_CON),
			readl(g_md_spm + SPM_MD_EXT_BUCK_ISO_CON));
	} else {
		writel(MD1_PROT_STEP1_0_MASK, g_md_infra + INFRA_TOPAXI_PROTECTEN_SET);
		readl_poll_timeout_atomic(g_md_infra + INFRA_TOPAXI_PROTECTEN_STA1, v,
					  (v & MD1_PROT_STEP1_0_MASK) == MD1_PROT_STEP1_0_MASK,
					  10, 50000);
		writel(MD1_PROT_STEP2_0_MASK, g_md_infra + INFRA_TOPAXI_PROTECTEN_SET);
		readl_poll_timeout_atomic(g_md_infra + INFRA_TOPAXI_PROTECTEN_STA1, v,
					  (v & MD1_PROT_STEP2_0_MASK) == MD1_PROT_STEP2_0_MASK,
					  10, 50000);
		writel(MD1_PROT_STEP2_1_MASK, g_md_infra + INFRA_TOPAXI_PROTECTEN_1_SET);
		readl_poll_timeout_atomic(g_md_infra + INFRA_TOPAXI_PROTECTEN_STA1_1, v,
					  (v & MD1_PROT_STEP2_1_MASK) == MD1_PROT_STEP2_1_MASK,
					  10, 50000);
		writel(readl(g_md_spm + SPM_MD1_PWR_CON) & ~PWR_ON,
		       g_md_spm + SPM_MD1_PWR_CON);
		readl_poll_timeout_atomic(g_md_spm + SPM_PWR_STATUS, v,
					  !(v & MD1_PWR_STA_MASK), 10, 50000);
		writel(readl(g_md_spm + SPM_MD_EXT_BUCK_ISO_CON) | BIT(0) | BIT(1),
		       g_md_spm + SPM_MD_EXT_BUCK_ISO_CON);
		writel(readl(g_md_spm + SPM_MD1_PWR_CON) & ~PWR_RST_B,
		       g_md_spm + SPM_MD1_PWR_CON);
		pr_info("MD1 MTCMOS powered OFF\n");
	}
	return 0;
}
EXPORT_SYMBOL(bg_spm_mtcmos_ctrl_md1);

/* Minimal stubs for legacy MTK symbols referenced by ECCCI */
unsigned int get_boot_mode(void) { return 0; }
unsigned int get_boot_type(void) { return 2; } /* BOOTDEV_UFS */
int is_meta_mode(void) { return 0; }
int is_advanced_meta_mode(void) { return 0; }
phys_addr_t get_max_DRAM_size(void) { return 0x180000000ULL; }
int mtk_get_battery_voltage(void) { return 4000; }
void inform_nfc_vsim_change(int md_id, int md_state, int vsim_state) {}
void vmd1_pmic_setting_on(void)
{
	int vmd_before = bg_pmic_read(0x16ae);
	int vsram_before = bg_pmic_read(0x1b46);

	bg_pmic_update(0x1b46, 0x7f, 0x4f);
	pr_info("vmd1_pmic_setting_on: VMODEM=%#x VSRAM_MD(0x1b46)=%#x->%#x\n",
		vmd_before, vsram_before, bg_pmic_read(0x1b46));
}
EXPORT_SYMBOL(vmd1_pmic_setting_on);

void spm_ap_mdsrc_req(u8 set)
{
	/* MTK_SIP_KERNEL_SPM_AP_MDSRC_REQ (AArch64) = 0xC2000223 */
	mt_secure_call(0xC2000223UL, set ? 1 : 0, 0, 0, 0);
}
void clk_buf_set_by_flightmode(bool is_flightmode_on) {}
bool spm_is_md1_sleep(void) { return false; }
unsigned int mt_irq_get_pending(unsigned int irq) { return 0; }
unsigned int get_sim_switch_type(void) { return 1; }
int switch_sim_mode(int id, char *buf, unsigned int len) { return 0; }
int rawbulk_push_upstream_buffer(int id, const void *buf, unsigned int len) { return -ENODEV; }
int mbim_start_xmit(struct sk_buff *skb, int ifid) { dev_kfree_skb_any(skb); return 0; }
struct port_ops ccci_udc_port_ops;
