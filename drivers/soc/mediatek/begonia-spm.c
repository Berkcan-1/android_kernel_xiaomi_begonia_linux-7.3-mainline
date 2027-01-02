// SPDX-License-Identifier: GPL-2.0-only
/* MT6785 SLP_DP with opt-in, single-cycle suspend qualification.
 * Firmware owns DDRPHY, SCP handshakes and INFRA power sequencing.
 */
#define pr_fmt(fmt) "begonia-spm: " fmt
#include <linux/begonia-trace.h>
#include <linux/begonia-pm.h>
#include <linux/arm-smccc.h>
#include <linux/begonia-io.h>
#include <linux/interrupt.h>
#include <linux/cpuhotplug.h>
#include <linux/topology.h>
#include <asm/smp_plat.h>
#include <uapi/linux/psci.h>
#include <linux/irq.h>
#include <linux/sched/clock.h>
#include <asm/arch_timer.h>
#include <linux/of_irq.h>
#include <linux/proc_fs.h>
#include <linux/psci.h>
#include <linux/seq_file.h>
#include <linux/suspend.h>
#include <asm/memory.h>
#include <asm/suspend.h>
#include <asm/cacheflush.h>
#include "begonia-sleep.h"

#define SIP_SLEEP_ARGS		0xc2000220
#define SIP_FW_STATUS		0xc2000221
#define SIP_IRQ0		0xc2000222
#define SIP_ARGS		0xc200022a
#define SIP_GET_PWR		0xc200022b
#define PCM_WDT			8
#define CTRL_SUSPEND		17
#define PW_WAKE_SRC		12
#define SLP_DP_FLAGS		(BIT(1) | BIT(3) | BIT(4) | BIT(8) | BIT(14))
#define SLP_DP_FLAGS1		(BIT(7) | BIT(8) | BIT(9) | BIT(22) | BIT(23))
/* Keep DDR PHY powered. Stage one also retains the bus and SYSRAM.
 */
#define KEEP_MEMORY_FLAGS	(BIT(2) | BIT(6) | BIT(16) | BIT(17))
#define KEEP_MEMORY_REQ		GENMASK(3, 0)
#define STOCK_WAKE_MASK		0x16c7ddfd
#define ABORT0			(BIT(10) | BIT(11) | BIT(29))
#define ABORT1			(BIT(7) | BIT(8) | GENMASK(30, 21))
#define PCM_HZ			32768U
#define SPM_IRQ_STA		0x130
#define SPM_R12			0x608
#define SPM_TIMER_OUT		0x620
#define IPI_SPM			BIT(1)
#define SSPM_SUSPEND		0
#define SSPM_RESUME		1
#define DP_ENTER		2
#define DP_LEAVE		3

static void __iomem *spm, *mbox, *ctrl, *rgu;
static u32 param, wake_mask, last_wake, last_ticks;
static int fw = -1, spm_irq, result = -EAGAIN;
static bool available, attempted, irq_claimed;
static bool cloned, replayed, restored;
static bool test_armed, test_active, gfx_armed, gfx_active;
static void __iomem *mux_base;
static u32 mux_sample[14], gfx_gate, gfx_status, gfx_ticks;
static int gfx_result = -ENODATA;
static bool gfx_blocked, gfx_probe;
static unsigned int gfx_passes, mm_passes;
static u32 cg_sample[4];

bool bg_gfx_trial(void)
{
	return READ_ONCE(gfx_active);
}

static void __iomem *bus_infra, *apmixed;
static u32 blockers[6], pll_block, test_wake, test_ticks, test_26m, test_debug;
static int test_result = -EAGAIN;
static bool clocks_clear, mp_blocked, mp_proven, main_clear;
static u32 scp_vote, mm_busy, main_busy, gate_saved[4];
static void __iomem *mm_regs;

bool bg_ufs_trial(void)
{
	return READ_ONCE(test_active);
}

static unsigned int direct_returns, near_alarm, pending_irq;
static bool preflight_ok, live, continuous, ufs_ok, fault;
static bool automatic = true, cancelled, ladder_ready;
static unsigned int cancellations, fallbacks, recovers, early_count;
static bool rechecking;
static unsigned int level, proven, short_wakes, alarm_arms, alarm_wakes;
static u32 pcm_limit, pcm_flags, pcm_req, off26;
static s64 alarm_ns;
static u64 alarm_start;
static bool alarm_armed;
static struct wakeup_source *spm_retry;
static unsigned int passes;
static u64 deep_ticks;
static u32 debug0, debug1, saved_flags, saved_flags1, delta_cnt, requests[5];
static int ipi_enter = -EAGAIN, ipi_leave = -EAGAIN, psci_result = -EAGAIN;
static u32 kick_ret;
static unsigned int rate, mismatch;
static u32 window_s;
static u32 watchdog_ms, pll_state, irq_state;
static bool checked, activated;
static DEFINE_MUTEX(trial_lock);
static bool check_platform(void);


static u32 sip(u32 fn, u32 a, u32 b, u32 c, u32 d)
{
	struct arm_smccc_res res;

	arm_smccc_smc(fn, a, b, c, d, 0, 0, 0, &res);
	return res.a0;
}

/* The only MMPLL user in this verified suspend topology is VENC,
 * whose domain must already be down. Do not detach active consumers.
 * The mask is deliberately exact: refuse any new clock configuration.
 */
static void __iomem *fhctl;
static int mm_check = -ENODATA;
static u32 mm_con, mm_power;
static bool mm_stopped;

static int mm_park(void)
{
	static const u32 known[] = {
		0x00000502, 0x08000006, 0x0f0f0d00, 0x00000d00, 0x81818181,
		0x01010100, 0x00010004, 0x00010201, 0x02030300, 0x03030302,
		0x05030301, 0x06010101, 0x02090b02, 0x81000200
	};
	int i;

	if (!mux_base || !apmixed || !fhctl || !gfx_gate ||
	    ((readl(spm + 0x160) | readl(spm + 0x164)) & BIT(21)) ||
	    (readl(fhctl) & BIT(9)))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(known); i++)
		if (mux_sample[i] != known[i])
			return -ESTALE;
	mm_con = readl(apmixed + 0x280);
	mm_power = readl(apmixed + 0x28c);
	if ((mm_con & (BIT(23) | 1)) != (BIT(23) | 1) || (mm_power & 3) != 1)
		return -EAGAIN;
	/* Gate VENC_SEL before its parent, CK_CFG_12[15], UPDATE1[18]. */
	writel(BIT(15), mux_base + 0xe4);
	writel(BIT(18), mux_base + 8);
	udelay(2);
	if (!(readl(mux_base + 0xe0) & BIT(15))) {
		writel(BIT(15), mux_base + 0xe8);
		writel(BIT(18), mux_base + 8);
		return -EIO;
	}
	mm_stopped = true;
	writel(mm_con & ~BIT(23), apmixed + 0x280);
	writel(mm_con & ~(BIT(23) | 1), apmixed + 0x280);
	writel(mm_power | 2, apmixed + 0x28c);
	writel((mm_power | 2) & ~1, apmixed + 0x28c);
	return (readl(apmixed + 0x28c) & 3) == 2 &&
	       !(readl(apmixed + 0x280) & 1) ? 0 : -EIO;
}

static void mm_unpark(void)
{
	if (!mm_stopped)
		return;
	writel(mm_power | 2, apmixed + 0x28c);
	udelay(2);
	writel(mm_power, apmixed + 0x28c);
	udelay(2);
	writel(mm_con & ~BIT(23), apmixed + 0x280);
	udelay(30);
	writel(mm_con, apmixed + 0x280);
	writel(BIT(15), mux_base + 0xe8);
	writel(BIT(18), mux_base + 8);
	udelay(2);
	if (readl(apmixed + 0x280) != mm_con ||
	    readl(apmixed + 0x28c) != mm_power ||
	    readl(mux_base + 0xe0) != mux_sample[12])
		mm_check = -EIO;
	mm_stopped = false;
}

/*
 * Qualify the two additional PLLs with a bounded first cycle. mm_park() must
 * have verified every mux and the display gates before we touch them.
 * This UFS-only build has no MSDC host. Park satellite consumers on
 * clk26m via shadow muxes, never cut a parent still selected.
 */
static bool park_active, park_blocked;
static unsigned int park_passes;
static int park_result = -ENODATA;
static u32 park_mask, park_ticks;
struct bg_parent {
	u8 idx;
	u32 select, update;
};
static const struct bg_parent parent[] = {
	{ 5, GENMASK(26, 24), BIT(23) }, /* MSDC50_0 */
	{ 6, GENMASK(2, 0), BIT(24) }, /* MSDC30_1 */
	{ 1, GENMASK(2, 0) | GENMASK(27, 24), BIT(4) | BIT(7) }, /* IMG, CAM */
	{ 7, GENMASK(18, 16), BIT(30) }, /* DPI0 */
	{ 0, GENMASK(10, 8), BIT(1) }, /* MM */
};

static int park_mux(const struct bg_parent *p, bool restore)
{
	void __iomem *reg = mux_base + 0x20 + 16 * p->idx;
	u32 target = restore ? mux_sample[p->idx] : mux_sample[p->idx] & ~p->select;
	u32 val;

	if (!restore && readl(reg) != mux_sample[p->idx])
		return -ESTALE;
	if (restore)
		writel(p->select & target, reg + 4);
	else
		writel(p->select, reg + 8);
	writel(p->update, mux_base + 4);
	udelay(2);
	if (readl_poll_timeout_atomic(mux_base + 4, val, !(val & p->update), 1, 100))
		return -ETIMEDOUT;
	return readl(reg) == target ? 0 : -EIO;
}

static u32 park_con[2], park_pwr[2];
static int nr_mux, nr_pll;

static int park_extra(void)
{
	int i;

	park_mask = 0;
	if (IS_ENABLED(CONFIG_MMC_MTK) || !mm_stopped || mm_check ||
	    gfx_gate != 0x900003 || !bg_ufs_asleep() ||
	    ((readl(spm + 0x160) | readl(spm + 0x164)) & (BIT(5) | BIT(25))) ||
	    (readl(fhctl) & (BIT(8) | BIT(11))))
		return -EBUSY;
	for (i = 0; i < 2; i++) {
		void __iomem *con = apmixed + 0x260 + 16 * i;

		park_con[i] = readl(con);
		park_pwr[i] = readl(con + 12);
		if (park_con[i] == ~0U || !(park_con[i] & 1) || (park_pwr[i] & 3) != 1)
			return -EAGAIN;
	}
	for (i = 0; i < ARRAY_SIZE(parent); i++) {
		int ret = park_mux(&parent[i], false);

		if (ret == -ESTALE)
			return ret;
		nr_mux++;
		if (ret)
			return ret;
	}
	for (i = 0; i < 2; i++) {
		void __iomem *con = apmixed + 0x260 + 16 * i;

		nr_pll++;
		writel(park_con[i] & ~1U, con);
		writel(park_pwr[i] | 2, con + 12);
		writel((park_pwr[i] | 2) & ~1U, con + 12);
		if ((readl(con + 12) & 3) != 2 || (readl(con) & 1))
			return -EIO;
		park_mask |= BIT(i + 2);
	}
	return 0;
}

static int restore_extra(void)
{
	int ret = 0;

	while (nr_pll) {
		int i = --nr_pll;
		void __iomem *con = apmixed + 0x260 + 16 * i;

		writel(park_pwr[i] | 2, con + 12);
		udelay(2);
		writel(park_pwr[i], con + 12);
		udelay(2);
		writel(park_con[i], con);
		udelay(30);
		if (readl(con) != park_con[i] || readl(con + 12) != park_pwr[i])
			ret = -EIO;
	}
	while (nr_mux)
		if (park_mux(&parent[--nr_mux], true))
			ret = -EIO;
	return ret;
}

/* Quiesce only after M-PHY isolation and MTU3 savecurrent. The two
 * vendor trees share the CAMTM/UART update strobe. Never switch UART;
 * require the camera domain off, UART on clk26m and no pending update.
 */
static void __iomem *ovl2;
static u32 ovl_irq, ovl_en, ovl_flow, ovl_src, scp_now, scp_target, scp_state;
static u32 univ_con, univ_pwr, univ_aux, univ_saved[7];
static unsigned int univ_count, univ_passes, ovl_passes;
static bool aux_saved, univ_down, ovl_down, univ_block;
static int univ_rc = -ENODATA;
struct uv_route { u8 idx; u32 mask, upd0, upd1; };
static const struct uv_route uv[] = {
	{ 2, GENMASK(11,8), BIT(9), 0 },
	{ 3, GENMASK(11,8), BIT(13), 0 },
	{ 8, 0x00030300, 0, BIT(2) | BIT(3) },
	{ 9, 0x03030303, 0, GENMASK(8,5) },
	{ 10, GENMASK(26,24), 0, BIT(12) },
	{ 12, GENMASK(25,24) | GENMASK(19,16), BIT(20), BIT(19) },
};

static int uv_switch(int i, bool restore)
{
	const struct uv_route *r = &uv[i];
	void __iomem *reg = mux_base + 0x20 + 16 * r->idx;
	u32 v, expect = univ_saved[i];

	if (restore)
		writel(expect & r->mask, reg + 4);
	else {
		writel(r->mask, reg + 8);
		expect &= ~r->mask;
	}
	if (r->upd0)
		writel(r->upd0, mux_base + 4);
	if (r->upd1)
		writel(r->upd1, mux_base + 8);
	udelay(2);
	if (readl_poll_timeout_atomic(mux_base + 4, v, !(v & r->upd0), 1, 100) ||
	    readl_poll_timeout_atomic(mux_base + 8, v, !(v & r->upd1), 1, 100))
		return -ETIMEDOUT;
	return readl(reg) == expect ? 0 : -EIO;
}

static int uv_park(void)
{
	int i;

	univ_aux = readl(apmixed + 8);
	univ_con = readl(apmixed + 0x240);
	univ_pwr = readl(apmixed + 0x24c);
	if (!bg_usb_asleep() || !bg_ufs_gated() || !mm_stopped ||
	    ((readl(spm + 0x160) | readl(spm + 0x164)) & (BIT(5) | BIT(21) | BIT(25))) ||
	    (readl(mux_base + 0x70) & 1) || readl(mux_base + 4) || readl(mux_base + 8))
		return -EBUSY;
	/* All five CAMTG selectors must be powered down. The other
	 * 192 MHz consumers are covered by the verified mux snapshot. */
	if (univ_aux == U32_MAX ||
	    (readl(mux_base + 0x60) & 0x80808080) != 0x80808080 ||
	    !(readl(mux_base + 0xf0) & BIT(31)) || (univ_pwr & 3) != 1 ||
	    (univ_con & (BIT(24) | 1)) != (BIT(24) | 1) ||
	    univ_con == U32_MAX)
		return -EAGAIN;
	for (i = 0; i < ARRAY_SIZE(uv); i++) {
		int idx = uv[i].idx;
		u32 expected = mux_sample[idx] | (idx == 12 ? BIT(15) : 0);

		univ_saved[i] = readl(mux_base + 0x20 + idx * 16);
		if (univ_saved[i] != expected)
			return -ESTALE;
		univ_count++;
		if (uv_switch(i, false))
			return -EIO;
	}
	/* MT6785 univpll_192m_en(false), after all muxes are parked. */
	if (readl(apmixed + 8) != univ_aux)
		return -ESTALE;
	if (univ_aux & GENMASK(31, 29)) {
		aux_saved = true;
		writel(univ_aux & ~GENMASK(31, 29), apmixed + 8);
		if (readl(apmixed + 8) & GENMASK(31, 29))
			return -EIO;
	}
	univ_down = true;
	writel(univ_con & ~BIT(24), apmixed + 0x240);
	writel(univ_con & ~(BIT(24) | 1), apmixed + 0x240);
	writel(univ_pwr | 2, apmixed + 0x24c);
	writel((univ_pwr | 2) & ~1U, apmixed + 0x24c);
	return (readl(apmixed + 0x24c) & 3) == 2 &&
		!(readl(apmixed + 0x240) & 1) ? 0 : -EIO;
}

static int uv_restore(void)
{
	int ret = 0;

	if (univ_down) {
		writel(univ_pwr | 2, apmixed + 0x24c);
		udelay(2);
		writel(univ_pwr, apmixed + 0x24c);
		udelay(2);
		writel(univ_con & ~BIT(24), apmixed + 0x240);
		udelay(30);
		writel(univ_con, apmixed + 0x240);
		if (readl(apmixed + 0x240) != univ_con ||
		    readl(apmixed + 0x24c) != univ_pwr)
			ret = -EIO;
		univ_down = false;
	}
	if (aux_saved) {
		u32 mask = GENMASK(31, 29);

		writel((readl(apmixed + 8) & ~mask) | (univ_aux & mask), apmixed + 8);
		udelay(2);
		if ((readl(apmixed + 8) ^ univ_aux) & mask)
			ret = -EIO;
		aux_saved = false;
	}
	while (univ_count)
		if (uv_switch(--univ_count, true))
			ret = -EIO;
	return ret;
}

static void ovl_park(void)
{
	if (!ovl2 || !mm_regs || (readl(mm_regs + 0x100) & BIT(21)))
		return;
	ovl_en = readl(ovl2 + 0xc);
	ovl_flow = readl(ovl2 + 0x240) & 0x3ff;
	ovl_src = readl(ovl2 + 0x2c);
	if (ovl_flow != 1 && ovl_flow != 2)
		return;
	/* Stop only the known idle LK layer. Do not alter its address,
	 * routing, layer selection, shadow mode or pending IRQs. */
	if (ovl_en & 1) {
		u32 v;

		if (ovl_en != 1 || ovl_src != 1 || gfx_gate != 0x900003)
			return;
		ovl_irq = readl(ovl2 + 4);
		if (ovl_irq == U32_MAX)
			return;
		writel(0, ovl2 + 4);
		writel(0, ovl2 + 0xc);
		if (readl_poll_timeout_atomic(ovl2 + 0xc, v, !(v & 1), 1, 100) ||
		    readl_poll_timeout_atomic(ovl2 + 0x240, v,
				(v & 0x3ff) == 1 || (v & 0x3ff) == 2, 1, 100)) {
			writel(ovl_en, ovl2 + 0xc);
			writel(ovl_irq, ovl2 + 4);
			return;
		}
	}
	ovl_down = true;
	writel(BIT(21), mm_regs + 0x104);
	readl(mm_regs + 0x100);
}


/* MT6785 idle condition order is 0x94 then 0x90, unlike CLK_INFRA.
 * Apply only the subset of the 4.14 suspend golden gates owned here.
 * This is the single-CPU, noirq window, never runtime clock management. */
static const u16 sta[] = { 0x94, 0x90, 0xac, 0xc8 };
static const u16 set_cg[] = { 0x88, 0x80, 0xa4, 0xc0 };
static void __iomem *apdma, *uart1;
static u32 dma_busy, scp_lines, scp_mask, spm26, sys_pass, xo_pass;
/* Keep INFRA, DDRPHY and the SCP mux intact. Verify each requested
 * clock transition on this boot before allowing a longer timer. */
static unsigned int clk_done, clk_run, clk_retries, clk_long;
static u64 xo_edges;
static u64 auto_xo, auto_up, auto_ddr, auto_infra;
static unsigned int early_device_wakes;
static u32 lp_ddr_count, lp_infra_count;
static bool clk_failed;
static bool xo_returned(void)
{
	/* MT6785 SPM_26M_COUNT: sleep low, wake high. SW_RSV_4 may be
	 * zero in SLP_DP even when paired transitions are reported. */
	return (debug0 & 3) == 3 && (spm26 & 0xffff) &&
		(spm26 & 0xffff) == (spm26 >> 16);
}

static struct {
	u32 request, ticks, d0, d1, xo, count, before, after, wake;
	int result;
} test_clk[5];

static bool uart_req, sys_qualified, xo_qualified;
static int audio_rc, uart_rc;

static int uart_sleep(bool enter)
{
	u32 v;

	if (!uart1 || (readl(bus_infra + 0x90) & BIT(23)))
		return -ENODEV;
	if (enter) {
		if (readl(uart1 + 0xb4) || readl(uart1 + 0xb8))
			return -EBUSY;
		uart_req = true;
	}
	writel(enter, uart1 + 0xb4);
	if (readl_poll_timeout_atomic(uart1 + 0xb8, v,
			v != U32_MAX && (v & 1) == enter, 10, 1000))
		return -ETIMEDOUT;
	uart_req = enter;
	return 0;
}

/* Channel EN at +8. Include I2C virtual channels, UART VFF and both
 * BTIF channels. Leave the shared clock alone on any unreadable EN. */
static u32 apdma_active(void)
{
	u32 busy = 0;
	int ch;

	if (readl(bus_infra + 0x94) & BIT(18))
		return 0;
	if (!apdma)
		return U32_MAX;
	for (ch = 1; ch <= 24; ch++) {
		if (ch == 21 || ch == 22)
			continue; /* no such channel in the Begonia DT */
		if (readl(apdma + ch * 0x80 + 8))
			busy |= BIT(ch);
	}
	return busy;
}

static int peripheral_gates(bool enter)
{
	u32 mask[] = {
		BIT(2) | BIT(11), /* MSDC0 already asleep, CPUM debug */
		GENMASK(13, 11) | GENMASK(19, 15) | BIT(21) | BIT(8),
		BIT(0) | BIT(7),
		GENMASK(2, 0) | BIT(6) | BIT(7)
	};
	u32 v;
	int i, rc = 0;

	if (!bus_infra)
		return -ENODEV;
	if (enter) {
		/* This build has no AP SPI master or 8250 driver. SPI0 is
		 * additionally used by Goodix. UART0 is never gated here. */
		if (!IS_ENABLED(CONFIG_SPI)) {
			if (bg_fp_spi_idle())
				mask[0] |= BIT(1);
			mask[2] |= BIT(6) | GENMASK(10, 9) | GENMASK(26, 25);
			mask[3] |= GENMASK(31, 30);
		}
		uart_rc = -EBUSY;
		if (!IS_ENABLED(CONFIG_SERIAL_8250)) {
			mask[1] |= BIT(24) | BIT(25); /* no AP port 2 or 3 */
			uart_rc = uart_sleep(true);
			if (!uart_rc)
				mask[1] |= BIT(23);
			else if (uart_req && uart_sleep(false))
				rc = -EIO;
		}
		dma_busy = apdma_active();
		if (!dma_busy)
			mask[0] |= BIT(18);
		if (!(readl(bus_infra + 0x90) & BIT(14)) && bg_nfc_bus_idle())
			mask[1] |= BIT(14);
		audio_rc = -EBUSY;
		if ((readl(spm + 0x160) & readl(spm + 0x164) & BIT(24)) &&
		    !(readl(spm + 0x118) & GENMASK(11, 6)) &&
		    !(readl(bus_infra + 0x94) & BIT(25)) &&
		    !(readl(bus_infra + 0xac) & BIT(4)))
			audio_rc = bg_audio_park(true);
		if (!audio_rc) {
			mask[0] |= BIT(25);
			mask[2] |= BIT(4);
			if (!IS_ENABLED(CONFIG_MTK_ADSP_MBOX))
				mask[3] |= BIT(27);
		} else if (audio_rc == -EIO) {
			rc = -EIO;
		}
		for (i = 0; i < ARRAY_SIZE(sta); i++)
			gate_saved[i] = ~readl(bus_infra + sta[i]) & mask[i];
		if (rc)
			return rc;
	}
	for (i = 0; i < ARRAY_SIZE(sta); i++)
		if (gate_saved[i])
			writel(gate_saved[i], bus_infra + set_cg[i] + (enter ? 0 : 4));
	for (i = 0; i < ARRAY_SIZE(sta); i++)
		if (readl_poll_timeout_atomic(bus_infra + sta[i], v,
				v != U32_MAX && (v & gate_saved[i]) ==
				(enter ? gate_saved[i] : 0), 1, 100))
			rc = -EIO;
	if (!enter) {
		if (!(readl(bus_infra + 0x94) & BIT(25)) &&
		    !(readl(bus_infra + 0xac) & BIT(4)) && bg_audio_park(false))
			rc = -EIO;
		if (uart_req && uart_sleep(false))
			rc = -EIO;
	}
	return rc;
}

/* Separate SYSPLL and BUS26M masks from MT6785 mtk_idle_cond_check.c.
 * An unknown SCP vote or inaccessible display bank retains its clock.
 * SPM owns both sources. Never program MAINPLL or the crystal directly. */
static void clock_check(void)
{
	static const u32 bus[] = { 0x0a040802, 0x03aff900, 0x06000651, 0xc8000000 };
	static const u32 sys[] = { 0x08040802, 0x03afb900, 0x06000641, 0xc0000000 };
	u32 a = readl(spm + 0x160), b = readl(spm + 0x164), active, raw;
	int i;

	main_clear = clocks_clear = false;
	if (!bus_infra || !apmixed || a == U32_MAX || b == U32_MAX)
		return;
	blockers[0] = a & 0xbef020b0;
	blockers[1] = b & 0xbef020b0;
	scp_lines = readl(spm + 0x118) & GENMASK(5, 0);
	scp_mask = (readl(spm + 0xc0) >> 5) & GENMASK(5, 0);
	scp_vote = 0;
	mm_busy = 0;
	if ((a | b) & BIT(3)) {
		if (!mm_regs || !(a & b & BIT(3)))
			return;
		raw = readl(mm_regs + 0x100);
		if (raw == U32_MAX)
			return;
		mm_busy = ~raw & 0x03f63000;
	}
	bg_scp_sample(&scp_now, &scp_target, &scp_state);
	/* scp_request_freq() votes on behalf of the AP. SRC_REQ_STA_1
	 * instead reports the MCU's live requests to SPM, including while
	 * the AP is awake. Do not duplicate these as permanent AP votes.
	 * Never write the SCP mask. Require hardware routing for live lines. */
	if (scp_now != scp_target || scp_state == U32_MAX ||
	    !(scp_state & 3) || (scp_lines & ~scp_mask) ||
	    (scp_now != 110 && scp_now != 130 && scp_now != 165 &&
	     scp_now != 330 && scp_now != 416))
		scp_vote = BIT(0) | BIT(2) | BIT(3);
	else if (scp_now == 416)
		scp_vote = BIT(2) | BIT(3);
	active = blockers[0] | blockers[1] | (scp_vote & BIT(0));
	if (scp_vote & BIT(2))
		active |= BIT(30);
	main_busy = (active & ~BIT(30)) | mm_busy | (readl(fhctl) & BIT(7));
	for (i = 0; i < ARRAY_SIZE(sta); i++) {
		raw = readl(bus_infra + sta[i]);
		if (raw == U32_MAX)
			return;
		cg_sample[i] = raw;
		raw = ~raw;
		if (!i) {
			raw &= ~BIT(27);
			if (sip(0xc200022d, 0, 0, 0, 0))
				raw |= BIT(27);
		}
		blockers[i + 2] = raw & bus[i];
		active |= blockers[i + 2];
		main_busy |= raw & sys[i];
	}
	pll_block = 0;
	for (i = 0; i < 5; i++)
		if (readl(apmixed + 0x240 + i * 16) & 1)
			pll_block |= BIT(i);
	main_clear = !main_busy;
	clocks_clear = main_clear && !active && !pll_block;
}

/*
 * MT6785 requires a second handoff on the surviving CPU after PSCI
 * reports OFF. Both vendor trees use CPUHP_BP_PREPARE_DYN, not the
 * dying CPU's callback. The firmware consumes logical IDs (not MPIDRs).
 * See cpuhotplug/mtk_cpuhp_platform.c and mtk_cpuhp_private.h.
 */
#define BG_DOWN_CORE    0xc2000212
static unsigned int bg_dead_count;
static int bg_dead_ret;
static bool hp_fault;
static bool bg_hp_ready;
static cpumask_t bg_was_online;

static int bg_cpu_online(unsigned int cpu)
{
	cpumask_set_cpu(cpu, &bg_was_online);
	return 0;
}

static int bg_cpu_dead(unsigned int cpu)
{
	int ret;

	/* A failed bringup may also unwind through this state. */
	if (!bg_hp_ready || !cpu || cpu >= 8 || cpu_online(cpu) ||
	    !cpumask_test_and_clear_cpu(cpu, &bg_was_online))
		return 0;
	ret = psci_ops.affinity_info(cpu_logical_map(cpu), 0);
	if (ret != PSCI_0_2_AFFINITY_LEVEL_OFF) {
		hp_fault = true;
		pr_warn("CPU%u still active, skipping power handoff (%d)\n", cpu, ret);
		return 0;
	}
	bg_pm_stamp("core.off", cpu);
	bg_dead_ret = (int)sip(BG_DOWN_CORE, cpu, 0, 0, 0);
	if (bg_dead_ret)
		hp_fault = true;
	bg_dead_count++;
	bg_pm_stamp("core.off.done", bg_dead_ret);
	pr_debug("CPU%u OFF handoff=%d\n", cpu, bg_dead_ret);
	/* MT6785 MCDI has NF_CLUSTER=1 and cluster_idx_get() always
	 * returns 0. Never power down the shared DSU under CPU0.
	 */
	return 0;
}

static int __init bg_hp_init(void)
{
	int bp, ap, cpu;

	if (!of_machine_is_compatible("mediatek,MT6785") ||
	    !psci_ops.affinity_info || num_possible_cpus() != 8 ||
	    num_online_cpus() != 8)
		return 0;
	for (cpu = 0; cpu < 8; cpu++)
		if (!cpu_online(cpu) || topology_cluster_id(cpu) != (cpu >= 6) ||
		    cpu_logical_map(cpu) != ((u64)cpu << 8))
			return 0;

	bp = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN,
				       "begonia/mt6785:dead", NULL, bg_cpu_dead);
	if (bp < 0)
		return bp;
	ap = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "begonia/mt6785:online",
			       bg_cpu_online, NULL);
	if (ap < 0) {
		cpuhp_remove_state_nocalls(bp);
		return ap;
	}
	bg_hp_ready = true;
	pr_info("MT6785 CPU power handoff ready (%d,%d)\n", bp, ap);
	return 0;
}
late_initcall(bg_hp_init);

/* SPM_SUSPEND is pin 7 of mailbox 1 (base 6), slots 2..9. Do not
 * consume a pending response, write any other pin or reset the SSPM.
 */
static int dp_ipi(u32 cmd)
{
	void __iomem *slot = mbox + 8;
	int i, ack;

	if ((readl(ctrl) | readl(ctrl + 4)) & IPI_SPM)
		return -EBUSY;
	writel(cmd, slot);
	for (i = 1; i < 8; i++)
		writel(0, slot + i * 4);
	if (cmd == DP_ENTER || cmd == SSPM_SUSPEND) {
		u64 ts = sched_clock();
		u64 clk = __arch_counter_get_cntvct();

		writel(lower_32_bits(ts), slot + 4);
		writel(upper_32_bits(ts), slot + 8);
		writel(lower_32_bits(clk), slot + 12);
		writel(upper_32_bits(clk), slot + 16);
	}
	writel(IPI_SPM, ctrl);
	/* syscore has stopped timekeeping, so no jiffies or ktime here. */
	for (i = 0; i < 10000; i++) {
		if (readl(ctrl + 4) & IPI_SPM) {
			ack = readl(slot);
			writel(IPI_SPM, ctrl + 4);
			readl(ctrl + 4);
			return min(ack, 0);
		}
		udelay(1);
	}
	return -ETIMEDOUT;
}

static irqreturn_t spm_wake_irq(int irq, void *data)
{
	u32 status = readl(spm + SPM_IRQ_STA);

	disable_irq_nosync(irq);
	if (status && status != U32_MAX)
		sip(SIP_IRQ0, status, 0, 0, 0);
	pm_system_wakeup();
	return IRQ_HANDLED;
}

static noinstr int dp_finish(unsigned long state)
{
	/* A normal resume bypasses this return via cpu_resume. Preserve a
	 * direct PSCI SUCCESS as an interrupted entry, distinct from -95.
	 */
	int ret = psci_ops.cpu_suspend(state, __pa_symbol_nodebug((unsigned long)cpu_resume));

	return ret ?: -EINTR;
}

/* Fall back first. Re-arm only after a verified return. The AP watchdog
 * must already be running, with margin for firmware and CPU hotplug.
 */
/* PM30 trials are opt-in, consumed before firmware entry. No automatic
 * promotion, and no retry after a failed, interrupted or short cycle. */
enum pm_trial { BASELINE, DDR_TRIAL, INFRA_TRIAL, SCP_TRIAL, HUB_TRIAL };
static enum pm_trial armed, trial;
static bool ddr_passed, issued;
static unsigned int deferred;

static bool before_firmware_wake(void)
{
	return !issued && ((!attempted && cancelled && result == -EAGAIN) ||
			   (attempted && result == -ETIME && ipi_enter == -EAGAIN));
}
static bool check_dram(void);
static u32 canary[4096] __aligned(PAGE_SIZE);
static struct {
	u32 flags, ack_flags, d0, d1, wake, ticks, xo, src, scp, cg, count[6];
	int kind, error, sync, post, ufs, memory;
} record;

/* Same full profile as the measured PM30b DDR and INFRA trials.
 * One extra turn only. TOP_MUX_SCP uses SET/CLR without UPDATE for
 * its gate (clk-mux.c mtk_mux_disable_setclr). No parent change. */
static u32 sensor[7], sel_before, sel_gated, sel_after, lines_gated;
static int hub_vc, hub_vs, sensor_result = -ENODATA;

static int scp_test_enter(void)
{
	u32 v;
	int ret = bg_scp_clk_snapshot(sensor);

	sel_before = readl(mux_base + 0x20);
	if (ret || (sel_before & 0x870000) || (sensor[2] & (BIT(1) | BIT(3))))
		return -EBUSY;
	writel(BIT(23), mux_base + 0x24);
	ret = readl_poll_timeout_atomic(mux_base + 0x20, v,
					v == (sel_before | BIT(23)), 1, 100);
	sel_gated = v;
	udelay(50);
	lines_gated = readl(spm + 0x118) & 0x3f;
	if (ret || (lines_gated & 0x30)) {
		writel(BIT(23), mux_base + 0x28);
		sel_after = readl(mux_base + 0x20);
		return -EIO;
	}
	return 0;
}

static int scp_test_leave(void)
{
	writel(BIT(23), mux_base + 0x28);
	return readl_poll_timeout_atomic(mux_base + 0x20, sel_after,
					 sel_after == sel_before, 1, 100);
}

static int ram_probe(bool prepare)
{
	unsigned long a = (unsigned long)canary;
	unsigned int i;

	if (!prepare)
		dcache_inval_poc(a, a + sizeof(canary));
	for (i = 0; i < ARRAY_SIZE(canary); i++) {
		u32 pattern = 0xa55a1234U ^ (i * 0x9e3779b9U);

		if (prepare)
			WRITE_ONCE(canary[i], pattern);
		else if (READ_ONCE(canary[i]) != pattern)
			return -EIO;
	}
	if (prepare)
		dcache_clean_inval_poc(a, a + sizeof(canary));
	return 0;
}

/* Restore LK's five UFS clocks plus AXI before the UFS core runs its
 * system resume callback. Never write to HCI from the noirq window. */
static int ufs_clocks(bool restore)
{
	const u32 feeds = 0x50003800;
	u32 v;

	if (!mux_base || !bus_infra || (!restore && (readl(mux_base + 0xd0) & 0x87) != 1))
		return -ENODEV;
	if (restore) {
		writel(BIT(5), bus_infra + 0xc4);
		writel(feeds, bus_infra + 0xa8);
		if ((readl(mux_base + 0xd0) & 0x87) != 1)
			return -EIO;
	} else if ((readl(bus_infra + 0xc8) & BIT(5)) ||
		   (readl(bus_infra + 0xac) & feeds)) {
		return -EBUSY;
	}
	if (readl_poll_timeout_atomic(bus_infra + 0xc8, v, !(v & BIT(5)), 1, 100) ||
	    readl_poll_timeout_atomic(bus_infra + 0xac, v, !(v & feeds), 1, 100))
		return -EIO;
	return 0;
}

/* System PM has quiesced both doorbells and isolated the PHY.
 * No further HCI access until AXI and the original clocks are back. */
static int ufs_park_clocks(void)
{
	u32 v;

	if (ufs_clocks(false))
		return -EBUSY;
	writel(0x50003800, bus_infra + 0xa4);
	if (readl_poll_timeout_atomic(bus_infra + 0xac, v,
			v != U32_MAX && (v & 0x50003800) == 0x50003800, 1, 100))
		return -EIO;
	writel(BIT(5), bus_infra + 0xc0);
	return readl_poll_timeout_atomic(bus_infra + 0xc8, v,
					 v != U32_MAX && (v & BIT(5)), 1, 100);
}

/* MT6359 only. mt_pmic_sshub_init(), pmic_lp_api.c SRCLKEN11.
 * These selectors are dedicated SSHUB requests, never the live DA
 * selectors or the AP voltage. Configure LP before enabling the vote.
 * Program SRAM before VCORE and unwind in reverse. */
struct hub_field { u16 addr, mask, value, old; };
static struct hub_field hub[] = {
	{ 0x1f26, 0x00fe, 48 << 1 }, /* 500000 + 48 * 6250 */
	{ 0x152a, 0x07f0, 28 << 4 }, /* 400000 + 28 * 6250 */
	{ 0x1520, BIT(11), 0 },
	{ 0x1f1a, BIT(11), BIT(11) },
	{ 0x151a, BIT(11), BIT(11) },
	{ 0x1f14, BIT(11), BIT(11) },
	{ 0x1514, BIT(11), BIT(11) },
	{ 0x1ac, BIT(2), 0 },
	{ 0x1f26, BIT(0), BIT(0) },
	{ 0x152a, BIT(0), BIT(0) },
};
static int hub_depth, hub_apply = -ENODATA, hub_restore = -ENODATA;
static bool hub_spent;
static int hub_live[2], hub_set[2], hub_after[2];

static int hub_put(struct hub_field *f, u16 value)
{
	int ret = bg_pmic_update(f->addr, f->mask, value);
	int v;

	udelay(220);
	v = bg_pmic_read(f->addr);
	return ret ?: (v < 0 || (v & f->mask) != value ? -EIO : 0);
}

static int hub_undo(void)
{
	int i;

	while (hub_depth) {
		struct hub_field *f = &hub[hub_depth - 1];

		if (f->old != f->value) {
			for (i = 0; i < 3; i++)
				if (!hub_put(f, f->old))
					break;
			/* Never remove a selector before its enable is off. */
			if (i == 3)
				return -EIO;
		}
		hub_depth--;
	}
	for (i = 0; i < ARRAY_SIZE(hub); i++) {
		int v = bg_pmic_read(hub[i].addr);

		if (v < 0 || (v & hub[i].mask) != hub[i].old)
			return -EIO;
	}
	return 0;
}

static int hub_configure(void)
{
	int i, v;

	if (hub_spent || hub_depth || bg_pmic_read(8) != 0x5920)
		return -EPERM;
	hub_live[0] = bg_pmic_read(0x1526);
	hub_live[1] = bg_pmic_read(0x1f0e);
	if (hub_live[0] < 0 || hub_live[1] < 0 ||
	    (hub_live[0] & 127) < 28 || ((hub_live[1] >> 8) & 127) < 48)
		return -ERANGE;
	for (i = 0; i < ARRAY_SIZE(hub); i++) {
		v = bg_pmic_read(hub[i].addr);
		if (v < 0 || v == 0xffff)
			return -EIO;
		hub[i].old = v & hub[i].mask;
	}
	if (hub[8].old || hub[9].old || hub[0].old || hub[1].old)
		return -EBUSY;
	hub_spent = true;
	for (i = 0; i < ARRAY_SIZE(hub); i++) {
		struct hub_field *f = &hub[i];

		hub_depth = i + 1;
		if (f->old != f->value && hub_put(f, f->value))
			return -EIO;
	}
	hub_set[0] = bg_pmic_read(0x152a);
	hub_set[1] = bg_pmic_read(0x1f26);
	return hub_set[0] >= 0 && hub_set[1] >= 0 &&
	       (hub_set[0] & 0x7f1) == 0x1c1 && (hub_set[1] & 0xff) == 0x61 ? 0 : -EIO;
}

static void hub_wake(void)
{
	if (!hub_depth)
		return;
	hub_restore = hub_undo();
	hub_after[0] = bg_pmic_read(0x152a);
	hub_after[1] = bg_pmic_read(0x1f26);
	if (hub_restore || hub_after[0] != hub_vc || hub_after[1] != hub_vs) {
		pr_err("SSHUB restore failed, disabling suspend trials\n");
		hub_restore = -EIO;
		fault = true;
	}
}

static void trial_begin(void)
{
	trial = BASELINE;
	if (!armed || !test_active || !mp_proven || !sys_qualified ||
	    !xo_qualified || !continuous || proven != 2 || !clocks_clear)
		return;
	trial = armed;
	armed = BASELINE;
	memset(&record, 0, sizeof(record));
	record.kind = trial;
	record.error = record.ufs = record.memory = record.post = -EAGAIN;
	if (readl(spm + 4) != pll_state || !check_dram() ||
	    (trial == INFRA_TRIAL && !ddr_passed)) {
		record.error = -ESTALE;
		trial = BASELINE;
		return;
	}
	if (trial >= SCP_TRIAL) {
		hub_vc = bg_pmic_read(0x152a);
		hub_vs = bg_pmic_read(0x1f26);
		if (hub_vc < 0 || hub_vs < 0 || rate != 4266 || mismatch != 8 ||
		    !sys_qualified || !xo_qualified || !mm_passes || !univ_passes) {
			record.error = -ESTALE;
			trial = BASELINE;
			return;
		}
	}
	record.sync = bg_scp_pm_sync();
	if (record.sync) {
		record.error = record.sync;
		trial = BASELINE;
		return;
	}
	gfx_probe = true; /* 2 s maximum, shortened for an earlier alarm */
	ram_probe(true);
}

static void trial_end(void)
{
	if (!trial)
		return;
	hub_wake();
	record.post = bg_scp_pm_sync();
	record.error = result;
	/* Android can abort CPU freeze for an unrelated wakeup. Retain
	 * permission only if the firmware has not seen the new mode. */
	if (!hub_spent && before_firmware_wake() && !record.post && bg_ufs_can_test() &&
	    !hp_fault && num_online_cpus() == 8 && deferred < 2) {
		deferred++;
		armed = trial;
		trial = BASELINE;
		return;
	}
	if ((trial == HUB_TRIAL && (hub_apply || hub_restore)) || !issued || !restored || !bg_ufs_can_test() || hp_fault ||
	    num_online_cpus() != 8 || record.post || record.ufs ||
	    record.memory || !check_dram() || record.flags != record.ack_flags ||
	    (record.d0 & 0x300) != 0x300)
		record.error = result ?: -EIO;
	else if (alarm_armed || !(record.wake & BIT(0)) || record.ticks < 2 * PCM_HZ)
		record.error = result ?: -EINTR;
	if (record.error && record.error != -EINTR && issued)
		fault = true;
	if (trial == DDR_TRIAL)
		ddr_passed = !record.error;
	pr_info("PM32 stage=%d result=%d flags=%x debug=%x/%x ticks=%u xo=%u\n",
		trial, record.error, record.ack_flags, record.d0, record.d1,
		record.ticks, record.xo);
	trial = BASELINE;
}

static int dp_begin(suspend_state_t state)
{
	u32 mode, len;
	int ret;

	WRITE_ONCE(mem_sleep_current, PM_SUSPEND_TO_IDLE);
	cancelled = false;
	if (!automatic || !available || fault || hp_fault || attempted ||
	    !bg_spm_allowed() || !bg_key_irq_ready() || !bg_refresh_safe() ||
	    num_online_cpus() != 8 || (live && !preflight_ok))
		return -EBUSY;
	if (live)
		bg_fg_resume();
	mode = readl(rgu);
	len = readl(rgu + 4);
	if (mode == U32_MAX || !(mode & BIT(0)) || len == U32_MAX ||
	    ((len >> 5) & 0x7ff) < 20 * 64)
		return -EOPNOTSUPP;
	/* Retain at least six seconds of hardware watchdog margin. */
	window_s = min_t(u32, 24, ((len >> 5) & 0x7ff) / 64 - 6);
	if (sip(SIP_FW_STATUS, 0, 0, 0, 0) != 2 ||
	    sip(SIP_GET_PWR, CTRL_SUSPEND, PW_WAKE_SRC, 0, 0) != wake_mask)
		return -ENODEV;
	if (readl(spm + SPM_IRQ_STA))
		return -EBUSY;
	ret = request_irq(spm_irq, spm_wake_irq, IRQF_TRIGGER_LOW | IRQF_NO_SUSPEND,
			  "begonia-spm", &spm_irq);
	if (!ret) {
		pr_debug("stage begin, before device suspend\n");
		bg_pm_stamp("devices.begin", live);
		result = -EAGAIN;
		cloned = replayed = restored = ufs_ok = false;
		alarm_armed = false;
		pending_irq = 0;
		last_ticks = last_wake = debug0 = debug1 = delta_cnt = off26 = 0;
		pcm_req = pcm_limit = saved_flags = saved_flags1 = 0;
		memset(requests, 0, sizeof(requests));
		ipi_enter = ipi_leave = psci_result = -EAGAIN;
		gfx_active = !gfx_blocked && continuous && proven == 2;
		park_active = gfx_active && !park_blocked && gfx_passes && mm_passes;
		if (park_active) {
			park_result = -EAGAIN;
			park_mask = park_ticks = 0;
		}
		gfx_probe = gfx_active && (gfx_armed || !gfx_passes || (park_active && !park_passes));
		if (gfx_active) {
			gfx_gate = 0;
			gfx_status = ~0U;
			mm_check = -ENODATA;
		}
		if (gfx_active)
			gfx_armed = false;
		test_active = !mp_blocked && park_active && park_passes &&
			      bg_ufs_can_test() && !gfx_probe;
		if (test_active && (!mp_proven || test_armed))
			gfx_probe = true;
		test_armed = false;
		issued = false;
		trial_begin();
		irq_claimed = true;
		bg_kick_wdt();
	}
	return ret;
}

/* MT6785 FAST_CIRQ_CLONE_FLUSH monitors the falling edge keypad SPI.
 * PMIC EINT193 is a level source routed through SPM, not the keypad.
 * Match the 12 SPI words in mt_irq_mask_all, leaving SGIs/PPIs alone.
 */
#define KP_BIT BIT(11) /* INTID 107, CIRQ 11 */
#define SPM_BIT BIT(21) /* INTID 245 */
static void __iomem *gd, *cq, *pol;
static u32 enabled[12], old_sens, old_pol, old_mask, old_con;

static int gic_sync(void)
{
	u32 ctl;

	dsb(sy);
	return readl_poll_timeout_atomic(gd, ctl, !(ctl & BIT(31)), 1, 1000);
}

static int wake_init(void)
{
	struct device_node *np;
	struct resource r;
	u32 spec[3], n, start;
	int irq;
	bool ok;

	np = of_find_node_by_path("/sys_cirq@10204000");
	ok = np && !of_property_read_u32(np, "mediatek,cirq_num", &n) && n == 277 &&
	     !of_property_read_u32(np, "mediatek,spi_start_offset", &start) && start == 64;
	of_node_put(np);
	if (!ok || irq_get_irq_data(spm_irq)->hwirq != 213)
		return -EINVAL;
	cq = bg_bank("/sys_cirq@10204000", "mediatek,sys_cirq", 0x10204000);
	np = of_find_node_by_path("/interrupt-controller");
	if (np && of_device_is_compatible(np, "arm,gic-v3") &&
	    !of_address_to_resource(np, 0, &r) && r.start == 0xc000000 &&
	    resource_size(&r) == 0x40000 && !of_address_to_resource(np, 2, &r) &&
	    r.start == 0xc53a650 && resource_size(&r) == 0x50) {
		gd = of_iomap(np, 0);
		pol = of_iomap(np, 2);
	}
	of_node_put(np);
	if (!gd || !pol || !cq || (readl(gd + 4) & 31) < 12 || (readl(cq + 0x300) & 7))
		return -ENODEV;
	np = of_find_compatible_node(NULL, NULL, "mediatek,kp");
	irq = np && !of_property_read_u32_array(np, "interrupts", spec, 3) &&
	      !spec[0] && spec[1] == 75 && spec[2] == IRQ_TYPE_EDGE_FALLING ?
	      of_irq_get(np, 0) : 0;
	of_node_put(np);
	if (irq <= 0 || irq_get_irq_data(irq)->hwirq != 75 ||
	    irq_set_irq_type(irq, IRQ_TYPE_EDGE_FALLING))
		return -EINVAL;
	return (readl(pol + 8) & KP_BIT) ? 0 : -EINVAL;
}

static void wake_restore(void)
{
	int i;

	if (cloned) {
		writel(KP_BIT, cq + 0xc0);
		replayed = !!(readl(cq) & KP_BIT);
		if (replayed)
			writel(KP_BIT, gd + 0x20c);
		writel(old_con, cq + 0x300);
		writel(KP_BIT, cq + 0x40);
		writel(KP_BIT, cq + (old_sens ? 0x180 : 0x1c0));
		writel(KP_BIT, cq + (old_pol ? 0x240 : 0x280));
		if (!old_mask)
			writel(KP_BIT, cq + 0x100);
	}
	writel(KP_BIT, gd + 0x18c);
	writel(SPM_BIT, gd + 0x19c);
	restored = !gic_sync();
	for (i = 0; i < 12; i++)
		writel(enabled[i], gd + 0x104 + i * 4);
	if (gic_sync())
		restored = false;
	for (i = 0; i < 12; i++)
		if (readl(gd + 0x104 + i * 4) != enabled[i])
			restored = false;
}

static int wake_backup(void)
{
	int i;

	old_con = readl(cq + 0x300) & 7;
	if (old_con || !(readl(pol + 8) & KP_BIT) || gic_sync())
		return -EBUSY;
	old_mask = readl(cq + 0x80) & KP_BIT;
	old_sens = readl(cq + 0x140) & KP_BIT;
	old_pol = readl(cq + 0x200) & KP_BIT;
	for (i = 0; i < 12; i++) {
		enabled[i] = readl(gd + 0x104 + i * 4);
		writel(enabled[i], gd + 0x184 + i * 4);
	}
	if (gic_sync())
		goto fail;
	writel(KP_BIT, gd + 0x10c);
	writel(SPM_BIT, gd + 0x11c);
	if (gic_sync() || !(readl(gd + 0x10c) & KP_BIT) ||
	    !(readl(gd + 0x11c) & SPM_BIT))
		goto fail;
	cloned = true;
	writel(KP_BIT, cq + 0x1c0);
	writel(KP_BIT, cq + 0x280);
	writel(KP_BIT, cq + 0x40);
	writel(KP_BIT, cq + 0x100);
	writel(3, cq + 0x300);
	dsb(sy);
	if ((readl(cq + 0x300) & 7) == 3 &&
	    !((readl(cq + 0x80) | readl(cq + 0x140) | readl(cq + 0x200)) & KP_BIT))
		return 0;
fail:
	wake_restore();
	return -EIO;
}

/* Suzaku mt6359/v1/pmic_initial_setting.c, Deepidle only. HW_LP
 * requests via SRCLKEN2. Never write voltage selectors or SW enables.
 * VA09 is already isolated by the UFS owner in this mode. */
struct lp_rail {
	const char *name;
	u16 mode, en, bit;
	u8 step;
};
static const struct lp_rail rails[] = {
	{ "VA12",  0x1c5a, 0x1c5e, BIT(12), 1 },
	{ "VAUX18",0x1c88, 0x1c8c, BIT(12), 1 },
	{ "VXO22", 0x1b98, 0x1b9c, BIT(12), 1 },
	{ "VUSB",  0x1d08, 0x1d0c, BIT(12), 1 },
	{ "VS1",   0x1820, 0x1814, BIT(2),  2 },
	{ "VS2",   0x18a0, 0x1894, BIT(2),  2 },
	{ "VSRAM", 0x1f08, 0x1f14, BIT(12), 3 },
	{ "VCORE", 0x1520, 0x1514, BIT(2),  3 },
};
static struct hub_field lp_fields[ARRAY_SIZE(rails) * 3];
static unsigned int lp_nr, lp_depth;

static int lp_plan(unsigned int step, bool sr0)
{
	unsigned int i, j;

	if (lp_depth || !step || step > 4 || bg_pmic_read(8) != 0x5920)
		return -EPERM;
	lp_nr = 0;
	for (i = 0; i < ARRAY_SIZE(rails) && rails[i].step <= step; i++) {
		const struct lp_rail *r = &rails[i];
		struct hub_field *p = &lp_fields[lp_nr];
		/* MT6359: LDO mode shift = user + 10, buck = user.
		 * EN and CFG use the unshifted user in both cases. */
		u16 mode = sr0 ? r->bit >> 2 : r->bit;
		u16 vote = sr0 ? BIT(0) : BIT(2);

		p[0] = (struct hub_field){ r->mode, mode, mode };
		p[1] = (struct hub_field){ r->en + 6, vote, vote };
		p[2] = (struct hub_field){ r->en, vote, vote };
		for (j = 0; j < 3; j++) {
			int val = bg_pmic_read(p[j].addr);

			if (val < 0 || val == 0xffff)
				return -EIO;
			p[j].old = val & p[j].mask;
		}
		/* An active vote belongs to another owner. Never change it. */
		if (p[2].old && (!p[0].old || !p[1].old))
			return -EBUSY;
		lp_nr += 3;
	}
	return 0;
}

static int lp_write(void)
{
	unsigned int i;

	for (i = 0; i < lp_nr; i++) {
		struct hub_field *p = &lp_fields[i];
		int val = bg_pmic_read(p->addr);

		if (val < 0 || (val & p->mask) != p->old)
			return -ESTALE;
		lp_depth = i + 1; /* include even a timed out write */
		if (!p->old && hub_put(p, p->value))
			return -EIO;
	}
	return 0;
}

static int lp_undo(void)
{
	unsigned int i;

	while (lp_depth) {
		struct hub_field *p = &lp_fields[lp_depth - 1];

		if (!p->old) {
			for (i = 0; i < 3; i++)
				if (!hub_put(p, 0))
					break;
			/* Never clear HW_LP while its enable is still live. */
			if (i == 3)
				return -EIO;
		}
		lp_depth--;
	}
	for (i = 0; i < lp_nr; i++) {
		struct hub_field *p = &lp_fields[i];
		int val = bg_pmic_read(p->addr);

		if (val < 0 || (val & p->mask) != p->old)
			return -EIO;
	}
	return 0;
}

static struct lp_result {
	int apply, undo, rc;
	u32 ticks, wake, count, debug, debug1, req;
	s64 start, used;
	bool measured;
	u32 dvfs[2], levels[2], flags, ack;
	int enter, leave, feeds;
	u32 xo_ticks, infra, ddr;
} lp_results[7];
/* Each experiment is consumed before the first PMIC update. Only an
 * intact timer return permits a separate longer window. No INFRA PDN. */
static unsigned int sr_pending;
static bool sr_spent;
static u64 sr_deadline;
#define SR0_FLAGS ((SLP_DP_FLAGS | BIT(2) | BIT(17)) & ~BIT(14))
/* 3 qualifies SRCLKEN2 once per boot, 4 repeats on qualified sleeps.
 */
static unsigned int lp_arm = 3, lp_active, lp_done;
static unsigned int lp_cycles;
static u64 lp_ticks;
static s64 lp_nah;


static void lp_snapshot(int idx)
{
	struct lp_result *r = &lp_results[lp_active];

	r->dvfs[idx] = readl(spm + 0x708);
	r->levels[idx] = readl(spm + 0x7bc);
	r->flags = pcm_flags;
	if (idx) {
		r->ack = readl(spm + 0x624);
		r->xo_ticks = readl(spm + 0x618);
		r->infra = readl(spm + 0x1d8);
		r->ddr = readl(spm + 0x1c8);
		if (lp_active >= 5)
			r->feeds = ufs_clocks(false);
		lp_ddr_count = readl(spm + 0x1c8);
		lp_infra_count = readl(spm + 0x1d8);
	}
}

static void lp_restore(void)
{
	if (lp_depth) {
		int rc = lp_undo();

		lp_results[lp_active].undo = rc;
		if (rc) {
			lp_arm = 0;
			fault = true;
			pr_err("SRCLKEN restore failed, suspend blocked\n");
		}
	}
}

static void lp_wake(void)
{
	struct lp_result *r = &lp_results[lp_active];
	s64 end;

	lp_restore();
	hub_wake();
	if (lp_active && r->measured) {
		r->measured = !bg_fg_diag_car(&end, true);
		if (r->measured)
			r->used = r->start - end;
	}
}

static int lp_prepare(void)
{
	struct lp_result *r;
	u32 snap[7];
	int vc, vs, va;
	s64 ns;

	if (!lp_arm || !test_active || !continuous || !mp_proven ||
	    clk_done != 3 || clk_failed || !xo_qualified || trial || fault ||
	    !bg_ufs_context_ok() || !bg_usb_asleep() || pm_wakeup_pending() ||
	    bg_scp_clk_snapshot(snap) || snap[2] != BIT(2) || snap[4] != 3 ||
	    (readl(spm + 0x118) & 63))
		return 0;
	ns = bg_alarm_remaining_ns();
	if (sr_pending && ktime_get_boottime_seconds() >= sr_deadline)
		sr_pending = 0;
	if (ns < (lp_arm == 4 && sr_pending != 5 ? window_s + 1 : 3) * (s64)NSEC_PER_SEC)
		return 0;
	if (lp_arm == 4 && sr_pending) {
		if (level != 2 || window_s != 24 || ufs_clocks(false) ||
		    (readl(spm + 0x4ac) & 0x300))
			return 0;
		lp_active = sr_pending;
		sr_pending = 0;
	} else {
		lp_active = lp_arm;
	}
	lp_arm = 0;
	r = &lp_results[lp_active];
	memset(r, 0, sizeof(*r));
	r->apply = -EPERM;
	vc = bg_pmic_read(0x1526);
	vs = bg_pmic_read(0x1f0e);
	va = bg_pmic_read(0x1c3c);
	if (vc < 0 || vs < 0 || va < 0 || (va & 1) || (vc & 127) < 28 ||
	    ((vs >> 8) & 127) < 48 || !check_dram() || hp_fault ||
	    bg_fg_diag_car(&r->start, true))
		return -EPERM;
	r->measured = true;
	ram_probe(true);
	r->apply = lp_plan(3, lp_active >= 5);
	if (!r->apply)
		r->apply = lp_write();
	if (r->apply)
		lp_restore();
	return r->apply;
}

static void lp_finish(bool healthy)
{
	struct lp_result *r;

	if (!lp_active)
		return;
	lp_restore();
	r = &lp_results[lp_active];
	r->ticks = last_ticks;
	r->wake = last_wake;
	r->req = pcm_req;
	r->count = spm26;
	r->debug = debug0;
	r->debug1 = debug1;
	r->enter = ipi_enter;
	r->leave = ipi_leave;
	r->rc = r->apply ?: r->undo ?: result;
	/* No PCM entry. Preserve the qualified profile only after a
	 * verified rollback and successful device resume. */
	if (before_firmware_wake() && !r->apply && !r->undo && !lp_depth &&
	    healthy && !fault && !mp_blocked && bg_ufs_can_test() &&
	    !ram_probe(false) && check_dram()) {
		lp_arm = lp_active >= 5 ? 4 : lp_active;
		lp_active = 0;
		return;
	}
	if (!r->rc && lp_active >= 5 &&
	    (r->flags != SR0_FLAGS || r->ack != SR0_FLAGS || r->feeds ||
	     r->enter || r->leave || r->levels[0] != r->levels[1] ||
	     r->dvfs[0] != r->dvfs[1] || r->levels[0] == U32_MAX ||
	     (debug1 & (BIT(5) | BIT(6))))) {
		r->rc = -EIO;
		fault = true;
	}
	if (!r->rc && (!healthy || !restored || !bg_ufs_can_test() ||
	    !last_ticks || !last_wake || fault || mp_blocked || clk_failed ||
	    lp_depth || ram_probe(false) || !check_dram())) {
		r->rc = -EIO;
		fault = true;
	}
	if (!r->rc && (pcm_req || (debug1 & 12) != 12 || !xo_returned() ||
	    !r->measured || (lp_active != 4 && (!(last_wake & BIT(0)) || last_ticks < pcm_limit))))
		r->rc = -ENODATA;
	if (!r->rc) {
		lp_done = lp_active;
		if (lp_active == 5 && last_wake == BIT(0) && pcm_limit == 2 * PCM_HZ &&
		    r->used > 0 && !park_blocked && !gfx_blocked && !univ_block)
			sr_pending = 6;
		if (lp_active == 4) {
			lp_cycles++;
			lp_ticks += last_ticks;
			lp_nah += r->used;
			auto_xo += r->count & 0xffff;
			auto_up += r->count >> 16;
			auto_ddr += lp_ddr_count;
			auto_infra += lp_infra_count & 0xffff;
		}
		lp_arm = 4;
	} else if (r->rc == -ENODATA && !fault && !result && !r->undo &&
		   !r->apply && healthy && restored && !clk_failed && !mp_blocked) {
		/* A short wake cannot qualify a profile. */
		lp_arm = lp_active == 3 ? 3 : 4;
	}
	lp_active = 0;
}

static int dp_prepare_late(void)
{
	ufs_ok = bg_ufs_asleep();
	if (!ufs_ok || (test_active && !bg_ufs_gated()))
		return -EBUSY;
	if (trial == HUB_TRIAL) {
		u32 status[7];

		if (bg_scp_clk_snapshot(status) || status[3] || !bg_ufs_context_ok() ||
		    !bg_usb_asleep() || pm_wakeup_pending())
			return -EBUSY;
		hub_apply = hub_configure();
		if (hub_apply) {
			hub_wake();
			return hub_apply;
		}
	}
	if (lp_arm) {
		int rc = lp_prepare();

		if (rc)
			return rc;
	}
	alarm_start = __arch_counter_get_cntvct();
	alarm_ns = bg_alarm_remaining_ns();
	return 0;
}

static int select_timer(void)
{
	u64 elapsed = __arch_counter_get_cntvct() - alarm_start;
	s64 ns;

	alarm_armed = false;
	pcm_limit = (continuous && !gfx_probe ? window_s : 2) * PCM_HZ;
	if (lp_active == 3 || lp_active == 5 || (clk_done < 3 && !clk_failed && !mp_blocked &&
			       mp_proven && clk_long == 0 && passes < 15))
		pcm_limit = min_t(u32, pcm_limit, 2 * PCM_HZ);
	if (elapsed > 13000000)
		return -ETIME;
	if (alarm_ns <= 0)
		return -ETIME;
	/* Include time spent stopping CPUs, and leave 250ms for resume. */
	ns = alarm_ns - div_u64(elapsed * 1000, 13) - 250 * NSEC_PER_MSEC;
	if (ns < 500 * NSEC_PER_MSEC)
		return -ETIME;
	if (ns < (s64)(pcm_limit / PCM_HZ) * NSEC_PER_SEC) {
		pcm_limit = div_u64(ns * PCM_HZ, NSEC_PER_SEC);
		alarm_armed = true;
		alarm_arms++;
	}
	return 0;
}

static int dp_enter(suspend_state_t state)
{
	int ret, leave, i;
	u64 start;

	if (!ufs_ok || !bg_ufs_asleep() || hp_fault || !irq_claimed || attempted || !bg_spm_allowed() ||
	    num_online_cpus() != 1 || smp_processor_id() || !irqs_disabled())
		return -EBUSY;

	/* Linux CPU_PM syscore has already saved CPU and cluster state. */
	WRITE_ONCE(attempted, true);
	bg_pm_stamp("platform.enter", live);
	if (!live) {
		ret = wake_backup();
		bg_pm_stamp("probe.cirq", ret);
		if (!ret)
			wake_restore();
		preflight_ok = !ret && restored && !hp_fault;
		bg_pm_stamp("probe.restore", preflight_ok);
		/* No fake successful sleep in Android statistics. */
		WRITE_ONCE(result, ret ?: (restored ? -EAGAIN : -EIO));
		return result;
	}
	ret = select_timer();
	if (ret) {
		WRITE_ONCE(result, ret);
		return ret;
	}
	/* Drop only the explicit DRAM vote first. Then allow bus clock
	 * gating and SYSRAM sleep. Keep PHY, INFRA, MAINPLL and XO powered.
	 */
	pcm_req = KEEP_MEMORY_REQ & ~BIT(1);
	pcm_flags = SLP_DP_FLAGS | KEEP_MEMORY_FLAGS;
	if (level == 2) {
		pcm_req &= ~BIT(3);
		pcm_flags &= ~(BIT(6) | BIT(16));
	}
	main_clear = clocks_clear = false;
	if (lp_active >= 5) {
		if (trial || level != 2 || alarm_armed || !bg_ufs_context_ok() ||
		    !bg_usb_asleep() || ufs_clocks(false) ||
		    pcm_limit != (lp_active == 5 ? 2 : 24) * PCM_HZ)
			return result = -EBUSY;
		/* Retain CPU debug acknowledgement, SSPM SRAM, INFRA, DDRPHY
		 * and both voltage/frequency inhibits. Only change SRCLKEN. */
		BUILD_BUG_ON(SR0_FLAGS != 0x2011e);
		pcm_flags = SR0_FLAGS;
	}
	if (trial) {
		if (!bg_ufs_context_ok() || !test_active || level != 2 ||
		    !bg_usb_asleep() || ufs_clocks(false))
			return result = -EBUSY;
		/* Only relax DISABLE_DDRPHY_PDN on stage 1. Full suspend
		 * uses suspend_pcm_flags and the SSPM suspend/resume pair. */
		if (alarm_armed)
			return result = -ETIME;
		pcm_flags &= ~BIT(2);
		if (trial >= INFRA_TRIAL)
			pcm_flags = BIT(3) | BIT(4);
		record.flags = pcm_flags;
	}
	bg_kick_wdt();
	ret = -EIO;
	if (sip(SIP_ARGS, PCM_WDT, 1, 30, 0))
		goto disarm;
	pr_debug("stage single CPU, cloning CIRQ\n");
	bg_pm_stamp("wdt.armed", 0);
	ret = wake_backup();
	if (ret)
		goto disarm;
	pr_debug("stage CIRQ enabled, sending SSPM\n");
	bg_pm_stamp("cirq.ready", 0);
	ret = dp_ipi((trial >= INFRA_TRIAL || lp_active >= 5) ? SSPM_SUSPEND : DP_ENTER);
	bg_pm_stamp("sspm.enter", ret);
	ipi_enter = ret;
	if (ret)
		goto restore;
	pending_irq = (readl(gd + 0x20c) & KP_BIT) | (readl(gd + 0x21c) & SPM_BIT);
	if (pending_irq || readl(spm + SPM_IRQ_STA)) {
		ret = -EBUSY;
	} else {
		bool gated = false;
		pr_debug("stage SSPM ack, entering PSCI\n");
		bg_pm_stamp("psci.enter", param);
		start = __arch_counter_get_cntvct();
		if (gfx_active) {
			gfx_gate = bg_disp_gate(true);
			gfx_status = readl(spm + 0x160);
		}
		if (mux_base && (gfx_active || !continuous))
			for (i = 0; i < ARRAY_SIZE(mux_sample); i++)
				mux_sample[i] = readl(mux_base + 0x20 + 16 * i);
		if (gfx_active)
			mm_check = mm_park();
		if (park_active)
			park_result = park_extra();
		if (park_active && park_result) {
			/* An optional clock may still be requested. Restore
			 * any partial changes before the normal suspend. */
			if (restore_extra())
				park_result = -EIO;
			park_blocked = true;
		}
		if (test_active && bg_ufs_gated() && !park_result &&
		    park_mask == 0xc && !mm_check && bus_infra) {
			gated = true;
			if (peripheral_gates(true)) {
				mp_blocked = true;
			} else {
				ovl_park();
				if (!univ_block) {
					univ_rc = uv_park();
					if (univ_rc && uv_restore())
						univ_rc = -EIO;
					if (univ_rc == -EIO)
						univ_block = true;
				}
				clock_check();
				/* Do not infer a safe clock transition from a timer wake.
				 * Keep the SCP mux and both memory power domains intact. */
				if (!clk_failed && !trial && mp_proven && main_clear && clocks_clear &&
				    (!alarm_armed || clk_done == 3) && !scp_vote && !scp_lines && scp_state == 3 &&
				    scp_now == 110 && scp_target == 110 && scp_mask == 0x1f &&
				    !dma_busy && !audio_rc && !uart_rc &&
				    !univ_block && !mp_blocked && bg_ufs_context_ok()) {
					u32 v[7];

					if (!bg_scp_clk_snapshot(v) && v[2] == BIT(2) &&
					    v[4] == 3 && !(readl(spm + 0x118) & 63)) {
						clk_run = clk_done + 1;
						if (clk_run < 4)
							pcm_limit = min_t(u32, pcm_limit, 2 * PCM_HZ);
						if (clk_run >= 2)
							pcm_req &= ~BIT(0);
						if (clk_run >= 3)
							pcm_req &= ~BIT(2);
						test_clk[clk_run].request = pcm_req;
						test_clk[clk_run].before = v[2];
					}
				}

				if (scp_vote & BIT(3))
					pcm_req |= BIT(3);
			}
		}
		if ((gated && (univ_block || mp_blocked)) || (park_active && park_result == -EIO) ||
		    (gfx_active && mm_check == -EIO))
			ret = -EIO;
		else if (lp_active && (!gated || clk_run != 4 || pcm_req ||
			 !clocks_clear || !bg_ufs_gated() || alarm_armed ||
			 (readl(spm + 0x118) & 63)))
			ret = -EAGAIN;
		else if (trial && (!gated || !clocks_clear || pcm_req || scp_mask != 0x1f ||
				   scp_now != 110 || scp_target != 110 || !(scp_state & 3) ||
				   dma_busy || audio_rc || uart_rc || !bg_ufs_gated() ||
				   (readl(spm + 0x118) & 0x30) || (readl(spm + 0x4ac) & 0x300)))
			ret = -EBUSY;
		else if (sip(SIP_SLEEP_ARGS, pcm_flags, SLP_DP_FLAGS1, pcm_limit, pcm_req))
			ret = -EIO;
		else {
			ret = trial >= INFRA_TRIAL ? ufs_park_clocks() : 0;
			if (!ret && trial >= SCP_TRIAL)
				ret = sensor_result = scp_test_enter();
			if (!ret) {
				issued = !!trial;
				if (lp_active)
					lp_snapshot(0);
				ret = cpu_suspend(param, dp_finish);
				if (lp_active)
					lp_snapshot(1);
				if (trial >= SCP_TRIAL && scp_test_leave())
					ret = sensor_result = -EIO;
			}
			if (trial) {
				record.ufs = ufs_clocks(trial >= INFRA_TRIAL);
				record.memory = ram_probe(false);
				record.src = readl(spm + 0x118);
				record.scp = readl(spm + 0x4ac);
				record.cg = readl(spm + 0x1bc);
				record.ack_flags = readl(spm + 0x624);
				record.d0 = readl(spm + 0x89c);
				record.d1 = readl(spm + 0x8a0);
				record.wake = readl(spm + SPM_R12);
				record.ticks = readl(spm + SPM_TIMER_OUT);
				record.xo = readl(spm + 0x618);
				for (i = 0; i < ARRAY_SIZE(record.count); i++)
					record.count[i] = readl(spm + 0x1c8 + 4 * i);
				if (record.ufs || record.memory)
					ret = -EIO;
			}
		}
		if (univ_down) {
			if (uv_restore()) {
				univ_block = true;
				ret = -EIO;
			} else if (!ret) {
				univ_passes++;
			}
		}
		if (ovl_down) {
			writel(BIT(21), mm_regs + 0x108);
			if (readl(mm_regs + 0x100) & BIT(21))
				ret = -EIO;
			else {
				if (ovl_en & 1) {
					writel(ovl_en, ovl2 + 0xc);
					writel(ovl_irq, ovl2 + 4);
					if (readl(ovl2 + 0xc) != ovl_en ||
					    readl(ovl2 + 4) != ovl_irq)
						ret = -EIO;
				}
				if (!ret)
					ovl_passes++;
			}
			ovl_down = false;
		}
		if (gated && peripheral_gates(false)) {
			mp_blocked = true;
			ret = -EIO;
		}
		if (park_active && restore_extra()) {
			park_result = -EIO;
			ret = -EIO;
		}
		if (gfx_active) {
			mm_unpark();
			if (mm_check == -EIO)
				ret = -EIO;
		}
		if (gfx_active)
			bg_disp_gate(false);
		bg_pm_stamp("psci.return", ret);
		pr_debug("PSCI returned %d\n", ret);
		psci_result = ret;
		delta_cnt = __arch_counter_get_cntvct() - start;
		if (ret == -EINTR)
			direct_returns++;
		if (ret)
			goto leave_sspm;
		debug0 = readl(spm + 0x89c);
		debug1 = readl(spm + 0x8a0);
		saved_flags = readl(spm + 0x624);
		saved_flags1 = readl(spm + 0x628);
		for (i = 0; i < ARRAY_SIZE(requests); i++)
			requests[i] = readl(spm + 0x114 + 4 * i);
		if (!ret && ((debug0 & ABORT0) || (debug1 & ABORT1)))
			ret = -ECANCELED;
		WRITE_ONCE(last_wake, readl(spm + SPM_R12));
		WRITE_ONCE(last_ticks, readl(spm + SPM_TIMER_OUT));
		off26 = readl(spm + 0x618);
		spm26 = readl(spm + 0x1dc);
		if (!ret && (!(debug0 & BIT(12)) || saved_flags != pcm_flags ||
			     !last_wake || !last_ticks || last_ticks > pcm_limit + PCM_HZ ||
			     abs((s64)delta_cnt - div_u64((u64)last_ticks * 13000000, PCM_HZ)) > 1300000))
			ret = -ENODATA;
	}
leave_sspm:
	bg_pm_stamp("sspm.leave", ret);
	leave = dp_ipi((trial >= INFRA_TRIAL || lp_active >= 5) ? SSPM_RESUME : DP_LEAVE);
	ipi_leave = leave;
	if (leave)
		ret = leave;
restore:
	wake_restore();
	bg_pm_stamp("cirq.restore", restored);
	if (!restored)
		ret = -EIO;
disarm:
	if (sip(SIP_ARGS, PCM_WDT, 0, 0, 0))
		ret = -EIO;
	bg_kick_wdt();
	WRITE_ONCE(result, ret);
	return ret;
}

/* Called at the actual pm_wakeup_pending() decision. That check
 * consumes the event, so querying again in ->end() loses the reason.
 */
void bg_spm_wakeup_pending(void)
{
	if (READ_ONCE(irq_claimed))
		WRITE_ONCE(cancelled, true);
}

static void rearm(void)
{
	WRITE_ONCE(attempted, false);
	WRITE_ONCE(mem_sleep_current, PM_SUSPEND_MEM);
}

static void fallback(void)
{
	fallbacks++;
	continuous = false;
	rechecking = true;
	WRITE_ONCE(mem_sleep_current, PM_SUSPEND_TO_IDLE);
	if (spm_retry)
		__pm_wakeup_event(spm_retry, 1500);
}

static void dp_end(void)
{
	bool healthy;

	lp_restore();
	trial_end();
	if (park_active) {
		park_ticks = last_ticks;
		if (!park_result)
			park_result = result;
		if (!park_result && park_mask == 0xc && last_ticks)
			park_passes++;
		if (park_result == -EIO)
			park_blocked = true;
		park_active = false;
	}
	if (gfx_active) {
		if (mm_check == -EIO)
			gfx_blocked = true;
		if (!result && last_ticks && gfx_gate == 0x900003 &&
		    !(gfx_status & 0xd02090)) {
			gfx_passes++;
			if (!mm_check)
				mm_passes++;
		} else if (!result && last_ticks)
			gfx_blocked = true;
		gfx_probe = false;
		gfx_ticks = last_ticks;
		gfx_result = result;
		gfx_active = false;
	}
	if (!attempted && cancelled && irq_claimed)
		early_device_wakes++;
	if (test_active) {
		test_wake = last_wake;
		test_ticks = last_ticks;
		test_26m = off26;
		test_debug = debug1;
		test_result = result;
		if (!bg_ufs_can_test() || park_blocked || gfx_blocked ||
		    ((result || !restored) && !before_firmware_wake()))
			mp_blocked = true;
		else if (last_ticks && (last_wake & BIT(0)) && !alarm_armed &&
			 last_ticks >= pcm_limit)
			mp_proven = true;
		test_active = false;
	}
	test_armed = false;
	if (!irq_claimed) {
		fallback();
		return;
	}
	bg_pm_stamp("devices.end", result);
	free_irq(spm_irq, &spm_irq);
	irq_claimed = false;
	healthy = !hp_fault && num_online_cpus() == 8;
	if (!healthy)
		fault = true;

	if (clk_run) {
		typeof(test_clk[0]) *r = &test_clk[clk_run];

		r->ticks = last_ticks;
		r->wake = last_wake;
		r->d0 = debug0;
		r->d1 = debug1;
		r->xo = off26;
		r->count = spm26;
		r->after = requests[1] & 63;
		r->result = result ?: (!healthy || !restored || !bg_ufs_can_test() ||
				mp_blocked || !last_ticks || !last_wake ||
				park_blocked || gfx_blocked || univ_block ? -EIO : 0);
		if (r->result) {
			clk_failed = true;
			if (result != -EINTR)
				fault = true;
		} else {
			bool pll = (debug1 & 12) == 12;
			bool xo = xo_returned();

			if (clk_run >= 2 && pll)
				sys_pass++;
			if (clk_run >= 3 && xo) {
				xo_pass++;
				xo_edges += spm26 & 0xffff;
			}
			if (clk_run == 4) {
				clk_long++;
			} else if ((last_wake & BIT(0)) && last_ticks >= pcm_limit &&
				   (clk_run < 2 || pll) && (clk_run < 3 || xo)) {
				clk_done = clk_run;
				sys_qualified = clk_done >= 2;
				xo_qualified = clk_done == 3;
				clk_retries = 0;
			} else if (++clk_retries >= 3) {
				clk_failed = true;
			}
		}
		clk_run = 0;
	}
	lp_finish(healthy);
	if (live)
		bg_fg_resume();
	if (healthy && automatic && bg_key_irq_ready() &&
	    ((!attempted && cancelled) || (attempted && result == -ETIME) ||
	     (result == -EINTR && !ipi_leave && restored))) {
		if (result == -ETIME)
			near_alarm++;
		else
			cancellations++;
		/* Service the event, then let Android request a new sleep. */
		__pm_wakeup_event(spm_retry, result == -ETIME ? 1200 : 500);
		if (++early_count < 3) {
			rearm();
			return;
		}
		fallback();
		return;
	}

	pr_info("trial attempted=%d result=%d wake=%#x ticks=%u\n",
		attempted, result, last_wake, last_ticks);
	if (!healthy || fault || !automatic || !attempted || !bg_key_irq_ready()) {
		fallback();
		return;
	}
	if (!live && preflight_ok && result == -EAGAIN && restored) {
		live = true;
		level = 1;
		early_count = 0;
		rearm();
		return;
	}
	if (!live || result || !restored) {
		/* A busy CIRQ before cloning or a pending SPI is transient.
		 * A failed restore, firmware error or stale timer is not.
		 */
		if (!(result == -EBUSY && (!cloned || (restored && !ipi_leave))) &&
		    result != -ETIME)
			fault = true;
		fallback();
		return;
	}
	early_count = 0;
	pr_info("level=%u req=%#x debug=%#x/%#x timer=%u alarm=%d off26=%u\n",
		level, pcm_req, debug0, debug1, pcm_limit, alarm_armed, off26);
	passes++;
	deep_ticks += last_ticks;
	if (alarm_armed && (last_wake & BIT(0))) {
		alarm_wakes++;
		__pm_wakeup_event(spm_retry, 1000);
	}
	if (!continuous && !alarm_armed && (last_wake & BIT(0)) &&
	    last_ticks >= pcm_limit && (debug0 & 0x300) == 0x300) {
		proven = level;
		if (level == 1)
			level = 2;
		else
			ladder_ready = continuous = true;
	}
	short_wakes = last_ticks < PCM_HZ / 4 ? short_wakes + 1 : 0;
	if (short_wakes >= 3) {
		fallback();
		return;
	}
	rearm();
}

/* Snapshot only. No control operations or MMIO from this path. */
void bg_spm_stats(struct seq_file *m)
{
	seq_printf(m, "deep_cycles %u\ndeep_ms %llu\ndeep_level %u\nspm_fault %d\n",
		   READ_ONCE(passes), div_u64(READ_ONCE(deep_ticks) * 1000, PCM_HZ),
		   READ_ONCE(proven), READ_ONCE(fault));
	/* PM54 measures the LP interval at the fuel gauge, excluding Android
	 * resume time. Report this separately from whole screen-off drain. */
	seq_printf(m, "lp_cycles %u\nlp_ms %llu\nlp_nah %lld\nlp_stage %u\nclock_stage %u\n",
		   READ_ONCE(lp_cycles), div_u64(READ_ONCE(lp_ticks) * 1000, PCM_HZ),
		   READ_ONCE(lp_nah), READ_ONCE(lp_done), READ_ONCE(clk_done));
	seq_printf(m, "lp_xo %llu\nlp_up %llu\nlp_ddren %llu\nlp_infra %llu\nlp_early %u\n",
		   READ_ONCE(auto_xo), READ_ONCE(auto_up), READ_ONCE(auto_ddr),
		   READ_ONCE(auto_infra), READ_ONCE(early_device_wakes));
	seq_printf(m, "gfx_ok %u\npark_ok %u\nmp_ok %u\nclock_failed %u\n"
		   "dma_busy %u\naudio_rc %d\nuart_rc %d\nxo_ok %u\nlp_armed %u\n",
		   !!READ_ONCE(gfx_passes), !!READ_ONCE(park_passes),
		   READ_ONCE(mp_proven), READ_ONCE(clk_failed), READ_ONCE(dma_busy),
		   READ_ONCE(audio_rc), READ_ONCE(uart_rc), READ_ONCE(xo_qualified),
		   READ_ONCE(lp_arm));
	seq_printf(m, "mp_blocked %u\nmain_busy %#x\nmm_busy %#x\npll_block %#x\n"
		   "scp_mhz %u\nscp_vote %#x\nscp_lines %#x\nclocks_clear %u\n",
		   READ_ONCE(mp_blocked), READ_ONCE(main_busy), READ_ONCE(mm_busy),
		   READ_ONCE(pll_block), READ_ONCE(scp_now), READ_ONCE(scp_vote),
		   READ_ONCE(scp_lines), READ_ONCE(clocks_clear));
}

static const struct platform_suspend_ops dp_ops = {
	.valid = suspend_valid_only_mem,
	.begin = dp_begin,
	.prepare_late = dp_prepare_late,
	.wake = lp_wake,
	.enter = dp_enter,
	.end = dp_end,
};

/* MT6785 dramc/mtk_dramc.c get_dram_data_rate(), top shuffle only.
 * Reject a lower shuffle instead of guessing the firmware's step 0.
 */
static u32 dram_rate(void __iomem *mc, void __iomem *phy)
{
	u32 select, pcw, div, rate;

	if (readl(mc + 0xe4) & 6)
		return 0;
	select = readl(phy + 0x510) >> 31;
	pcw = readl(phy + (select ? 0xd94 : 0xd9c)) >> 24;
	div = readl(phy + (select ? 0xda0 : 0xda8));
	rate = ((52 >> ((div >> 18) & 3)) * pcw) >> (div & 7);
	if (readl(phy + 0xd18) & BIT(27))
		rate >>= 1;
	if (readl(phy + 0xd90) & BIT(13))
		rate <<= 1;
	return rate == 4264 ? 4266 : rate == 3718 ? 3733 : 0;
}

static u32 differences[67], vals[67];
static unsigned int banks[67], offsets[67];
static bool check_dram(void)
{
	/* mt6785/mtk_spm_dram.c, ddrphy_setting_lp4_2ch, read only. */
	static const struct {
		u16 bank, offset;
		u32 mask, want;
	} checks[] = {
		{ 0, 0x038, 0xC0000027, 0xC0000007 },
		{ 1, 0x038, 0xC0000027, 0xC0000007 },
		{ 0, 0x03C, 0xFF99FFFF, 0x10000000 },
		{ 1, 0x03C, 0xFF99FFFF, 0x10000000 },
		{ 0, 0x048, 0x0000F000, 0x00000000 },
		{ 1, 0x048, 0x0000F000, 0x00000000 },
		{ 0, 0x050, 0x00000080, 0x00000000 },
		{ 1, 0x050, 0x00000080, 0x00000000 },
		{ 0, 0x0D0, 0x01000000, 0x01000000 },
		{ 1, 0x0D0, 0x01000000, 0x01000000 },
		{ 0, 0x0D4, 0x00000004, 0x00000000 },
		{ 1, 0x0D4, 0x00000004, 0x00000000 },
		{ 0, 0x218, 0x00020000, 0x00000000 },
		{ 1, 0x218, 0x00020000, 0x00000000 },
		{ 0, 0x6E4, 0x00080000, 0x00000000 },
		{ 1, 0x6E4, 0x00080000, 0x00000000 },
		{ 2, 0x00BC, 0x00000010, 0x00000010 },
		{ 3, 0x00BC, 0x00000010, 0x00000010 },
		{ 2, 0x00D0, 0x000003FF, 0x00000000 },
		{ 3, 0x00D0, 0x000003FF, 0x00000000 },
		{ 2, 0x013C, 0x00000010, 0x00000010 },
		{ 3, 0x013C, 0x00000010, 0x00000010 },
		{ 2, 0x0150, 0x000003FF, 0x00000000 },
		{ 3, 0x0150, 0x000003FF, 0x00000000 },
		{ 2, 0x0184, 0x00100000, 0x00000000 },
		{ 3, 0x0184, 0x00100000, 0x00000000 },
		{ 2, 0x01D0, 0x00001FFF, 0x000011C0 },
		{ 3, 0x01D0, 0x00001FFF, 0x000011C0 },
		{ 2, 0x0260, 0x600BFF00, 0x20000100 },
		{ 3, 0x0260, 0x600BFF00, 0x20000100 },
		{ 2, 0x028C, 0x04000040, 0x00000000 },
		{ 3, 0x028C, 0x04000040, 0x00000000 },
		{ 2, 0x0294, 0xFFFFFFFF, 0x11400000 },
		{ 3, 0x0294, 0xFFFFFFFF, 0x11400000 },
		{ 2, 0x0298, 0x00770000, 0x00770000 },
		{ 3, 0x0298, 0x00770000, 0x00770000 },
		{ 2, 0x029C, 0x08000000, 0x08000000 },
		{ 3, 0x029C, 0x08000000, 0x08000000 },
		{ 2, 0x02A0, 0x84FF7F7E, 0x8000300C },
		{ 3, 0x02A0, 0x84FF7F7E, 0x8000300C },
		{ 2, 0x02AC, 0x000001FF, 0x000001FF },
		{ 3, 0x02AC, 0x000001FF, 0x000001FF },
		{ 2, 0x02B0, 0xFFFFE3FF, 0xC20122A4 },
		{ 3, 0x02B0, 0xFFFFE3FF, 0xC20122A4 },
		{ 2, 0x0308, 0x00000003, 0x00000003 },
		{ 3, 0x0308, 0x00000003, 0x00000003 },
		{ 2, 0x0318, 0x000FFF11, 0x000BBB11 },
		{ 3, 0x0318, 0x000FFF11, 0x000BBB11 },
		{ 2, 0x0C1C, 0x000F0000, 0x000E0000 },
		{ 3, 0x0C1C, 0x000F0000, 0x000E0000 },
		{ 2, 0x0C20, 0xFFF80000, 0x00200000 },
		{ 3, 0x0C20, 0xFFF80000, 0x00200000 },
		{ 2, 0x0C34, 0x01000001, 0x01000001 },
		{ 3, 0x0C34, 0x01000001, 0x01000001 },
		{ 2, 0x0C9C, 0x000F0000, 0x000E0000 },
		{ 3, 0x0C9C, 0x000F0000, 0x000E0000 },
		{ 2, 0x0CA0, 0xFFF80000, 0x00200000 },
		{ 3, 0x0CA0, 0xFFF80000, 0x00200000 },
		{ 2, 0x0CB4, 0x01000001, 0x01000001 },
		{ 3, 0x0CB4, 0x01000001, 0x01000001 },
		{ 2, 0x0D1C, 0x000F0001, 0x000A0000 },
		{ 3, 0x0D1C, 0x000F0001, 0x000A0000 },
		{ 2, 0x0D20, 0xFC300000, 0x00000000 },
		{ 3, 0x0D20, 0xFC300000, 0x00000000 },
		{ 2, 0x0D34, 0x01000001, 0x01000001 },
		{ 3, 0x0D34, 0x01000001, 0x01000001 },
		{ 2, 0x0DD8, 0x00000001, 0x00000001 },
	};
	static const u32 base[] = { 0x10230000, 0x10240000, 0x10238000, 0x10248000 };
	struct device_node *np;
	void __iomem *regs[4] = {};
	struct resource r;
	unsigned int i;
	bool ok = false;

	np = of_find_node_by_path("/dramc@10230000");
	if (!np || !of_device_is_available(np) ||
	    !of_device_is_compatible(np, "mediatek,dramc"))
		goto done;
	for (i = 0; i < 4; i++) {
		int n = i < 2 ? i : i + 2;

		if (of_address_to_resource(np, n, &r) || r.start != base[i] ||
		    resource_size(&r) != 0x2000)
			goto done;
		regs[i] = of_iomap(np, n);
		if (!regs[i])
			goto done;
	}
	BUILD_BUG_ON(ARRAY_SIZE(checks) != ARRAY_SIZE(vals));
	rate = dram_rate(regs[0], regs[2]);
	mismatch = 0;
	for (i = 0; i < ARRAY_SIZE(checks); i++) {
		u32 v = readl(regs[checks[i].bank] + checks[i].offset);

		if ((v & checks[i].mask) != checks[i].want) {
			banks[mismatch] = checks[i].bank;
			offsets[mismatch] = checks[i].offset;
			differences[mismatch] = (v & checks[i].mask) ^ checks[i].want;
			vals[mismatch] = v;
			pr_info("bank %u off %#x masked %#x expected %#x\n",
				checks[i].bank, checks[i].offset, v & checks[i].mask,
				checks[i].want);
			mismatch++;
		}
	}
	/* A/B symmetry by itself is insufficient. Accept only the measured
	 * LK deltas and only in pairs. These are never written to DRAM.
	 */
	/* PLL selection is defined only on CHA (mt6785 get_dram_data_rate).
	 * Check the channel B shuffle, never use CHB as a PLL source.
	 */
	ok = rate == 4266 && !(readl(regs[1] + 0xe4) & 6) &&
	     dram_rate(regs[0], regs[2]) == rate;
	for (i = 0; i < mismatch; i += 2) {
		unsigned int b = banks[i], off = offsets[i];
		u32 delta = differences[i];

		if (i + 1 >= mismatch || banks[i + 1] != b + 1 ||
		    offsets[i + 1] != off || differences[i + 1] != delta ||
		    vals[i] == U32_MAX || vals[i + 1] == U32_MAX ||
		    !((b == 0 && off == 0x03c && delta == BIT(28)) ||
		      (b == 0 && off == 0x6e4 && delta == BIT(19)) ||
		      (b == 2 && off == 0x184 && delta == BIT(20)) ||
		      (b == 2 && off == 0x260 && delta == BIT(8)))) {
			ok = false;
			break;
		}
	}
done:
	for (i = 0; i < 4; i++)
		if (regs[i])
			iounmap(regs[i]);
	of_node_put(np);
	return ok;
}

static bool check_platform(void)
{
	u32 mode = readl(rgu), len = readl(rgu + 4);

	watchdog_ms = (mode != U32_MAX && (mode & BIT(0)) && len != U32_MAX) ?
		      ((len >> 5) & 0x7ff) * 1000 / 64 : 0;
	pll_state = readl(spm + 4);
	irq_state = readl(spm + SPM_IRQ_STA);
	/* This board's bootloader leaves a live PHY in POWER_ON_VAL0.
	 * Accept only the measured LK state or the vendor's zero state.
	 * Never clear these bits by hand.
	 */
	return check_dram() && (!pll_state || pll_state == 0x1600f100) &&
	       !irq_state && watchdog_ms >= 8000 &&
	       read_sysreg(cntfrq_el0) == 13000000;
}

/* Only the LK-supplied image at the validated frequency. */
static int start_firmware(void)
{
	u32 ret;

	activated = true;
	fw = sip(SIP_FW_STATUS, 0, 0, 0, 0);
	if (fw == 1) {
		/* SPM_ARGS_SPMFW_IDX_KICK, mt6785 index 0, dram_steps_freq(0). */
		bg_kick_wdt();
		ret = sip(SIP_ARGS, 0, 0, rate, 0);
		kick_ret = ret;
		fw = sip(SIP_FW_STATUS, 0, 0, 0, 0);
		pr_info("start ret=%#x fw=%d\n", ret, fw);
		if (ret || fw != 2)
			return -EIO;
	}
	if (fw != 2)
		return -ENODEV;
	wake_mask = sip(SIP_GET_PWR, CTRL_SUSPEND, PW_WAKE_SRC, 0, 0);
	if (wake_mask != STOCK_WAKE_MASK ||
	    readl(spm + SPM_IRQ_STA))
		return -EINVAL;
	spm_retry = wakeup_source_register(NULL, "begonia-spm-retry");
	if (!spm_retry || wake_init())
		return -ENODEV;
	available = true;
	return 0;
}

/* The qualification sleep must not depend on the next user alarm. */
bool bg_spm_need_check(void)
{
	return automatic && checked && !fault && !hp_fault && bg_hp_ready &&
	       bg_key_irq_ready() && (!activated || rechecking);
}

/* Called after devices and timekeeping have resumed, with the system
 * sleep lock held. Do not call suspend_set_ops() recursively here.
 */
void bg_spm_idle_complete(void)
{
	int ret;

	guard(mutex)(&trial_lock);
	if (!automatic || !checked || fault || hp_fault || !bg_hp_ready ||
	    !bg_key_irq_ready() || num_online_cpus() != 8 ||
	    !bg_refresh_safe() || !check_platform())
		return;
	if (!activated) {
		ret = start_firmware();
		if (ret) {
			fault = true;
			pr_warn("SPM setup failed %d, retaining s2idle\n", ret);
			return;
		}
	}
	if (!available)
		return;
	if (rechecking)
		recovers++;
	rechecking = false;
	short_wakes = early_count = 0;
	continuous = ladder_ready;
	rearm();
}

static ssize_t activate(struct file *file, const char __user *buf,
			size_t size, loff_t *pos)
{
	char token[16];
	unsigned int flags;
	bool enable;

	if (!capable(CAP_SYS_ADMIN) || !size || size >= sizeof(token) || *pos)
		return -EPERM;
	if (copy_from_user(token, buf, size))
		return -EFAULT;
	token[size] = 0;
	if (!memchr(token, 0, size) && sysfs_streq(token, "sr0-once")) {
		int rc = -EBUSY;

		flags = lock_system_sleep();
		if (!sr_spent && !trial && !armed && !lp_depth && !lp_active &&
		    lp_arm && automatic && checked && !fault && !hp_fault &&
		    !mp_blocked && !clk_failed && bg_screen_is_on() &&
		    bg_pmic_read(8) == 0x5920) {
			sr_spent = true;
			sr_deadline = ktime_get_boottime_seconds() + 180;
			sr_pending = 5;
			rc = size;
		}
		unlock_system_sleep(flags);
		return rc;
	}
	if (!memchr(token, 0, size) && sysfs_streq(token, "sr0-cancel")) {
		flags = lock_system_sleep();
		sr_pending = 0;
		unlock_system_sleep(flags);
		return size;
	}
	/* No direct full-power or clock-test override. */
	enable = sysfs_streq(token, "auto");
	if (memchr(token, 0, size) || (!enable && !sysfs_streq(token, "stop")))
		return -EINVAL;
	flags = lock_system_sleep();
	if (enable && (fault || hp_fault || !checked)) {
		unlock_system_sleep(flags);
		return -EIO;
	}
	test_armed = false;
	gfx_armed = false;
	armed = BASELINE;
	sr_pending = 0;
	lp_arm = enable && !lp_depth ? 3 : 0;
	automatic = enable;
	continuous = false;
	WRITE_ONCE(mem_sleep_current, PM_SUSPEND_TO_IDLE);
	unlock_system_sleep(flags);
	return size;
}

static int dp_show(struct seq_file *m, void *unused)
{
	unsigned int i;

	guard(mutex)(&trial_lock);
	bg_ufs_show(m);
	seq_printf(m, "lp arm=%u done=%u active=%u depth=%u\n",
		   lp_arm, lp_done, lp_active, lp_depth);
	seq_printf(m, "lp_auto cycles=%u ticks=%llu nah=%lld\n",
		   lp_cycles, lp_ticks, lp_nah);
	seq_printf(m, "lp_totals xo=%llu up=%llu ddren=%llu infra=%llu early=%u\n",
		   auto_xo, auto_up, auto_ddr, auto_infra, early_device_wakes);
	seq_printf(m, "sr0 pending=%u spent=%u\n", sr_pending, sr_spent);
	for (i = 1; i <= 6; i++) {
		struct lp_result *r = &lp_results[i];

		seq_printf(m, "lp_step=%u rc=%d apply=%d undo=%d ticks=%u wake=%#x req=%#x dbg=%#x/%#x count=%#x valid=%d nah=%lld\n",
			   i, r->rc, r->apply, r->undo, r->ticks, r->wake, r->req,
			   r->debug, r->debug1, r->count, r->measured, r->used);
		if (i >= 5)
			seq_printf(m, "sr0_step=%u ipi=%d/%d feeds=%d xo_ticks=%u infra=%#x ddr=%u\n",
				   i, r->enter, r->leave, r->feeds, r->xo_ticks, r->infra, r->ddr);
		if (r->flags)
			seq_printf(m, "lp_dvfs step=%u flags=%#x/%#x level=%#x/%#x dvsdfs=%#x/%#x\n",
				   i, r->flags, r->ack, r->dvfs[0], r->dvfs[1],
				   r->levels[0], r->levels[1]);
	}
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		const struct lp_rail *r = &rails[i];

		seq_printf(m, "lp_rail=%s mode=%#x cfg=%#x en=%#x\n", r->name,
			   bg_pmic_read(r->mode), bg_pmic_read(r->en + 6),
			   bg_pmic_read(r->en));
	}
	seq_printf(m, "clk_done=%u run=%u failed=%d long=%u edges=%llu\n",
		   clk_done, clk_run, clk_failed, clk_long, xo_edges);
	for (i = 1; i <= 4; ++i) {
		typeof(test_clk[0]) *r = &test_clk[i];

		seq_printf(m, "clk_stage=%u rc=%d req=%#x ticks=%u debug=%#x/%#x xo=%u count=%#x scp_dbg=%#x after=%#x wake=%#x\n",
			   i, r->result, r->request, r->ticks, r->d0, r->d1,
			   r->xo, r->count, r->before, r->after, r->wake);
	}
	if (spm && mux_base) {
		u32 v[7] = {};
		int rc = bg_scp_clk_snapshot(v);

		seq_printf(m, "scp_live rc=%d req=%#x dbg=%#x status=%#x cfg=%#x/%#x\n",
			   rc, readl(spm + 0x118) & 63, v[2], v[4],
			   readl(mux_base + 0x200), readl(mux_base + 0x210));
	}
	seq_printf(m, "sshub spent=%d depth=%d apply=%d restore=%d live=%#x/%#x set=%#x/%#x after=%#x/%#x\n",
		   hub_spent, hub_depth, hub_apply, hub_restore, hub_live[0], hub_live[1],
		   hub_set[0], hub_set[1], hub_after[0], hub_after[1]);
	seq_puts(m, "sshub_ro");
	for (i = 0; i < ARRAY_SIZE(hub) - 2; i++)
		seq_printf(m, " %x=%#x", hub[i].addr, bg_pmic_read(hub[i].addr));
	seq_putc(m, '\n');
	seq_printf(m, "scp_trial ret=%d sel=%#x/%#x/%#x lines=%#x hub=%#x/%#x\n",
		   sensor_result, sel_before, sel_gated, sel_after, lines_gated, hub_vc, hub_vs);
	seq_printf(m, "scp_hw sw=%#x enable=%#x debug=%#x volt=%#x status=%#x gipc=%#x irq=%#x\n",
		   sensor[0], sensor[1], sensor[2], sensor[3], sensor[4], sensor[5], sensor[6]);
	seq_printf(m, "power_trial armed=%d stage=%d result=%d ddr_ok=%d sync=%d/%d ufs=%d ram=%d deferred=%u\n",
		   armed, record.kind, record.error, ddr_passed, record.sync, record.post,
		   record.ufs, record.memory, deferred);
	seq_printf(m, "power_pcm flags=%#x/%#x debug=%#x/%#x ticks=%u xo=%u wake=%#x\n",
		   record.flags, record.ack_flags, record.d0, record.d1, record.ticks,
		   record.xo, record.wake);
	seq_printf(m, "power_src req1=%#x scp=%#x cg=%#x counts=%#x/%#x/%#x/%#x/%#x/%#x\n",
		   record.src, record.scp, record.cg, record.count[0], record.count[1],
		   record.count[2], record.count[3], record.count[4], record.count[5]);
	seq_printf(m, "univ rc=%d passes=%u con=%#x pwr=%#x aux=%#x\n",
		   univ_rc, univ_passes, univ_con, univ_pwr, univ_aux);
	seq_printf(m, "ovl2 en=%#x flow=%#x src=%#x passes=%u\nscp now=%u target=%u state=%#x\n",
		   ovl_en, ovl_flow, ovl_src, ovl_passes, scp_now, scp_target, scp_state);
	seq_printf(m, "phy_proven %d blocked=%d main_clear=%d main_busy=%#x mm=%#x scp=%#x\n",
		   mp_proven, mp_blocked, main_clear, main_busy, mm_busy, scp_vote);
	seq_printf(m, "gfx %d result=%d status=%#x gated=%#x ticks=%u\n",
		   gfx_armed, gfx_result, gfx_status, gfx_gate, gfx_ticks);
	seq_printf(m, "gfx_auto %d passes=%u mm=%u\n", !gfx_blocked, gfx_passes, mm_passes);
	seq_printf(m, "peripheral uart=%d audio=%d dma=%#x gates=%#x/%#x/%#x/%#x\n",
		   uart_rc, audio_rc, dma_busy, gate_saved[0], gate_saved[1], gate_saved[2], gate_saved[3]);
	seq_printf(m, "sources lines=%#x mask=%#x proxy=%#x counts=%#x sys_off_on=%u xo_off_on=%u qualified=%d/%d\n",
		   scp_lines, scp_mask, scp_vote, spm26, sys_pass, xo_pass, sys_qualified, xo_qualified);
	seq_printf(m, "cg %08x %08x %08x %08x\n", cg_sample[0], cg_sample[1], cg_sample[2], cg_sample[3]);
	seq_printf(m, "park_auto %d result=%d mask=%#x ticks=%u passes=%u\n",
		   !park_blocked, park_result, park_mask, park_ticks, park_passes);
	seq_printf(m, "mmpll %d\n", mm_check);
	seq_puts(m, "mux");
	for (i = 0; i < ARRAY_SIZE(mux_sample); i++)
		seq_printf(m, " %08x", mux_sample[i]);
	seq_putc(m, '\n');
	seq_printf(m, "mp_armed %d\nmp_spm %d %#x %u %u %#x\n",
		   test_armed, test_result, test_wake, test_ticks, test_26m, test_debug);
	seq_printf(m, "clock_clear %d\nclock_block %#x %#x %#x %#x %#x %#x pll=%#x\n",
		   clocks_clear, blockers[0], blockers[1], blockers[2],
		   blockers[3], blockers[4], blockers[5], pll_block);
	for (i = 0; i < mismatch; i++)
		seq_printf(m, "dram_diff %u %#x value=%#x delta=%#x\n",
			   banks[i], offsets[i], vals[i], differences[i]);
	seq_printf(m, "key_irq_ready %d\nhp_fault %d\n", bg_key_irq_ready(), hp_fault);
	seq_printf(m, "hotplug %d\ncore_off %u %d\n",
		   bg_hp_ready, bg_dead_count, bg_dead_ret);
	seq_printf(m, "probe_ok %d\nlive %d\n", preflight_ok, live);
	seq_printf(m, "cloned %d\nreplayed %d\nrestored %d\n", cloned, replayed, restored);
	seq_printf(m, "kick %#x\nipi_enter %d\nipi_leave %d\npsci_result %d\n",
		   kick_ret, ipi_enter, ipi_leave, psci_result);
	seq_printf(m, "debug %#x %#x\nflags %#x %#x\ncnt_ticks %u\n",
		   debug0, debug1, saved_flags, saved_flags1, delta_cnt);
	seq_printf(m, "requests %#x %#x %#x %#x %#x\n",
		   requests[0], requests[1], requests[2], requests[3], requests[4]);
	seq_printf(m, "dram_mt %u\ndram_mismatch %u\npll %#x\nirq_status %#x\nwdt_ms %u\nchecked %d\nactivated %d\n",
		   rate, mismatch, pll_state, irq_state, watchdog_ms, checked, activated);
	seq_printf(m, "fw %d\nwake_mask %#x\npsci %#x\navailable %d\n",
		   fw, wake_mask, param, available);
	seq_printf(m, "direct_returns %u\npending_irq %#x\nnear_alarm %u\n",
		   direct_returns, pending_irq, near_alarm);
	seq_printf(m, "ufs_ok %d\nlevel %u\nproven %u\nfault %d\ncontinuous %d\n",
		   ufs_ok, level, proven, fault, continuous);
	seq_printf(m, "pcm_req %#x\nlimit %u\noff26 %u\nalarm_arms %u\nalarm_wakes %u\n",
		   pcm_req, pcm_limit, off26, alarm_arms, alarm_wakes);
	seq_printf(m, "automatic %d\ncancellations %u\nfallbacks %u\nrecoveries %u\n",
		   automatic, cancellations, fallbacks, recovers);
	seq_printf(m, "passes %u\ndeep_ticks %llu\n", passes, deep_ticks);
	seq_printf(m, "attempted %d\nresult %d\nwake %#x\nticks %u\n",
		   READ_ONCE(attempted), READ_ONCE(result),
		   READ_ONCE(last_wake), READ_ONCE(last_ticks));
	return 0;
}

static int dp_open(struct inode *inode, struct file *file)
{
	return single_open(file, dp_show, NULL);
}

static const struct proc_ops trial_ops = {
	.proc_open = dp_open,
	.proc_read = seq_read,
	.proc_write = activate,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static void __iomem * __init sspm_bank(struct device_node *np, int index,
				       u32 address, u32 size)
{
	struct resource r;

	if (of_address_to_resource(np, index, &r) ||
	    r.start != address || resource_size(&r) != size ||
	    !request_mem_region(address, size, "begonia-sspm"))
		return NULL;
	return of_iomap(np, index);
}

void __init bg_spm_init(void)
{
	struct device_node *np;
	const char *version;
	bool valid;

	proc_create("begonia_spm", 0600, NULL, &trial_ops);
	np = of_find_node_by_path("/cpus/idle-states/suspend");
	valid = np && of_device_is_available(np) &&
		of_device_is_compatible(np, "arm,idle-state") &&
		!of_property_read_u32(np, "arm,psci-suspend-param", &param);
	of_node_put(np);
	if (!valid || param != 0x1010005 || !psci_ops.cpu_suspend ||
	    !psci_power_state_is_valid(param) || !IS_ENABLED(CONFIG_CPU_PM))
		return;
	np = of_find_node_by_path("/sleep@10006000");
	valid = np && of_device_is_available(np) &&
		of_device_is_compatible(np, "mediatek,sleep") &&
		!of_property_read_string(np, "spmfw_version", &version) &&
		!strcmp(version, "pcm_suspend_v02.05_20200507");
	if (valid)
		spm_irq = of_irq_get(np, 0);
	of_node_put(np);
	if (spm_irq <= 0)
		return;

	/* No firmware upload, boot-time mailbox sends or SPM writes. */
	fw = sip(SIP_FW_STATUS, 0, 0, 0, 0);
	if (fw != 1 && fw != 2)
		return;
	spm = bg_bank("/sleep@10006000", "mediatek,sleep", 0x10006000);
	rgu = bg_bank("/toprgu@10007000", "mediatek,toprgu", 0x10007000);
	if (!spm || !rgu)
		return;
	np = of_find_node_by_path("/sspm@10400000");
	if (np && of_device_is_available(np) && of_device_is_compatible(np, "mediatek,sspm")) {
		mbox = sspm_bank(np, 4, 0x10460000, 0x100);
		ctrl = sspm_bank(np, 5, 0x10461000, 8);
	}
	of_node_put(np);
	if (!mbox || !ctrl)
		return;
	bg_pm_stamp("boot", fw);
	checked = check_platform() && watchdog_ms >= 20000;
	if (checked) {
		bus_infra = bg_infra();
		apdma = bg_bank("/ap_dma@11000000", "mediatek,ap_dma", 0x11000000);
		uart1 = bg_bank("/serial@11003000", "mediatek,mt6577-uart", 0x11003000);
		ovl2 = bg_bank("/disp_ovl0_2l@14009000", "mediatek,disp_ovl0_2l", 0x14009000);
		mm_regs = bg_bank("/mmsys_config@14000000", "mediatek,mmsys_config", 0x14000000);
		mux_base = bg_top();
		fhctl = bg_bank("/fhctl@1000ce00", "mediatek,fhctl", 0x1000ce00);
		apmixed = bg_bank("/apmixed@1000c000", "mediatek,apmixed", 0x1000c000);
		mem_sleep_default = PM_SUSPEND_TO_IDLE;
		suspend_set_ops(&dp_ops);
	}
	pr_info("fw=%d DRAM=%u mismatches=%u wdt=%u ms checks=%d\n",
		fw, rate, mismatch, watchdog_ms, checked);
}
