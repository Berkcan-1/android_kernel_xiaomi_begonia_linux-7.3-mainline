// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 AFE + MT6359 Codec + NXP TFA9874 SmartPA Audio Driver for Begonia (Linux 7.3)
 *
 * Brings up:
 *   1. MT6359 PMIC Audio Codec via regmap bridge over begonia-pwrap (HPL/HPR, RCV, LOL, UL).
 *   2. MT6785 AFE (0x11210000, GIC SPI 184): SPM SYS_AUDIO MTCMOS, INFRA/TOP/APLL1 clocks,
 *      MTKAIF & I2S3 GPIO pinmux, DL1/DL2/DL3 DMA engines + IRQ0/1/2, ADDA_DL & I2S3 outputs.
 *   3. NXP TFA9874 SmartPA on I2C6 (0x11005000, addr 0x34) for the main bottom speaker.
 *   4. ALSA SoC card "mt6785-mt6359" matching Android's audio.primary.mt6785.so HAL.
 */
#define pr_fmt(fmt) "begonia-audio: " fmt

#include <linux/begonia-io.h>
#include "begonia-sleep.h"
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* Hardware physical bases */
#define BG_TOPCKGEN_BASE		0x10000000UL
#define BG_INFRACFG_BASE		0x10001000UL
#define BG_GPIO_BASE			0x10005000UL
#define BG_SPM_BASE			0x10006000UL
#define BG_APMIXED_BASE			0x1000c000UL
#define BG_I2C6_BASE			0x11005000UL
#define BG_AFE_BASE			0x11210000UL

/* SPM SYS_AUDIO MTCMOS */
#define SPM_POWERON_CONFIG_EN		0x0000
#define SPM_PROJECT_CODE_EN		0x0b160001U
#define SPM_PWR_STATUS			0x0160
#define SPM_PWR_STATUS_2ND		0x0164
#define SPM_AUDIO_PWR_CON		0x031c
#define AUDIO_PWR_STA_MASK		BIT(24)
#define PWR_RST_B			BIT(0)
#define PWR_ISO				BIT(1)
#define PWR_ON				BIT(2)
#define PWR_ON_2ND			BIT(3)
#define PWR_CLK_DIS			BIT(4)

/* INFRACFG_AO */
#define INFRA1_CG_CLR			0x008c
#define INFRA2_CG_CLR			0x00a8
#define INFRA3_CG_CLR			0x00c4
#define INFRA_TOPAXI_PROTECTEN_CLR	0x02a4

/* TOPCKGEN */
#define CLK_CFG_UPDATE			0x0004
#define CLK_CFG_UPDATE1			0x0008
#define CK_CFG_6			0x0080
#define CK_CFG_6_SET			0x0084
#define CK_CFG_6_CLR			0x0088
#define CK_CFG_10_CLR			0x00c8
#define CK_CFG_11_CLR			0x00d8
#define CK_CFG_13			0x00f0
#define CK_CFG_13_SET			0x00f4
#define CK_CFG_13_CLR			0x00f8

/* APMIXEDSYS APLL1 (22.5792M) & APLL2 (24.576M) */
#define APLL1_CON0			0x02c0
#define APLL1_PWR_CON0			0x02d0
#define APLL2_CON0			0x02d4
#define APLL2_PWR_CON0			0x02e4

/* MT6785 AFE registers (0x11210000) */
#define AUDIO_TOP_CON0			0x0000
#define AUDIO_TOP_CON1			0x0004
#define AUDIO_TOP_CON3			0x000c
#define AFE_DAC_CON0			0x0010
#define AFE_CONN0			0x0020
#define AFE_CONN1			0x0024
#define AFE_CONN3			0x002c
#define AFE_CONN4			0x0030
#define AFE_I2S_CON3			0x0040
#define AFE_CONN_24BIT			0x0048
#define AFE_DL1_CON0			0x004c
#define AFE_DL1_BASE_MSB		0x0050
#define AFE_DL1_BASE			0x0054
#define AFE_DL1_CUR_MSB			0x0058
#define AFE_DL1_CUR			0x005c
#define AFE_DL1_END_MSB			0x0060
#define AFE_DL1_END			0x0064
#define AFE_DL2_CON0			0x0068
#define AFE_DL2_BASE_MSB		0x006c
#define AFE_DL2_BASE			0x0070
#define AFE_DL2_CUR_MSB			0x0074
#define AFE_DL2_CUR			0x0078
#define AFE_DL2_END_MSB			0x007c
#define AFE_DL2_END			0x0080
#define AFE_DL3_CON0			0x0084
#define AFE_DL3_BASE_MSB		0x0088
#define AFE_DL3_BASE			0x008c
#define AFE_DL3_CUR_MSB			0x0090
#define AFE_DL3_CUR			0x0094
#define AFE_DL3_END_MSB			0x0098
#define AFE_DL3_END			0x009c
#define AFE_DL12_CON0			0x00e8
#define AFE_DL12_BASE_MSB		0x00ec
#define AFE_DL12_BASE			0x00f0
#define AFE_DL12_CUR_MSB		0x00f4
#define AFE_DL12_CUR			0x00f8
#define AFE_DL12_END_MSB		0x00fc
#define AFE_DL12_END			0x0100
#define AFE_ADDA_DL_SRC2_CON0		0x0108
#define AFE_ADDA_DL_SRC2_CON1		0x010c
#define AFE_ADDA_UL_DL_CON0		0x0124
#define AFE_ADDA_PREDIS_CON0		0x0260
#define AFE_ADDA_PREDIS_CON1		0x0264
#define AFE_IRQ_MCU_CON1		0x02e4
#define AFE_IRQ_MCU_CNT0		0x0300
#define AFE_IRQ_MCU_CON0		0x03a0
#define AFE_IRQ_MCU_STATUS		0x03a4
#define AFE_IRQ_MCU_CLR			0x03a8
#define AFE_IRQ_MCU_CNT1		0x03ac
#define AFE_IRQ_MCU_CNT2		0x03b0
#define AFE_IRQ_MCU_EN			0x03b4
#define AFE_IRQ_MCU_CNT3		0x03e4
#define AFE_APLL1_TUNER_CFG		0x03f0
#define AFE_APLL2_TUNER_CFG		0x03f4
#define AFE_MEMIF_CON0			0x08cc
#define AFE_CONN_24BIT_1		0x0994
#define AFE_HD_ENGEN_ENABLE		0x0dd0
#define AFE_ADDA_MTKAIF_CFG0		0x0e00
#define AFE_AUD_PAD_TOP			0x0e40

/* Interconnection input bits */
#define I_DL1_CH1			5
#define I_DL1_CH2			6
#define I_DL2_CH1			7
#define I_DL2_CH2			8
#define I_DL12_CH1			19
#define I_DL12_CH2			20
#define I_DL3_CH1			23
#define I_DL3_CH2			24

enum bg_dai_id {
	BG_DAI_DL1 = 0,
	BG_DAI_DL2,
	BG_DAI_DL3,
	BG_DAI_DL12,
	BG_DAI_UL1,
	BG_DAI_NUM,
};

struct bg_dl_regs {
	u32 con0, base, base_msb, cur, end, end_msb;
	u32 dac_bit;
	u32 ch1_bit, ch2_bit;
	u32 irq_bit;
	u32 irq_cnt_reg;
	u32 irq_mode_sft;
};

#define BG_DL_COUNT			4

static const struct bg_dl_regs bg_dl_map[BG_DL_COUNT] = {
	[BG_DAI_DL1] = {
		.con0 = AFE_DL1_CON0, .base = AFE_DL1_BASE, .base_msb = AFE_DL1_BASE_MSB,
		.cur = AFE_DL1_CUR, .end = AFE_DL1_END, .end_msb = AFE_DL1_END_MSB,
		.dac_bit = 4, .ch1_bit = I_DL1_CH1, .ch2_bit = I_DL1_CH2,
		.irq_bit = 0, .irq_cnt_reg = AFE_IRQ_MCU_CNT0, .irq_mode_sft = 0,
	},
	[BG_DAI_DL2] = {
		.con0 = AFE_DL2_CON0, .base = AFE_DL2_BASE, .base_msb = AFE_DL2_BASE_MSB,
		.cur = AFE_DL2_CUR, .end = AFE_DL2_END, .end_msb = AFE_DL2_END_MSB,
		.dac_bit = 5, .ch1_bit = I_DL2_CH1, .ch2_bit = I_DL2_CH2,
		.irq_bit = 1, .irq_cnt_reg = AFE_IRQ_MCU_CNT1, .irq_mode_sft = 4,
	},
	[BG_DAI_DL3] = {
		.con0 = AFE_DL3_CON0, .base = AFE_DL3_BASE, .base_msb = AFE_DL3_BASE_MSB,
		.cur = AFE_DL3_CUR, .end = AFE_DL3_END, .end_msb = AFE_DL3_END_MSB,
		.dac_bit = 6, .ch1_bit = I_DL3_CH1, .ch2_bit = I_DL3_CH2,
		.irq_bit = 2, .irq_cnt_reg = AFE_IRQ_MCU_CNT2, .irq_mode_sft = 8,
	},
	[BG_DAI_DL12] = {
		.con0 = AFE_DL12_CON0, .base = AFE_DL12_BASE, .base_msb = AFE_DL12_BASE_MSB,
		.cur = AFE_DL12_CUR, .end = AFE_DL12_END, .end_msb = AFE_DL12_END_MSB,
		.dac_bit = 15, .ch1_bit = I_DL12_CH1, .ch2_bit = I_DL12_CH2,
		.irq_bit = 3, .irq_cnt_reg = AFE_IRQ_MCU_CNT3, .irq_mode_sft = 12,
	},
};

struct bg_audio_priv {
	struct device *dev;
	void __iomem *afe;
	void __iomem *spm;
	void __iomem *infra;
	void __iomem *top;
	void __iomem *apmixed;
	void __iomem *gpio;
	void __iomem *i2c6;
	int irq;
	spinlock_t lock;
	struct mutex i2c_lock;
	struct snd_pcm_substream *substreams[BG_DL_COUNT];
	struct delayed_work tfa_work;
	int active_dls;
	bool tfa_present;
	bool tfa_on;
	int spk_amp_sw;
	int spk_class_sw;
};

static struct bg_audio_priv *g_aud;

/* Called with secondary CPUs and IRQs stopped. Restore the exact AFE
 * state only after both INFRA clocks have been verified back on. */
int bg_audio_park(bool enter)
{
	static u32 dac, i2s;
	static bool parked;
	struct bg_audio_priv *a = g_aud;
	u32 v;

	if (!enter && !parked)
		return 0;
	if (!a || READ_ONCE(a->active_dls) || delayed_work_pending(&a->tfa_work))
		return -EBUSY;
	if (enter) {
		if (parked || (readl(a->top + CK_CFG_6) & 0x830000) != BIT(16))
			return -EBUSY;
		dac = readl(a->afe + AFE_DAC_CON0);
		i2s = readl(a->afe + AFE_I2S_CON3);
		if (dac & ~1U || i2s == U32_MAX || readl(a->afe + AFE_IRQ_MCU_CON0))
			return -EBUSY;
		parked = true;
		writel(i2s & ~1U, a->afe + AFE_I2S_CON3);
		writel(dac & ~1U, a->afe + AFE_DAC_CON0);
		udelay(25);
		if (readl(a->afe + AFE_DAC_CON0) || (readl(a->afe + AFE_I2S_CON3) & 1))
			return -EIO;
	}
	/* Suzaku aud_intbus_mux_sel(): 26M on entry, mainpll_d2_d4 on exit. */
	writel(GENMASK(17, 16), a->top + CK_CFG_6_CLR);
	if (!enter)
		writel(BIT(16), a->top + CK_CFG_6_SET);
	writel(BIT(26), a->top + CLK_CFG_UPDATE);
	if (readl_poll_timeout_atomic(a->top + CK_CFG_6, v,
			(v & 0x830000) == (enter ? 0 : BIT(16)), 1, 100))
		return -EIO;
	if (!enter) {
		writel(dac, a->afe + AFE_DAC_CON0);
		writel(i2s, a->afe + AFE_I2S_CON3);
		parked = false;
		if (readl(a->afe + AFE_DAC_CON0) != dac || readl(a->afe + AFE_I2S_CON3) != i2s)
			return -EIO;
	}
	return 0;
}


/* ---- PMIC regmap bridge for upstream sound/soc/codecs/mt6359.c ---- */
static int bg_pmic_reg_read(void *ctx, unsigned int reg, unsigned int *val)
{
	int ret = bg_pmic_read((u16)reg);

	if (ret < 0)
		return ret;
	*val = (unsigned int)ret;
	return 0;
}

static int bg_pmic_reg_write(void *ctx, unsigned int reg, unsigned int val)
{
	return bg_pmic_update((u16)reg, 0xffff, (u16)val);
}

static const struct regmap_config bg_mt6359_regmap_cfg = {
	.name = "begonia-mt6359-aud",
	.reg_bits = 16,
	.val_bits = 16,
	.reg_stride = 2,
	.max_register = 0x2600,
	.reg_read = bg_pmic_reg_read,
	.reg_write = bg_pmic_reg_write,
	.fast_io = false,
};

/* ---- GPIO pinmux helper (MT6785 GPIO_MODE @ 0x10005300) ---- */
static void bg_gpio_set_mode(void __iomem *gpio, unsigned int pin, unsigned int mode)
{
	u32 reg = 0x300 + (pin / 8) * 0x10;
	u32 shift = (pin % 8) * 4;

	writel(0xfu << shift, gpio + reg + 8); /* CLR */
	if (mode)
		writel((mode & 0x7u) << shift, gpio + reg + 4); /* SET */
}

/* ---- Bare-metal MT6785 I2C6 helper for NXP TFA9874 (addr 0x34) ---- */
static int bg_tfa_i2c_read16(struct bg_audio_priv *aud, u8 reg, u16 *val)
{
	void __iomem *b = aud->i2c6;
	u16 status, hi, lo;

	if (!b)
		return -ENODEV;

	guard(mutex)(&aud->i2c_lock);
	writew(0xffff, b + 0x0c); /* clear INTR_STAT */
	writew(0, b + 0x08);      /* INTR_MASK = 0 */
	writew(0x28 | 0x12, b + 0x10); /* CONTROL: RS + DIR_CHANGE + ACKERR */
	writew(0x34 << 1, b + 0x04);
	writew(1, b + 0x38);      /* FIFO_ADDR_CLR */
	writew(1, b + 0x14);      /* TRANSFER_LEN = 1 (reg) */
	writew(2, b + 0x44);      /* TRANSFER_LEN_AUX = 2 (16-bit read) */
	writew(2, b + 0x18);      /* TRANSAC_LEN = 2 */
	writew(reg, b + 0x00);
	writew(1, b + 0x24);      /* START */
	if (readw_poll_timeout(b + 0x0c, status,
			       status && !(readw(b + 0x24) & 1), 10, 3000)) {
		writew(1, b + 0x50); /* SOFTRESET */
		return -ETIMEDOUT;
	}
	writew(status, b + 0x0c);
	if (status != 1)
		return -EIO;
	hi = readw(b + 0x00) & 0xff;
	lo = readw(b + 0x00) & 0xff;
	*val = (hi << 8) | lo;
	return 0;
}

static int bg_tfa_i2c_write16(struct bg_audio_priv *aud, u8 reg, u16 val)
{
	void __iomem *b = aud->i2c6;
	u16 status;

	if (!b)
		return -ENODEV;

	guard(mutex)(&aud->i2c_lock);
	writew(0xffff, b + 0x0c);
	writew(0, b + 0x08);
	writew(0x28, b + 0x10);
	writew(0x34 << 1, b + 0x04);
	writew(1, b + 0x38);
	writew(3, b + 0x14);      /* TRANSFER_LEN = 3 (reg + hi + lo) */
	writew(0, b + 0x44);
	writew(1, b + 0x18);      /* TRANSAC_LEN = 1 */
	writew(reg, b + 0x00);
	writew((val >> 8) & 0xff, b + 0x00);
	writew(val & 0xff, b + 0x00);
	writew(1, b + 0x24);
	if (readw_poll_timeout(b + 0x0c, status,
			       status && !(readw(b + 0x24) & 1), 10, 3000)) {
		writew(1, b + 0x50);
		return -ETIMEDOUT;
	}
	writew(status, b + 0x0c);
	return status == 1 ? 0 : -EIO;
}

static void bg_tfa_set_bf(struct bg_audio_priv *aud, u16 bf, u16 val)
{
	u8 reg = (bf >> 8) & 0xff;
	u8 pos = (bf >> 4) & 0xf;
	u8 len = (bf & 0xf) + 1;
	u16 mask = (u16)(((1u << len) - 1u) << pos);
	u16 cur = 0;

	if (!bg_tfa_i2c_read16(aud, reg, &cur))
		bg_tfa_i2c_write16(aud, reg, (cur & ~mask) | ((val << pos) & mask));
}

static void bg_tfa9874_probe_hw(struct bg_audio_priv *aud)
{
	/* Exact factory Begonia TFA9874 bitfields extracted from /vendor/firmware/tfa98xx.cnt */
	static const struct { u16 bf; u16 val; } cnt_bf[] = {
		{ 0x20c3, 0x0002 }, { 0x2144, 0x001f }, { 0x2224, 0x0017 }, { 0x2103, 0x0001 },
		{ 0x2330, 0x0001 }, { 0x2340, 0x0001 }, { 0x26c3, 0x0001 }, { 0x2703, 0x0000 },
		{ 0x6802, 0x0002 }, { 0x2603, 0x0000 }, { 0x2643, 0x0001 }, { 0x2310, 0x0000 },
		{ 0x6163, 0x0004 }, { 0x6123, 0x000f }, { 0x6831, 0x0001 }, { 0x6851, 0x0002 },
		{ 0x0255, 0x0016 }, { 0x5257, 0x00be }, { 0x64e1, 0x0002 }, { 0x5350, 0x0001 },
		{ 0x5690, 0x0000 }, { 0x6f02, 0x0005 }, { 0x6f72, 0x0001 }, { 0x7071, 0x0003 },
		{ 0x7430, 0x0001 }, { 0x7494, 0x0008 }, { 0x75f0, 0x0001 }, { 0x74f0, 0x0000 },
		{ 0x8001, 0x0000 }, { 0x8305, 0x0019 }, { 0x8364, 0x001e }, { 0x8453, 0x0004 },
		{ 0x5150, 0x0000 }, { 0x5844, 0x0001 }, { 0x6f50, 0x0001 }, { 0x8510, 0x0001 },
		{ 0x8530, 0x0000 }, { 0x8540, 0x0000 }, { 0x8801, 0x0002 }, { 0x8440, 0x0000 },
		{ 0xc4d0, 0x0000 }, { 0xb050, 0x0000 }, { 0x7033, 0x000c }, { 0x7444, 0x000a },
		{ 0x7534, 0x0006 }, { 0x7584, 0x0010 }, { 0x7635, 0x001e }, { 0x7695, 0x003f },
		/* Speaker profile (48kHz, DCA=1, DCDC active) */
		{ 0x0040, 0x0001 }, { 0x7090, 0x0001 }, { 0x64e1, 0x0002 }, { 0x62e1, 0x0000 },
		{ 0x0203, 0x0008 },
	};
	u16 rev = 0, v = 0;
	int i;

	/* Ensure I2C6 timing is initialized if LK left it zero */
	if (readw(aud->i2c6 + 0x20) == 0) {
		writew(0x1020, aud->i2c6 + 0x20);
		writew(0x1020, aud->i2c6 + 0x2c);
	}
	/* Clear any stale INTR_STAT */
	writew(0xffff, aud->i2c6 + 0x0c);

	if (bg_tfa_i2c_read16(aud, 0x03, &rev)) {
		pr_info("TFA9874 not responding on I2C6 (0x34); MT6359 path still active\n");
		return;
	}
	pr_info("TFA9874 detected on I2C6 rev=0x%04x\n", rev);
	if ((rev & 0xff) != 0x74)
		return;

	aud->tfa_present = true;

	/* Soft reset + unlock key 1 & 2 (exact tfa98xx.cnt + tfa9874_specific) */
	bg_tfa_i2c_write16(aud, 0x00, 0x0002);
	usleep_range(2000, 3000);
	bg_tfa_i2c_write16(aud, 0x0f, 0x5a6b);
	if (!bg_tfa_i2c_read16(aud, 0xfb, &v))
		bg_tfa_i2c_write16(aud, 0xa0, v ^ 0x005a);
	bg_tfa_i2c_write16(aud, 0xa1, 0x005a);
	bg_tfa_i2c_write16(aud, 0x02, 0x22a8);
	bg_tfa_i2c_write16(aud, 0x51, 0x0020);
	bg_tfa_i2c_write16(aud, 0x52, 0x57dc);
	bg_tfa_i2c_write16(aud, 0x58, 0x16a4);
	bg_tfa_i2c_write16(aud, 0x61, 0x0110);
	bg_tfa_i2c_write16(aud, 0x66, 0x0701);
	bg_tfa_i2c_write16(aud, 0x6f, 0x00a3);

	/* Apply all factory Begonia tfa98xx.cnt bitfields preserving POR defaults */
	for (i = 0; i < ARRAY_SIZE(cnt_bf); i++)
		bg_tfa_set_bf(aud, cnt_bf[i].bf, cnt_bf[i].val);

	/* MANSCONF=1 so TFA9874 is configured and ready */
	bg_tfa_set_bf(aud, 0x0120, 1);
}

static void bg_tfa9874_set_power(struct bg_audio_priv *aud, bool on)
{
	u16 st0 = 0, st1 = 0, st3 = 0, sys0 = 0;

	if (!aud->tfa_present || aud->tfa_on == on)
		return;
	aud->tfa_on = on;
	if (on) {
		/* Ensure MANSCONF=1, then PWDN=0, AMPE=1, DCA=1 */
		bg_tfa_set_bf(aud, 0x0120, 1);
		if (!bg_tfa_i2c_read16(aud, 0x00, &sys0))
			bg_tfa_i2c_write16(aud, 0x00,
					   (sys0 & ~BIT(0)) | BIT(3) | BIT(4));
		else
			bg_tfa_i2c_write16(aud, 0x00, 0x0018);
		usleep_range(3000, 4000);
		bg_tfa_i2c_read16(aud, 0x10, &st0);
		bg_tfa_i2c_read16(aud, 0x11, &st1);
		bg_tfa_i2c_read16(aud, 0x13, &st3);
		pr_info("TFA9874 ON: sys0=0x%04x st0=0x%04x st1=0x%04x st3=0x%04x dac=0x%08x i2s3=0x%08x conn0=0x%08x conn1=0x%08x dl3=%08x/%08x\n",
			sys0, st0, st1, st3,
			readl(aud->afe + AFE_DAC_CON0),
			readl(aud->afe + AFE_I2S_CON3),
			readl(aud->afe + AFE_CONN0),
			readl(aud->afe + AFE_CONN1),
			readl(aud->afe + AFE_DL3_BASE),
			readl(aud->afe + AFE_DL3_CUR));
	} else {
		if (!bg_tfa_i2c_read16(aud, 0x00, &sys0))
			bg_tfa_i2c_write16(aud, 0x00, (sys0 & ~BIT(3)) | BIT(0));
		else
			bg_tfa_i2c_write16(aud, 0x00, 0x0001);
	}
}

/* ---- MT6785 Audio Power, Clocks & Pinmux ---- */
static int bg_afe_power_init(struct bg_audio_priv *aud)
{
	u32 v;
	int ret;

	/* 1. Unlock SPM & power on SYS_AUDIO MTCMOS */
	writel(SPM_PROJECT_CODE_EN, aud->spm + SPM_POWERON_CONFIG_EN);
	writel(readl(aud->spm + SPM_AUDIO_PWR_CON) | PWR_ON,
	       aud->spm + SPM_AUDIO_PWR_CON);
	writel(readl(aud->spm + SPM_AUDIO_PWR_CON) | PWR_ON_2ND,
	       aud->spm + SPM_AUDIO_PWR_CON);
	ret = readl_poll_timeout_atomic(aud->spm + SPM_PWR_STATUS, v,
					(v & AUDIO_PWR_STA_MASK) == AUDIO_PWR_STA_MASK,
					5, 5000);
	if (ret) {
		pr_err("SYS_AUDIO PWR_STATUS timeout (%#x)\n", v);
		return ret;
	}
	writel(readl(aud->spm + SPM_AUDIO_PWR_CON) & ~PWR_CLK_DIS,
	       aud->spm + SPM_AUDIO_PWR_CON);
	writel(readl(aud->spm + SPM_AUDIO_PWR_CON) & ~PWR_ISO,
	       aud->spm + SPM_AUDIO_PWR_CON);
	writel(readl(aud->spm + SPM_AUDIO_PWR_CON) | PWR_RST_B,
	       aud->spm + SPM_AUDIO_PWR_CON);
	writel(readl(aud->spm + SPM_AUDIO_PWR_CON) & ~BIT(8),
	       aud->spm + SPM_AUDIO_PWR_CON);
	ret = readl_poll_timeout_atomic(aud->spm + SPM_AUDIO_PWR_CON, v,
					!(v & BIT(12)), 5, 5000);
	if (ret) {
		pr_err("SYS_AUDIO SRAM ack timeout (%#x)\n", v);
		return ret;
	}
	writel(BIT(31), aud->infra + INFRA_TOPAXI_PROTECTEN_CLR);

	/* 2. Ungate INFRACFG_AO audio clocks + I2C6 */
	writel(BIT(25), aud->infra + INFRA1_CG_CLR); /* infra_audio */
	writel(BIT(4), aud->infra + INFRA2_CG_CLR);  /* audio_26m_bclk */
	writel(BIT(6), aud->infra + INFRA3_CG_CLR);  /* infra_i2c6 */

	/* 3. Enable APLL1 (44.1k family) & APLL2 (48k family = 196.608 MHz) */
	if (!(readl(aud->apmixed + APLL1_CON0) & BIT(0))) {
		writel(readl(aud->apmixed + APLL1_PWR_CON0) | BIT(0),
		       aud->apmixed + APLL1_PWR_CON0);
		udelay(5);
		writel(readl(aud->apmixed + APLL1_PWR_CON0) & ~BIT(1),
		       aud->apmixed + APLL1_PWR_CON0);
		udelay(5);
		writel(readl(aud->apmixed + APLL1_CON0) | BIT(0),
		       aud->apmixed + APLL1_CON0);
		udelay(30);
	}
	if (!(readl(aud->apmixed + APLL2_CON0) & BIT(0))) {
		writel(readl(aud->apmixed + APLL2_PWR_CON0) | BIT(0),
		       aud->apmixed + APLL2_PWR_CON0);
		udelay(5);
		writel(readl(aud->apmixed + APLL2_PWR_CON0) & ~BIT(1),
		       aud->apmixed + APLL2_PWR_CON0);
		udelay(5);
		writel(readl(aud->apmixed + APLL2_CON0) | BIT(0),
		       aud->apmixed + APLL2_CON0);
		udelay(30);
	}

	/* 4. Configure & ungate TOPCKGEN audio muxes (exact Suzaku mt6785_afe_enable_clock):
	 *    - audio_sel (CK_CFG_6[9:8]) = 0 (clk26m), ungate bit 15
	 *    - aud_intbus_sel (CK_CFG_6[17:16]) = 1 (mainpll_d2_d4), ungate bit 23
	 *    - audio_h_sel (CK_CFG_13[9:8]) = 2 (apll2_ck), ungate bit 15
	 *    - APLL12_DIV3 (0x320/0x324): select APLL2 (bit 11) for 48kHz, div=16 -> 12.288MHz
	 */
	writel((3U << 8) | BIT(15) | (3U << 16) | BIT(23), aud->top + CK_CFG_6_CLR);
	writel(1U << 16, aud->top + CK_CFG_6_SET);
	writel(BIT(25) | BIT(26), aud->top + CLK_CFG_UPDATE);

	writel(BIT(15) | BIT(23), aud->top + CK_CFG_10_CLR);
	writel(BIT(15) | BIT(23), aud->top + CK_CFG_11_CLR);
	writel((3U << 8) | BIT(15), aud->top + CK_CFG_13_CLR);
	writel(2U << 8, aud->top + CK_CFG_13_SET);
	writel(BIT(10) | BIT(11) | BIT(14) | BIT(15) | BIT(22),
	       aud->top + CLK_CFG_UPDATE1);

	writel((readl(aud->top + 0x324) & 0x00ffffffU) | (15U << 24),
	       aud->top + 0x324);
	/* Bit 11 = i2s3_m_ck_sel -> 1 (APLL2 48kHz); Bit 5 = apll12_div3_pdn -> 0 (enable) */
	writel((readl(aud->top + 0x320) | BIT(11)) & ~BIT(5),
	       aud->top + 0x320);

	/* 5. Pinmux MTKAIF (GPIO189..192 -> mode 1) & I2S3 (GPIO67,68,71 -> mode 1) */
	bg_gpio_set_mode(aud->gpio, 189, 1);
	bg_gpio_set_mode(aud->gpio, 190, 1);
	bg_gpio_set_mode(aud->gpio, 191, 1);
	bg_gpio_set_mode(aud->gpio, 192, 1);
	bg_gpio_set_mode(aud->gpio, 67, 1);
	bg_gpio_set_mode(aud->gpio, 68, 1);
	bg_gpio_set_mode(aud->gpio, 71, 1);

	/* 6. Clear AFE internal clock gates while preserving bit 14 (APB3_SEL)
	 *    and enabling bit 29 (AHB_IDLE_EN_EXT). Clearing APB3_SEL drops all
	 *    APB writes to AFE_CONN* interconnection registers!
	 */
	writel(BIT(29) | BIT(14), aud->afe + AUDIO_TOP_CON0);
	writel(0x0, aud->afe + AUDIO_TOP_CON1);
	writel(0x00000833, aud->afe + AFE_APLL1_TUNER_CFG);
	writel(0x00000835, aud->afe + AFE_APLL2_TUNER_CFG);
	writel(readl(aud->afe + AFE_HD_ENGEN_ENABLE) | BIT(0) | BIT(1),
	       aud->afe + AFE_HD_ENGEN_ENABLE);
	writel(0xffffffff, aud->afe + AFE_CONN_24BIT);
	writel(0xffffffff, aud->afe + AFE_CONN_24BIT_1);
	writel(readl(aud->afe + AFE_DAC_CON0) | BIT(0), aud->afe + AFE_DAC_CON0);
	return 0;
}

static u32 bg_afe_rate_code(unsigned int rate)
{
	switch (rate) {
	case 8000:  return 0;
	case 11025: return 1;
	case 12000: return 2;
	case 16000: return 4;
	case 22050: return 5;
	case 24000: return 6;
	case 32000: return 8;
	case 44100: return 9;
	case 48000: return 10;
	case 88200: return 11;
	case 96000: return 12;
	default:    return 10;
	}
}

static u32 bg_adda_rate_code(unsigned int rate)
{
	switch (rate) {
	case 8000:  return 0;
	case 11025: return 1;
	case 12000: return 2;
	case 16000: return 3;
	case 22050: return 4;
	case 24000: return 5;
	case 32000: return 6;
	case 44100: return 7;
	case 48000: return 8;
	default:    return 8;
	}
}

/* ---- AFE IRQ Handler ---- */
static irqreturn_t bg_afe_irq_handler(int irq, void *dev_id)
{
	struct bg_audio_priv *aud = dev_id;
	u32 status;
	int i;

	status = readl(aud->afe + AFE_IRQ_MCU_STATUS);
	if (!status)
		return IRQ_NONE;
	writel(status & 0x7fff, aud->afe + AFE_IRQ_MCU_CLR);

	for (i = 0; i < BG_DL_COUNT; i++) {
		if (status & BIT(bg_dl_map[i].irq_bit)) {
			struct snd_pcm_substream *ss;

			spin_lock(&aud->lock);
			ss = aud->substreams[i];
			spin_unlock(&aud->lock);
			if (ss)
				snd_pcm_period_elapsed(ss);
		}
	}
	return IRQ_HANDLED;
}

/* ---- ALSA PCM Operations ---- */
static const struct snd_pcm_hardware bg_pcm_hw = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_PAUSE |
		SNDRV_PCM_INFO_RESUME,
	.formats = SNDRV_PCM_FMTBIT_S16_LE |
		   SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_8000_96000,
	.rate_min = 8000,
	.rate_max = 96000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = 256 * 1024,
	.period_bytes_min = 256,
	.period_bytes_max = 64 * 1024,
	.periods_min = 2,
	.periods_max = 64,
};

static int bg_pcm_open(struct snd_soc_component *cmpnt,
		       struct snd_pcm_substream *ss)
{
	snd_soc_set_runtime_hwparams(ss, &bg_pcm_hw);
	return snd_pcm_hw_constraint_integer(ss->runtime,
					     SNDRV_PCM_HW_PARAM_PERIODS);
}

static int bg_pcm_hw_params(struct snd_soc_component *cmpnt,
			    struct snd_pcm_substream *ss,
			    struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(ss);
	int id = snd_soc_rtd_to_cpu(rtd, 0)->id;
	struct bg_audio_priv *aud = g_aud;
	dma_addr_t addr;
	size_t size;
	u32 con0, rate_code;

	if (id >= BG_DL_COUNT || ss->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	addr = ss->runtime->dma_addr;
	size = params_buffer_bytes(params);
	rate_code = bg_afe_rate_code(params_rate(params));

	/* Program DMA buffer addresses */
	writel(lower_32_bits(addr), aud->afe + bg_dl_map[id].base);
	writel(upper_32_bits(addr), aud->afe + bg_dl_map[id].base_msb);
	writel(lower_32_bits(addr + size - 1), aud->afe + bg_dl_map[id].end);
	writel(upper_32_bits(addr + size - 1), aud->afe + bg_dl_map[id].end_msb);

	/* Program DLx_CON0: rate, minlen=3, pbuf_size=3, normal_mode=1, mono, hd_mode/halign */
	con0 = (rate_code << 24) | (3u << 20) | (3u << 12) | BIT(5);
	if (params_channels(params) == 1)
		con0 |= BIT(8);
	if (params_width(params) == 32)
		con0 |= BIT(4) | BIT(0); /* 32-bit high-aligned (S32_LE) */
	else if (params_width(params) > 16)
		con0 |= BIT(0);
	writel(con0, aud->afe + bg_dl_map[id].con0);
	writel(0x0, aud->afe + AFE_MEMIF_CON0);

	/* Program IRQ counter (period frames) & rate */
	writel(params_period_size(params), aud->afe + bg_dl_map[id].irq_cnt_reg);
	{
		u32 m = readl(aud->afe + AFE_IRQ_MCU_CON1);
		u32 sft = bg_dl_map[id].irq_mode_sft;

		m = (m & ~(0xfu << sft)) | ((rate_code & 0xfu) << sft);
		writel(m, aud->afe + AFE_IRQ_MCU_CON1);
	}

	/* Ensure AFE_ON=1 before programming interconnection matrix */
	writel(readl(aud->afe + AFE_DAC_CON0) | BIT(0), aud->afe + AFE_DAC_CON0);

	/* Route DLx -> ADDA_DL (MT6359) and DLx -> I2S3 (TFA9874) */
	writel(readl(aud->afe + AFE_CONN3) | BIT(bg_dl_map[id].ch1_bit),
	       aud->afe + AFE_CONN3);
	writel(readl(aud->afe + AFE_CONN4) | BIT(bg_dl_map[id].ch2_bit),
	       aud->afe + AFE_CONN4);
	writel(readl(aud->afe + AFE_CONN0) | BIT(bg_dl_map[id].ch1_bit),
	       aud->afe + AFE_CONN0);
	writel(readl(aud->afe + AFE_CONN1) | BIT(bg_dl_map[id].ch2_bit),
	       aud->afe + AFE_CONN1);
	writel(0xffffffff, aud->afe + AFE_CONN_24BIT);
	writel(0xffffffff, aud->afe + AFE_CONN_24BIT_1);

	/* Configure ADDA DL SRC2 (MT6359 MTKAIF) */
	writel(0, aud->afe + AFE_ADDA_PREDIS_CON0);
	writel(0, aud->afe + AFE_ADDA_PREDIS_CON1);
	writel(0, aud->afe + AFE_ADDA_MTKAIF_CFG0);
	writel((bg_adda_rate_code(params_rate(params)) << 28) |
	       (3u << 24) | BIT(12) | BIT(11) | BIT(1) | BIT(0),
	       aud->afe + AFE_ADDA_DL_SRC2_CON0);
	writel(0xf74f0000U, aud->afe + AFE_ADDA_DL_SRC2_CON1);
	writel(readl(aud->afe + AFE_ADDA_UL_DL_CON0) | BIT(0),
	       aud->afe + AFE_ADDA_UL_DL_CON0);
	writel(readl(aud->afe + AFE_AUD_PAD_TOP) | BIT(0),
	       aud->afe + AFE_AUD_PAD_TOP);

	/* Configure I2S3 (exact Suzaku mt6785-dai-i2s.c: HD_EN + rate + FMT_I2S + WLEN_32BIT + EN) */
	writel(BIT(12) | (rate_code << 8) | BIT(3) | BIT(1) | BIT(0),
	       aud->afe + AFE_I2S_CON3);

	return 0;
}

static int bg_pcm_trigger(struct snd_soc_component *cmpnt,
			  struct snd_pcm_substream *ss, int cmd)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(ss);
	int id = snd_soc_rtd_to_cpu(rtd, 0)->id;
	struct bg_audio_priv *aud = g_aud;
	unsigned long flags;

	if (id >= BG_DL_COUNT || ss->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	spin_lock_irqsave(&aud->lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		aud->substreams[id] = ss;
		aud->active_dls |= BIT(id);
		writel(readl(aud->afe + AFE_IRQ_MCU_EN) | BIT(bg_dl_map[id].irq_bit),
		       aud->afe + AFE_IRQ_MCU_EN);
		writel(readl(aud->afe + AFE_IRQ_MCU_CON0) | BIT(bg_dl_map[id].irq_bit),
		       aud->afe + AFE_IRQ_MCU_CON0);
		writel(readl(aud->afe + AFE_DAC_CON0) | BIT(0) | BIT(bg_dl_map[id].dac_bit),
		       aud->afe + AFE_DAC_CON0);
		writel(readl(aud->afe + AFE_CONN0) | BIT(bg_dl_map[id].ch1_bit),
		       aud->afe + AFE_CONN0);
		writel(readl(aud->afe + AFE_CONN1) | BIT(bg_dl_map[id].ch2_bit),
		       aud->afe + AFE_CONN1);
		mod_delayed_work(system_wq, &aud->tfa_work, msecs_to_jiffies(10));
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		aud->substreams[id] = NULL;
		aud->active_dls &= ~BIT(id);
		writel(readl(aud->afe + AFE_DAC_CON0) & ~BIT(bg_dl_map[id].dac_bit),
		       aud->afe + AFE_DAC_CON0);
		writel(readl(aud->afe + AFE_CONN0) & ~BIT(bg_dl_map[id].ch1_bit),
		       aud->afe + AFE_CONN0);
		writel(readl(aud->afe + AFE_CONN1) & ~BIT(bg_dl_map[id].ch2_bit),
		       aud->afe + AFE_CONN1);
		writel(readl(aud->afe + AFE_CONN3) & ~BIT(bg_dl_map[id].ch1_bit),
		       aud->afe + AFE_CONN3);
		writel(readl(aud->afe + AFE_CONN4) & ~BIT(bg_dl_map[id].ch2_bit),
		       aud->afe + AFE_CONN4);
		writel(readl(aud->afe + AFE_IRQ_MCU_CON0) & ~BIT(bg_dl_map[id].irq_bit),
		       aud->afe + AFE_IRQ_MCU_CON0);
		writel(BIT(bg_dl_map[id].irq_bit), aud->afe + AFE_IRQ_MCU_CLR);
		break;
	default:
		spin_unlock_irqrestore(&aud->lock, flags);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&aud->lock, flags);
	return 0;
}

static snd_pcm_uframes_t bg_pcm_pointer(struct snd_soc_component *cmpnt,
					struct snd_pcm_substream *ss)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(ss);
	int id = snd_soc_rtd_to_cpu(rtd, 0)->id;
	struct bg_audio_priv *aud = g_aud;
	u32 base, cur;

	if (id >= BG_DL_COUNT || ss->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	base = lower_32_bits(ss->runtime->dma_addr);
	cur = readl(aud->afe + bg_dl_map[id].cur);
	if (cur < base)
		return 0;
	return bytes_to_frames(ss->runtime, cur - base);
}

static int bg_pcm_construct(struct snd_soc_component *cmpnt,
			    struct snd_soc_pcm_runtime *rtd)
{
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
				       cmpnt->dev, 64 * 1024, 256 * 1024);
	return 0;
}

static void bg_tfa_work_fn(struct work_struct *work)
{
	struct bg_audio_priv *aud = container_of(to_delayed_work(work),
						 struct bg_audio_priv, tfa_work);
	u16 st0 = 0, st1 = 0;

	/* Skip re-init if TFA9874 is already locked & unmuted (avoids click on concurrent DL) */
	if (aud->tfa_on && aud->tfa_present &&
	    !bg_tfa_i2c_read16(aud, 0x10, &st0) &&
	    !bg_tfa_i2c_read16(aud, 0x11, &st1) &&
	    (st0 & BIT(1)) && !(st0 & BIT(7)) && (st1 & BIT(15)))
		return;

	/* Re-apply power-on AFTER AFE_ON=1 so I2S3 BCK/LRCK is actively running */
	aud->tfa_on = false;
	bg_tfa9874_set_power(aud, true);
}

static int bg_pcm_prepare(struct snd_soc_component *cmpnt,
			  struct snd_pcm_substream *ss)
{
	return 0;
}

/* ---- Android HAL Mixer Controls ---- */
static int bg_spk_sw_get(struct snd_kcontrol *kctl, struct snd_ctl_elem_value *u)
{
	u->value.integer.value[0] = g_aud ? g_aud->spk_amp_sw : 0;
	return 0;
}

static int bg_spk_sw_put(struct snd_kcontrol *kctl, struct snd_ctl_elem_value *u)
{
	if (!g_aud)
		return 0;
	g_aud->spk_amp_sw = u->value.integer.value[0] ? 1 : 0;
	bg_tfa9874_set_power(g_aud, !!g_aud->spk_amp_sw);
	return 1;
}

static int bg_dummy_get(struct snd_kcontrol *kctl, struct snd_ctl_elem_value *u)
{
	u->value.integer.value[0] = 1;
	return 0;
}

static int bg_dummy_put(struct snd_kcontrol *kctl, struct snd_ctl_elem_value *u)
{
	return 0;
}

static const struct snd_kcontrol_new bg_afe_controls[] = {
	SOC_SINGLE_EXT("Ext_Speaker_Amp Switch", SND_SOC_NOPM, 0, 1, 0,
		       bg_spk_sw_get, bg_spk_sw_put),
	SOC_SINGLE_EXT("Ext_Speaker_Amp_Switch", SND_SOC_NOPM, 0, 1, 0,
		       bg_spk_sw_get, bg_spk_sw_put),
	SOC_SINGLE_EXT("ADDA_DL_CH1 DL1_CH1", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("ADDA_DL_CH2 DL1_CH2", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("ADDA_DL_CH1 DL2_CH1", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("ADDA_DL_CH2 DL2_CH2", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("ADDA_DL_CH1 DL3_CH1", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("ADDA_DL_CH2 DL3_CH2", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("I2S3_CH1 DL1_CH1", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("I2S3_CH2 DL1_CH2", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("I2S3_CH1 DL2_CH1", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("I2S3_CH2 DL2_CH2", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("I2S3_CH1 DL3_CH1", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
	SOC_SINGLE_EXT("I2S3_CH2 DL3_CH2", SND_SOC_NOPM, 0, 1, 0,
		       bg_dummy_get, bg_dummy_put),
};

static const struct snd_soc_component_driver bg_afe_component = {
	.name = "begonia-afe",
	.controls = bg_afe_controls,
	.num_controls = ARRAY_SIZE(bg_afe_controls),
	.open = bg_pcm_open,
	.hw_params = bg_pcm_hw_params,
	.prepare = bg_pcm_prepare,
	.trigger = bg_pcm_trigger,
	.pointer = bg_pcm_pointer,
	.pcm_new = bg_pcm_construct,
};

static struct snd_soc_dai_driver bg_afe_dais[] = {
	{
		.name = "DL1",
		.id = BG_DAI_DL1,
		.playback = {
			.stream_name = "Playback_1",
			.channels_min = 1, .channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_96000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
	{
		.name = "DL2",
		.id = BG_DAI_DL2,
		.playback = {
			.stream_name = "Playback_2",
			.channels_min = 1, .channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_96000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
	{
		.name = "DL3",
		.id = BG_DAI_DL3,
		.playback = {
			.stream_name = "Playback_3",
			.channels_min = 1, .channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_96000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
	{
		.name = "DL12",
		.id = BG_DAI_DL12,
		.playback = {
			.stream_name = "Playback_12",
			.channels_min = 1, .channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_96000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
	{
		.name = "UL1",
		.id = BG_DAI_UL1,
		.capture = {
			.stream_name = "Capture_1",
			.channels_min = 1, .channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
	},
};

/* ---- ALSA SoC Machine Card "mt6785-mt6359" ---- */
SND_SOC_DAILINK_DEFS(dl1,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_CODEC("mt6359-sound", "mt6359-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_PLATFORM("begonia-audio")));

SND_SOC_DAILINK_DEFS(dl12,
	DAILINK_COMP_ARRAY(COMP_CPU("DL12")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_PLATFORM("begonia-audio")));

SND_SOC_DAILINK_DEFS(dl2,
	DAILINK_COMP_ARRAY(COMP_CPU("DL2")),
	DAILINK_COMP_ARRAY(COMP_CODEC("mt6359-sound", "mt6359-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_PLATFORM("begonia-audio")));

SND_SOC_DAILINK_DEFS(dl3,
	DAILINK_COMP_ARRAY(COMP_CPU("DL3")),
	DAILINK_COMP_ARRAY(COMP_CODEC("mt6359-sound", "mt6359-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_PLATFORM("begonia-audio")));

SND_SOC_DAILINK_DEFS(ul1,
	DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
	DAILINK_COMP_ARRAY(COMP_CODEC("mt6359-sound", "mt6359-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_PLATFORM("begonia-audio")));

static struct snd_soc_dai_link bg_dai_links[] = {
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.playback_only = 1,
		SND_SOC_DAILINK_REG(dl1),
	},
	{
		.name = "Playback_12",
		.stream_name = "Playback_12",
		.playback_only = 1,
		SND_SOC_DAILINK_REG(dl12),
	},
	{
		.name = "Playback_2",
		.stream_name = "Playback_2",
		.playback_only = 1,
		SND_SOC_DAILINK_REG(dl2),
	},
	{
		.name = "Playback_3",
		.stream_name = "Playback_3",
		.playback_only = 1,
		SND_SOC_DAILINK_REG(dl3),
	},
	{
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.capture_only = 1,
		SND_SOC_DAILINK_REG(ul1),
	},
};

static struct snd_soc_card bg_snd_card = {
	.name = "mt6785-mt6359",
	.owner = THIS_MODULE,
	.dai_link = bg_dai_links,
	.num_links = ARRAY_SIZE(bg_dai_links),
};

static int bg_audio_proc_show(struct seq_file *m, void *v)
{
	struct bg_audio_priv *aud = g_aud;
	u16 r00 = 0, r01 = 0, r02 = 0, r10 = 0, r11 = 0, r13 = 0;
	u16 r20 = 0, r21 = 0, r22 = 0, r23 = 0, r52 = 0, r61 = 0, r68 = 0;

	if (!aud)
		return 0;
	seq_printf(m, "TOP_CON0=0x%08x TOP_CON1=0x%08x DAC_CON0=0x%08x\n",
		   readl(aud->afe + AUDIO_TOP_CON0),
		   readl(aud->afe + AUDIO_TOP_CON1),
		   readl(aud->afe + AFE_DAC_CON0));
	seq_printf(m, "CONN0=0x%08x CONN1=0x%08x CONN3=0x%08x CONN4=0x%08x CONN24=0x%08x\n",
		   readl(aud->afe + AFE_CONN0),
		   readl(aud->afe + AFE_CONN1),
		   readl(aud->afe + AFE_CONN3),
		   readl(aud->afe + AFE_CONN4),
		   readl(aud->afe + AFE_CONN_24BIT));
	seq_printf(m, "I2S_CON3=0x%08x DL3_CON0=0x%08x DL3_BASE=0x%08x DL3_CUR=0x%08x DL3_END=0x%08x\n",
		   readl(aud->afe + AFE_I2S_CON3),
		   readl(aud->afe + AFE_DL3_CON0),
		   readl(aud->afe + AFE_DL3_BASE),
		   readl(aud->afe + AFE_DL3_CUR),
		   readl(aud->afe + AFE_DL3_END));
	seq_printf(m, "SGEN_CON0=0x%08x SGEN_CON2=0x%08x CK_CFG6=0x%08x CK_CFG13=0x%08x AUDDIV0=0x%08x\n",
		   readl(aud->afe + 0x01f0),
		   readl(aud->afe + 0x01dc),
		   readl(aud->top + CK_CFG_6),
		   readl(aud->top + CK_CFG_13),
		   readl(aud->top + 0x320));
	if (aud->tfa_present) {
		bg_tfa_i2c_read16(aud, 0x00, &r00);
		bg_tfa_i2c_read16(aud, 0x01, &r01);
		bg_tfa_i2c_read16(aud, 0x02, &r02);
		bg_tfa_i2c_read16(aud, 0x10, &r10);
		bg_tfa_i2c_read16(aud, 0x11, &r11);
		bg_tfa_i2c_read16(aud, 0x13, &r13);
		bg_tfa_i2c_read16(aud, 0x20, &r20);
		bg_tfa_i2c_read16(aud, 0x21, &r21);
		bg_tfa_i2c_read16(aud, 0x22, &r22);
		bg_tfa_i2c_read16(aud, 0x23, &r23);
		bg_tfa_i2c_read16(aud, 0x52, &r52);
		bg_tfa_i2c_read16(aud, 0x61, &r61);
		bg_tfa_i2c_read16(aud, 0x68, &r68);
		seq_printf(m, "TFA: 00=%04x 01=%04x 02=%04x 10=%04x 11=%04x 13=%04x 20=%04x 21=%04x 22=%04x 23=%04x 52=%04x 61=%04x 68=%04x\n",
			   r00, r01, r02, r10, r11, r13, r20, r21, r22, r23, r52, r61, r68);
	}
	return 0;
}

static int bg_audio_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, bg_audio_proc_show, NULL);
}

static ssize_t bg_audio_proc_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	char buf[64];
	char cmd[16];
	u32 reg = 0, val = 0;

	if (!g_aud || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	if (sscanf(buf, "%15s %x %x", cmd, &reg, &val) == 3) {
		if (!strcmp(cmd, "afe") && reg < 0x1000)
			writel(val, g_aud->afe + reg);
		else if (!strcmp(cmd, "top") && reg < 0x1000)
			writel(val, g_aud->top + reg);
		else if (!strcmp(cmd, "tfa") && reg <= 0xff)
			bg_tfa_i2c_write16(g_aud, (u8)reg, (u16)val);
	}
	return count;
}

static const struct proc_ops bg_audio_proc_ops = {
	.proc_open = bg_audio_proc_open,
	.proc_read = seq_read,
	.proc_write = bg_audio_proc_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int bg_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bg_audio_priv *aud;
	struct mt6397_chip *chip;
	struct platform_device *codec_pdev;
	struct device_node *afe_np;
	int ret;

	aud = devm_kzalloc(dev, sizeof(*aud), GFP_KERNEL);
	if (!aud)
		return -ENOMEM;
	aud->dev = dev;
	spin_lock_init(&aud->lock);
	mutex_init(&aud->i2c_lock);
	INIT_DELAYED_WORK(&aud->tfa_work, bg_tfa_work_fn);

	dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));

	aud->afe = devm_ioremap(dev, BG_AFE_BASE, 0x2000);
	aud->spm = devm_ioremap(dev, BG_SPM_BASE, 0x1000);
	aud->infra = devm_ioremap(dev, BG_INFRACFG_BASE, 0x1000);
	aud->top = devm_ioremap(dev, BG_TOPCKGEN_BASE, 0x1000);
	aud->apmixed = devm_ioremap(dev, BG_APMIXED_BASE, 0x1000);
	aud->gpio = devm_ioremap(dev, BG_GPIO_BASE, 0x1000);
	aud->i2c6 = devm_ioremap(dev, BG_I2C6_BASE, 0x1000);
	if (!aud->afe || !aud->spm || !aud->infra || !aud->top ||
	    !aud->apmixed || !aud->gpio || !aud->i2c6)
		return -ENOMEM;

	ret = bg_afe_power_init(aud);
	if (ret)
		return ret;

	/* Request AFE IRQ from DT node /mt6785-afe-pcm@11210000 */
	afe_np = of_find_node_by_path("/mt6785-afe-pcm@11210000");
	if (afe_np) {
		aud->irq = of_irq_get(afe_np, 0);
		of_node_put(afe_np);
	}
	if (aud->irq > 0) {
		ret = devm_request_irq(dev, aud->irq, bg_afe_irq_handler,
				       IRQF_SHARED, "begonia-afe", aud);
		if (ret)
			pr_warn("AFE IRQ %d request failed (%d)\n", aud->irq, ret);
	} else {
		pr_warn("AFE IRQ not found in DT (%d)\n", aud->irq);
	}

	/* Probe TFA9874 SmartPA on I2C6 */
	bg_tfa9874_probe_hw(aud);

	g_aud = aud;

	/* Spawn upstream MT6359 codec child using regmap over begonia-pwrap */
	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = dev;
	chip->regmap = devm_regmap_init(dev, NULL, NULL, &bg_mt6359_regmap_cfg);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);
	platform_set_drvdata(pdev, chip);

	codec_pdev = platform_device_alloc("mt6359-sound", PLATFORM_DEVID_NONE);
	if (!codec_pdev)
		return -ENOMEM;
	codec_pdev->dev.parent = dev;
	ret = platform_device_add(codec_pdev);
	if (ret) {
		platform_device_put(codec_pdev);
		return ret;
	}

	ret = devm_snd_soc_register_component(dev, &bg_afe_component,
					      bg_afe_dais, ARRAY_SIZE(bg_afe_dais));
	if (ret) {
		pr_err("AFE component register failed (%d)\n", ret);
		return ret;
	}

	bg_snd_card.dev = dev;
	ret = devm_snd_soc_register_card(dev, &bg_snd_card);
	if (ret) {
		pr_err("ALSA card register failed (%d)\n", ret);
		return ret;
	}

	proc_create("begonia_audio", 0600, NULL, &bg_audio_proc_ops);
	pr_info("registered ALSA card 'mt6785-mt6359' (irq=%d, tfa9874=%d)\n",
		aud->irq, aud->tfa_present);
	return 0;
}

static struct platform_driver bg_audio_driver = {
	.probe = bg_audio_probe,
	.driver = {
		.name = "begonia-audio",
	},
};

static int __init bg_audio_init(void)
{
	struct platform_device *pdev;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	ret = platform_driver_register(&bg_audio_driver);
	if (ret)
		return ret;

	pdev = platform_device_register_simple("begonia-audio",
					       PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&bg_audio_driver);
		return PTR_ERR(pdev);
	}
	return 0;
}
late_initcall(bg_audio_init);
