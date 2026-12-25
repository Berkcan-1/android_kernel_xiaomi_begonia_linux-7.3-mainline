// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 Begonia Camera Hardware Glue for Linux 7.3:
 *   - Bare-metal I2C2 (0x11009000), I2C4 (0x11011000), I2C7 (0x1101a000)
 *   - Bare-metal camera_hw GPIO (RST/PDN/AVDD/DVDD/MIPI_SWITCH), MCLK pinmux,
 *     and MT6359 VCAMIO LDO (SW_OP_EN)
 *   - Bare-metal TOPCKGEN CAMTG0..4 (24 MHz MCLK) + seninf_clk + DFS stubs
 */
#define pr_fmt(fmt) "begonia-cam: " fmt

#include <linux/begonia-io.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>

#include "imgsensor_common.h"
#include "imgsensor_cfg_table.h"
#include "imgsensor_hw.h"
#include "imgsensor_i2c.h"
#include "seninf_clk.h"
#include "inc/cam_qos.h"
#include "smi_public.h"
#include "ion_drv.h"

extern int bg_pmic_read(u16 addr);
extern int bg_pmic_update(u16 addr, u16 mask, u16 val);

/* MT6359 VCAMIO LDO (1.8V DOVDD for all 5 cameras) */
#define MT6359_LDO_VCAMIO_CON0		0x1c4aU
#define MT6359_LDO_VCAMIO_MON		0x1c4cU
#define MT6359_LDO_VCAMIO_OP_EN_SET	0x1c50U
#define MT6359_LDO_VCAMIO_OP_EN_CLR	0x1c52U

/* MT6785 I2C V2 controller registers (from i2c-mtk.h I2C_REGS_OFFSET_V2) */
#define I2C_DATA_PORT			0x0000
#define I2C_SLAVE_ADDR			0x0004
#define I2C_INTR_MASK			0x0008
#define I2C_INTR_STAT			0x000c
#define I2C_CONTROL			0x0010
#define I2C_TRANSFER_LEN		0x0014
#define I2C_TRANSAC_LEN			0x0018
#define I2C_DELAY_LEN			0x001c
#define I2C_TIMING			0x0020
#define I2C_START			0x0024
#define I2C_EXT_CONF			0x0028
#define I2C_LTIMING			0x002c
#define I2C_HS				0x0030
#define I2C_IO_CONFIG			0x0034
#define I2C_FIFO_ADDR_CLR		0x0038
#define I2C_TRANSFER_LEN_AUX		0x0044
#define I2C_CLOCK_DIV			0x0048
#define I2C_SOFTRESET			0x0050

#define I2C_CTRL_RS			BIT(1)
#define I2C_CTRL_DIR_CHANGE		BIT(4)
#define I2C_CTRL_ACKERR_DET_EN		BIT(5)
#define I2C_CTRL_CLK_EXT_EN		BIT(3)

#define I2C_STAT_TRANSAC_COMP		BIT(0)
#define I2C_STAT_ACKERR			BIT(1)
#define I2C_STAT_HS_NACKERR		BIT(2)

/* TOPCKGEN CAMTG0..4 mux registers */
#define TOP_CLK_CFG_UPDATE		0x004
#define TOP_CLK_CFG_UPDATE1		0x008
#define TOP_CK_CFG_4			0x060
#define TOP_CK_CFG_4_SET		0x064
#define TOP_CK_CFG_4_CLR		0x068
#define TOP_CK_CFG_13			0x0f0
#define TOP_CK_CFG_13_SET		0x0f4
#define TOP_CK_CFG_13_CLR		0x0f8

static void __iomem *g_cam_gpio;
static void __iomem *g_cam_top;
static void __iomem *g_cam_infra;
static void __iomem *g_cam_i2c[3]; /* 0=I2C2, 1=I2C4, 2=I2C7 */
static struct mutex g_cam_i2c_lock[3];
static DEFINE_MUTEX(g_cam_vcamio_lock);
static int g_cam_vcamio_ref;
static struct wakeup_source *g_cam_ws;

#undef __pm_stay_awake
#undef __pm_relax

void bg_cam_pm_stay_awake(void)
{
	if (!g_cam_ws)
		g_cam_ws = wakeup_source_register(NULL, "begonia_cam");
	if (g_cam_ws)
		__pm_stay_awake(g_cam_ws);
}
EXPORT_SYMBOL(bg_cam_pm_stay_awake);

void bg_cam_pm_relax(void)
{
	if (g_cam_ws)
		__pm_relax(g_cam_ws);
}
EXPORT_SYMBOL(bg_cam_pm_relax);

static void bg_cam_gpio_mode(unsigned int pin, u32 func);

static void bg_cam_ensure_io(void)
{
	static bool inited;
	static const phys_addr_t i2c_phys[3] = {
		0x11009000UL, /* IMGSENSOR_I2C_DEV_0 -> I2C2 (MAIN) */
		0x11011000UL, /* IMGSENSOR_I2C_DEV_1 -> I2C4 (SUB, SUB2) */
		0x1101a000UL, /* IMGSENSOR_I2C_DEV_2 -> I2C7 (MAIN2, MAIN3) */
	};
	int i;

	if (inited)
		return;
	g_cam_gpio = bg_gpio();
	g_cam_top = bg_top();
	g_cam_infra = bg_infra();
	if (g_cam_infra) {
		/* Ungate I2C2 (INFRA0 bit 13), I2C4 (INFRA2 bit 7),
		 * I2C2_ARBITER/IMM (INFRA2 bits 23/24), I2C7 (INFRA3 bit 22)
		 */
		writel(BIT(13), g_cam_infra + 0x84);
		writel(BIT(7) | BIT(23) | BIT(24), g_cam_infra + 0xa8);
		writel(BIT(22), g_cam_infra + 0xc4);
	}
	for (i = 0; i < 3; i++) {
		void __iomem *raw = ioremap(i2c_phys[i], 0x1000);

		mutex_init(&g_cam_i2c_lock[i]);
		/* MT6785 I2C2/4/7 are multi-channel: AP channel is at ch_offset=0x100 */
		g_cam_i2c[i] = raw ? (raw + 0x100) : NULL;
	}
	/* Set SCL/SDA pinmux (FUNC=1) for I2C2 (112/113), I2C4 (110/111), I2C7 (198/199) */
	bg_cam_gpio_mode(112, 1);
	bg_cam_gpio_mode(113, 1);
	bg_cam_gpio_mode(110, 1);
	bg_cam_gpio_mode(111, 1);
	bg_cam_gpio_mode(198, 1);
	bg_cam_gpio_mode(199, 1);
	inited = true;
}

/* ---- Bare-metal MT6785 GPIO helpers ---- */
static void bg_cam_gpio_mode(unsigned int pin, u32 func)
{
	u32 ofs = 0x300 + (pin / 8) * 0x10;
	u32 shift = (pin % 8) * 4;
	u32 v;

	if (!g_cam_gpio)
		return;
	v = readl(g_cam_gpio + ofs);
	v &= ~(0xfU << shift);
	v |= (func & 0xfU) << shift;
	writel(v, g_cam_gpio + ofs);
}

static void bg_cam_gpio_out(unsigned int pin, int val)
{
	u32 bank = (pin / 32) * 0x10;
	u32 bit = BIT(pin % 32);

	if (!g_cam_gpio)
		return;
	bg_cam_gpio_mode(pin, 0);
	writel(bit, g_cam_gpio + 0x004 + bank); /* DIR_SET = output */
	writel(bit, g_cam_gpio + (val ? 0x104 : 0x108) + bank); /* DOUT_SET/CLR */
}

/* ---- Bare-metal MT6785 I2C2/I2C4/I2C7 engine ---- */
static int bg_i2c_xfer_one(int bus, u8 addr7, const u8 *wbuf, u16 wlen,
			   u8 *rbuf, u16 rlen, int speed)
{
	void __iomem *base;
	u32 stat, i;
	int ret = 0;

	bg_cam_ensure_io();
	if (bus < 0 || bus >= 3 || !g_cam_i2c[bus])
		return -ENODEV;
	base = g_cam_i2c[bus];

	mutex_lock(&g_cam_i2c_lock[bus]);

	writew(0, base + I2C_INTR_MASK);
	writew(0x01ff, base + I2C_INTR_STAT);
	/* Multi-channel FIFO clear: I2C_FIFO_ADDR_CLR_MCH (0x4) | I2C_FIFO_ADDR_CLR (0x1) */
	writew(0x0005, base + I2C_FIFO_ADDR_CLR);
	writew(0x0003, base + I2C_IO_CONFIG); /* Open-drain */
	/* DT clock-div = 5 -> ((5-1)<<8)|(5-1) = 0x0404; 24.96MHz / (2*4*8) = 390 kHz */
	writew(0x0404, base + I2C_CLOCK_DIV);
	writew(0x0307, base + I2C_TIMING);
	writew(0x0307, base + I2C_LTIMING);
	writew(0x0000, base + I2C_HS);
	writew(0x1800, base + I2C_EXT_CONF);
	writew(0x000a, base + I2C_DELAY_LEN);

	if (wlen > 0 && rlen > 0) {
		/* Combined Write-then-Read: RS | CLK_EXT | DIR_CHANGE | ACKERR | LEN_CHANGE */
		if (wlen > 8 || rlen > 8) {
			ret = -EINVAL;
			goto out;
		}
		writew((addr7 << 1) | 0, base + I2C_SLAVE_ADDR);
		writew(0x007a, base + I2C_CONTROL);
		writew(wlen, base + I2C_TRANSFER_LEN);
		writew(rlen, base + I2C_TRANSFER_LEN_AUX);
		writew(2, base + I2C_TRANSAC_LEN);
		for (i = 0; i < wlen; i++)
			writeb(wbuf[i], base + I2C_DATA_PORT);
		wmb();
		writew(1, base + I2C_START);
		ret = readl_poll_timeout_atomic(base + I2C_INTR_STAT, stat,
						stat & 0x01ff, 5, 25000);
		writew(stat, base + I2C_INTR_STAT);
		if (ret || !(stat & 0x01) || (stat & 0x01ee)) {
			static int err_log;
			if (err_log++ < 8)
				pr_info("i2c[%d] wrrd addr=%#x ret=%d stat=%#x\n",
					bus, addr7, ret, stat);
			ret = -ENXIO;
			goto out;
		}
		for (i = 0; i < rlen; i++)
			rbuf[i] = readb(base + I2C_DATA_PORT);
		{
			static int ok_log;
			if (ok_log++ < 8)
				pr_info("i2c[%d] wrrd OK addr=%#x r[0]=%#x\n",
					bus, addr7, rbuf[0]);
		}
	} else if (wlen > 0) {
		/* Pure Write */
		if (wlen > 8) {
			ret = -EINVAL;
			goto out;
		}
		writew((addr7 << 1) | 0, base + I2C_SLAVE_ADDR);
		writew(0x0028, base + I2C_CONTROL);
		writew(wlen, base + I2C_TRANSFER_LEN);
		writew(1, base + I2C_TRANSAC_LEN);
		for (i = 0; i < wlen; i++)
			writeb(wbuf[i], base + I2C_DATA_PORT);
		wmb();
		writew(1, base + I2C_START);
		ret = readl_poll_timeout_atomic(base + I2C_INTR_STAT, stat,
						stat & 0x01ff, 5, 25000);
		writew(stat, base + I2C_INTR_STAT);
		if (ret || !(stat & 0x01) || (stat & 0x01ee))
			ret = -ENXIO;
	} else if (rlen > 0) {
		/* Pure Read */
		if (rlen > 8) {
			ret = -EINVAL;
			goto out;
		}
		writew((addr7 << 1) | 1, base + I2C_SLAVE_ADDR);
		writew(0x0028, base + I2C_CONTROL);
		writew(rlen, base + I2C_TRANSFER_LEN);
		writew(1, base + I2C_TRANSAC_LEN);
		wmb();
		writew(1, base + I2C_START);
		ret = readl_poll_timeout_atomic(base + I2C_INTR_STAT, stat,
						stat & 0x01ff, 5, 25000);
		writew(stat, base + I2C_INTR_STAT);
		if (ret || !(stat & 0x01) || (stat & 0x01ee)) {
			static int err_log;
			if (err_log++ < 8)
				pr_info("i2c[%d] wrrd addr=%#x ret=%d stat=%#x\n",
					bus, addr7, ret, stat);
			ret = -ENXIO;
			goto out;
		}
		for (i = 0; i < rlen; i++)
			rbuf[i] = readb(base + I2C_DATA_PORT);
		{
			static int ok_log;
			if (ok_log++ < 8)
				pr_info("i2c[%d] wrrd OK addr=%#x r[0]=%#x\n",
					bus, addr7, rbuf[0]);
		}
	}
out:
	mutex_unlock(&g_cam_i2c_lock[bus]);
	return ret;
}

int bg_cam_i2c_read(int bus, u8 addr7, const u8 *wbuf, u16 wlen, u8 *rbuf, u16 rlen)
{
	return bg_i2c_xfer_one(bus, addr7, wbuf, wlen, rbuf, rlen, 400);
}
EXPORT_SYMBOL(bg_cam_i2c_read);

/* ---- imgsensor_i2c.h implementation ---- */
struct IMGSENSOR_I2C gi2c;
static struct IMGSENSOR_I2C_CFG *g_legacy_i2c_cfg;
static struct i2c_adapter g_dummy_adap[IMGSENSOR_I2C_DEV_MAX_NUM];
static struct i2c_client g_dummy_client[IMGSENSOR_I2C_DEV_MAX_NUM];

enum IMGSENSOR_RETURN imgsensor_i2c_create(void)
{
	int i;

	bg_cam_ensure_io();
	for (i = 0; i < IMGSENSOR_I2C_DEV_MAX_NUM; i++) {
		g_dummy_adap[i].nr = (i < 3) ? i : 0;
		g_dummy_client[i].adapter = &g_dummy_adap[i];
		gi2c.inst[i].pi2c_client = &g_dummy_client[i];
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_i2c_delete(void)
{
	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_i2c_init(struct IMGSENSOR_I2C_CFG *pi2c_cfg,
					 enum IMGSENSOR_I2C_DEV device)
{
	if (!pi2c_cfg || device >= IMGSENSOR_I2C_DEV_MAX_NUM)
		return IMGSENSOR_RETURN_ERROR;
	mutex_init(&pi2c_cfg->i2c_mutex);
	pi2c_cfg->pinst = &gi2c.inst[device];
	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_i2c_buffer_mode(int enable)
{
	return IMGSENSOR_RETURN_SUCCESS;
}

static int cfg_to_bus(struct IMGSENSOR_I2C_CFG *pi2c_cfg)
{
	if (!pi2c_cfg || !pi2c_cfg->pinst || !pi2c_cfg->pinst->pi2c_client ||
	    !pi2c_cfg->pinst->pi2c_client->adapter)
		return 0;
	return pi2c_cfg->pinst->pi2c_client->adapter->nr;
}

enum IMGSENSOR_RETURN imgsensor_i2c_read(struct IMGSENSOR_I2C_CFG *pi2c_cfg,
					 u8 *pwrite_data, u16 write_length,
					 u8 *pread_data, u16 read_length,
					 u16 id, int speed)
{
	int bus = cfg_to_bus(pi2c_cfg);
	u8 addr7 = (id >> 1) & 0x7f;
	int ret;

	if (read_length <= 8) {
		ret = bg_i2c_xfer_one(bus, addr7, pwrite_data, write_length,
				      pread_data, read_length, speed);
		return ret ? IMGSENSOR_RETURN_ERROR : IMGSENSOR_RETURN_SUCCESS;
	}
	/* Multi-chunk sequential read if > 8 bytes */
	ret = bg_i2c_xfer_one(bus, addr7, pwrite_data, write_length, NULL, 0, speed);
	if (ret)
		return IMGSENSOR_RETURN_ERROR;
	while (read_length > 0) {
		u16 chunk = min_t(u16, read_length, 8);

		ret = bg_i2c_xfer_one(bus, addr7, NULL, 0, pread_data, chunk, speed);
		if (ret)
			return IMGSENSOR_RETURN_ERROR;
		pread_data += chunk;
		read_length -= chunk;
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_i2c_write(struct IMGSENSOR_I2C_CFG *pi2c_cfg,
					  u8 *pwrite_data, u16 write_length,
					  u16 write_per_cycle, u16 id, int speed)
{
	int bus = cfg_to_bus(pi2c_cfg);
	u8 addr7 = (id >> 1) & 0x7f;
	u16 step = write_per_cycle ? write_per_cycle : write_length;
	u16 pos = 0;

	if (step == 0 || step > 8)
		step = min_t(u16, write_length, 8);

	while (pos < write_length) {
		u16 chunk = min_t(u16, step, write_length - pos);
		int ret = bg_i2c_xfer_one(bus, addr7, pwrite_data + pos,
					  chunk, NULL, 0, speed);
		if (ret)
			return IMGSENSOR_RETURN_ERROR;
		pos += chunk;
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

void imgsensor_i2c_filter_msg(struct IMGSENSOR_I2C_CFG *pi2c_cfg, bool en)
{
	if (pi2c_cfg && pi2c_cfg->pinst)
		pi2c_cfg->pinst->status.filter_msg = en;
}

void imgsensor_i2c_set_device(struct IMGSENSOR_I2C_CFG *pi2c_cfg)
{
	g_legacy_i2c_cfg = pi2c_cfg;
}

struct IMGSENSOR_I2C_CFG *imgsensor_i2c_get_device(void)
{
	return g_legacy_i2c_cfg;
}

/* ---- Bare-metal camera_hw GPIO / Regulator / MCLK devices ---- */
struct bg_cam_pins {
	u16 rst;
	u16 pdn;
	u16 avdd;
	u16 dvdd;
	u16 mclk_gpio;
};

/* Exact Begonia MT6785 pins from cust_mt6785_camera.dtsi */
static const struct bg_cam_pins g_cam_pins[5] = {
	[0] = { .rst = 118, .pdn =  93, .avdd = 114, .dvdd = 114, .mclk_gpio = 116 }, /* MAIN  */
	[1] = { .rst = 124, .pdn = 122, .avdd = 123, .dvdd = 122, .mclk_gpio = 120 }, /* SUB   */
	[2] = { .rst = 125, .pdn = 123, .avdd = 123, .dvdd = 123, .mclk_gpio = 121 }, /* MAIN2 */
	[3] = { .rst = 119, .pdn = 115, .avdd = 195, .dvdd = 195, .mclk_gpio = 117 }, /* SUB2  */
	[4] = { .rst = 197, .pdn = 115, .avdd = 195, .dvdd = 195, .mclk_gpio = 196 }, /* MAIN3 */
};

static enum IMGSENSOR_RETURN bg_hw_noop_init(void *inst, struct IMGSENSOR_HW_DEVICE_COMMON *c)
{
	bg_cam_ensure_io();
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN bg_hw_noop_release(void *inst)
{
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN bg_gpio_set(void *inst, enum IMGSENSOR_SENSOR_IDX idx,
					 enum IMGSENSOR_HW_PIN pin,
					 enum IMGSENSOR_HW_PIN_STATE state)
{
	int high = (state != IMGSENSOR_HW_PIN_STATE_LEVEL_0);
	const struct bg_cam_pins *p;

	bg_cam_ensure_io();
	if (idx < 0 || idx >= 5)
		return IMGSENSOR_RETURN_SUCCESS;
	p = &g_cam_pins[idx];

	switch (pin) {
	case IMGSENSOR_HW_PIN_RST:
		bg_cam_gpio_out(p->rst, high);
		break;
	case IMGSENSOR_HW_PIN_PDN:
		bg_cam_gpio_out(p->pdn, high);
		break;
	case IMGSENSOR_HW_PIN_AVDD:
		bg_cam_gpio_out(p->avdd, high);
		break;
	case IMGSENSOR_HW_PIN_DVDD:
		bg_cam_gpio_out(p->dvdd, high);
		break;
#ifdef MIPI_SWITCH
	case IMGSENSOR_HW_PIN_MIPI_SWITCH_SEL:
		bg_cam_gpio_out(94, high);
		break;
	case IMGSENSOR_HW_PIN_MIPI_SWITCH_EN:
		break;
#endif
	default:
		break;
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN bg_reg_set(void *inst, enum IMGSENSOR_SENSOR_IDX idx,
					enum IMGSENSOR_HW_PIN pin,
					enum IMGSENSOR_HW_PIN_STATE state)
{
	int on = (state != IMGSENSOR_HW_PIN_STATE_LEVEL_0);

	if (pin != IMGSENSOR_HW_PIN_DOVDD)
		return IMGSENSOR_RETURN_SUCCESS;

	mutex_lock(&g_cam_vcamio_lock);
	if (on) {
		if (g_cam_vcamio_ref == 0) {
			/* Enable MT6359 VCAMIO 1.8V in SW mode (BIT 15 = SW_OP_EN) */
			bg_pmic_update(MT6359_LDO_VCAMIO_OP_EN_SET, 0xffffU, BIT(15));
			bg_pmic_update(MT6359_LDO_VCAMIO_OP_EN_CLR, 0xffffU, BIT(0));
			bg_pmic_update(MT6359_LDO_VCAMIO_CON0, BIT(0) | BIT(1), BIT(0));
			udelay(300);
			pr_info_once("VCAMIO ON: con0=%#x mon=%#x\n",
				     bg_pmic_read(MT6359_LDO_VCAMIO_CON0),
				     bg_pmic_read(MT6359_LDO_VCAMIO_MON));
		}
		g_cam_vcamio_ref++;
	} else {
		if (g_cam_vcamio_ref > 0 && --g_cam_vcamio_ref == 0)
			bg_pmic_update(MT6359_LDO_VCAMIO_CON0, BIT(0), 0);
	}
	mutex_unlock(&g_cam_vcamio_lock);
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN bg_mclk_set(void *inst, enum IMGSENSOR_SENSOR_IDX idx,
					 enum IMGSENSOR_HW_PIN pin,
					 enum IMGSENSOR_HW_PIN_STATE state)
{
	int on = (state != IMGSENSOR_HW_PIN_STATE_LEVEL_0);

	bg_cam_ensure_io();
	if (idx < 0 || idx >= 5)
		return IMGSENSOR_RETURN_SUCCESS;
	/* All 5 CMMCLK pins use FUNC=1 when active, FUNC=0 (GPIO) when off */
	bg_cam_gpio_mode(g_cam_pins[idx].mclk_gpio, on ? 1 : 0);
	return IMGSENSOR_RETURN_SUCCESS;
}

static struct IMGSENSOR_HW_DEVICE g_hw_gpio = {
	.id = IMGSENSOR_HW_ID_GPIO,
	.init = bg_hw_noop_init,
	.set = bg_gpio_set,
	.release = bg_hw_noop_release,
};

static struct IMGSENSOR_HW_DEVICE g_hw_reg = {
	.id = IMGSENSOR_HW_ID_REGULATOR,
	.init = bg_hw_noop_init,
	.set = bg_reg_set,
	.release = bg_hw_noop_release,
};

static struct IMGSENSOR_HW_DEVICE g_hw_mclk = {
	.id = IMGSENSOR_HW_ID_MCLK,
	.init = bg_hw_noop_init,
	.set = bg_mclk_set,
	.release = bg_hw_noop_release,
};

enum IMGSENSOR_RETURN imgsensor_hw_gpio_open(struct IMGSENSOR_HW_DEVICE **pdevice)
{
	*pdevice = &g_hw_gpio;
	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_hw_regulator_open(struct IMGSENSOR_HW_DEVICE **pdevice)
{
	*pdevice = &g_hw_reg;
	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_hw_mclk_open(struct IMGSENSOR_HW_DEVICE **pdevice)
{
	*pdevice = &g_hw_mclk;
	return IMGSENSOR_RETURN_SUCCESS;
}

/* ---- Bare-metal TOPCKGEN CAMTG0..4 (MCLK) + seninf_clk ---- */
static void bg_camtg_set(unsigned int tg, unsigned int freq_mhz, bool enable)
{
	u32 parent = 1; /* univpll_192m_d8 = 24 MHz */
	u32 reg_set, reg_clr, shift, pdn_bit, upd_reg, upd_bit;

	bg_cam_ensure_io();
	if (!g_cam_top || tg >= 5)
		return;

	switch (freq_mhz) {
	case 6:  parent = 7; break;
	case 12: parent = 6; break;
	case 13: parent = 5; break;
	case 24: parent = 1; break;
	case 26: parent = 0; break;
	case 48: parent = 3; break;
	case 52: parent = 2; break;
	default: parent = 1; break;
	}

	if (tg < 4) {
		reg_set = TOP_CK_CFG_4_SET;
		reg_clr = TOP_CK_CFG_4_CLR;
		shift = tg * 8;
		pdn_bit = BIT(shift + 7);
		upd_reg = TOP_CLK_CFG_UPDATE;
		upd_bit = BIT(16 + tg);
	} else {
		reg_set = TOP_CK_CFG_13_SET;
		reg_clr = TOP_CK_CFG_13_CLR;
		shift = 24;
		pdn_bit = BIT(31);
		upd_reg = TOP_CLK_CFG_UPDATE1;
		upd_bit = BIT(24);
	}

	if (enable) {
		writel((0x7U << shift) | pdn_bit, g_cam_top + reg_clr);
		writel((parent & 0x7U) << shift, g_cam_top + reg_set);
	} else {
		writel(pdn_bit, g_cam_top + reg_set);
	}
	writel(upd_bit, g_cam_top + upd_reg);
}

enum SENINF_RETURN seninf_clk_init(struct SENINF_CLK *pclk)
{
	bg_cam_ensure_io();
	return SENINF_RETURN_SUCCESS;
}

void seninf_clk_open(struct SENINF_CLK *pclk)
{
	bg_cam_ensure_io();
}

void seninf_clk_release(struct SENINF_CLK *pclk)
{
	int i;

	for (i = 0; i < 5; i++)
		bg_camtg_set(i, 24, false);
}

int seninf_clk_set(struct SENINF_CLK *pclk, struct ACDK_SENSOR_MCLK_STRUCT *pmclk)
{
	if (!pmclk)
		return -EINVAL;
	bg_camtg_set(pmclk->TG, pmclk->freq ? pmclk->freq : 24, pmclk->on != 0);
	return 0;
}

unsigned int seninf_clk_get_meter(struct SENINF_CLK *pclk, unsigned int clk)
{
	return 24000;
}

int imgsensor_dfs_ctrl(enum DFS_OPTION option, void *pbuff)
{
	if (option == DFS_SUPPORTED_ISP_CLOCKS && pbuff) {
		struct IMAGESENSOR_GET_SUPPORTED_ISP_CLK *p = pbuff;

		p->clklevelcnt = 1;
		p->clklevel[0] = 546000000;
	} else if (option == DFS_CUR_ISP_CLOCK && pbuff) {
		*(unsigned int *)pbuff = 546000000;
	}
	return 0;
}

/* ---- Phase 2: Bare-metal SPM CAM/ISP MTCMOS + SMI LARB + ISP QoS ---- */
struct ion_device *g_ion_device;
EXPORT_SYMBOL(g_ion_device);

static DEFINE_MUTEX(g_cam_mtcmos_lock);
static int g_cam_mtcmos_ref;

static void bg_spm_power_domain(void __iomem *spm, u32 pwr_con, u32 sta_mask,
				u32 sram_pdn, u32 sram_ack, int enable)
{
	u32 v;

	writel(0x0b160001U, spm + 0x0000);
	if (enable) {
		if ((readl(spm + 0x0160) & sta_mask) && (readl(spm + 0x0164) & sta_mask))
			return;
		writel(readl(spm + pwr_con) | BIT(2), spm + pwr_con); /* PWR_ON */
		writel(readl(spm + pwr_con) | BIT(3), spm + pwr_con); /* PWR_ON_2ND */
		readl_poll_timeout_atomic(spm + 0x0160, v, (v & sta_mask) == sta_mask, 10, 50000);
		writel(readl(spm + pwr_con) & ~BIT(4), spm + pwr_con); /* PWR_CLK_DIS=0 */
		writel(readl(spm + pwr_con) & ~BIT(1), spm + pwr_con); /* PWR_ISO=0 */
		writel(readl(spm + pwr_con) | BIT(0), spm + pwr_con);  /* PWR_RST_B=1 */
		writel(readl(spm + pwr_con) & ~sram_pdn, spm + pwr_con);
		readl_poll_timeout_atomic(spm + pwr_con, v, !(v & sram_ack), 10, 50000);
	}
}

int bg_smi_larb_enable(u32 larb_id, const char *user)
{
	void __iomem *top, *spm, *infra, *smi, *camsys, *imgsys;

	mutex_lock(&g_cam_mtcmos_lock);
	if (g_cam_mtcmos_ref++ == 0) {
		/* Ungate TOPCKGEN IMG/CAM/SENINF/CAMTM clocks BEFORE touching
		 * ISP/CAM/DIP registers so AXI transactions never stall!
		 */
		top = bg_top();
		if (top) {
			/* Match stock 4.14 live camera muxes exactly:
			 * CK_CFG_0 (0x20): mm_sel -> 3 (mmpll_d5_d2, 315MHz)
			 * CK_CFG_1 (0x30): img_sel -> 5, ipe_sel -> 5, cam_sel -> 6 (all mmpll_d5_d2, 315MHz)
			 * CK_CFG_9 (0xb0): seninf/1/2_sel -> 3 (univpll_d2_d2, 312MHz)
			 */
			writel(0x00000007U | BIT(7), top + 0x0028);
			writel(3U, top + 0x0024);
			writel(0x0f000707U | BIT(7) | BIT(15) | BIT(31), top + 0x0038);
			writel((6U << 24) | (5U << 8) | 5U, top + 0x0034);
			/* CK_CFG_12_CLR (0xe8): camtm_sel (BIT 31) */
			writel(BIT(31), top + 0x00e8);
			writel(BIT(1) | BIT(4) | BIT(5) | BIT(7) | BIT(20), top + 0x0004);
			/* CK_CFG_9 (0xb0): seninf/seninf1/seninf2 -> 3 (univpll_d2_d2 312MHz) */
			writel((3U << 8) | (3U << 16) | (3U << 24) |
			       BIT(15) | BIT(23) | BIT(31), top + 0x00b8);
			writel((3U << 8) | (3U << 16) | (3U << 24), top + 0x00b4);
			writel(BIT(6) | BIT(7) | BIT(8), top + 0x0008);
			udelay(10);
			pr_info("TOPCKGEN CK_CFG_0=%#x CK_CFG_1=%#x CK_CFG_9=%#x\n",
				readl(top + 0x0020), readl(top + 0x0030), readl(top + 0x00b0));
		}
		spm = bg_bank("/sleep@10006000", "mediatek,sleep", 0x10006000);
		if (spm) {
			/* Power ON ISP (0x308, BIT 5) & CAM (0x324, BIT 25) */
			bg_spm_power_domain(spm, 0x0308, BIT(5), BIT(8), BIT(12), 1);
			bg_spm_power_domain(spm, 0x0324, BIT(25), 0x3 << 8, 0x3 << 12, 1);
			iounmap(spm);
		}
		/* Release MT6785 ISP & CAM bus protect (clk-mt6785-pg.c) */
		infra = bg_infra();
		if (infra) {
			/* INFRA_TOPAXI_PROTECTEN_CLR (0x2a4): CAM step2_0 (BIT 28) */
			writel(BIT(28), infra + 0x02a4);
			/* INFRA_TOPAXI_PROTECTEN_MM_CLR (0x2d8): ISP + CAM masks */
			writel(BIT(3) | BIT(4) | BIT(5) | BIT(8) | BIT(9) |
			       BIT(10) | BIT(11) | BIT(13), infra + 0x02d8);
		}
		smi = ioremap(0x14019000UL, 0x1000);
		if (smi) {
			u32 l1_before = readl(smi + 0x0100);
			u32 bus_sel = readl(smi + 0x0220);

			/* SMI_COMMON_SMI_CLAMP_CLR (0x3c8): ISP BIT(4) + CAM BIT(6)|BIT(7) */
			writel(BIT(4) | BIT(6) | BIT(7), smi + 0x03c8);
			/* MT6785 stock smi_comm_conf_pair (smi/mt6785/smi_conf.h) */
			writel(0x0000000bU, smi + 0x0100); /* SMI_L1LEN */
			{
				int k;

				for (k = 0; k < 8; k++)
					writel(0U, smi + 0x0104 + k * 4); /* SMI_L1ARB(0..7) */
			}
			writel(0x0e100e10U, smi + 0x0234); /* SMI_M4U_TH */
			writel(0x0506090aU, smi + 0x0238); /* SMI_FIFO_TH1 */
			writel(0x0506090aU, smi + 0x023c); /* SMI_FIFO_TH2 */
			writel(0x000004f1U, smi + 0x0300); /* SMI_DCM */
			writel(0x00000001U, smi + 0x0444); /* SMI_DUMMY */
			pr_info("SMI_COMMON L1LEN=%#x->%#x BUS_SEL=%#x CLAMP=%#x\n",
				l1_before, readl(smi + 0x0100), bus_sel,
				readl(smi + 0x03c0));
			iounmap(smi);
		}
		/* Ungate CAMSYS clocks (0x1a000008 CG_CLR) */
		camsys = ioremap(0x1a000000UL, 0x1000);
		if (camsys) {
			writel(0xffffffffU, camsys + 0x0008);
			iounmap(camsys);
		}
		/* Ungate IMGSYS clocks (0x15020008 CG_CLR) for camera-dip */
		imgsys = ioremap(0x15020000UL, 0x1000);
		if (imgsys) {
			writel(0xffffffffU, imgsys + 0x0008);
			iounmap(imgsys);
		}
		/* Ungate MMSYS MDP clocks (0x14000108 / 0x14000118 CG_CLR0/1) for CMDQ/MDP */
		{
			void __iomem *mmsys = ioremap(0x14000000UL, 0x1000);

			if (mmsys) {
				writel(0xffffffffU, mmsys + 0x0108);
				writel(0xffffffffU, mmsys + 0x0118);
				iounmap(mmsys);
			}
		}
		/* Enable M4U MMU_EN (BIT 0) on SMI LARB1 MDP ports (5..12 ONLY;
		 * ports 0..4 are DISP_OVL0_2L/1_2L/RDMA1 which use physical PA!),
		 * LARB5 (ISP/DIP 0x15021000, ports 0..25), and LARB6 (CAM
		 * 0x1a001000, ports 0..30). Never touch LARB0 (0x14017000, DISP).
		 */
		{
			static const struct {
				phys_addr_t pa;
				int p_start;
				int p_end;
			} larbs[4] = {
				{ 0x14018000UL, 5, 12 }, /* SMI_LARB1: MDP only */
				{ 0x15021000UL, 0, 25 }, /* SMI_LARB5: ISP/DIP */
				{ 0x1a001000UL, 0, 30 }, /* SMI_LARB6: CAM */
				{ 0x1a002000UL, 0, 4 },  /* SMI_LARB7: CAMSV/CAM_C */
			};
			static const u8 larb1_mdp_ostdl[8] = {
				0x01, 0x01, 0x0d, 0x0d, 0x0e, 0x01, 0x0e, 0x01,
			};
			static const u8 larb5_ostdl[26] = {
				0x0c, 0x01, 0x04, 0x04, 0x01, 0x02, 0x02, 0x06,
				0x01, 0x09, 0x02, 0x02, 0x02, 0x01, 0x06, 0x09,
				0x01, 0x01, 0x06, 0x04, 0x04, 0x01, 0x01, 0x01,
				0x01, 0x02,
			};
			static const u8 larb6_ostdl[31] = {
				0x1f, 0x14, 0x02, 0x02, 0x02, 0x01, 0x16, 0x08,
				0x02, 0x02, 0x02, 0x01, 0x0a, 0x0a, 0x04, 0x02,
				0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02,
				0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
			};
			static const u8 larb7_ostdl[5] = {
				0x1f, 0x14, 0x1f, 0x1f, 0x14,
			};
			int l, p;

			for (l = 0; l < 4; l++) {
				void __iomem *lb = ioremap(larbs[l].pa, 0x1000);

				if (!lb)
					continue;
				if (l == 0) { /* SMI_LARB1: MDP ports 5..12 + WRR_PORT */
					writel(0x370256U, lb + 0x024);
					writel(0x1U, lb + 0x040);
					for (p = 0; p < 8; p++) {
						writel(0x1U, lb + 0x100 + (5 + p) * 4);
						writel(larb1_mdp_ostdl[p], lb + 0x200 + (5 + p) * 4);
					}
					writel(0x4U, lb + 0x100 + 13 * 4);
					writel(0x28U, lb + 0x200 + 13 * 4);
				} else if (l == 1) { /* SMI_LARB5: ISP/DIP */
					writel(0x300256U, lb + 0x024);
					writel(0x1U, lb + 0x040);
					for (p = 0; p < 26; p++)
						writel(larb5_ostdl[p], lb + 0x200 + p * 4);
				} else if (l == 2) { /* SMI_LARB6: CAM */
					writel(0x370256U, lb + 0x024);
					writel(0x1U, lb + 0x040);
					for (p = 0; p < 31; p++)
						writel(larb6_ostdl[p], lb + 0x200 + p * 4);
				} else if (l == 3) { /* SMI_LARB7: CAMSV/CAM_C */
					writel(0x370256U, lb + 0x024);
					writel(0x1U, lb + 0x040);
					for (p = 0; p < 5; p++)
						writel(larb7_ostdl[p], lb + 0x200 + p * 4);
				}
				for (p = larbs[l].p_start; p <= larbs[l].p_end; p++) {
					u32 v = readl(lb + 0x380 + p * 4);

					writel(v | BIT(0), lb + 0x380 + p * 4);
				}
				iounmap(lb);
			}
		}
		/* Clear SENINF_CAM_MUX_EN (0x1a040410, resets to 0x7ff) so
		 * SeninfDrvImp::seninfCamMUXArbitration finds free CAM MUXes.
		 */
		{
			void __iomem *seninf = ioremap(0x1a040000UL, 0x1000);

			if (seninf) {
				writel(0U, seninf + 0x0410);
				iounmap(seninf);
			}
		}
		pr_info("CAM/ISP/IMG MTCMOS + bus-prot released (larb=%u user=%s)\n",
			larb_id, user ? user : "?");
	}
	mutex_unlock(&g_cam_mtcmos_lock);
	return 0;
}
EXPORT_SYMBOL(bg_smi_larb_enable);

int bg_smi_larb_disable(u32 larb_id, const char *user)
{
	mutex_lock(&g_cam_mtcmos_lock);
	if (g_cam_mtcmos_ref > 0)
		g_cam_mtcmos_ref--;
	mutex_unlock(&g_cam_mtcmos_lock);
	return 0;
}
EXPORT_SYMBOL(bg_smi_larb_disable);

int SV_SetPMQOS(enum E_QOS_OP cmd, enum ISP_IRQ_TYPE_ENUM module, unsigned int *pvalue)
{
	if (cmd == E_CLK_SUPPORTED && pvalue) {
		pvalue[0] = 312000000;
		pvalue[1] = 458000000;
		pvalue[2] = 546000000;
		return 3;
	}
	if (cmd == E_CLK_CUR && pvalue)
		*pvalue = 546000000;
	return 0;
}
EXPORT_SYMBOL(SV_SetPMQOS);

int ISP_SetPMQOS(enum E_QOS_OP cmd, enum ISP_IRQ_TYPE_ENUM module, unsigned int *pvalue)
{
	if (cmd == E_CLK_SUPPORTED && pvalue) {
		pvalue[0] = 312000000;
		pvalue[1] = 458000000;
		pvalue[2] = 546000000;
		return 3;
	}
	if (cmd == E_CLK_CUR && pvalue)
		*pvalue = 546000000;
	return 0;
}
EXPORT_SYMBOL(ISP_SetPMQOS);

/* M4U 3.2 & CMDQ test stubs for Linux 7.3 */
struct m4u_device;
int m4u_debug_init(struct m4u_device *m4u_dev) { return 0; }
void show_pte(struct mm_struct *mm, unsigned long addr) {}
void testcase_clkmgr_impl(unsigned int engine, char *name,
			  const unsigned long testWriteReg,
			  const u32 testWriteValue,
			  const unsigned long testReadReg,
			  const bool verifyWriteResult) {}

/* Minimal /dev/MTK_SMI device for camerahalserver SMI scenario ioctls */
static long bg_smi_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	return 0;
}

static const struct file_operations bg_smi_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = bg_smi_ioctl,
	.compat_ioctl = bg_smi_ioctl,
};

static struct miscdevice bg_smi_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "MTK_SMI",
	.fops = &bg_smi_fops,
	.mode = 0660,
};

static int __init bg_cam_glue_misc_init(void)
{
	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;
	misc_register(&bg_smi_misc);
	return 0;
}
late_initcall(bg_cam_glue_misc_init);
