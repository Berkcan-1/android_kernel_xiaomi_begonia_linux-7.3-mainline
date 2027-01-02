// SPDX-License-Identifier: GPL-2.0-only
/* MT6359 ID, CHRDET and power button via LK-initialised MT6785 WACS2.
 * Register layout: Suzaku pwrap_hal.h, read protocol: NetizenCore power.rs.
 */
#include <linux/bitops.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/of_irq.h>
#include <linux/begonia-io.h>
#include <linux/begonia-pm.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include "begonia-sleep.h"
#include "begonia-soc.h"

struct begonia_wrap {
	struct notifier_block reboot_nb;
	void __iomem *base;
	struct mutex lock;
	bool late;
	struct input_dev *key;
	struct delayed_work key_work;
	void __iomem *eint;
	int parent, irq;
	atomic_t pending;
	u16 added, seen;
	unsigned int empty_irqs;
	bool failed, armed;
	bool pressed;
	bool key_ok;
};

static int wait_state(struct begonia_wrap *w, unsigned int state, u32 *val)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(w->base + 0xc24, v,
			v == U32_MAX || (v & GENMASK(22, 21)) != GENMASK(22, 21) ||
			((v >> 16) & 7) == state, 5, 500);
	if (ret)
		return ret;
	if (v == U32_MAX || (v & GENMASK(22, 21)) != GENMASK(22, 21))
		return -EIO;
	*val = v;
	return 0;
}

static int pmic_read_locked(struct begonia_wrap *w, u16 addr)
{
	u32 val;
	int ret;

	lockdep_assert_held(&w->lock);
	if (w->late) {
		/* Acknowledge only our own delayed transaction. */
		ret = wait_state(w, 6, &val);
		if (ret)
			return ret;
		writel(1, w->base + 0xc28);
		w->late = false;
	}
	ret = wait_state(w, 0, &val);
	if (ret)
		return ret;
	/* Bit 31 stays zero: PMIC read, never a PMIC register write. */
	writel(((u32)addr >> 1) << 16, w->base + 0xc20);
	ret = wait_state(w, 6, &val);
	if (ret) {
		w->late = true;
		return ret;
	}
	writel(1, w->base + 0xc28);
	return val & 0xffff;
}

static int pmic_read_word(struct begonia_wrap *w, u16 addr)
{
	guard(mutex)(&w->lock);
	return pmic_read_locked(w, addr);
}

static int pmic_read(struct begonia_wrap *w, u16 addr)
{
	int val = pmic_read_word(w, addr);

	return val == 0xffff ? -EIO : val;
}

/* MT6359 PSC IRQ 48/50, routed via MT6785 EINT193. Keep WACS2 out of
 * interrupt context. PSC also latches CHRDET on this shared line.
 */
#define PSC_EN		0x910
#define PSC_EN_SET	0x912
#define PSC_EN_CLR	0x914
#define PSC_MASK	0x916
#define PSC_STA		0x91c
#define PSC_KEYS	(BIT(0) | BIT(2))
#define PSC_CHRDET	BIT(5)
#define EINT193		BIT(1)	/* bank 6 */

static int key_write(struct begonia_wrap *w, u16 addr, u16 bits)
{
	u32 val;

	if (!bits)
		return 0;
	if ((bits & ~(addr == PSC_STA ? PSC_KEYS | PSC_CHRDET : PSC_KEYS)) || (addr != PSC_STA && addr != PSC_EN_SET &&
				  addr != PSC_EN_CLR))
		return -EINVAL;
	guard(mutex)(&w->lock);
	if (w->late || wait_state(w, 0, &val))
		return -EBUSY;
	writel(BIT(31) | ((u32)addr << 15) | bits, w->base + 0xc20);
	return wait_state(w, 0, &val);
}

static irqreturn_t key_irq(int irq, void *data)
{
	struct begonia_wrap *w = data;

	if (!READ_ONCE(w->armed) || !(readl(w->eint) & EINT193) ||
	    (readl(w->eint + 0x080) & EINT193))
		return IRQ_NONE;
	writel(EINT193, w->eint + 0x0c0);
	writel(EINT193, w->eint + 0x040);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t key_thread(int irq, void *data)
{
	struct begonia_wrap *w = data;

	atomic_set(&w->pending, 1);
	mod_delayed_work(system_wq, &w->key_work, 0);
	return IRQ_HANDLED;
}

static void key_irq_stop(struct begonia_wrap *w)
{
	if (!w->irq)
		return;
	WRITE_ONCE(w->armed, false);
	writel(EINT193, w->eint + 0x0c0);
	synchronize_irq(w->irq);
	disable_irq_wake(w->irq);
	key_write(w, PSC_EN_CLR, w->added);
	w->added = 0;
	w->irq = 0;
}

static void key_irq_start(struct begonia_wrap *w)
{
	int enable, mask, status;

	if (!w->parent || w->failed)
		return;
	enable = pmic_read(w, PSC_EN);
	mask = pmic_read(w, PSC_MASK);
	status = pmic_read(w, PSC_STA);
	if (enable < 0 || mask < 0 || status < 0 || (mask & PSC_KEYS) ||
	    enable_irq_wake(w->parent))
		return;
	w->irq = w->parent;
	writel(EINT193, w->eint + 0x0c0);
	writel(EINT193, w->eint + 0x180); /* level */
	writel(EINT193, w->eint + 0x340); /* high */
	writel(readl(w->eint + 0x400) | EINT193, w->eint + 0x400);
	w->added = PSC_KEYS & ~enable;
	if (key_write(w, PSC_STA, status & PSC_KEYS) ||
	    key_write(w, PSC_EN_SET, w->added) ||
	    (enable = pmic_read(w, PSC_EN)) < 0 ||
	    (enable & PSC_KEYS) != PSC_KEYS) {
		key_irq_stop(w);
		return;
	}
	w->seen = 0;
	w->empty_irqs = 0;
	atomic_set(&w->pending, 0);
	WRITE_ONCE(w->armed, true);
	writel(EINT193, w->eint + 0x040);
	writel(EINT193, w->eint + 0x100);
	dev_info(w->key->dev.parent, "power key EINT193 armed, IRQ %d\n", w->irq);
}

static void key_irq_init(struct platform_device *pdev, struct begonia_wrap *w)
{
	struct device_node *np;
	u32 spec[2];
	int irq;
	void __iomem *base;
	bool valid;

	np = of_get_child_by_name(pdev->dev.of_node, "mt6359-pmic");
	valid = np && of_device_is_available(np) &&
		of_device_is_compatible(np, "mediatek,mt6359-pmic") &&
		!of_property_read_u32_array(np, "interrupts", spec, 2) &&
		spec[0] == 193 && spec[1] == IRQ_TYPE_LEVEL_HIGH;
	of_node_put(np);
	if (!valid)
		return;
	np = of_find_node_by_path("/apirq@1000b000");
	if (!np)
		return;
	irq = of_irq_get(np, 0);
	of_node_put(np);
	if (irq <= 0)
		return;
	base = bg_bank("/apirq@1000b000", "mediatek,apirq", 0x1000b000);
	if (!base)
		return;
	w->eint = base + 6 * 4;
	if (devm_request_threaded_irq(&pdev->dev, irq, key_irq, key_thread,
				      IRQF_SHARED | IRQF_ONESHOT,
				      "begonia-pwr-eint193", w)) {
		iounmap(base);
		return;
	}
	w->parent = irq;
}

/* The input core poller freezes before s2idle. Use normal delayed work
 * for this one key so WACS2 can both wake the AP and report short presses.
 */
static void power_poll(struct work_struct *work)
{
	struct begonia_wrap *w = container_of(to_delayed_work(work),
					      struct begonia_wrap, key_work);
	bool pending = atomic_xchg(&w->pending, 0);
	int latch = pending ? pmic_read(w, PSC_STA) : 0;
	int status = pmic_read(w, 0x2a);
	bool ok = status >= 0;
	unsigned int interval = 60;

	if (pending && w->irq) {
		/* A level interrupt can linger after the W1C reaches the PMIC.
		 * Allow a bounded deassertion delay. Never drain other sources.
		 */
		int ret = latch < 0 ? latch : 0;

		/* Match mt6358_irq_sp_handler: acknowledge CHRDET_EDGE
		 * separately before dispatching key status. Keep the LK
		 * enable mask and all other charger interrupts untouched.
		 */
		if (!ret && (latch & PSC_CHRDET)) {
			ret = key_write(w, PSC_STA, PSC_CHRDET);
			if (!ret) {
				bg_chrdet_event();
				pr_info_ratelimited("begonia-pwrap: CHRDET edge\n");
			}
		}
		if (!ret)
			ret = key_write(w, PSC_STA, latch & PSC_KEYS);

		if (latch & (PSC_KEYS | PSC_CHRDET))
			w->empty_irqs = 0;
		else
			w->empty_irqs++;
		if (!ok || ret || w->empty_irqs >= 3) {
			w->failed = true;
			key_irq_stop(w);
			pr_warn("begonia-pwrap: polling, latch=%d ret=%d top=%d\n",
				latch, ret, pmic_read(w, 0x19e));
		} else {
			u16 seen = w->seen | (latch & PSC_KEYS);

			if (w->seen != PSC_KEYS && seen == PSC_KEYS)
				pr_info("begonia-pwrap: both power key interrupts verified\n");
			w->seen = seen;
			usleep_range(500, 800);
			writel(EINT193, w->eint + 0x040);
			writel(EINT193, w->eint + 0x100);
		}
	}
	if (ok) {
		bool pressed = !(status & BIT(1));

		/* Both edges may have arrived while the CPU was asleep. */
		if (pending && latch >= 0 && (latch & PSC_KEYS))
			pr_info_ratelimited("begonia-pwrap: key latch=%#x pressed=%d\n",
					    latch, pressed);
		if (!w->failed && !pressed && !w->pressed && pending &&
		    latch >= 0 && (latch & PSC_KEYS) == PSC_KEYS &&
		    !bg_screen_is_on()) {
			w->pressed = true;
			bg_power_key_event();
			input_report_key(w->key, KEY_POWER, 1);
			input_sync(w->key);
		}
		if (pressed != w->pressed) {
			if (!pending)
				w->seen = 0;
			w->pressed = pressed;
			bg_power_key_event();
			input_report_key(w->key, KEY_POWER, pressed);
			input_sync(w->key);
		}
	}
	/* A held key must not be turned into a synthetic release by
	 * input_dev_suspend() in the middle of the long-press gesture.
	 */
	if ((ok && !w->pressed) != w->key_ok) {
		w->key_ok = ok && !w->pressed;
		bg_sleep_block(BG_KEY_UNREADY, !w->key_ok);
	}
	if (w->irq && w->seen == PSC_KEYS && ok && !w->pressed && !bg_screen_is_on())
		interval = 250;
	schedule_delayed_work(&w->key_work, msecs_to_jiffies(interval));
}

static int power_open(struct input_dev *input)
{
	struct begonia_wrap *w = input_get_drvdata(input);

	key_irq_start(w);
	schedule_delayed_work(&w->key_work, 0);
	return 0;
}

static void power_close(struct input_dev *input)
{
	struct begonia_wrap *w = input_get_drvdata(input);

	WRITE_ONCE(w->armed, false);
	if (w->parent)
		synchronize_irq(w->parent);
	cancel_delayed_work_sync(&w->key_work);
	key_irq_stop(w);
	w->key_ok = false;
	bg_sleep_block(BG_KEY_UNREADY, true);
}

extern int bg_mt6360_charger_status(int *vbus_gd, int *chg_stat);

static int online(struct power_supply *supply, enum power_supply_property prop,
		  union power_supply_propval *val)
{
	int vbus_gd = 0, status;

	if (prop == POWER_SUPPLY_PROP_CURRENT_MAX || prop == POWER_SUPPLY_PROP_VOLTAGE_MAX) {
		val->intval = bg_usb_limit(prop == POWER_SUPPLY_PROP_VOLTAGE_MAX);
		return 0;
	}
	if (prop != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	/* Prefer MT6360 real VBUS_GD so an unplugged adapter/cable never reports online. */
	if (!bg_mt6360_charger_status(&vbus_gd, NULL)) {
		val->intval = vbus_gd;
		return 0;
	}
	status = pmic_read(power_supply_get_drvdata(supply), 0xa88);
	if (status < 0)
		return status;
	val->intval = status & 1;
	return 0;
}

static const enum power_supply_property props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};
static const struct power_supply_desc ext_supply = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = props,
	.num_properties = ARRAY_SIZE(props),
	.get_property = online,
};

static int bg_input_suspend;
static int bg_charging_enabled = 1;

static ssize_t input_suspend_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", bg_input_suspend);
}

static ssize_t input_suspend_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	bg_input_suspend = val ? 1 : 0;
	bg_charging_enabled = bg_input_suspend ? 0 : 1;
	return count;
}
static DEVICE_ATTR_RW(input_suspend);

static ssize_t charging_enabled_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", bg_charging_enabled);
}

static ssize_t charging_enabled_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	bg_charging_enabled = val ? 1 : 0;
	bg_input_suspend = bg_charging_enabled ? 0 : 1;
	return count;
}
static DEVICE_ATTR_RW(charging_enabled);

static ssize_t battery_charging_enabled_show(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	return sysfs_emit(buf, "%d\n", bg_charging_enabled);
}

static ssize_t battery_charging_enabled_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	return charging_enabled_store(dev, attr, buf, count);
}
static DEVICE_ATTR_RW(battery_charging_enabled);

static struct attribute *bg_bat_attrs[] = {
	&dev_attr_input_suspend.attr,
	&dev_attr_charging_enabled.attr,
	&dev_attr_battery_charging_enabled.attr,
	NULL,
};
ATTRIBUTE_GROUPS(bg_bat);

/* MT6359 Hardware Fuel Gauge (FGADC) & Boot OCV registers (mt6785 upmu_hw.h) */
#define MT6359_FGADC_CON0	0x0d08
#define MT6359_FGADC_CON1	0x0d0a
#define MT6359_FGADC_CAR_CON0	0x0d16
#define MT6359_FGADC_CAR_CON1	0x0d18
#define MT6359_FGADC_IAVG_CON0	0x0d2c
#define MT6359_FGADC_IAVG_CON1	0x0d2e
#define MT6359_FGADC_CUR_CON0	0x0d8a
#define MT6359_SYSTEM_INFO_CON0	0x0d9a
#define MT6359_AUXADC_PWRON_PCHR 0x10aa	/* MT6359_AUXADC_ADC19: HW boot OCV */
#define MT6359_AUXADC_FGADC_PCHR 0x10b6	/* MT6359_AUXADC_ADC26: HW ZCV */

/* MT6359 RTC & Power-Hold registers (mt6785 upmu_hw.h) */
#define MT6359_RTC_BBPU		0x0588
#define MT6359_RTC_AL_MASK	0x0590
#define MT6359_RTC_PDN1		0x05b4
#define MT6359_RTC_PROT		0x05bc
#define MT6359_RTC_WRTGR	0x05c2
#define MT6359_PPCCTL0		0x0a08
#define MT6359_RTC_PROT_UNLOCK1	0x586a
#define MT6359_RTC_PROT_UNLOCK2	0x9136
#define MT6359_RTC_AL_HOU	0x05a4
#define MT6359_RTC_AL_MTH	0x05aa
#define BG_FG_BAT_PRESENT BIT(3)
#define BG_FG_CON0_MASK		GENMASK(15, 9)
#define BG_FG_RTC_UI_MASK	GENMASK(14, 8)
#define MT6359_RTC_BBPU_KEY	0x4300
#define MT6359_RTC_BBPU_PWREN	BIT(0)
#define MT6359_RTC_BBPU_CLR	BIT(1)
#define MT6359_RTC_BBPU_RELOAD	BIT(5)
#define MT6359_RTC_BBPU_CBUSY	BIT(6)
#define MT6359_RTC_PDN1_RECOVERY BIT(4)
#define MT6359_RTC_PDN1_BYPASS	BIT(6)
#define MT6359_RTC_PDN1_FASTBOOT BIT(13)
#define MT6359_RTC_PDN1_KPOC	BIT(14)

bool bg_charging_is_enabled(void)
{
	return !!bg_charging_enabled;
}
EXPORT_SYMBOL(bg_charging_is_enabled);

#define BG_FG_MAX_ROWS		100

struct bg_fg_row {
	int dod;	/* 0.1 mAh discharged from full */
	int ocv;	/* 0.1 mV */
	int rint;	/* 0.1 mOhm */
};

struct bg_fg_state {
	struct mutex lock;
	bool initialized;
	bool fg_ok;
	bool dt_loaded;
	int rows;
	struct bg_fg_row tbl[BG_FG_MAX_ROWS];
	int qmax_01mah;		/* e.g. 45110 = 4511.0 mAh */
	int r_fg_01mohm;	/* e.g. 50 = 5.0 mOhm */
	int car_tune;		/* e.g. 1000 = 1.000x */
	s64 last_car_01mah;
	u32 raw_car;
	int raw_current;
	s64 car_rem;
	int soc_x100;		/* 100..10000 => 1.00%..100.00% */
	int last_saved_pct, last_rtc_pct;
	int mv;
	int deci;
	int ext;
	int chg_stat;		/* MT6360 0x4a[7:6]: 0=ready, 1=chg, 2=done, 3=fault */
	int cur_ua;		/* signed: +charging, -discharging */
	ktime_t last_sample, last_adjust;
	int ocv_01mv, voltage_soc, pwron_mv;
	int init_saved, init_rtc, init_ocv_soc;
	const char *init_source;
	unsigned int errors;
};

static struct bg_fg_state bg_fg = {
	.lock = __MUTEX_INITIALIZER(bg_fg.lock),
	.qmax_01mah = 45110,
	.r_fg_01mohm = 50,
	.car_tune = 1000,
	.last_saved_pct = -1,
};

/* Fallback Begonia BN46 25C table (extracted from /battery/battery0_profile_t1) */
static const struct bg_fg_row bg_fg_fallback[] = {
	{     0, 43720, 1150 }, {  4511, 42516, 1183 }, {  9022, 41381, 1198 },
	{ 13533, 40344, 1275 }, { 18044, 39426, 1375 }, { 22556, 38541, 1100 },
	{ 27067, 38099, 1150 }, { 31578, 37768, 1187 }, { 36089, 37357, 1149 },
	{ 40600, 36888, 1204 }, { 44660, 30370, 5950 },
};

static void bg_fg_load_dt(void)
{
	struct device_node *np;
	u32 val, *buf;
	int i, len, rows;

	if (bg_fg.dt_loaded)
		return;
	bg_fg.dt_loaded = true;

	/* Default to fallback table */
	bg_fg.rows = ARRAY_SIZE(bg_fg_fallback);
	memcpy(bg_fg.tbl, bg_fg_fallback, sizeof(bg_fg_fallback));
	bg_fg.qmax_01mah = 45110;

	np = of_find_node_by_path("/battery");
	if (!np)
		return;

	if (!of_property_read_u32(np, "R_FG_VALUE", &val) && val > 0 && val <= 100)
		bg_fg.r_fg_01mohm = val * 10;
	if (!of_property_read_u32(np, "CAR_TUNE_VALUE", &val) && val >= 50 && val <= 200)
		bg_fg.car_tune = val * 10;

	len = of_property_count_u32_elems(np, "battery0_profile_t1");
	if (len >= 6 && (len % 3) == 0) {
		rows = min(len / 3, BG_FG_MAX_ROWS);
		buf = kmalloc_array(rows * 3, sizeof(u32), GFP_KERNEL);
		if (buf) {
			if (!of_property_read_u32_array(np, "battery0_profile_t1",
							buf, rows * 3)) {
				for (i = 0; i < rows; i++) {
					bg_fg.tbl[i].dod = (int)buf[i * 3];
					bg_fg.tbl[i].ocv = (int)buf[i * 3 + 1];
					bg_fg.tbl[i].rint = (int)buf[i * 3 + 2];
				}
				bg_fg.rows = rows;
				if (bg_fg.tbl[rows - 1].dod > 10000)
					bg_fg.qmax_01mah = bg_fg.tbl[rows - 1].dod;
			}
			kfree(buf);
		}
	}
	of_node_put(np);
}

static int bg_fg_lookup_ocv(int ocv_01mv, int *rint_01mohm)
{
	int i, rows = bg_fg.rows;
	int dod, qmax = max(bg_fg.qmax_01mah, 10000);

	if (ocv_01mv >= bg_fg.tbl[0].ocv) {
		if (rint_01mohm)
			*rint_01mohm = bg_fg.tbl[0].rint;
		return 10000;
	}
	if (ocv_01mv <= bg_fg.tbl[rows - 1].ocv) {
		if (rint_01mohm)
			*rint_01mohm = bg_fg.tbl[rows - 1].rint;
		return 100;
	}
	for (i = 0; i < rows - 1; i++) {
		if (ocv_01mv >= bg_fg.tbl[i + 1].ocv) {
			int span_v = max(1, bg_fg.tbl[i].ocv - bg_fg.tbl[i + 1].ocv);
			int frac = bg_fg.tbl[i].ocv - ocv_01mv;

			dod = bg_fg.tbl[i].dod +
			      ((bg_fg.tbl[i + 1].dod - bg_fg.tbl[i].dod) * frac) / span_v;
			if (rint_01mohm)
				*rint_01mohm = bg_fg.tbl[i].rint +
					((bg_fg.tbl[i + 1].rint - bg_fg.tbl[i].rint) * frac) /
					span_v;
			return clamp((int)div_s64((s64)(qmax - dod) * 10000LL, qmax),
				     100, 10000);
		}
	}
	if (rint_01mohm)
		*rint_01mohm = 1200;
	return 5000;
}

static struct begonia_wrap *battery_wrap;

static int bg_fg_read_hw(s64 *car_01mah, int *cur_ua)
{
	int con0, st, car_lo, car_hi, cur_raw, iavg_lo, iavg_hi, i;
	u32 ucar;
	bool neg;
	s64 mag, car, ua;

	con0 = bg_pmic_read(MT6359_FGADC_CON0);
	if (con0 < 0)
		return con0;
	if (!(con0 & BIT(0))) {
		if (bg_pmic_update(MT6359_FGADC_CON0, BIT(0), BIT(0)) < 0)
			return -EIO;
	}

	/* Ensure any stale latch state is cleared before requesting a new latch */
	st = bg_pmic_read(MT6359_FGADC_CON1);
	if (st >= 0 && (st & BIT(15))) {
		bg_pmic_update(MT6359_FGADC_CON1, BIT(3) | BIT(0), BIT(3));
		for (i = 0; i < 40; i++) {
			st = bg_pmic_read(MT6359_FGADC_CON1);
			if (st >= 0 && !(st & BIT(15)))
				break;
			usleep_range(200, 300);
		}
		bg_pmic_update(MT6359_FGADC_CON1, BIT(3), 0);
	}

	/* Latch FGADC registers */
	if (bg_pmic_update(MT6359_FGADC_CON1, BIT(0), BIT(0)) < 0)
		return -EIO;
	for (i = 0; i < 80; i++) {
		st = bg_pmic_read(MT6359_FGADC_CON1);
		if (st >= 0 && (st & BIT(15)))
			break;
		usleep_range(200, 300);
	}
	if (i == 80) {
		bg_pmic_update(MT6359_FGADC_CON1, BIT(0), 0);
		return -ETIMEDOUT;
	}

	/* A near-zero negative CAR legitimately has a 0xffff high word. */
	car_lo = pmic_read_word(battery_wrap, MT6359_FGADC_CAR_CON0);
	car_hi = pmic_read_word(battery_wrap, MT6359_FGADC_CAR_CON1);
	cur_raw = pmic_read_word(battery_wrap, MT6359_FGADC_CUR_CON0);
	iavg_lo = pmic_read_word(battery_wrap, MT6359_FGADC_IAVG_CON0);
	iavg_hi = bg_pmic_read(MT6359_FGADC_IAVG_CON1);

	/* Release latch */
	bg_pmic_update(MT6359_FGADC_CON1, BIT(3) | BIT(0), BIT(3));
	for (i = 0; i < 25; i++) {
		st = bg_pmic_read(MT6359_FGADC_CON1);
		if (st >= 0 && !(st & BIT(15)))
			break;
		usleep_range(200, 300);
	}
	bg_pmic_update(MT6359_FGADC_CON1, BIT(3), 0);

	if (car_lo < 0 || car_hi < 0 || cur_raw < 0 ||
	    (car_hi == 0xffff && car_lo == 0xffff && cur_raw == 0xffff && iavg_hi < 0))
		return -EIO;

	/* Convert 32-bit CAR (0.085 uAh/LSB) to signed 0.1 mAh */
	ucar = (car_lo & 0xffffu) | ((car_hi & 0x7fffu) << 16);
	bg_fg.raw_car = ucar | ((u32)(car_hi & 0x8000) << 16);
	bg_fg.raw_current = cur_raw;
	neg = !!(car_hi & 0x8000u);
	mag = neg ? (0x7fffffffLL - (s64)ucar) : (s64)ucar;
	car = div_s64(mag * 85LL + 50000LL, 100000LL);
	car = div_s64(car * 50LL * bg_fg.car_tune, (s64)bg_fg.r_fg_01mohm * 1000LL);
	if (neg)
		car = -car;
	*car_01mah = car;

	/* Prefer hardware averaged current (IAVG) if valid, else instant CURRENT_OUT */
	if (iavg_lo >= 0 && iavg_hi >= 0 && (iavg_hi & BIT(15))) {
		u32 u28 = (iavg_lo & 0xffffu) | ((iavg_hi & 0x0fffu) << 16);
		s32 s28 = sign_extend32(u28, 27);

		ua = div_s64((s64)s28 * 305176LL, 1000LL);
	} else {
		/* Instant current is one's complement on the MT6359. */
		s32 scur = cur_raw > 0x7fff ? cur_raw - 0xffff : cur_raw;

		ua = div_s64((s64)scur * 610352LL, 1000LL);
	}
	ua = div_s64(ua * 50LL * bg_fg.car_tune, (s64)bg_fg.r_fg_01mohm * 1000LL);
	*cur_ua = (int)clamp_t(s64, ua, -6000000, 6000000);
	return 0;
}

static int checkpoint_rc = -ENODATA;
static int bg_checkpoint_save(int pct);
static void bg_fg_update(bool force)
{
	int mv = 0, deci = 0, ext = 0, cur_ua = 0, vbus_gd = 0, chg_stat = 0;
	int rint_01mohm = 1200, ocv_01mv, ocv_soc_x100, pct;
	s64 car_01mah = 0;
	int hw_ret;

	guard(mutex)(&bg_fg.lock);

	if (bg_fg.initialized && !force &&
	    ktime_ms_delta(ktime_get_boottime(), bg_fg.last_sample) < 2000)
		return;

	bg_fg_load_dt();

	if (bg_battery(&mv, &deci, &ext)) {
		bg_sleep_charge(false, 0);
		bg_fg.last_sample = 0;
		bg_fg.errors++;
		return;
	}

	if (!bg_mt6360_charger_status(&vbus_gd, &chg_stat))
		ext = vbus_gd;
	else
		chg_stat = (ext && bg_charging_enabled) ? 1 : 0;

	hw_ret = bg_fg_read_hw(&car_01mah, &cur_ua);
	/* Preserve sub-uAh resolution for short suspend intervals. */
	bg_sleep_charge(!hw_ret && !ext,
		div_s64((s64)(s32)bg_fg.raw_car * 85 * 50 * bg_fg.car_tune,
			bg_fg.r_fg_01mohm * 1000));
	if (hw_ret) {
		/* No invented current, no double counting across a broken
		 * interval if OCV tracking took over during that interval.
		 */
		bg_fg.errors++;
		bg_fg.fg_ok = false;
		cur_ua = 0;
	}

	/* Compute IR-compensated OCV using real battery current and factory R_int */
	bg_fg_lookup_ocv(mv * 10, &rint_01mohm);
	ocv_01mv = mv * 10 - (int)div_s64((s64)cur_ua * rint_01mohm, 1000000LL);
	ocv_soc_x100 = bg_fg_lookup_ocv(ocv_01mv, NULL);

	if (!bg_fg.initialized) {
		int sysinfo = bg_pmic_read(MT6359_SYSTEM_INFO_CON0);
		int saved_soc = (sysinfo >= 0) ? ((sysinfo >> 9) & 0x7f) : 0;
		int pwron_raw = bg_pmic_read(MT6359_AUXADC_PWRON_PCHR);
		int zcv_raw = bg_pmic_read(MT6359_AUXADC_FGADC_PCHR);
		int pwron_mv = (pwron_raw >= 0) ? ((pwron_raw & 0x7fff) * 6300 / 32768) : 0;
		int zcv_mv = (zcv_raw >= 0) ? ((zcv_raw & 0x7fff) * 6300 / 32768) : 0;
		int boot_ocv_01mv = ocv_01mv;
		int boot_soc_x100;
		int low = bg_fg_lookup_ocv(ocv_01mv - 600, NULL);
		int high = bg_fg_lookup_ocv(ocv_01mv + 600, NULL);

		int mth = bg_pmic_read(MT6359_RTC_AL_MTH);
		int hou = bg_pmic_read(MT6359_RTC_AL_HOU);
		int rtc_ui = mth >= 0 && (mth & BIT(15)) ? (mth >> 8) & 127 : 0;
		bool retained = hou >= 0 && (hou & BIT(13));
		bool system_valid = sysinfo >= 0 && (sysinfo & BIT(3));
		bool from_rtc, from_con0, measured = false, warm_match;

		/* Reject an old or charger-biased boot sample far from the
		 * current IR-compensated voltage. A warm reset may leave a
		 * numeric value with its ready bit clear.
		 */
		if (pwron_raw >= 0 && (pwron_raw & BIT(15)) &&
		    pwron_mv >= 3000 && pwron_mv <= 4450 &&
		    abs(pwron_mv - mv) <= 100 &&
		    (!ext || abs(pwron_mv * 10 - ocv_01mv) <= 800)) {
			boot_ocv_01mv = pwron_mv * 10;
			measured = true;
		} else if (zcv_raw >= 0 && (zcv_raw & BIT(15)) &&
			   zcv_mv >= 3000 && zcv_mv <= 4450 &&
			   abs(zcv_mv - mv) <= 100 &&
			   (!ext || abs(zcv_mv * 10 - ocv_01mv) <= 800)) {
			boot_ocv_01mv = zcv_mv * 10;
			measured = true;
		}
		warm_match = !measured && !hw_ret && system_valid && mv >= 3500 &&
			     saved_soc == rtc_ui && saved_soc > 0 &&
			     saved_soc * 100 >= bg_fg_lookup_ocv(ocv_01mv - 600, NULL) &&
			     saved_soc * 100 <= bg_fg_lookup_ocv(ocv_01mv + 600, NULL);
		boot_soc_x100 = bg_fg_lookup_ocv(boot_ocv_01mv, NULL);
		pr_info("begonia-fg: RTC present=%d time=%d raw=%d car=%lld live=%d bounds=%d..%d\n",
			retained, (hou >> 8) & 31, saved_soc, car_01mah,
			ocv_soc_x100, low, high);
		if ((!hw_ret && sysinfo >= 0 && hou >= 0 && mth >= 0 &&
		     bg_checkpoint(rtc_ui, saved_soc, system_valid, retained,
				   (hou >> 8) & 31, mv, low, high, cur_ua, car_01mah)) ||
		    bg_ui_pair(rtc_ui, saved_soc, retained, system_valid && !hw_ret,
			       mv, low, high) ||
		    bg_live_ui(rtc_ui, saved_soc, retained, system_valid && !hw_ret,
			       mv, low, high, ocv_soc_x100, cur_ua)) {
			from_rtc = true;
			from_con0 = false;
			bg_fg.soc_x100 = rtc_ui * 100;
		} else
			bg_fg.soc_x100 = bg_initial_soc(boot_soc_x100, rtc_ui,
					       system_valid ? saved_soc : 0,
					       retained, warm_match, &from_rtc, &from_con0);
		bg_fg.init_saved = saved_soc;
		bg_fg.init_rtc = rtc_ui;
		bg_fg.init_ocv_soc = boot_soc_x100;
		bg_fg.init_source = from_rtc ? "rtc" : from_con0 ? "con0" : "ocv";
		pr_info("begonia-fg: rtc_ui=%d retained=%d system_valid=%d pwron_ready=%d ocv=%d source=%s selected=%d/100\n",
			rtc_ui, retained, system_valid, pwron_raw >= 0 && !!(pwron_raw & BIT(15)),
			boot_ocv_01mv, bg_fg.init_source,
			bg_fg.soc_x100);
		bg_fg.fg_ok = (hw_ret == 0);
		bg_fg.last_car_01mah = car_01mah;
		bg_fg.car_rem = 0;
		bg_fg.pwron_mv = pwron_raw >= 0 && (pwron_raw & BIT(15)) ? pwron_mv : 0;
		bg_fg.last_adjust = ktime_get_boottime();
		bg_fg.initialized = true;
		pr_info("begonia-fg: init vbat=%dmV pwron=%dmV zcv=%dmV ibat=%dmA boot_soc=%d%% saved_soc=%d%% -> soc=%d%% car=%lld fg_ok=%d qmax=%d\n",
			mv, pwron_mv, zcv_mv, cur_ua / 1000,
			boot_soc_x100 / 100, saved_soc, bg_fg.soc_x100 / 100,
			car_01mah, bg_fg.fg_ok, bg_fg.qmax_01mah);
	} else if (hw_ret == 0) {
		if (!bg_fg.fg_ok) {
			bg_fg.fg_ok = true;
			bg_fg.last_car_01mah = car_01mah;
		} else {
			s64 delta = car_01mah - bg_fg.last_car_01mah;

			bg_fg.last_car_01mah = car_01mah;
			/* Reject impossible spikes (>500mAh in one poll) */
			if (delta >= -5000 && delta <= 5000) {
				s32 rem = 0;
				s64 num = delta * 10000LL + bg_fg.car_rem;
				s64 dsoc = div_s64_rem(num, bg_fg.qmax_01mah, &rem);

				bg_fg.car_rem = rem;
				bg_fg.soc_x100 += (int)dsoc;
			}
		}

		/* CAR is authoritative between endpoints. USB current and
		 * loaded VBAT are not relaxed-cell OCV. Never adjust per read.
		 */
		if (ktime_ms_delta(ktime_get_boottime(), bg_fg.last_adjust) >= 10000) {
			if (ext && chg_stat == 2 && mv >= 4250 && abs(cur_ua) < 200000)
				bg_fg.soc_x100 = min(10000, bg_fg.soc_x100 + 10);
			else if (!ext && mv <= 3400 && cur_ua < 0)
				bg_fg.soc_x100 = max(100, bg_fg.soc_x100 - 10);
			bg_fg.last_adjust = ktime_get_boottime();
		}
	} else if (ktime_ms_delta(ktime_get_boottime(), bg_fg.last_adjust) >= 10000) {
		/* Fallback if FGADC temporarily unavailable: slow OCV tracking */
		int err = ocv_soc_x100 - bg_fg.soc_x100;

		bg_fg.last_adjust = ktime_get_boottime();
		if (err > 0 && ext && bg_charging_enabled)
			bg_fg.soc_x100 += min(err, 10);
		else if (err < 0 && (!ext || !bg_charging_enabled))
			bg_fg.soc_x100 += max(err, -10);
	}

	bg_fg.soc_x100 = clamp(bg_fg.soc_x100, 100, 10000);
	bg_fg.mv = mv;
	bg_fg.deci = deci;
	bg_fg.ext = ext;
	bg_fg.chg_stat = chg_stat;
	bg_fg.cur_ua = cur_ua;
	bg_fg.last_sample = ktime_get_boottime();
	bg_fg.ocv_01mv = ocv_01mv;
	bg_fg.voltage_soc = ocv_soc_x100;

	pct = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);
	if (pct != bg_fg.last_saved_pct) {
		/* Like mt6359_gauge, record BAT_PLUG_STATUS only after
		 * consuming the previous flag and validating the battery.
		 */
		u16 valid = !hw_ret ? BG_FG_BAT_PRESENT : 0;

		if (!bg_pmic_update(MT6359_SYSTEM_INFO_CON0, BG_FG_CON0_MASK | valid,
				    (pct << 9) | valid))
			bg_fg.last_saved_pct = pct;
	}
	if (!hw_ret && pct == bg_fg.last_saved_pct && pct != bg_fg.last_rtc_pct) {
		checkpoint_rc = bg_checkpoint_save(pct);
		if (!checkpoint_rc)
			bg_fg.last_rtc_pct = pct;
	}
}

static int battery_prop(struct power_supply *supply,
			enum power_supply_property prop,
			union power_supply_propval *val)
{
	switch (prop) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = bg_fg.qmax_01mah * 100;
		return 0;
	default:
		break;
	}

	bg_fg_update(false);
	if (!bg_fg.initialized)
		return -ENODATA;

	switch (prop) {
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		if (!bg_fg.initialized || !bg_fg.fg_ok)
			return -ENODATA;
		/* Remaining uAh, not the PMIC's arbitrary signed CAR origin. */
		val->intval = div_s64((s64)bg_fg.qmax_01mah * bg_fg.soc_x100, 100);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = bg_fg.mv * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!bg_fg.fg_ok)
			return -ENODATA;
		val->intval = bg_fg.cur_ua;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = bg_fg.deci;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		if (bg_fg.ext) {
			int pct = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);

			if (bg_fg.mv >= 4250 && bg_fg.fg_ok && abs(bg_fg.cur_ua) < 200000 &&
			    (bg_fg.chg_stat == 2 || pct >= 100))
				val->intval = POWER_SUPPLY_STATUS_FULL;
			else if (bg_fg.chg_stat == 1 && bg_charging_enabled)
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
			else
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		} else {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		}
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = bg_fg.deci >= 450 ? POWER_SUPPLY_HEALTH_OVERHEAT :
			      bg_fg.deci < 0 ? POWER_SUPPLY_HEALTH_COLD :
			      POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property bat_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
};
static const struct power_supply_desc bat_supply = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = bat_props,
	.num_properties = ARRAY_SIZE(bat_props),
	.get_property = battery_prop,
};

static struct power_supply *bg_usb_psy;
static struct power_supply *bg_bat_psy;

static int wait_state_atomic(struct begonia_wrap *w, unsigned int state, u32 *val)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout_atomic(w->base + 0xc24, v,
			v == U32_MAX || (v & GENMASK(22, 21)) != GENMASK(22, 21) ||
			((v >> 16) & 7) == state, 5, 5000);
	if (ret)
		return ret;
	if (v == U32_MAX || (v & GENMASK(22, 21)) != GENMASK(22, 21))
		return -EIO;
	*val = v;
	return 0;
}

static int pmic_read_atomic(struct begonia_wrap *w, u16 addr)
{
	u32 val;

	if (!w)
		return -ENODEV;
	if (wait_state_atomic(w, 0, &val))
		return -ETIMEDOUT;
	writel(((u32)addr >> 1) << 16, w->base + 0xc20);
	if (wait_state_atomic(w, 6, &val))
		return -ETIMEDOUT;
	writel(1, w->base + 0xc28);
	return (val & 0xffff) == 0xffff ? -EIO : (int)(val & 0xffff);
}

static int pmic_update_atomic(struct begonia_wrap *w, u16 addr, u16 mask, u16 val)
{
	int cur = 0;
	u16 next;
	u32 raw;

	if (!w)
		return -ENODEV;
	if (mask != 0xffff) {
		cur = pmic_read_atomic(w, addr);
		if (cur < 0)
			return cur;
	}
	next = ((u16)cur & ~mask) | (val & mask);
	if (wait_state_atomic(w, 0, &raw))
		return -ETIMEDOUT;
	writel(BIT(31) | (((u32)addr >> 1) << 16) | next, w->base + 0xc20);
	return wait_state_atomic(w, 0, &raw);
}

static void bg_rtc_write_trigger_atomic(struct begonia_wrap *w)
{
	int i, bbpu;

	pmic_update_atomic(w, MT6359_RTC_WRTGR, 0xffff, 1);
	for (i = 0; i < 40; i++) {
		bbpu = pmic_read_atomic(w, MT6359_RTC_BBPU);
		if (bbpu >= 0 && !(bbpu & MT6359_RTC_BBPU_CBUSY))
			break;
		udelay(500);
	}
}

static void bg_rtc_unlock_atomic(struct begonia_wrap *w)
{
	pmic_update_atomic(w, MT6359_RTC_PROT, 0xffff, MT6359_RTC_PROT_UNLOCK1);
	bg_rtc_write_trigger_atomic(w);
	pmic_update_atomic(w, MT6359_RTC_PROT, 0xffff, MT6359_RTC_PROT_UNLOCK2);
	bg_rtc_write_trigger_atomic(w);
}

/* Same spare field as mt6359_gauge. Serialize the complete RTC
 * transaction and never alter alarm month, validity, PDN or HOU. */
static int bg_checkpoint_save(int pct)
{
	struct begonia_wrap *w = battery_wrap;
	int old, val;

	if (!w)
		return -ENODEV;
	guard(mutex)(&w->lock);
	if (w->late)
		return -EBUSY;
	old = pmic_read_atomic(w, MT6359_RTC_AL_MTH);
	if (old < 0 || !(old & BIT(15)))
		return -ENODATA;
	val = (old & ~BG_FG_RTC_UI_MASK) | (pct << 8);
	if (old == val)
		return 0;
	bg_rtc_unlock_atomic(w);
	if (pmic_update_atomic(w, MT6359_RTC_AL_MTH, BG_FG_RTC_UI_MASK, pct << 8))
		return -EIO;
	bg_rtc_write_trigger_atomic(w);
	return pmic_read_atomic(w, MT6359_RTC_AL_MTH) == val ? 0 : -EIO;
}

static void bg_fg_save_soc_atomic(struct begonia_wrap *w)
{
	int pct;

	if (!bg_fg.initialized)
		return;
	pct = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);
	pmic_update_atomic(w, MT6359_SYSTEM_INFO_CON0, BG_FG_CON0_MASK, pct << 9);
	/* RTC already unlocked by the shutdown path. Preserve the alarm
	 * month and existing validity bit. The PDN1 trigger commits both.
	 */
	if (pmic_read_atomic(w, MT6359_RTC_AL_MTH) >= 0x8000)
		pmic_update_atomic(w, MT6359_RTC_AL_MTH, BG_FG_RTC_UI_MASK, pct << 8);
}

static void __iomem *bg_rgu_base;

/* restart_prep_handler_list is called with NULL on 7.3. The reboot
 * notifier receives the real command before device shutdown.
 */
static int bg_restart_prepare(struct notifier_block *nb, unsigned long action, void *arg)
{
	struct begonia_wrap *w = container_of(nb, struct begonia_wrap, reboot_nb);
	const char *cmd = arg;
	u16 mask = MT6359_RTC_PDN1_RECOVERY | MT6359_RTC_PDN1_BYPASS |
		   MT6359_RTC_PDN1_FASTBOOT | MT6359_RTC_PDN1_KPOC;
	u16 val = 0;

	if (action != SYS_RESTART)
		return NOTIFY_DONE;
	guard(mutex)(&w->lock);
	bg_rtc_unlock_atomic(w);
	bg_fg_save_soc_atomic(w);

	if (cmd && (!strcmp(cmd, "bootloader") || !strcmp(cmd, "fastboot")))
		val = MT6359_RTC_PDN1_FASTBOOT;
	else if (cmd && !strcmp(cmd, "recovery"))
		val = MT6359_RTC_PDN1_RECOVERY;
	else if (cmd && !strcmp(cmd, "kpoc"))
		val = MT6359_RTC_PDN1_KPOC;
	else if (!cmd || strcmp(cmd, "charger"))
		val = MT6359_RTC_PDN1_BYPASS;

	pr_info("begonia-pwrap: restart_prepare cmd='%s' pdn1_val=%#x\n",
		cmd ? cmd : "", val);
	pmic_update_atomic(w, MT6359_RTC_PDN1, mask, val);
	bg_rtc_write_trigger_atomic(w);
	return NOTIFY_DONE;
}

static int bg_wdt_restart(struct sys_off_data *data)
{
	const char *cmd = data->cmd;
	bool bypass_pwrkey = true;
	u32 nonrst2, mode;

	if (!bg_rgu_base)
		return NOTIFY_DONE;

	if (cmd && (!strcmp(cmd, "bootloader") || !strcmp(cmd, "fastboot") ||
		    !strcmp(cmd, "recovery") || !strcmp(cmd, "kpoc") ||
		    !strcmp(cmd, "charger")))
		bypass_pwrkey = false;

	nonrst2 = readl(bg_rgu_base + 0x0024);
	if (bypass_pwrkey)
		nonrst2 |= BIT(13); /* MTK_WDT_NONRST2_BYPASS_PWR_KEY */
	else
		nonrst2 &= ~BIT(13);
	writel(nonrst2, bg_rgu_base + 0x0024);

	/* Kick WDT & clear stale status/latches before SW reset (matches stock mtk_wdt_v2.c) */
	writel(0x1971U, bg_rgu_base + 0x0008); /* MTK_WDT_RESTART_KEY */
	writel(0, bg_rgu_base + 0x0020);       /* clear MTK_WDT_NONRST_REG */
	writel(0x95000000U, bg_rgu_base + 0x0044); /* MTK_WDT_LATCH_CTL */
	writel(0x95000000U, bg_rgu_base + 0x0048); /* MTK_WDT_LATCH_CTL2 */

	mode = readl(bg_rgu_base + 0x0000);
	mode &= ~0x00f8U; /* clear DDR_RESERVE, DUAL_MODE, IRQ_LEVEL, EXTRA_CNT, IRQ */
	mode |= 0x22000004U; /* MTK_WDT_MODE_KEY | MTK_WDT_MODE_EXTEN */
	writel(mode, bg_rgu_base + 0x0000);
	wmb();
	udelay(100);
	writel(0x1209U, bg_rgu_base + 0x0014); /* MTK_WDT_SWRST_KEY */
	mdelay(1000);
	return NOTIFY_DONE;
}

static int bg_pmic_power_off(struct sys_off_data *data)
{
	struct begonia_wrap *w = data->cb_data;
	u16 mask = MT6359_RTC_PDN1_RECOVERY | MT6359_RTC_PDN1_BYPASS |
		   MT6359_RTC_PDN1_FASTBOOT | MT6359_RTC_PDN1_KPOC;

	pr_info("begonia-pwrap: power_off via MT6359 RTC_BBPU(PWREN=0) + RG_PWRHOLD=0\n");
	bg_rtc_unlock_atomic(w);
	bg_fg_save_soc_atomic(w);

	/* Clear reboot/fastboot/recovery flags so PMIC stays powered off */
	pmic_update_atomic(w, MT6359_RTC_PDN1, mask, 0);
	bg_rtc_write_trigger_atomic(w);

	/* MT6359 power-down: clear BBPU without PWREN, mask DOW alarm, drop PWRHOLD */
	pmic_update_atomic(w, MT6359_RTC_BBPU, 0xffff,
			   MT6359_RTC_BBPU_KEY | MT6359_RTC_BBPU_CLR);
	pmic_update_atomic(w, MT6359_RTC_AL_MASK, 0xffff, 0x0010);
	bg_rtc_write_trigger_atomic(w);

	pmic_update_atomic(w, MT6359_RTC_BBPU, 0xffff,
			   MT6359_RTC_BBPU_KEY | MT6359_RTC_BBPU_RELOAD);
	bg_rtc_write_trigger_atomic(w);

	/* Drop PMIC_POWER_HOLD(0): cuts PMIC power rails cleanly */
	pmic_update_atomic(w, MT6359_PPCCTL0, BIT(0), 0);
	mdelay(1000);
	return NOTIFY_DONE;
}

static int bg_fg_show(struct seq_file *m, void *unused)
{
	bg_fg_update(false);
	guard(mutex)(&bg_fg.lock);
	seq_printf(m, "rtc_pct %d checkpoint_rc %d\n", bg_fg.last_rtc_pct, checkpoint_rc);
	seq_printf(m, "car_raw 0x%08x\ncur_raw 0x%04x\nr_fg_01mohm %d\ncar_tune %d\nqmax_01mah %d\n",
		   bg_fg.raw_car, bg_fg.raw_current, bg_fg.r_fg_01mohm,
		   bg_fg.car_tune, bg_fg.qmax_01mah);
	seq_printf(m, "valid %d\nerrors %u\nsample_ms %lld\ncar_01mah %lld\nsoc_x100 %d\n",
		   bg_fg.fg_ok, bg_fg.errors, ktime_to_ms(bg_fg.last_sample),
		   bg_fg.last_car_01mah, bg_fg.soc_x100);
	seq_printf(m, "pwron_mv %d\nvbat_mv %d\ncurrent_ua %d\nmodel_ocv_01mv %d\nmodel_soc_x100 %d\n",
		   bg_fg.pwron_mv, bg_fg.mv, bg_fg.cur_ua, bg_fg.ocv_01mv, bg_fg.voltage_soc);
	seq_printf(m, "init_source %s\ninit_saved %d\ninit_rtc %d\ninit_ocv_soc %d\n",
		   bg_fg.init_source ? bg_fg.init_source : "none",
		   bg_fg.init_saved, bg_fg.init_rtc, bg_fg.init_ocv_soc);
	return 0;
}

/* Reuse the normal FGADC latch. Leave the Android polling sample,
 * charge accumulator and its timestamp unchanged. */
int bg_fg_diag_car(s64 *nah, bool fresh)
{
	s64 car;
	int ua, ret, old_cur;
	u32 raw, old_car;

	guard(mutex)(&bg_fg.lock);
	if (!bg_fg.initialized || !bg_fg.fg_ok || bg_fg.ext ||
	    !bg_fg.last_sample || !bg_fg.r_fg_01mohm)
		return -ENODATA;
	raw = bg_fg.raw_car;
	if (fresh) {
		old_car = raw;
		old_cur = bg_fg.raw_current;
		ret = bg_fg_read_hw(&car, &ua);
		raw = bg_fg.raw_car;
		bg_fg.raw_car = old_car;
		bg_fg.raw_current = old_cur;
		if (ret)
			return ret;
	}
	*nah = div_s64(((s64)(s32)raw + !!(raw & BIT(31))) * 85 * 50 *
		       bg_fg.car_tune, bg_fg.r_fg_01mohm * 1000);
	return 0;
}

void bg_fg_resume(void)
{
	bg_fg_update(true);
}

/* Must precede the board I2C lock: FG sampling reads CHG_STAT. */
int bg_fg_percent(void)
{
	bg_fg_update(false);
	guard(mutex)(&bg_fg.lock);
	if (!bg_fg.initialized || !bg_fg.fg_ok || !bg_fg.last_sample ||
	    ktime_ms_delta(ktime_get_boottime(), bg_fg.last_sample) > 3000)
		return -ENODATA;
	return (bg_fg.soc_x100 + 50) / 100;
}

void bg_fg_sample(void)
{
	bg_fg_update(false);
}

void bg_pwrap_power_changed(void)
{
	bg_fg_update(true);
	if (bg_usb_psy)
		power_supply_changed(bg_usb_psy);
	if (bg_bat_psy)
		power_supply_changed(bg_bat_psy);
}
EXPORT_SYMBOL(bg_pwrap_power_changed);

static int wrap_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *r = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct power_supply_config cfg = {};
	struct power_supply *supply, *bat;
	struct begonia_wrap *w;
	struct input_dev *input;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785") ||
	    !r || r->start != 0x1000d000 || resource_size(r) != 0x1000)
		return -ENODEV;
	w = devm_kzalloc(dev, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	mutex_init(&w->lock);
	w->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(w->base))
		return PTR_ERR(w->base);
	ret = pmic_read(w, 8);
	if (ret < 0 || (ret >> 8) != 0x59)
		return dev_err_probe(dev, ret < 0 ? ret : -ENODEV, "MT6359 ID unavailable\n");
	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "Begonia power key";
	input->id.bustype = BUS_HOST;
	input_set_drvdata(input, w);
	input_set_capability(input, EV_KEY, KEY_POWER);
	w->key = input;
	INIT_DELAYED_WORK(&w->key_work, power_poll);
	key_irq_init(pdev, w);
	input->open = power_open;
	input->close = power_close;
	ret = input_register_device(input);
	if (ret)
		return ret;
	cfg.drv_data = w;
	battery_wrap = w;
	supply = devm_power_supply_register(dev, &ext_supply, &cfg);
	if (IS_ERR(supply)) {
		battery_wrap = NULL;
		return PTR_ERR(supply);
	}
	bg_usb_psy = supply;
	proc_create_single("begonia_fg", 0400, NULL, bg_fg_show);
	cfg.attr_grp = bg_bat_groups;
	{
		struct device *mt_chg;
		struct device *bat_parent = dev;

		mt_chg = bus_find_device_by_name(&platform_bus_type, NULL, "mt_charger");
		if (mt_chg) {
			bat_parent = mt_chg;
		} else {
			struct platform_device *chg_pdev;

			chg_pdev = platform_device_register_simple("mt_charger",
								   PLATFORM_DEVID_NONE,
								   NULL, 0);
			if (!IS_ERR(chg_pdev))
				bat_parent = &chg_pdev->dev;
		}
		bat = power_supply_register(bat_parent, &bat_supply, &cfg);
		if (mt_chg)
			put_device(mt_chg);
	}
	if (IS_ERR(bat))
		dev_warn(dev, "read-only battery supply registration failed (%ld)\n",
			 PTR_ERR(bat));
	else
		bg_bat_psy = bat;

	bg_rgu_base = devm_ioremap(dev, 0x10007000UL, 0x1000);
	if (bg_rgu_base) {
		/* Mark RGU_STAGE_KERNEL (3) in NONRST2[31:29], matching stock mtk_wdt_v2.c */
		u32 nr2 = readl(bg_rgu_base + 0x0024);

		nr2 = (nr2 & ~(0x7U << 29)) | (0x3U << 29);
		writel(nr2, bg_rgu_base + 0x0024);
	}
	w->reboot_nb.notifier_call = bg_restart_prepare;
	if (devm_register_reboot_notifier(dev, &w->reboot_nb))
		dev_warn(dev, "RTC reboot mode unavailable\n");
	devm_register_sys_off_handler(dev, SYS_OFF_MODE_RESTART,
				      SYS_OFF_PRIO_HIGH, bg_wdt_restart, w);
	devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF,
				      SYS_OFF_PRIO_HIGH, bg_pmic_power_off, w);
	return 0;
}

static const struct of_device_id wrap_match[] = {
	{ .compatible = "mediatek,mt6785-pwrap" }, {}
};
static struct platform_driver wrap_driver = {
	.probe = wrap_probe,
	.driver = { .suppress_bind_attrs = true, .name = "begonia-pwrap", .of_match_table = wrap_match },
};
builtin_platform_driver(wrap_driver);

/* AUXADC one-shot requests only. No regulator, calibration or fuel gauge writes. */
static int adc(struct begonia_wrap *w, bool ntc)
{
	int v, i;
	u32 raw;

	{
		guard(mutex)(&w->lock);
		if (w->late || wait_state(w, 0, &raw))
			return -EBUSY;
		writel(BIT(31) | (0x1108u >> 1) << 16 | (ntc ? 8 : 1), w->base+0xc20);
		if (wait_state(w, 0, &raw))
			return -ETIMEDOUT;
	}
	usleep_range(1300, 1600);
	for (i = 0; i < 32; i++) {
		v = pmic_read(w, ntc ? 0x108e : 0x1088);
		if (v < 0)
			return v;
		if (v & BIT(15))
			return ntc ? (v & 4095)*4500/4096 : (v & 32767)*6300/32768;
		usleep_range(100, 150);
	}
	return -ETIMEDOUT;
}

int bg_battery(int *mv, int *deci, int *ext)
{
	static const int ntc[] = {195652,148171,113347,87559,68237,53650,42506,
		33892,27219,22021,17926,14674,12081,10000,8315,6948,5834,4917,4161,3535,3014};
	struct begonia_wrap *w = battery_wrap;
	int i, v, ohm;

	if (!w)
		return -ENODEV;
	v = pmic_read(w, 0xa88);
	if (v < 0)
		return v;
	*ext = v & 1;
	*mv = adc(w, false);
	v = adc(w, true);
	if (v <= 0 || v >= 2800 || *mv < 2700 || *mv > 4600)
		return -ENODATA;
	ohm = 24000*v/(2800-v);
	for (i = 0; i < ARRAY_SIZE(ntc)-1; i++)
		if (ohm <= ntc[i] && ohm >= ntc[i+1]) {
			*deci = -400 + i*50 + (ntc[i]-ohm)*50/(ntc[i]-ntc[i+1]);
			return 0;
		}
	return -ERANGE;
}

bool bg_key_irq_ready(void)
{
	struct begonia_wrap *w = battery_wrap;

	return w && READ_ONCE(w->armed) && !READ_ONCE(w->failed) &&
	       READ_ONCE(w->seen) == PSC_KEYS;
}

int bg_pmic_read(u16 addr)
{
	struct begonia_wrap *w = battery_wrap;

	if (!w)
		return -ENODEV;
	return pmic_read(w, addr);
}

int bg_pmic_update(u16 addr, u16 mask, u16 val)
{
	struct begonia_wrap *w = battery_wrap;
	int cur;
	u16 next;
	u32 raw;

	if (!w)
		return -ENODEV;
	guard(mutex)(&w->lock);
	cur = pmic_read_locked(w, addr);
	if (cur == 0xffff)
		return -EIO;
	if (cur < 0)
		return cur;
	next = ((u16)cur & ~mask) | (val & mask);
	if (w->late || wait_state(w, 0, &raw))
		return -EBUSY;
	writel(BIT(31) | (((u32)addr >> 1) << 16) | next, w->base + 0xc20);
	return wait_state(w, 0, &raw);
}

/* Dedicated CW09 SET/CLR ports, never modify another XO or the mode. */
int bg_ufs_xo(bool on)
{
	struct begonia_wrap *w = battery_wrap;
	u32 val;
	int ret;

	if (!w)
		return -ENODEV;
	scoped_guard(mutex, &w->lock) {
		if (w->late || wait_state(w, 0, &val))
			return -EBUSY;
		writel(BIT(31) | ((on ? 0x7a0U : 0x7a2U) << 15) | BIT(14),
		       w->base + 0xc20);
		if (wait_state(w, 0, &val))
			return -ETIMEDOUT;
	}
	if (on)
		usleep_range(400, 500);
	ret = pmic_read(w, 0x79e);
	return ret >= 0 && !!(ret & BIT(14)) == on ? 0 : -EIO;
}
