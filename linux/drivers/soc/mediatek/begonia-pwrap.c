// SPDX-License-Identifier: GPL-2.0-only
/* MT6359 ID, CHRDET and power button via LK-initialised MT6785 WACS2.
 * Register layout: Suzaku pwrap_hal.h, read protocol: NetizenCore power.rs.
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/begonia-io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>

struct begonia_wrap {
	void __iomem *base;
	struct mutex lock;
	bool late;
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

static int pmic_read(struct begonia_wrap *w, u16 addr)
{
	u32 val;
	int ret;

	guard(mutex)(&w->lock);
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
	return (val & 0xffff) == 0xffff ? -EIO : (int)(val & 0xffff);
}

static void power_poll(struct input_dev *input)
{
	int status = pmic_read(input_get_drvdata(input), 0x2a);

	if (status >= 0) {
		input_report_key(input, KEY_POWER, !(status & BIT(1)));
		input_sync(input);
	}
}

extern int bg_mt6360_charger_status(int *vbus_gd, int *chg_stat);

static int online(struct power_supply *supply, enum power_supply_property prop,
		  union power_supply_propval *val)
{
	int vbus_gd = 0, status;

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

static const enum power_supply_property props[] = { POWER_SUPPLY_PROP_ONLINE };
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
#define BG_FG_SAVED_VALID	BIT(8)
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
	s64 car_rem;
	int soc_x100;		/* 100..10000 => 1.00%..100.00% */
	int last_saved_pct;
	int mv;
	int deci;
	int ext;
	int chg_stat;		/* MT6360 0x4a[7:6]: 0=ready, 1=chg, 2=done, 3=fault */
	int cur_ua;		/* signed: +charging, -discharging */
	unsigned long last_jiffies;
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

	car_lo = bg_pmic_read(MT6359_FGADC_CAR_CON0);
	car_hi = bg_pmic_read(MT6359_FGADC_CAR_CON1);
	cur_raw = bg_pmic_read(MT6359_FGADC_CUR_CON0);
	iavg_lo = bg_pmic_read(MT6359_FGADC_IAVG_CON0);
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

	if (car_lo < 0 || car_hi < 0 || cur_raw < 0)
		return -EIO;

	/* Convert 32-bit CAR (0.085 uAh/LSB) to signed 0.1 mAh */
	ucar = (car_lo & 0xffffu) | ((car_hi & 0x7fffu) << 16);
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
		s32 scur = (s16)cur_raw;

		ua = div_s64((s64)scur * 610352LL, 1000LL);
	}
	ua = div_s64(ua * 50LL * bg_fg.car_tune, (s64)bg_fg.r_fg_01mohm * 1000LL);
	*cur_ua = (int)clamp_t(s64, ua, -6000000, 6000000);
	return 0;
}

static void bg_fg_update(bool force)
{
	int mv = 0, deci = 0, ext = 0, cur_ua = 0, vbus_gd = 0, chg_stat = 0;
	int rint_01mohm = 1200, ocv_01mv, ocv_soc_x100, pct;
	s64 car_01mah = 0;
	int hw_ret;

	guard(mutex)(&bg_fg.lock);

	if (bg_fg.initialized && !force &&
	    time_before(jiffies, bg_fg.last_jiffies + 2 * HZ))
		return;

	bg_fg_load_dt();

	if (bg_battery(&mv, &deci, &ext)) {
		if (!bg_fg.initialized) {
			bg_fg.mv = 3900;
			bg_fg.deci = 280;
			bg_fg.ext = 0;
			bg_fg.cur_ua = -200000;
			bg_fg.soc_x100 = 5000;
		}
		return;
	}

	if (!bg_mt6360_charger_status(&vbus_gd, &chg_stat))
		ext = vbus_gd;
	else
		chg_stat = (ext && bg_charging_enabled) ? 1 : 0;

	hw_ret = bg_fg_read_hw(&car_01mah, &cur_ua);
	if (hw_ret) {
		cur_ua = (ext && bg_charging_enabled) ? 450000 : -250000;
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

		bool saved_valid = (sysinfo >= 0) && !!(sysinfo & BG_FG_SAVED_VALID);

		/* Prefer hardware pre-load OCV latched by MT6359 at power-on
		 * (before CPU/screen/modem boot load drags VBAT down).
		 */
		if (pwron_mv >= 3000 && pwron_mv <= 4450)
			boot_ocv_01mv = pwron_mv * 10;
		else if (zcv_mv >= 3000 && zcv_mv <= 4450)
			boot_ocv_01mv = zcv_mv * 10;
		boot_soc_x100 = bg_fg_lookup_ocv(boot_ocv_01mv, NULL);

		/* If our own kernel saved SOC before reboot/shutdown, trust it
		 * across warm reboots (where PWRON_PCHR is not refreshed and
		 * boot load pulls VBAT down to ~3.70V).
		 */
		if (saved_valid && saved_soc >= 1 && saved_soc <= 100 && mv >= 3400) {
			bg_fg.soc_x100 = saved_soc * 100;
		} else if (saved_soc >= 1 && saved_soc <= 100 &&
			   abs(saved_soc * 100 - boot_soc_x100) <= 800) {
			bg_fg.soc_x100 = saved_soc * 100;
		} else {
			bg_fg.soc_x100 = boot_soc_x100;
		}
		bg_fg.fg_ok = (hw_ret == 0);
		bg_fg.last_car_01mah = car_01mah;
		bg_fg.car_rem = 0;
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

		/* Monotonic, Coulomb-counter-driven SOC with very gentle relaxed-cell
		 * drift correction: never drop SOC while actively charging, and never
		 * jump SOC upward while discharging.
		 */
		if (ext && chg_stat == 2) {
			if (bg_fg.soc_x100 < 10000)
				bg_fg.soc_x100 = min(10000, bg_fg.soc_x100 + 5);
		} else if (ext && bg_charging_enabled && mv >= 4365 &&
		    cur_ua > 0 && cur_ua < 200000) {
			if (bg_fg.soc_x100 < 10000)
				bg_fg.soc_x100 = min(10000, bg_fg.soc_x100 + 5);
		} else if (!ext && mv <= 3400 && cur_ua < 0) {
			if (bg_fg.soc_x100 > 100)
				bg_fg.soc_x100 = max(100, bg_fg.soc_x100 - 10);
		} else if (abs(cur_ua) < 150000 && ocv_01mv > 35500 && ocv_01mv < 43000) {
			int err = ocv_soc_x100 - bg_fg.soc_x100;

			if (err > 300 && ext && cur_ua >= 0)
				bg_fg.soc_x100 += 2;
			else if (err < -300 && !ext && cur_ua <= 0)
				bg_fg.soc_x100 -= 2;
		}
	} else {
		/* Fallback if FGADC temporarily unavailable: slow OCV tracking */
		int err = ocv_soc_x100 - bg_fg.soc_x100;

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
	bg_fg.last_jiffies = jiffies;

	pct = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);
	if (pct != bg_fg.last_saved_pct) {
		bg_fg.last_saved_pct = pct;
		bg_pmic_update(MT6359_SYSTEM_INFO_CON0, (0x7f << 9) | BG_FG_SAVED_VALID,
			       (((u16)pct & 0x7f) << 9) | BG_FG_SAVED_VALID);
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
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = 1;
		return 0;
	default:
		break;
	}

	bg_fg_update(false);

	switch (prop) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = bg_fg.mv * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = bg_fg.cur_ua;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = bg_fg.deci;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		if (bg_fg.ext) {
			int pct = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);

			if (bg_fg.chg_stat == 2 || (pct >= 100 && bg_fg.cur_ua < 150000))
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
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};
static const struct power_supply_desc bat_supply = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = bat_props,
	.num_properties = ARRAY_SIZE(bat_props),
	.get_property = battery_prop,
};

static struct begonia_wrap *battery_wrap;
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

static void bg_fg_save_soc_atomic(struct begonia_wrap *w)
{
	int pct;

	if (!bg_fg.initialized)
		return;
	pct = clamp((bg_fg.soc_x100 + 50) / 100, 1, 100);
	pmic_update_atomic(w, MT6359_SYSTEM_INFO_CON0, (0x7f << 9) | BG_FG_SAVED_VALID,
			   (((u16)pct & 0x7f) << 9) | BG_FG_SAVED_VALID);
}

static void __iomem *bg_rgu_base;

static int bg_restart_prepare(struct sys_off_data *data)
{
	struct begonia_wrap *w = data->cb_data;
	const char *cmd = data->cmd;
	u16 mask = MT6359_RTC_PDN1_RECOVERY | MT6359_RTC_PDN1_BYPASS |
		   MT6359_RTC_PDN1_FASTBOOT | MT6359_RTC_PDN1_KPOC;
	u16 val = 0;

	bg_fg_save_soc_atomic(w);
	bg_rtc_unlock_atomic(w);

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
	bg_fg_save_soc_atomic(w);
	bg_rtc_unlock_atomic(w);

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
	ret = input_setup_polling(input, power_poll);
	if (ret)
		return ret;
	input_set_poll_interval(input, 80);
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
	devm_register_sys_off_handler(dev, SYS_OFF_MODE_RESTART_PREPARE,
				      SYS_OFF_PRIO_HIGH, bg_restart_prepare, w);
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
	cur = pmic_read(w, addr);
	if (cur < 0)
		return cur;
	next = ((u16)cur & ~mask) | (val & mask);
	guard(mutex)(&w->lock);
	if (w->late || wait_state(w, 0, &raw))
		return -EBUSY;
	writel(BIT(31) | (((u32)addr >> 1) << 16) | next, w->base + 0xc20);
	return wait_state(w, 0, &raw);
}
