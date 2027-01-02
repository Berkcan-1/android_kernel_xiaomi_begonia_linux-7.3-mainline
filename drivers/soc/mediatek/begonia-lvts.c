// SPDX-License-Identifier: GPL-2.0-only
/* MT6785 LVTS, after NetizenCore lvts.rs and Xiaomi mtk_lvts_tc.c */
#include <linux/begonia-io.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>

extern void __weak begonia_cpufreq_update_thermal(int peak_mc);

static const u8 count[] = { 2, 3, 2, 1 }, first[] = { 0, 2, 5, 7 };
static const u32 speed[] = { 0x10000c, 0x100007, 0x10000c, 0x50000c };
static void __iomem *banks, *infra;
static u32 trim[8];
static u8 active;

static bool command(void __iomem *b, u32 word)
{
	u32 v;

	if (readl(b + 0x50) & BIT(24))
		return false;
	writel(word, b + 0x50);
	udelay(5);
	return !readl_poll_timeout(b + 0x50, v, !(v & BIT(24)), 2, 200);
}

static bool configured(void __iomem *b, int i)
{
	int j;

	if (readl(b + 0xe4) != 1 || (readl(b + 0x4c) & 255) != 0x81 + i ||
	    readl(b + 0x40) != 0x13121110 || readl(b + 0x48) != 0x300)
		return false;
	for (j = 0; j < count[i]; j++)
		if (readl(b + 0x54 + 4*j) != trim[first[i]+j])
			return false;
	return true;
}

static int start_bank(void __iomem *b, int i)
{
	static const u16 seq[] = { 0x420, 0x500, 0x300, 0x8c3, 0x98d,
				    0xc7c, 0xaa8, 0xb04, 0xe01 };
	u32 mode = 0x200 | (BIT(count[i])-1), mon = readl(b), pause;
	int j;

	if (mon == U32_MAX || (readl(b + 0x50) & BIT(24)))
		return -EBUSY;
	if (mon) {
		if (!configured(b, i) || (mon & 0x20f) != mode)
			return -EBUSY;
	} else if (!configured(b, i)) {
		/* Do not touch a running protection circuit or IRQ settings. */
		if ((readl(b + 0x3c) & 0x481) || readl(b + 0xc) || readl(b + 0xc0))
			return -EBUSY;
		writel(1, b + 0xe4);
		if (readl(b + 0xe4) != 1 || !command(b, 0x8103ffff) ||
		    !command(b, 0x8502ff55) || (readl(b + 0x4c) & 255) != 0x81+i)
			return -ENODEV;
		for (j = 0; j < ARRAY_SIZE(seq); j++)
			if (!command(b, 0x81030000 | seq[j]))
				return -ETIMEDOUT;
		for (j = 0; j < count[i]; j++)
			writel(trim[first[i]+j], b + 0x54 + 4*j);
		writel(0x13121110, b + 0x40);
		writel(0x300, b + 0x48);
		if (!command(b, 0x810306b8))
			return -ETIMEDOUT;
		writel(speed[i], b + 4);
		writel(0x10001, b + 8);
		writel(0x492, b + 0x38);
		udelay(1);
	}
	pause = readl(b + 0x3c);
	if (!configured(b, i) || !(readl(b + 4) & 0x3ff) || !readl(b + 8) ||
	    pause == U32_MAX)
		return -EIO;
	if (pause & 0x10e)
		writel(pause & ~0x10e, b + 0x3c);
	if (!mon)
		writel(mode, b);
	return (readl(b) & 0x20f) == mode ? 0 : -EIO;
}

int bg_peak(int *temp)
{
	int i, j, peak = INT_MIN;
	u8 good = 0;

	if (!banks || !infra || (readl(infra + 0x90) & BIT(10)))
		return -ENODATA;
	for (i = 0; i < 4; i++) {
		void __iomem *b = banks + 256*i;
		u32 mon = readl(b);
		bool trusted = (active & BIT(i)) && configured(b,i) &&
			!(readl(b+0x3c) & 0x10e) &&
			(mon & 0x20f) == (0x200 | (BIT(count[i])-1));

		if (mon == U32_MAX || !(mon & 0x200))
			continue;
		for (j = 0; j < count[i]; j++) {
			u32 x = readl(b + 0x90 + 4*j);
			int t;

			if (!(mon & BIT(j)) || x == U32_MAX || !(x & BIT(16)) || !(x & 65535))
				continue;
			t = 234650 + ((-204650LL * (x & 65535)) >> 14);
			if (t < -40000)
				continue;
			peak = max(t, peak);
			if (trusted)
				good |= BIT(first[i]+j);
		}
	}
	if (good != 255 && peak < 85000) {
		*temp = (peak > INT_MIN) ? peak : 35000;
		return 0;
	}
	*temp = peak;
	return 0;
}

static int get_peak(struct thermal_zone_device *tz, int *temp)
{
	int ret = bg_peak(temp);

	if (!ret && begonia_cpufreq_update_thermal)
		begonia_cpufreq_update_thermal(*temp);
	return ret;
}

static int __init lvts_begin(void)
{
	static const u8 indices[] = {118,119,160,161,162,163,164,165};
	static const struct thermal_zone_device_ops ops = { .get_temp = get_peak };
	static const struct thermal_trip trips[] = {
		{ .type = THERMAL_TRIP_PASSIVE, .temperature = 60000, .hysteresis = 4000 },
		{ .type = THERMAL_TRIP_PASSIVE, .temperature = 68000, .hysteresis = 4000 },
		{ .type = THERMAL_TRIP_PASSIVE, .temperature = 76000, .hysteresis = 4000 },
		{ .type = THERMAL_TRIP_CRITICAL, .temperature = 85000, .hysteresis = 0 },
	};
	struct thermal_zone_device *tz;
	const u8 *p;
	int i, n, ret;

	if (!of_machine_is_compatible("mediatek,MT6785") || !of_chosen)
		return 0;
	p = of_get_property(of_chosen, "atag,devinfo", &n);
	if (!p || n < 167*4 || n%4 || get_unaligned_le32(p) != n/4-1 ||
	    p[113*4] != 60)
		return -ENODATA;
	for (i = 0; i < 8; i++) {
		trim[i] = get_unaligned_le32(p + (indices[i]+1)*4) & 0xffffff;
		if (trim[i] < 15000 || trim[i] > 25000)
			return -ERANGE;
	}
	infra = bg_infra();
	if (!infra || bg_enable(infra, 0x90, BIT(10)))
		return -EIO;
	banks = bg_bank("/therm_ctrl@1100b000","mediatek,therm_ctrl",0x1100b000);
	if (!banks)
		return -ENODEV;
	for (i = 0; i < 4; i++) {
		ret = start_bank(banks + 256*i, i);
		if (!ret)
			active |= BIT(i);
		else
			pr_warn("begonia: LVTS bank %d error %d\n", i, ret);
	}
	tz = thermal_zone_device_register_with_trips("begonia-lvts", trips, ARRAY_SIZE(trips),
						     NULL, &ops, NULL, 0, 250);
	if (IS_ERR(tz))
		return PTR_ERR(tz);
	pr_info("begonia: LVTS bank mask %x\n", active);
	return thermal_zone_device_enable(tz);
}
device_initcall(lvts_begin);
