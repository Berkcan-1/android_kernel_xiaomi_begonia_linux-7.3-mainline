/* SPDX-License-Identifier: GPL-2.0-only */
/* Conservative NetizenCore bench profile. Never request charging from off. */
static inline int allow_existing(int valid, int ext, int mv, int deci, int mc)
{
	return valid && ext == 1 && mv >= 3200 && mv < 4350 &&
	       deci >= 50 && deci < 430 && mc >= -20000 && mc < 70000;
}
static inline int too_hot(int mc, int deci)
{
	return mc >= 85000 || deci >= 500;
}

/* These caps can only reduce the original HVDCP target. The stock
 * warm/weak-source, voltage and 80% taper guards still apply. */
static inline int bg_hv_soc_cap(int pct, int requested)
{
	int cap = pct >= 70 ? 0x2c : pct >= 60 ? 0x38 : 0x4c;

	return requested < cap ? requested : cap;
}

enum bg_rate { BG_NORMAL, BG_TAPER, BG_STOP };
struct bg_charge_latch { bool full, slow; };

static inline enum bg_rate bg_charge_rate(struct bg_charge_latch *l,
					  int pct, int mv)
{
	/* Latch full even when the voltage guard also trips. Only a
	 * subsequent valid sample at or below 95% can permit a restart. */
	if (pct == 100)
		l->full = true;
	if (pct < 1 || pct > 100 || mv < 3000 || mv >= 4420)
		return BG_STOP;
	if (pct <= 95)
		l->full = false;
	l->slow = pct >= 80 || mv >= 4200 ||
		  (l->slow && (pct > 78 || mv > 4100));
	return l->full ? BG_STOP : l->slow ? BG_TAPER : BG_NORMAL;
}
