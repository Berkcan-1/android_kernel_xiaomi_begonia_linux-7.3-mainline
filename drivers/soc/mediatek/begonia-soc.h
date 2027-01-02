/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef BEGONIA_SOC_H
#define BEGONIA_SOC_H

/* The gauge stores raw capacity in SYSTEM_INFO and UI capacity separately
 * in RTC_AL_MTH. A previous kernel's private bit 8 is not a freshness tag.
 * Inputs and output use hundredths of one percent except saved integers.
 */
/* Stock keeps UI and raw SOC separately. A charger-biased PWRON
 * conversion can disagree with both. Check the live, compensated
 * voltage and the two independent retention flags before trusting UI.
 */
static inline bool bg_ui_pair(int rtc, int raw, bool retained, bool valid,
			      int mv, int low, int high)
{
	return retained && valid && mv >= 3500 && mv <= 4420 &&
	       rtc > 0 && rtc <= 100 && raw > 0 && raw <= 100 &&
	       abs(raw - rtc) <= 10 && raw * 100 >= low && raw * 100 <= high &&
	       rtc * 100 >= low && rtc * 100 <= high;
}

/* A stock UI checkpoint and raw estimate need not agree. When
 * they diverge, accept UI only if the live compensated measurement
 * independently supports it and both records fit the loaded cell.
 * Do not extend this exception to empty/full or heavy-load samples.
 */
static inline bool bg_live_ui(int rtc, int raw, bool retained, bool valid,
			      int mv, int low, int high, int live, int ua)
{
	return retained && valid && mv >= 3500 && mv <= 4250 &&
	       rtc >= 10 && rtc <= 90 && raw > 0 && raw <= 100 &&
	       abs(ua) <= 500000 && abs(live - rtc * 100) <= 800 &&
	       abs(raw - rtc) > 10 && abs(raw - rtc) <= 20 &&
	       raw * 100 >= low && raw * 100 <= high &&
	       rtc * 100 >= low && rtc * 100 <= high;
}

/* RTC_AL_MTH survives a PMIC counter reset. Never substitute an old
 * checkpoint after a long battery removal, a failed gauge read or
 * outside the validated mid-cell voltage window. */
static inline bool bg_checkpoint(int ui, int raw, bool valid, bool present,
				int absent_time, int mv, int low, int high,
				int ua, long long car)
{
	if (ui < 5 || ui > 95 || mv < 3500 || mv > 4250 ||
	    abs(ua) > 1000000)
		return false;
	/* A matching RTC and CON0 pair is only valid when it stays
	 * inside the tightened OCV window; do not add extra margin
	 * that lets a stale percentage lock across reboots. */
	if (valid)
		return raw == ui && ui * 100 >= low && ui * 100 <= high;
	/* Cold PMIC reset with zero absence time and a freshly reset
	 * accumulator. Allow 1.5 points below the voltage-derived floor
	 * only for a midrange UI and modest load. */
	if (!present && !absent_time && !raw && car >= -10 && car <= 10 &&
	    ui >= 20 && ui <= 75 && abs(ua) <= 500000 &&
	    ui * 100 >= low - 150 && ui * 100 <= high)
		return true;
	if (ui * 100 < low || ui * 100 > high)
		return false;
	return (present || absent_time == 0) && raw == 0 &&
	       car >= -100 && car <= 100;
}

static inline int bg_initial_soc(int ocv, int rtc, int saved, bool retained,
				 bool warm_match, bool *from_rtc, bool *from_con0)
{
	*from_rtc = false;
	*from_con0 = false;
	/* During a warm reboot, require two matching stores within a tight
	 * bound of the compensated OCV estimate.
	 */
	if (warm_match && saved == rtc && saved > 0 && saved <= 100 &&
	    abs(saved * 100 - ocv) <= 800) {
		*from_con0 = true;
		return saved * 100;
	}
	if (retained && rtc > 0 && rtc <= 100 && abs(rtc * 100 - ocv) <= 600) {
		*from_rtc = true;
		return rtc * 100;
	}
	/* Caller supplies zero unless the independent BAT_PLUG_STATUS is set. */
	if (saved > 0 && saved <= 100 && abs(saved * 100 - ocv) <= 500) {
		*from_con0 = true;
		return saved * 100;
	}
	return ocv;
}
#endif
