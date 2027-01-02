// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 LK handoff: allow Android SystemSuspend to freeze userspace and
 * suspend devices, but keep the ARM timer, PWRAP and TOPRGU alive. The
 * SPM path is selected only after a real s2idle cycle.
 */
#define pr_fmt(fmt) "begonia-sleep: " fmt

#include <linux/begonia-io.h>
#include <linux/pm_wakeup.h>
#include <linux/hrtimer.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/suspend.h>
#include <trace/events/alarmtimer.h>
#include "begonia-sleep.h"

static DEFINE_MUTEX(sleep_lock);
static unsigned int blockers = BG_SCREEN_ACTIVE | BG_POWER_UNSAFE | BG_KEY_UNREADY;
static struct wakeup_source *guard_ws, *key_ws, *alarm_ws, *retry_ws;
static bool ready;
static ktime_t entered;
static ktime_t sample_start;
static s64 last_charge, off_ms, off_nah, long_ms, long_nah;
static unsigned int off_samples;
static bool short_sleep;
static atomic64_t sleep_ms, sleep_count, key_events, alarm_events;

void bg_sleep_block(unsigned int reason, bool block)
{
	unsigned int old;

	guard(mutex)(&sleep_lock);
	old = blockers;
	WRITE_ONCE(blockers, block ? old | reason : old & ~reason);
	if (blockers & (BG_SCREEN_ACTIVE | BG_POWER_UNSAFE))
		sample_start = 0;
	if (!ready)
		return;
	if (!old && blockers) {
		__pm_stay_awake(guard_ws);
		pm_system_wakeup();
	} else if (old && !blockers) {
		__pm_relax(guard_ws);
	}
}

/* Count only contiguous, successful hardware samples on battery with
 * the screen dark. Do not infer drain from the SOC estimate or USB current.
 */
void bg_sleep_charge(bool valid, s64 car_nah)
{
	ktime_t now = ktime_get_boottime();
	s64 delta, ms;

	guard(mutex)(&sleep_lock);
	if (!valid || (blockers & (BG_SCREEN_ACTIVE | BG_POWER_UNSAFE))) {
		sample_start = 0;
		return;
	}

	delta = last_charge - car_nah;
	ms = ktime_ms_delta(now, sample_start);
	if (sample_start && ms > 0 && ms < 90000 && abs(delta) <= 500000000) {
		off_ms += ms;
		off_nah += delta;
		if (ms >= 10000) {
			long_ms += ms;
			long_nah += delta;
			pr_info("long sample ms=%lld used_nah=%lld avg_ua=%lld\n",
				ms, delta, div_s64(delta * 3600, (s32)ms));
		}
		off_samples++;
	}
	last_charge = car_nah;
	sample_start = now;
}

void bg_power_key_event(void)
{
	atomic64_inc(&key_events);
	pm_wakeup_ws_event(key_ws, 1500, true);
}

/*
 * No wake RTC is registered. With WFI and no cpuidle tick freeze, Android
 * CLOCK_{REALTIME,BOOTTIME}_ALARM timerfds still expire. A normal hrtimer
 * interrupt alone won't break s2idle_enter() or thaw the alarm receiver.
 */
static void bg_alarm(void *data, struct alarm *alarm, ktime_t now)
{
	if (READ_ONCE(blockers) & BG_SCREEN_ACTIVE)
		return;
	atomic64_inc(&alarm_events);
	pm_wakeup_ws_event(alarm_ws, 1000, true);
}

bool bg_spm_allowed(void)
{
	/* Require an actual s2idle cycle on this boot before a trial. */
	return READ_ONCE(ready) && !READ_ONCE(blockers) &&
	       atomic64_read(&sleep_ms) >= 1000;
}

static int bg_sleep_begin(void)
{
	guard(mutex)(&sleep_lock);
	short_sleep = true;
	if (!ready || blockers)
		return -EBUSY;
	bg_kick_wdt();
	return 0;
}

static struct hrtimer qualify;
static atomic_t qualify_wakes = ATOMIC_INIT(0);

static enum hrtimer_restart qualify_wake(struct hrtimer *timer)
{
	atomic_inc(&qualify_wakes);
	pm_wakeup_ws_event(retry_ws, 250, true);
	return HRTIMER_NORESTART;
}

static void bg_sleep_check(void)
{
	if (!entered) {
		entered = ktime_get_boottime();
		/* Never spin if platform checks cannot complete. */
		if (bg_spm_need_check() && atomic_read(&qualify_wakes) < 3)
			hrtimer_start(&qualify, ms_to_ktime(1350), HRTIMER_MODE_REL);
	}
}

static void bg_sleep_restore(void)
{
	s64 ms = 0;

	hrtimer_cancel(&qualify);
	bg_kick_wdt();
	if (entered) {
		ms = ktime_ms_delta(ktime_get_boottime(), entered);
		atomic64_add(ms, &sleep_ms);
		atomic64_inc(&sleep_count);
		entered = 0;
	}
	short_sleep = ms < 1000;
}

static void bg_sleep_end(void)
{
	hrtimer_cancel(&qualify);
	/* Back off on a rejected device suspend or an immediate wake IRQ. */
	if (short_sleep && retry_ws)
		__pm_wakeup_event(retry_ws, 2000);
	else if (!short_sleep)
		bg_spm_idle_complete();
}

static const struct platform_s2idle_ops bg_sleep_ops = {
	.begin = bg_sleep_begin,
	.check = bg_sleep_check,
	.restore_early = bg_sleep_restore,
	.end = bg_sleep_end,
};

static int bg_sleep_show(struct seq_file *m, void *unused)
{
	bg_spm_stats(m);
	bg_board_stats(m);
	bg_bl_stats(m);
	guard(mutex)(&sleep_lock);
	seq_printf(m, "ready %d\nscreen_on %d\npower_block %d\nkey_block %d\n",
		   ready, !!(blockers & BG_SCREEN_ACTIVE),
		   !!(blockers & BG_POWER_UNSAFE), !!(blockers & BG_KEY_UNREADY));
	seq_printf(m, "qualify_wakes %d\n", atomic_read(&qualify_wakes));
	seq_printf(m, "cycles %lld\ns2idle_ms %lld\nkey_events %lld\nalarm_events %lld\n",
		   atomic64_read(&sleep_count), atomic64_read(&sleep_ms),
		   atomic64_read(&key_events), atomic64_read(&alarm_events));
	seq_printf(m, "off_sample_ms %lld\noff_used_uah %lld\noff_samples %u\n",
		   off_ms, div_s64(off_nah, 1000), off_samples);
	seq_printf(m, "long_ms %lld\nlong_nah %lld\n", long_ms, long_nah);
	return 0;
}

static int __init bg_sleep_init(void)
{
	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	hrtimer_setup(&qualify, qualify_wake, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	s2idle_set_ops(&bg_sleep_ops);
	proc_create_single("begonia_sleep", 0444, NULL, bg_sleep_show);
	guard_ws = wakeup_source_register(NULL, "begonia-guard");
	if (!guard_ws)
		return -ENOMEM;
	__pm_stay_awake(guard_ws);
	key_ws = wakeup_source_register(NULL, "begonia-power-key");
	alarm_ws = wakeup_source_register(NULL, "begonia-alarm");
	retry_ws = wakeup_source_register(NULL, "begonia-retry");

	/* Fail closed if a future config can freeze the poller or the timer. */
	if (!key_ws || !alarm_ws || !retry_ws || IS_ENABLED(CONFIG_CPU_IDLE) ||
	    !IS_ENABLED(CONFIG_SUSPEND) || !IS_ENABLED(CONFIG_ARM_ARCH_TIMER) ||
	    !IS_ENABLED(CONFIG_TRACEPOINTS) || !pm_suspend_default_s2idle() ||
	    register_trace_alarmtimer_fired(bg_alarm, NULL)) {
		pr_err("wake support incomplete, retaining guard\n");
		return -ENODEV;
	}

	bg_spm_init();
	guard(mutex)(&sleep_lock);
	ready = true;
	if (!blockers)
		__pm_relax(guard_ws);
	pr_info("guarded s2idle enabled\n");
	return 0;
}
late_initcall_sync(bg_sleep_init);
