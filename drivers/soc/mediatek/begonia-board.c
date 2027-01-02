// SPDX-License-Identifier: GPL-2.0-only
/* Limited MT6785 v2 FIFO access on LK-configured buses 0, 5 and 8.
 * NetizenCore i2c.rs, charge.rs, display.rs. Single built-in board owner.
 */
#include <linux/begonia-io.h>
#include <linux/backlight.h>
#include <linux/proc_fs.h>
#include <linux/leds.h>
#include <linux/suspend.h>
#include "begonia-sleep.h"
#include <linux/reboot.h>
#include <linux/sched/debug.h>
#include <linux/sched/signal.h>
#include <linux/string.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>
#include "begonia-policy.h"

struct port {
	const char *path, *target;
	u32 base, pin, shift, reg, gate, addr;
	void __iomem *io;
	bool failed;
};
static struct port main_chg = {"/i2c5@11016000","mediatek,subpmic",0x11016000,0x330,16,0xac,BIT(18),0x34};
static struct port aux = {"/i2c8@1101b000","qcom,smb1351-charger",0x1101b000,0x430,8,0xc8,BIT(23),0x1d};
static struct port bl = {"/i2c0@11007000","mediatek,i2c_lcd_bias",0x11007000,0x360,12,0x90,BIT(11),0x11};
static void __iomem *infra, *gpio, *top;
static DEFINE_MUTEX(bg_i2c5_lock);
static bool bg_mt6360_present;


static bool ready(struct port *p)
{
	u32 parent = readl(top + 0xb0);

	return !(parent & 128) && (parent & 3) != 3 &&
	       ((readl(gpio+p->pin) >> p->shift) & 255) == 0x11;
}

static void get_port(struct port *p)
{
	struct device_node *np = of_find_node_by_path(p->path);
	bool found = false;

	if (!np)
		return;
	for_each_available_child_of_node_scoped(np, child) {
		u32 addr;

		if (of_device_is_compatible(child,p->target) &&
		    !of_property_read_u32(child,"reg",&addr) && addr == p->addr)
			found = true;
	}
	of_node_put(np);
	if (!found || !ready(p) || bg_enable(infra,p->reg,p->gate))
		return;
	p->io = bg_bank(p->path,"mediatek,i2c",p->base);
}

static int xfer(struct port *p, int reg, int data)
{
	static const u8 offsets[] = {4,8,0x10,0x14,0x18,0x44};
	u16 saved[6], status, ctrl, timing;
	void __iomem *b = p->io;
	bool rd = data < 0;
	int i, ret;

	if (!b || p->failed || !ready(p) || (readl(infra+p->reg) & p->gate))
		return -ENODEV;
	timing = readw(b+0x20);
	if (!timing || timing == 0xffff || (readw(b+0x24) & 1))
		return -EBUSY;
	/* Clear stale INTR_STAT or CTRL.DMA_EN/RS if controller is idle. */
	status = readw(b+12);
	if (status)
		writew(status, b+12);
	ctrl = readw(b+16);
	if (ctrl & 4)
		writew(ctrl & ~4, b+16);
	for (i=0; i<6; i++)
		saved[i] = readw(b+offsets[i]);
	ctrl = p->base == main_chg.base && (readw(b+0x30)&128) ? 0x22 : 0x28;
	writew(0,b+8);
	writew(ctrl | (rd ? 0x12 : 0),b+0x10);
	writew(p->addr<<1,b+4);
	writew(1,b+0x38);
	writew(rd ? 1:2,b+0x14);
	writew(rd,b+0x44);
	writew(1+rd,b+0x18);
	writew(reg,b);
	if (!rd)
		writew(data,b);
	writew(1,b+0x24);
	if (readw_poll_timeout(b+12,status,status && !(readw(b+0x24)&1),5,1500)) {
		p->failed = true;
		return -ETIMEDOUT;
	}
	ret = status != 1 ? -EIO : rd ? readw(b)&255 : 0;
	writew(status,b+12);
	for (i=0; i<6; i++)
		writew(saved[i],b+offsets[i]);
	return ret;
}

static int rd8(struct port *p, int reg)
{
	return xfer(p,reg,-1);
}
static int rd8_retry(struct port *p, int reg)
{
	int v = rd8(p, reg);

	if (v >= 0)
		return v;
	usleep_range(100, 150);
	return rd8(p, reg);
}
static bool update(struct port *p, int reg, int old, int val)
{
	if (old < 0 || val < 0 || val > 255 || rd8(p,reg) != old)
		return false;
	return old == val || (!xfer(p,reg,val) && rd8(p,reg) == val);
}

static bool stop_aux(void)
{
	int id = rd8_retry(&aux,0x2e), mode, ctrl, lock, status;

	if (id<0 || (id&2))
		return false;
	mode = rd8(&aux,6);
	ctrl = rd8(&aux,0x32);
	if (mode<0 || (mode&0x60) || ctrl<0 || (ctrl&1))
		return false;
	if (ctrl&2) {
		lock = rd8(&aux,0x30);
		if (lock<0 || !(lock&64) || !update(&aux,0x32,ctrl,ctrl&~2))
			return false;
	}
	status = rd8(&aux,0x3a);
	return status>=0 && !(status&0x87);
}

/* Do not increase voltage/current or turn charging on. Verify both chips.
 * MT6360 VSYS needs a full tick at reduced ICHG before disabling CHG_EN.
 */
static int limit_primary(bool allow)
{
	struct port *p = &main_chg;
	int id = rd8_retry(p,0), path, ctrl, current_reg, cv, timer, fault, mode, in, limit;

	if (id<0 || (id&0xf0)!=0x50)
		return -ENODEV;
	path = rd8(p,0x11);
	ctrl = rd8(p,0x12);
	if (path<0 || (path&1) || ctrl<0 || (ctrl&0xa0))
		return -EINVAL;
	if (ctrl&1) {
		current_reg = rd8(p,0x17);
		if (current_reg<0 || (current_reg>>2)>49)
			return -ERANGE;
		if ((current_reg>>2)>4)
			return update(p,0x17,current_reg,16|(current_reg&3)) ? 1 : -EIO;
		if (allow && !(path&12) && (ctrl&0x1e)==0x1a) {
			cv = rd8(p,0x14);
			timer = rd8(p,0x1c);
			fault = rd8(p,0xe3);
			mode = rd8(p,0x4a);
			in = rd8(p,0xe0);
			limit = rd8(p,0x13);
			if (cv>=0 && (cv>>1)<=49 && timer>=0 && (timer&2) &&
			    fault>=0 && !(fault&8) && mode>=0 && (mode>>6)!=3 &&
			    in>=0 && (in&0xd0)==0x80 && limit>=0 &&
			    update(p,0x13,limit,min(limit,32|(limit&3))) &&
			    rd8(p,0x17)==current_reg && rd8(p,0x12)==ctrl)
				return 2;
		}
		if (!update(p,0x12,ctrl,ctrl&~1))
			return -EIO;
	}
	mode = rd8(p,0x4a);
	return mode>=0 && !(mode&0x40) ? 0 : -EIO;
}

static void begonia_dump_boot_tasks(void)
{
	struct task_struct *g, *t;
	int shown = 0;

	rcu_read_lock();
	for_each_process_thread(g, t) {
		unsigned int state = READ_ONCE(t->__state);
		bool running = task_is_running(t) || READ_ONCE(t->on_cpu);
		bool unint = (state & TASK_UNINTERRUPTIBLE) && !(state & TASK_NOLOAD);
		bool key = t->pid == 1 ||
			   !strcmp(t->comm, "vdc") ||
			   !strcmp(t->comm, "vold") ||
			   !strcmp(t->comm, "keystore2") ||
			   !strcmp(t->comm, "adbd") ||
			   !strcmp(t->comm, "usbd") ||
			   !strcmp(t->comm, "netd") ||
			   !strcmp(t->comm, "surfaceflinger") ||
			   strstarts(t->comm, "UsbFfs") ||
			   strstarts(t->comm, "teei_") ||
			   strstarts(t->comm, "android.hardwar") ||
			   strstarts(t->comm, "keymaster");

		if (running && t != current)
			pr_notice("begonia: RUN cpu=%u on_cpu=%d pid=%d comm=%s\n",
				  task_cpu(t), READ_ONCE(t->on_cpu), t->pid, t->comm);
		if (shown < 24 && (unint || (key && (t == g || strstarts(t->comm, "UsbFfs") || !strcmp(t->comm, "adbd"))))) {
			pr_notice("begonia: TASK cpu=%u on_cpu=%d state=%#x pid=%d comm=%s\n",
				  task_cpu(t), READ_ONCE(t->on_cpu), state, t->pid, t->comm);
			if (!running)
				sched_show_task(t);
			shown++;
		}
	}
	rcu_read_unlock();
}

static void bg_limit_shutdown(struct work_struct *work)
{
	kernel_power_off();
}
static DECLARE_WORK(limit_shutdown, bg_limit_shutdown);

/* Delayed work uses jiffies and may be deferred across many PCM wakes. */
bool bg_refresh_safe(void)
{
	int mv, deci, ext, mc;

	return !bg_battery(&mv, &deci, &ext) && !ext && !bg_peak(&mc) &&
	       !too_hot(mc, deci) && mv >= 3500 && mv <= 4450;
}

static void supervise(struct work_struct *work);
static DECLARE_DELAYED_WORK(monitor,supervise);
static bool monitor_ready;

static atomic_t cable_seq = ATOMIC_INIT(0);

/* Begonia routes BC1.2 to chg2 (SMB1351), not the MT6360. Use
 * only the source detector. No parallel current or HV negotiation. */
/* Only count actual detection attempts. Retain observations when the
 * user reconnects a data cable to read them. No new bus transactions. */
static unsigned int bc_attempts, dcp_samples, hv_checks, hv_commands;
static unsigned int usb_detaches, bc_busy;
static int last_bc_error;
static int last_bc_type, last_bc_port = -1, last_dcp_ua, last_dcp_pct;
static struct charge_sense last_sense;
static int last_check_cpu;
static int last_check_mv, last_check_tj, last_check_batt_mv, last_check_temp;
static int last_check_status = -1, last_check_valid = -1, last_dcp_ichg_ma;

static int bc_detect(int generation, bool *held)
{
	int cmd, fn, hv, irq = -1, port = -1, i, type = 0, repeat = 0;
	bool fresh = false;

	int err;

	if (bg_usb_ready() || !stop_aux())
		return 0;
	err = bg_usb_bc12(true);
	if (err) {
		WRITE_ONCE(last_bc_error, err);
		WRITE_ONCE(bc_busy, bc_busy + 1);
		return 0;
	}
	msleep(30);
	cmd = rd8_retry(&aux, 0x30);
	fn = rd8_retry(&aux, 2);
	hv = rd8_retry(&aux, 0x12);
	if (cmd < 0 || fn < 0 || hv < 0 || (cmd & BIT(7)) ||
	    !update(&aux, 0x30, cmd, cmd | BIT(6)))
		goto out;
	if (!update(&aux, 0x12, hv, hv & ~BIT(5)) ||
	    !update(&aux, 2, fn, fn | BIT(2)))
		goto done;
again:
	fresh = false;
	type = 0;
	if (generation != atomic_read(&cable_seq) || bg_usb_ready() ||
	    rd8_retry(&aux, 0x46) < 0 || xfer(&aux, 0x34, BIT(7)))
		goto done;
	for (i = 0; i < 24; i++) {
		msleep(50);
		if (generation != atomic_read(&cable_seq) || bg_usb_ready())
			break;
		irq = rd8_retry(&aux, 0x46);
		port = rd8_retry(&aux, 0x3b);
		if (irq < 0 || port < 0)
			break;
		if (!(irq & BIT(6)) || (irq & BIT(7)))
			fresh = true;
		if (!fresh || !(irq & BIT(6)) || !port)
			continue;
		if (port == 0x40)
			type = 4;
		else if (port == 0x10)
			type = 2;
		else if (port == 0x80)
			type = 5;
		else
			type = 3;
		break;
	}
	/* OTHER during attachment can precede DCP. Keep the PHY routed
	 * to chg2 while rerunning APSD. A host is never retried here. */
	if (type == 3 && port == 0x20 && repeat++ < 2) {
		pr_info("begonia-bc: OTHER, retry %d\n", repeat);
		msleep(400);
		goto again;
	}
done:
	if (!(cmd & BIT(6)) && !update(&aux, 0x30, cmd | BIT(6), cmd))
		type = 0;
out:
	/* Keep D+/D- on the detector across the DCP -> HVDCP handoff.
	 * The worker releases this lease unless hv_step takes ownership. */
	*held = type == 4 && generation == atomic_read(&cable_seq) && !bg_usb_ready();
	if (!*held)
		bg_usb_bc12(false);
	if (generation == atomic_read(&cable_seq) && !bg_usb_ready()) {
		WRITE_ONCE(last_bc_port, port);
		WRITE_ONCE(last_bc_type, type);
		WRITE_ONCE(bc_attempts, bc_attempts + 1);
	}
	pr_info("begonia-bc: seq=%d type=%d cmd=%x fn=%x hv=%x irq=%x port=%x fresh=%d\n",
		generation, type, cmd, fn, hv, irq, port, fresh);
	return type;
}

/* LK's normal USB is 500/500 mA. Only change those exact defaults
 * on a fresh DCP. Roll back both limits on detach or failed checks. */
static bool dcp_owned, hv_raised;
static int hv_ichg = 0x2c, hv_input = 0x4a;
static bool hv_stop(void);
static bool charge_limit(bool dcp, int seq)
{
	struct port *p = &main_chg;
	int in, ch, v, st, tm, fault, mode, iv;
	bool old = dcp_owned;

	if (!dcp && !old)
		return true;
	in = rd8_retry(p, 0x13);
	ch = rd8_retry(p, 0x17);
	if (in < 0 || ch < 0)
		return !old;
	if (dcp) {
		v = rd8_retry(p, 0x14);
		st = rd8_retry(p, 0xe0);
		tm = rd8_retry(p, 0x1c);
		fault = rd8_retry(p, 0xe3);
		mode = rd8_retry(p, 0x4a);
		iv = rd8_retry(p, 0x16);
		dcp = v >= 0 && (v >> 1) <= 45 && iv >= 0 && (iv >> 1) >= 5 &&
		      st >= 0 && (st & 0xd0) == 0x80 && tm >= 0 && (tm & 2) &&
		      fault >= 0 && !(fault & 8) && mode >= 0 && (mode >> 6) == 1 &&
		      rd8_retry(p, 0x11) == 0 && rd8_retry(p, 0x12) == 0x1b &&
		      seq == atomic_read(&cable_seq) && !bg_usb_ready();
	}
	if (old && dcp && in == (hv_raised ? hv_input : 0x4a) &&
	    ch == (hv_raised ? hv_ichg : 0x24))
		return true;
	if (!old) {
		if (!dcp || in != 0x22 || ch != 0x10)
			return true;
		dcp_owned = true;
		if (update(p, 0x13, in, 0x4a) && update(p, 0x17, ch, 0x24) &&
		    seq == atomic_read(&cable_seq)) {
			pr_info("begonia-bc: verified DCP 1000/1000 mA\n");
			return true;
		}
	}
	in = rd8_retry(p, 0x13);
	ch = rd8_retry(p, 0x17);
	if (in >= 0 && ch >= 0 && update(p, 0x13, in, min(in, 0x20 | (in & 3))) &&
	    update(p, 0x17, ch, min(ch, 0x10 | (ch & 3)))) {
		dcp_owned = false;
		pr_info("begonia-bc: restored USB limits\n");
		return true;
	}
	return false;
}

static bool stopping;
static int charge_stop(struct notifier_block *nb, unsigned long action, void *data)
{
	WRITE_ONCE(stopping, true);
	guard(mutex)(&bg_i2c5_lock);
	if (!hv_stop() || !charge_limit(false, 0))
		pr_err("begonia-bc: rollback failed during shutdown\n");
	return NOTIFY_DONE;
}

static struct notifier_block charge_nb = { .notifier_call = charge_stop };

/* MT6360 ADC is shared with background ZCV and TS conversions.
 * Borrow only an idle user channel and restore the original configuration.
 * Caller serializes bus 5. Require matching tags around both data bytes.
 */
static int charge_adc(int chan)
{
	struct port *p = &main_chg;
	int cfg = rd8_retry(p, 0x56), en = rd8_retry(p, 0x57);
	int pref = rd8_retry(p, 0x5a), i, val = -EIO;
	int hi, lo, a, b;

	if (cfg < 0 || en || pref < 0 || (cfg & 7))
		return -EBUSY;
	if (xfer(p, 0x5a, chan << 4) ||
	    xfer(p, 0x56, cfg | 0x80 | (BIT(chan) >> 8)) ||
	    xfer(p, 0x57, BIT(chan) & 255))
		goto restore;
	msleep(32);
	for (i = 0; i < 9; i++) {
		a = rd8_retry(p, 0x5a);
		hi = rd8_retry(p, 0x5b);
		lo = rd8_retry(p, 0x5c);
		b = rd8_retry(p, 0x5a);
		if (a >= 0 && b == a && (a & 15) == chan && hi >= 0 && lo >= 0 &&
		    hi == rd8_retry(p, 0x5b) && lo == rd8_retry(p, 0x5c)) {
			val = hi << 8 | lo;
			break;
		}
		usleep_range(3000, 4500);
	}
restore:
	if (xfer(p, 0x57, en))
		val = -EIO;
	if (xfer(p, 0x56, cfg))
		val = -EIO;
	if (xfer(p, 0x5a, pref & 0xf0))
		val = -EIO;
	return val;
}

struct charge_sense {
	int mv, tj, ts, ovp, cc, power, rx, fault, id;
};

static struct charge_sense charge_measure(void)
{
	struct port tc = main_chg;
	struct charge_sense s;
	int t = charge_adc(8), ts = charge_adc(10);
	/* Sample VBUS immediately before CHG_STAT2. Two intervening ADC
	 * conversions used to leave the voltage at least 64 ms stale
	 * during the adapter ramp. Still reject any disagreement. */
	int v = charge_adc(1);

	s.fault = rd8_retry(&main_chg, 0xe1);

	tc.addr = 0x4e;
	s.mv = v < 0 ? v : v * 625 / 100;
	s.tj = t < 0 ? -100 : (t * 105 - 8000) / 100;
	s.ts = ts < 0 ? ts : ts * 1250;
	s.ovp = rd8_retry(&main_chg, 0x61);
	s.id = rd8_retry(&tc, 0);
	s.cc = rd8_retry(&tc, 0x1d);
	s.power = rd8_retry(&tc, 0x1e);
	s.rx = rd8_retry(&tc, 0x2f);
	pr_info_ratelimited("begonia-sense: mv=%d tj=%d ts=%d ovp=%x fault=%x id=%x cc=%x power=%x rx=%x\n",
		s.mv, s.tj, s.ts, s.ovp, s.fault, s.id, s.cc, s.power, s.rx);
	return s;
}

/* One hardware HVDCP negotiation per fresh DCP attachment. Never
 * negotiate from a live USB data session or an active PD receiver.
 * Keep the secondary charging path disabled. Serialized by bg_i2c5_lock.
 */
static unsigned long hv_deadline, hv_timeout;
static bool apsd_rechecked;
static unsigned int apsd_rechecks;
static int hv_irq_h = -1, hv_peak_mv, hv_status_4s = -1;
/* Retain the last confirmed HVDCP sample across a return to USB data.
 * IBAT is the ADC reading. The ICHG setting is a separate limit. */
static int last_hv_mv, last_hv_ibat_ma, last_hv_ichg_ma, last_hv_pct;
static unsigned int hv_samples, full_stop_samples;
static int hv_seq = -1, hv_good, hv_host = -1;
static bool hv_active, hv_pending, hv_verify, hv_derated, hv_taper;

static bool bg_chg_set(bool enable);
static bool qc_ramp;
static int qc_steps, qc_prev, qc_rc, qc_mode, qc_ctrl;

/* Manual mode only. Never issue FORCE, change OVP, or retry a lost
 * SMB1351 command. Recheck live QC3 and cable identity on each pulse. */
static bool qc_inc(int seq)
{
	int cmd = rd8_retry(&aux, 0x30), mode = rd8_retry(&aux, 0x11);
	int irq = rd8_retry(&aux, 0x47);
	bool ok;

	if (irq < 0 || !(irq & BIT(4)) || cmd < 0 || (cmd & BIT(7)) ||
	    mode < 0 || !stop_aux() ||
	    rd8_retry(&main_chg, 0x12) != 0x1a ||
	    !update(&aux, 0x30, cmd, cmd | BIT(6)))
		return false;
	/* As in smb1351_set_hvdcp_dpdm(), disable automatic increments
	 * only. Leave the safety timer and authentication bits untouched. */
	ok = update(&aux, 0x11, mode, mode & ~BIT(2)) &&
	     rd8_retry(&aux, 0x34) == 0 && rd8_retry(&aux, 0x3b) == 0x40 &&
	     atomic_read(&cable_seq) == seq && !bg_usb_ready() &&
	     !READ_ONCE(stopping) && time_before(jiffies, hv_deadline) &&
	     !xfer(&aux, 0x34, BIT(0));
	if (!(cmd & BIT(6)) && !update(&aux, 0x30, cmd | BIT(6), cmd))
		ok = false;
	return ok;
}

static bool hv_command(bool on)
{
	int cmd = rd8_retry(&aux, 0x30), reg = rd8_retry(&aux, 0x12);
	bool ok;

	if (cmd < 0 || reg < 0 || (cmd & BIT(7)) ||
	    !update(&aux, 0x30, cmd, cmd | BIT(6)))
		return false;
	ok = update(&aux, 0x12, reg, on ? (reg & 0x1f) | 0x60 : reg & ~BIT(5));
	if (ok && (on || (reg & BIT(5))))
		ok = !xfer(&aux, 0x34, BIT(7));
	if (!(cmd & BIT(6)) && !update(&aux, 0x30, cmd | BIT(6), cmd))
		ok = false;
	return ok;
}

static bool hv_stop(void)
{
	bool ok;

	if (!hv_active && !hv_pending)
		return true;
	if (qc_ramp && !qc_rc)
		qc_rc = -ECANCELED;
	qc_ramp = false;
	hv_active = false;
	hv_raised = false;
	ok = charge_limit(false, 0);
	if (!hv_command(false))
		ok = false;
	bg_usb_bc12(false);
	hv_pending = !ok;
	hv_verify = true;
	pr_info_ratelimited("begonia-hv: release ok=%d\n", ok);
	return ok;
}

static bool hv_safe(struct charge_sense s, int batt, int deci, int cpu)
{
	return s.id == 0xcf && s.rx == 0 && (s.power == 8 || s.power == 12) &&
	       (s.cc == 0 || s.cc == 0x11 || s.cc == 0x14) &&
	       s.ovp >= 0 && (s.ovp & 0x60) >= 0x40 &&
	       /* MT6360 CHG_STAT2[3] is FLED VIN > 5.6V, not VBUSOV
		* (bit 7). Require exact agreement with the ADC at 9V.
		* Torch and strobe are interlocked under bg_i2c5_lock. */
	       s.fault == (s.mv >= 5600 ? 0x08 : 0) && s.mv >= 4500 && s.mv <= 9700 &&
	       s.tj >= 5 && s.tj < 48 && s.ts >= 1000000 && s.ts <= 1500000 &&
	       batt >= 3500 && batt < 4150 && deci >= 150 && deci < 390 &&
	       cpu >= 0 && cpu < 65000;
}

static bool hv_step(bool allowed, int seq, int mv, int temp, int cpu, int pct)
{
	struct charge_sense s;
	int status, port, st, timer, err, mode, ibat, ibus, next;
	bool start = !hv_active;

	if (hv_pending) {
		hv_stop();
		return false;
	}
	if (hv_verify) {
		s = charge_measure();
		if (s.mv < 0 || s.mv > 5500)
			return false;
		hv_verify = false;
		pr_info("begonia-hv: rollback measured %d mV\n", s.mv);
		return true;
	}
	if (start) {
		if (!allowed || !dcp_owned || !seq || seq == hv_seq || seq == hv_host ||
		    temp < 180 || temp >= 370 || mv < 3500 || mv >= 4080 ||
		    cpu < 0 || cpu >= 60000)
			return true;
		hv_seq = seq;
		hv_irq_h = hv_status_4s = -1;
		hv_peak_mv = 0;
		qc_rc = qc_prev = qc_steps = 0;
	}
	if (!allowed || (hv_raised && !dcp_owned) || bg_usb_ready() || READ_ONCE(stopping) ||
	    (!start && (seq != hv_seq || time_after_eq(jiffies, hv_timeout))))
		return hv_stop();
	/* APSD clears its previous result while negotiating. Reduce to
	 * 500 mA first and wait for independent adapter + ADC confirmation.
	 * No current promotion is permitted on an unknown port. */
	if (start && !charge_limit(false, 0))
		return false;
	s = charge_measure();
	st = rd8_retry(&main_chg, 0xe0);
	timer = rd8_retry(&main_chg, 0x1c);
	err = rd8_retry(&main_chg, 0xe3);
	mode = rd8_retry(&main_chg, 0x4a);
	port = rd8_retry(&aux, 0x3b);
	if (qc_ramp) {
		qc_mode = mode;
		qc_ctrl = rd8_retry(&main_chg, 0x12);
	}
	WRITE_ONCE(hv_checks, hv_checks + 1);
	last_sense = s;
	WRITE_ONCE(last_check_cpu, cpu);
	WRITE_ONCE(last_check_mv, s.mv);
	if (!start && s.mv > 0)
		hv_peak_mv = max(hv_peak_mv, s.mv);
	WRITE_ONCE(last_check_tj, s.tj);
	WRITE_ONCE(last_check_batt_mv, mv);
	WRITE_ONCE(last_check_temp, temp);
	WRITE_ONCE(last_check_valid, hv_safe(s, mv, temp, cpu));
	pr_debug("begonia-hv: phase=%d port=%x st=%x mode=%x timer=%x err=%x\n",
		start ? 0 : hv_raised ? 2 : 1, port, st, mode, timer, err);
	if ((rd8_retry(&main_chg, 0x7e) & 0x0f) ||
	    !hv_safe(s, mv, temp, cpu) || atomic_read(&cable_seq) != seq ||
	    port < 0 || (start && port != 0x40) ||
	    (port != 0 && port != 0x20 && port != 0x40) ||
	    st < 0 || (st & 0xd0) != 0x80 || timer < 0 || !(timer & 2) ||
	    err < 0 || (err & 8) || mode < 0 ||
	    /* MT6360 reports READY while CHG_EN is deliberately clear.
	     * Require both readbacks. DONE and FAULT are never accepted. */
	    (qc_ramp ? ((mode >> 6) != 0 || rd8_retry(&main_chg, 0x12) != 0x1a)
		     : (mode >> 6) != 1) ||
	    rd8_retry(&main_chg, 0x13) != (hv_raised ? hv_input : 0x22) ||
	    rd8_retry(&main_chg, 0x17) != (hv_raised ? hv_ichg : 0x10)) {
		bool ok = hv_stop();

		return ok && s.mv >= 0 && s.mv <= 5500;
	}
	if (start) {
		if (s.mv > 5400)
			return false;
		if (s.tj >= 43 || s.mv < 4650 || (s.cc != 0 && s.cc != 0x11 && s.cc != 0x14))
			return true;
		if (bg_usb_bc12(true))
			return true;
		hv_active = true;
		hv_derated = hv_taper = false;
		apsd_rechecked = false;
		hv_deadline = jiffies + 8 * HZ;
		hv_timeout = jiffies + 30 * 60 * HZ;
		hv_good = 0;
		msleep(30);
		if (seq != atomic_read(&cable_seq) || !hv_command(true))
			return hv_stop();
		WRITE_ONCE(hv_commands, hv_commands + 1);
		pr_info("begonia-hv: starting stock adapter detection\n");
		return true;
	}
	status = rd8_retry(&aux, 0x3d);
	WRITE_ONCE(last_check_status, status);
	/* SMB1351 IRQ_H is latched. Sample once at the OEM 4 s check.
	 * Never restart APSD on a QC3 session or an unreadable result. */
	if (hv_status_4s < 0 && status >= 0 && !hv_raised &&
	    time_after_eq(jiffies, hv_deadline - 4 * HZ)) {
		hv_status_4s = status;
		hv_irq_h = rd8_retry(&aux, 0x47);
	}
	pr_debug("begonia-hv: status=%x mv=%d tj=%d batt=%d temp=%d good=%d\n",
		status, s.mv, s.tj, mv, temp, hv_good);
	/* Two independent controllers: pause both charge paths, then
	 * allow one 200 mV request per fresh, guarded monitor sample.
	 * Leave the original 8 s timeout and HV promotion checks intact. */
	if (!hv_raised && (qc_ramp || (!qc_steps && hv_irq_h >= 0 &&
	    (hv_irq_h & BIT(4)) && s.mv >= 4650 && s.mv <= 5250))) {
		if (status < 0 || (status & 8) || port != 0x40 || dcp_owned ||
		    s.tj >= 43 || temp < 180 || temp >= 370 || cpu >= 60000 ||
		    mv >= 4080 || pct < 1 || pct >= 80 || s.mv > 9200 ||
		    time_after_eq(jiffies, hv_deadline)) {
			qc_rc = -EPERM;
			return hv_stop();
		}
		if (!qc_ramp) {
			qc_ramp = true;
			if (!bg_chg_set(false))
				return hv_stop();
			return true;
		}
		if (qc_prev && (s.mv - qc_prev < 75 || s.mv - qc_prev > 325)) {
			qc_rc = -ERANGE;
			return hv_stop();
		}
		if (s.mv < 8900) {
			if (qc_steps >= 22 || (!qc_steps && (s.mv < 4650 || s.mv > 5250)) ||
			    !qc_inc(seq)) {
				qc_rc = -EIO;
				return hv_stop();
			}
			qc_prev = s.mv;
			qc_steps++;
			return true;
		}
		if ((status & 0x0c) != 4 || !qc_steps) {
			qc_rc = -EPROTO;
			return hv_stop();
		}
		qc_ramp = false;
	}
	if (status < 0 || s.mv < 8000 || (status & 0x0c) != 4 || port != 0x40) {
		hv_good = 0;
		if (hv_raised || status < 0 || time_after_eq(jiffies, hv_deadline))
			return hv_stop();
		/* Match the stock SMB1351 four-second APSD recheck while
		 * still on a verified 5 V DCP. Keep the original deadline
		 * and low input limit. Never retry a failed safety check. */
		if (!apsd_rechecked && time_after_eq(jiffies, hv_deadline - 4 * HZ) &&
		    time_before(jiffies, hv_deadline - 2 * HZ) &&
		    hv_irq_h >= 0 && !(hv_irq_h & BIT(4)) &&
		    (status == 0x91 || status == 0x80) && port == 0x40 && s.mv >= 4650 && s.mv <= 5250 &&
		    s.tj < 43 && temp >= 180 && temp < 370 && cpu < 60000 &&
		    mv < 4080 && !dcp_owned && !bg_usb_ready() &&
		    atomic_read(&cable_seq) == seq && !READ_ONCE(stopping)) {
			apsd_rechecked = true;
			if (!hv_command(true))
				return hv_stop();
			WRITE_ONCE(apsd_rechecks, apsd_rechecks + 1);
		}
		return true;
	}
	if (++hv_good == 2 && !hv_raised) {
		if (atomic_read(&cable_seq) != seq || !charge_limit(true, seq) || !dcp_owned ||
		    !update(&main_chg, 0x17, 0x24, 0x2c))
			return hv_stop();
		hv_input = 0x4a;
		hv_ichg = 0x2c;
		hv_raised = true;
		pr_info("begonia-hv: confirmed 9V, primary ICHG 1200mA\n");
	}
	if (!hv_raised)
		return true;

	/* MT6360 PMU ADC channels 5/6, 2.5 mA/count for AICR >= 400 mA.
	 * Keep sampling after promotion, including when the display is off.
	 */
	ibus = charge_adc(5);
	ibat = charge_adc(6);
	if (ibus <= 0 || ibat < 0 || ibus > 500 || ibat > 880 ||
	    ibat * 5 > (hv_ichg / 4 + 1) * 200 + 400 ||
	    atomic_read(&cable_seq) != seq || bg_usb_ready())
		return hv_stop();
	WRITE_ONCE(last_hv_mv, s.mv);
	WRITE_ONCE(last_hv_ibat_ma, ibat * 5 / 2);
	WRITE_ONCE(last_hv_ichg_ma, (hv_ichg / 4 + 1) * 100);
	WRITE_ONCE(last_hv_pct, pct);
	WRITE_ONCE(hv_samples, hv_samples + 1);
	if (hv_good <= 36 || !(hv_good % 30))
		pr_info("begonia-hv: vbus=%d ibus=%d ibat=%d tj=%d batt=%d temp=%d set=%d\n",
			s.mv, ibus * 5 / 2, ibat * 5 / 2, s.tj, mv, temp,
			(hv_ichg / 4 + 1) * 100);
	/* Latch a warm or weak source at 1.2 A until detach. Hard limits
	 * in hv_safe end the session, with no HV retry on the same cable.
	 */
	if (s.tj >= 45 || temp >= 370 || temp < 180 || cpu >= 60000 ||
	    s.mv < 8350 || mv >= 4130)
		hv_derated = true;
	/* Retain the 4.10 V step-down without dropping all the way
	 * to 1.2 A on normal cell resistance at the 2 A step. */
	if (mv >= 4100)
		hv_taper = true;
	next = hv_ichg;
	if (hv_derated)
		next = 0x2c;
	else if (hv_taper)
		next = min(hv_ichg, 0x40);
	else if (hv_good >= 14 && hv_ichg >= 0x38 && s.tj <= 42 && temp < 360 && mv < 4060)
		next = 0x4c;
	else if (hv_good >= 8 && hv_ichg < 0x38)
		next = 0x38;
	next = bg_hv_soc_cap(pct, next);
	if (next != hv_ichg) {
		/* 1.15 A input maximum, below stock HVDCP's 1.25 A. */
		if (next == 0x4c && hv_input == 0x4a) {
			if (!update(&main_chg, 0x13, hv_input, 0x56))
				return hv_stop();
			hv_input = 0x56;
		}
		if (atomic_read(&cable_seq) != seq ||
		    !update(&main_chg, 0x17, hv_ichg, next))
			return hv_stop();
		hv_ichg = next;
		if (next <= 0x40 && hv_input != 0x4a) {
			if (!update(&main_chg, 0x13, hv_input, 0x4a))
				return hv_stop();
			hv_input = 0x4a;
		}
		pr_info("begonia-hv: target=%d mA derated=%d\n",
			(next / 4 + 1) * 100, hv_derated);
	}
	return true;
}

static void charge_snapshot(int type)
{
	struct port *p = &main_chg;
	int path = rd8_retry(p, 0x11), ctrl = rd8_retry(p, 0x12);
	int in = rd8_retry(p, 0x13), cv = rd8_retry(p, 0x14);
	int iv = rd8_retry(p, 0x16), ch = rd8_retry(p, 0x17);
	int tm = rd8_retry(p, 0x1c), fault = rd8_retry(p, 0xe3);
	int mode = rd8_retry(p, 0x4a), stat = rd8_retry(p, 0xe0);

	pr_info("begonia-bc: type=%d path=%x ctrl=%x aicr=%x cv=%x iv=%x ichg=%x timer=%x fault=%x mode=%x stat=%x\n",
		type, path, ctrl, in, cv, iv, ch, tm, fault, mode, stat);
}

void bg_chrdet_event(void)
{
	atomic_inc(&cable_seq);
	if (smp_load_acquire(&monitor_ready)) {
		bg_sleep_block(BG_POWER_UNSAFE, true);
		mod_delayed_work(system_wq, &monitor, msecs_to_jiffies(150));
	}
}

/* Only lower ICHG. Preserve bits 1:0. MT6360 VSYS workaround
 * requires 2 ms per 50 mA before deasserting CHG_EN. */
static bool bg_taper(int old)
{
	int ch = rd8_retry(&main_chg, 0x17);

	if (ch < 0 || (ch >> 2) > 49)
		return false;
	if ((ch >> 2) > 4 && !update(&main_chg, 0x17, ch, 16 | (ch & 3)))
		return false;
	if (old < 0 || (old >> 2) > 49)
		msleep(180);
	else if ((old >> 2) > 4)
		msleep(((old >> 2) - 4) * 4);
	return true;
}

static bool bg_chg_set(bool enable)
{
	int i;

	for (i = 0; i < 2; i++) {
		int ctrl;

		main_chg.failed = false;
		ctrl = rd8_retry(&main_chg, 0x12);
		if (ctrl >= 0 && update(&main_chg, 0x12, ctrl,
					enable ? ctrl | 1 : ctrl & ~1))
			return true;
	}
	return false;
}

/* Only publish a verified source. A data cable has no negotiated
 * HVDCP contract. Limits are in uA/uV and are not measured power. */
static int reported_ua, reported_uv, charge_verified = -1, lm_readback = -1;
static bool full_hold;

int bg_usb_limit(bool voltage)
{
	return voltage ? READ_ONCE(reported_uv) : READ_ONCE(reported_ua);
}

void bg_board_stats(struct seq_file *m)
{
	seq_printf(m, "input_limit_ua %d\ninput_limit_uv %d\ncharge_enabled %d\nfull_hold %d\nlm36273_readback %d\n",
		   bg_usb_limit(false), bg_usb_limit(true), READ_ONCE(charge_verified),
		   READ_ONCE(full_hold), READ_ONCE(lm_readback));
	seq_printf(m, "hv_samples %u\nlast_hv_mv %d\nlast_hv_ibat_ma %d\n"
		   "last_hv_ichg_ma %d\nlast_hv_pct %d\nfull_stop_samples %u\n",
		   READ_ONCE(hv_samples), READ_ONCE(last_hv_mv),
		   READ_ONCE(last_hv_ibat_ma), READ_ONCE(last_hv_ichg_ma),
		   READ_ONCE(last_hv_pct), READ_ONCE(full_stop_samples));
	seq_printf(m, "usb_detaches %u\nbc_busy %u\nlast_bc_error %d\n",
		   READ_ONCE(usb_detaches), READ_ONCE(bc_busy), READ_ONCE(last_bc_error));
	seq_printf(m, "bc_attempts %u\nlast_bc_type %d\nlast_bc_port %d\n"
		   "dcp_samples %u\nlast_dcp_ua %d\nlast_dcp_pct %d\nlast_dcp_ichg_ma %d\n",
		   READ_ONCE(bc_attempts), READ_ONCE(last_bc_type), READ_ONCE(last_bc_port),
		   READ_ONCE(dcp_samples), READ_ONCE(last_dcp_ua), READ_ONCE(last_dcp_pct),
		   READ_ONCE(last_dcp_ichg_ma));
	seq_printf(m, "last_check_id %#x\nlast_check_rx %#x\nlast_check_power %#x\n"
		   "last_check_cc %#x\nlast_check_ovp %#x\nlast_check_fault %#x\n"
		   "last_check_ts_uv %d\nlast_check_cpu_mc %d\n",
		   READ_ONCE(last_sense.id), READ_ONCE(last_sense.rx),
		   READ_ONCE(last_sense.power), READ_ONCE(last_sense.cc),
		   READ_ONCE(last_sense.ovp), READ_ONCE(last_sense.fault),
		   READ_ONCE(last_sense.ts), READ_ONCE(last_check_cpu));
	seq_printf(m, "qc_mode %d\nqc_ctrl %d\n", READ_ONCE(qc_mode), READ_ONCE(qc_ctrl));
	seq_printf(m, "qc_steps %d\nqc_rc %d\nqc_prev_mv %d\n",
		   READ_ONCE(qc_steps), READ_ONCE(qc_rc), READ_ONCE(qc_prev));
	seq_printf(m, "hv_irq_h %d\nhv_status_4s %d\nhv_peak_mv %d\n",
		   READ_ONCE(hv_irq_h), READ_ONCE(hv_status_4s), READ_ONCE(hv_peak_mv));
	seq_printf(m, "apsd_rechecks %u\n", READ_ONCE(apsd_rechecks));
	seq_printf(m, "hv_checks %u\nhv_commands %u\nlast_check_mv %d\nlast_check_tj %d\n"
		   "last_check_batt_mv %d\nlast_check_temp %d\nlast_check_valid %d\nlast_check_status %d\n",
		   READ_ONCE(hv_checks), READ_ONCE(hv_commands), READ_ONCE(last_check_mv),
		   READ_ONCE(last_check_tj), READ_ONCE(last_check_batt_mv), READ_ONCE(last_check_temp),
		   READ_ONCE(last_check_valid), READ_ONCE(last_check_status));
}

static void supervise(struct work_struct *work)
{
	static struct bg_charge_latch latch;
	static int last_rate = -1, last_en = -1;
	static int missed;
	static unsigned int ticks;
	static int last_ext = -1, last_seq = -1, type, retries, stable;
	static unsigned long settled;
	int seq = atomic_read(&cable_seq);
	bool edge = seq != last_seq;
	int mv=0, deci=0, ext=-1, mc=0, state=0;
	bool bat = !bg_battery(&mv,&deci,&ext);
	bool cpu = !bg_peak(&mc);
	bool valid = bat && cpu;
	bool secondary = true, bc_held = false;
	int ua = 0, uv = 0, verified = -1;

	bg_kick_wdt();
	/* Keep this worker on system_wq: WFI leaves the AP watchdog running. */
	bg_sleep_block(BG_POWER_UNSAFE, !valid || ext != 0 || too_hot(mc, deci) ||
		       mv < 3000 || mv > 4450);

	if (edge || ext != last_ext) {
		type = retries = stable = 0;
		last_seq = seq;
		settled = jiffies + 3 * HZ;
	}
	if (ext >= 0 && (ext != last_ext || (ticks % 10) == 0)) {
		if (ext != last_ext)
			bg_diag_log("usb ext changed %d -> %d (mv=%d deci=%d)\n",
				    last_ext, ext, mv, deci);
		/* Preserve the coulomb counter without unnecessary USB uevents. */
		if (ext == last_ext && !ext && READ_ONCE(pm_suspend_target_state) == PM_SUSPEND_TO_IDLE)
			bg_fg_sample();
		else
			bg_pwrap_power_changed();
		last_ext = ext;
	}

	if (ext == 0 && bat && seq == atomic_read(&cable_seq) &&
	    bg_usb_confirm_detach())
		WRITE_ONCE(usb_detaches, usb_detaches + 1);
	if (bg_usb_ready() && ext == 1)
		hv_host = seq;
	if (ext != 0 || dcp_owned || hv_active || hv_pending || hv_verify) {
		extern bool bg_charging_is_enabled(void);
		int pct = ext == 1 ? bg_fg_percent() : -1;
		enum bg_rate rate = bg_charge_rate(&latch, pct, mv);
		bool safe_chg = rate != BG_STOP && ext == 1 && valid && deci >= 0 && !too_hot(mc, deci) &&
				mv >= 3000 && mv < 4420 && deci < 440 &&
				bg_charging_is_enabled();

		WRITE_ONCE(full_hold, latch.full);
		secondary = stop_aux();
		/* CHRDET can lead PMU PWR_RDY by several seconds. Do not
		 * latch a stale gadget state or consume an APSD attempt then.
		 */
		if (type == 2 && !bg_usb_ready() && retries < 3)
			type = 0;
		if (bg_usb_ready() && type)
			type = 2;
		if (!type && rate == BG_NORMAL && safe_chg && bg_mt6360_present && !hv_verify && !hv_pending) {
			int st;

			mutex_lock(&bg_i2c5_lock);
			main_chg.failed = false;
			st = rd8_retry(&main_chg, 0xe0);
			mutex_unlock(&bg_i2c5_lock);
			if (st < 0 || !(st & BIT(7)) || seq != atomic_read(&cable_seq))
				stable = 0;
			else if (stable < 2)
				stable++;
			if (stable >= 2 && time_after_eq(jiffies, settled)) {
				if (bg_usb_ready())
					type = 2;
				else {
					type = bc_detect(seq, &bc_held);
					if ((!type || type == 3) && ++retries >= 3)
						type = -1;
					else if (type == 3)
						type = 0;
					settled = jiffies + 3 * HZ;
					edge = true;
				}
			}
		}
		mutex_lock(&bg_i2c5_lock);
		if (main_chg.io) {
			int old = rd8_retry(&main_chg, 0x17);
			bool dcp = rate == BG_NORMAL && !hv_verify && !hv_pending && !READ_ONCE(stopping) && type == 4 && secondary && safe_chg &&
					  allow_existing(valid, ext, mv, deci, mc) &&
					  deci >= 100 && deci < 400 && mv < 4250 &&
					  (hv_active || rd8_retry(&aux, 0x3b) == 0x40);

			if (hv_active && !dcp)
				pr_info("begonia-hv: abort type=%d aux=%d safe=%d seq=%d\n",
					type, secondary, safe_chg, seq);
			if ((!hv_active || hv_raised) && !charge_limit(dcp, seq))
				safe_chg = false;
			if (!hv_step(dcp && safe_chg, seq, mv, deci, mc, pct) || hv_verify || hv_pending)
				safe_chg = false;
			if (ext != 0 && (rate != BG_NORMAL || !safe_chg) && !bg_taper(old))
				safe_chg = false;
			if (hv_verify && type == 4) {
				type = retries = stable = 0;
				settled = jiffies + 3 * HZ;
			}
			if (edge || ticks % 10 == 0) {
				charge_snapshot(type);
				if (ext == 1 && bg_mt6360_present && !hv_active && (edge || type == 4))
					charge_measure();
			}

			if (!ext && !dcp_owned && !hv_pending && !hv_verify) {
				state = 0;
			} else {
				if (seq != atomic_read(&cable_seq) || !bg_charging_is_enabled())
					safe_chg = false;
				if (qc_ramp)
					safe_chg = false;
				if (!bg_chg_set(safe_chg)) {
					safe_chg = false;
					if (!bg_chg_set(false))
						pr_err_ratelimited("begonia-charge: CHG_EN unverified\n");
					else
						verified = 0;
				} else {
					verified = safe_chg;
				}
				if (verified == 1 && dcp_owned && !hv_pending && !hv_verify &&
				    !bg_usb_ready() && seq == atomic_read(&cable_seq) &&
				    (!hv_active || hv_raised)) {
					ua = hv_raised && hv_input == 0x56 ? 1150000 : 1000000;
					uv = hv_raised ? 9000000 : 5000000;
					WRITE_ONCE(last_dcp_ua, ua);
					WRITE_ONCE(last_dcp_pct, pct);
					WRITE_ONCE(last_dcp_ichg_ma, hv_raised ?
						   (hv_ichg / 4 + 1) * 100 : 1000);
					WRITE_ONCE(dcp_samples, dcp_samples + 1);
				}
				state = safe_chg ? 2 : 0;
				if (rate != last_rate || state != last_en || edge) {
					pr_info("begonia-charge: pct=%d rate=%d en=%d ctrl=%x ichg=%x aux_off=%d\n",
						pct, rate, safe_chg, rd8_retry(&main_chg, 0x12),
						rd8_retry(&main_chg, 0x17), secondary);
					last_rate = rate;
					last_en = state;
				}
			}
		}
		if (bc_held && !hv_active)
			bg_usb_bc12(false);
		mutex_unlock(&bg_i2c5_lock);
	}
	if (ext == 1 && latch.full && verified == 0 && secondary)
		WRITE_ONCE(full_stop_samples, full_stop_samples + 1);
	WRITE_ONCE(charge_verified, verified);
	WRITE_ONCE(reported_ua, ua);
	WRITE_ONCE(reported_uv, uv);
	missed = valid ? 0 : missed+1;
	ticks++;
	if (ticks <= 5 || (ticks % 10) == 0 || !valid) {
		int sc = -1, act = -1;
		int ust = bg_usb_info(&sc, &act);

		pr_notice("begonia: LVTS=%d valid=%d batt=%d/%d valid=%d ext=%d aux=%d main=%d usb=%d/%d/%d\n",
			  mc,cpu,mv,deci,bat,ext,secondary,state,ust,sc,act);
	}
	if (too_hot(mc,deci) || (bat && (mv<3000 || mv>4450)) || missed>=4) {
		pr_emerg("begonia: stopping lab session, thermal/voltage limit or missing telemetry\n");
		/* The guard above wakes a suspended system. Wait for device
		 * resume before starting shutdown on a freezable worker.
		 */
		queue_work(system_freezable_wq, &limit_shutdown);
		return;
	}
	static bool usb_announced;
	if (!usb_announced && bg_usb_ready()) {
		usb_announced = true;
		pr_notice("begonia: USB CONFIGURED! Live ADB session active (t=%us)\n", ticks);
	}
	schedule_delayed_work(&monitor, qc_ramp ? msecs_to_jiffies(20) :
			      (hv_active || hv_pending || (ext == 1 && !type && !latch.slow)) ? HZ / 2 :
			      (ext != 0 || bg_screen_is_on() || dcp_owned) ? HZ : 4 * HZ);
}

bool bg_mt6360_ready(void)
{
	return bg_mt6360_present;
}
EXPORT_SYMBOL(bg_mt6360_ready);

/* Read real MT6360 VBUS_GD (reg 0xe0 bit 7) and CHG_STAT (reg 0x4a bits 7:6:
 * 0=Ready/NotCharging, 1=Charging, 2=Done, 3=Fault). Returns 0 on success.
 */
int bg_mt6360_charger_status(int *vbus_gd, int *chg_stat)
{
	int st_e0, st_4a;

	if (!bg_mt6360_present || !main_chg.io)
		return -ENODEV;
	mutex_lock(&bg_i2c5_lock);
	main_chg.failed = false;
	st_e0 = rd8_retry(&main_chg, 0xe0);
	st_4a = rd8_retry(&main_chg, 0x4a);
	mutex_unlock(&bg_i2c5_lock);
	if (st_e0 < 0 || st_4a < 0)
		return -EIO;
	if (vbus_gd)
		*vbus_gd = !!(st_e0 & BIT(7));
	if (chg_stat)
		*chg_stat = (st_4a >> 6) & 0x3;
	return 0;
}
EXPORT_SYMBOL(bg_mt6360_charger_status);

int bg_mt6360_read(u8 reg)
{
	int ret;

	if (!main_chg.io)
		return -ENODEV;
	mutex_lock(&bg_i2c5_lock);
	main_chg.failed = false;
	ret = rd8_retry(&main_chg, reg);
	mutex_unlock(&bg_i2c5_lock);
	return ret;
}
EXPORT_SYMBOL(bg_mt6360_read);

int bg_mt6360_write(u8 reg, u8 val)
{
	int ret;

	if (!main_chg.io)
		return -ENODEV;
	mutex_lock(&bg_i2c5_lock);
	main_chg.failed = false;
	if (reg == 0x7e && (val & 0xf) && (hv_active || hv_pending || hv_verify))
		ret = -EBUSY;
	else
		ret = xfer(&main_chg, reg, val);
	mutex_unlock(&bg_i2c5_lock);
	return ret;
}
EXPORT_SYMBOL(bg_mt6360_write);

int bg_mt6360_update(u8 reg, u8 mask, u8 val)
{
	int cur, next, ret;

	if (!main_chg.io)
		return -ENODEV;
	mutex_lock(&bg_i2c5_lock);
	main_chg.failed = false;
	cur = rd8_retry(&main_chg, reg);
	if (cur < 0) {
		mutex_unlock(&bg_i2c5_lock);
		return cur;
	}
	next = (cur & ~mask) | (val & mask);
	if (reg == 0x7e && (next & 0xf) && (hv_active || hv_pending || hv_verify))
		ret = -EBUSY;
	else
		ret = (next == cur) ? 0 : xfer(&main_chg, reg, next);
	mutex_unlock(&bg_i2c5_lock);
	return ret;
}
EXPORT_SYMBOL(bg_mt6360_update);

static void clear_stale_i2c(struct port *p, const char *name)
{
	u16 st, ct, sr;

	if (!p->io)
		return;
	st = readw(p->io + 0x0c);
	ct = readw(p->io + 0x10);
	sr = readw(p->io + 0x24);
	if (st && !(sr & 1)) {
		writew(st, p->io + 0x0c);
		udelay(5);
		bg_diag_log("%s cleared stale stat=%#x -> %#x\n",
			    name, st, readw(p->io + 0x0c));
	}
	if ((ct & 4) && !(sr & 1)) {
		writew(ct & ~4, p->io + 0x10);
		udelay(5);
		bg_diag_log("%s cleared stale ctrl bit2 -> %#x\n",
			    name, readw(p->io + 0x10));
	}
}

static DEFINE_MUTEX(bg_bl_lock);
static bool bg_bl_present;
static int bg_bl_last = -1;

bool bg_lm36273_ready(void)
{
	return bg_bl_present;
}
EXPORT_SYMBOL(bg_lm36273_ready);

int bg_lm36273_set(int raw)
{
	int ret = 0;

	if (!bg_bl_present || !bl.io)
		return -ENODEV;

	mutex_lock(&bg_bl_lock);
	bl.failed = false;
	if (raw <= 0) {
		ret |= xfer(&bl, 0x04, 0);
		ret |= xfer(&bl, 0x05, 0);
		ret |= xfer(&bl, 0x08, 0x00);
		bg_bl_last = 0;
	} else {
		raw = clamp(raw, 1, 2047);
		ret |= xfer(&bl, 0x04, raw & 7);
		ret |= xfer(&bl, 0x05, raw >> 3);
		if (bg_bl_last <= 0) {
			ret |= xfer(&bl, 0x08, 0x17);
			ret |= xfer(&bl, 0x03, 0xcd);
		}
		bg_bl_last = raw;
	}
	{
		int en = rd8(&bl, 0x08), lo = rd8(&bl, 0x04), hi = rd8(&bl, 0x05);

		WRITE_ONCE(lm_readback, lo < 0 || hi < 0 || en < 0 ? -1 :
			   (en & 0x17) ? (hi << 3) | (lo & 7) : 0);
		bg_diag_log("lm36273 set raw=%d ret=%d en=%d lsb=%d msb=%d\n",
			    raw, ret, en, lo, hi);
	}
	mutex_unlock(&bg_bl_lock);
	return ret ? -EIO : 0;
}
EXPORT_SYMBOL(bg_lm36273_set);

static int __init board_begin(void)
{
	int rev, bc1, bc2, lo, hi, en, bias;

	infra = bg_infra();
	if (!infra)
		return 0; /* No physical MT6785 on QEMU. */
	gpio = bg_gpio();
	top = bg_top();
	if (gpio && top) {
		get_port(&main_chg);
		clear_stale_i2c(&main_chg, "i2c5");
		if (main_chg.io) {
			int mid = rd8_retry(&main_chg, 0);

			if (mid >= 0 && (mid & 0xf0) == 0x50)
				bg_mt6360_present = true;
			pr_info("begonia: mt6360 id=%#x ready=%d\n",
				mid, bg_mt6360_present);
		}
		get_port(&aux);
		clear_stale_i2c(&aux, "i2c8");
		pr_info("begonia: i2c5 io=%d rdy=%d top=%#x pin=%#x cg=%#x tim=%#x\n",
			!!main_chg.io, ready(&main_chg), readl(top + 0xb0) & 0xff,
			(readl(gpio + main_chg.pin) >> main_chg.shift) & 0xff,
			!!(readl(infra + main_chg.reg) & main_chg.gate),
			main_chg.io ? readw(main_chg.io + 0x20) : 0);
		pr_info("begonia: i2c8 io=%d rdy=%d top=%#x pin=%#x cg=%#x tim=%#x\n",
			!!aux.io, ready(&aux), readl(top + 0xb0) & 0xff,
			(readl(gpio + aux.pin) >> aux.shift) & 0xff,
			!!(readl(infra + aux.reg) & aux.gate),
			aux.io ? readw(aux.io + 0x20) : 0);

		get_port(&bl);
		if (bl.io) {
			u16 st = readw(bl.io + 0x0c);
			u16 ct = readw(bl.io + 0x10);
			u16 sr = readw(bl.io + 0x24);
			u16 tm = readw(bl.io + 0x20);

			bg_diag_log("i2c0 raw stat=%#x ctrl=%#x start=%#x tim=%#x\n",
				    st, ct, sr, tm);
			/* Clear stale INTR_STAT left by LK when controller is idle. */
			if (st && !(sr & 1)) {
				writew(st, bl.io + 0x0c);
				udelay(5);
				bg_diag_log("i2c0 cleared stale stat=%#x -> %#x\n",
					    st, readw(bl.io + 0x0c));
			}
			/* Clear stale DMA_EN/RS bit when idle so xfer() can run. */
			if ((ct & 4) && !(sr & 1)) {
				writew(ct & ~4, bl.io + 0x10);
				udelay(5);
				bg_diag_log("i2c0 cleared stale ctrl bit2 -> %#x\n",
					    readw(bl.io + 0x10));
			}
		}
		rev = rd8_retry(&bl, 0x01);
		bc1 = rd8(&bl, 0x02);
		bc2 = rd8(&bl, 0x03);
		lo = rd8(&bl, 0x04);
		hi = rd8(&bl, 0x05);
		en = rd8(&bl, 0x08);
		bias = rd8(&bl, 0x09);
		bg_diag_log("i2c0(bl) io=%d rdy=%d top=%#x pin=%#x cg=%#x tim=%#x rev=%d bc1=%d bc2=%d en=%d bias=%d lsb=%d msb=%d\n",
			    !!bl.io, ready(&bl), readl(top + 0xb0) & 0xff,
			    (readl(gpio + bl.pin) >> bl.shift) & 0xff,
			    !!(readl(infra + bl.reg) & bl.gate),
			    bl.io ? readw(bl.io + 0x20) : 0,
			    rev, bc1, bc2, en, bias, lo, hi);
		pr_notice("begonia: i2c0(bl) io=%d rdy=%d pin=%#x cg=%#x tim=%#x rev=%d bc1=%d bc2=%d en=%d bias=%d lsb=%d msb=%d\n",
			  !!bl.io, ready(&bl),
			  (readl(gpio + bl.pin) >> bl.shift) & 0xff,
			  !!(readl(infra + bl.reg) & bl.gate),
			  bl.io ? readw(bl.io + 0x20) : 0,
			  rev, bc1, bc2, en, bias, lo, hi);
		if (bl.io && en >= 0 && bias >= 0) {
			bg_bl_present = true;
			bg_bl_last = (en & 0x17) ? max(1, (hi * 8) + (lo & 7)) : 0;
			bg_diag_log("LM36273 ACTIVE cur=%d en=%#x bias=%#x\n",
				    bg_bl_last, en, bias);
			pr_notice("begonia: LM36273 backlight ACTIVE (cur=%d en=%#x bias=%#x)\n",
				  bg_bl_last, en, bias);
		} else {
			bg_diag_log("LM36273 NOT active (io=%d en=%d bias=%d)\n",
				    !!bl.io, en, bias);
		}
	}
	smp_store_release(&monitor_ready, true);
	register_reboot_notifier(&charge_nb);
	schedule_delayed_work(&monitor,msecs_to_jiffies(250));
	return 0;
}
late_initcall(board_begin);
