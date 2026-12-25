// SPDX-License-Identifier: GPL-2.0-only
/* Limited MT6785 v2 FIFO access on LK-configured buses 0, 5 and 8.
 * NetizenCore i2c.rs, charge.rs, display.rs. Single built-in board owner.
 */
#include <linux/begonia-io.h>
#include <linux/backlight.h>
#include <linux/leds.h>
#include <linux/pm_wakeup.h>
#include <linux/reboot.h>
#include <linux/sched/debug.h>
#include <linux/sched/signal.h>
#include <linux/string.h>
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
static struct wakeup_source *bg_nosuspend_ws;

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
	ctrl = p==&main_chg && (readw(b+0x30)&128) ? 0x22 : 0x28;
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

static void supervise(struct work_struct *work);
static DECLARE_DELAYED_WORK(monitor,supervise);
static void supervise(struct work_struct *work)
{
	static int missed;
	static unsigned int ticks;
	static int last_ext = -1;
	int mv=0, deci=0, ext=-1, mc=0, state=0;
	bool bat = !bg_battery(&mv,&deci,&ext);
	bool cpu = !bg_peak(&mc);
	bool valid = bat && cpu;
	bool secondary = true;

	bg_kick_wdt();

	if (ext >= 0 && (ext != last_ext || (ticks % 10) == 0)) {
		extern void bg_pwrap_power_changed(void);

		if (ext != last_ext)
			bg_diag_log("usb ext changed %d -> %d (mv=%d deci=%d)\n",
				    last_ext, ext, mv, deci);
		last_ext = ext;
		bg_pwrap_power_changed();
	}

	if (ext != 0) {
		extern bool bg_charging_is_enabled(void);
		bool safe_chg = valid && !too_hot(mc, deci) &&
				mv >= 3000 && mv < 4420 && deci < 440 &&
				bg_charging_is_enabled();

		secondary = stop_aux();
		mutex_lock(&bg_i2c5_lock);
		if (main_chg.io) {
			int ctrl = rd8_retry(&main_chg, 0x12);

			if (ctrl >= 0) {
				int want = safe_chg ? (ctrl | 1) : (ctrl & ~1);

				if (want != ctrl)
					xfer(&main_chg, 0x12, want);
				state = safe_chg ? 2 : 0;
			} else {
				state = ctrl;
			}
		}
		mutex_unlock(&bg_i2c5_lock);
	}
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
		kernel_power_off();
		return;
	}
	static bool usb_announced;
	if (!usb_announced && bg_usb_ready()) {
		usb_announced = true;
		pr_notice("begonia: USB CONFIGURED! Live ADB session active (t=%us)\n", ticks);
	}
	{
		extern bool bg_screen_is_on(void);

		schedule_delayed_work(&monitor, bg_screen_is_on() ? HZ : 4 * HZ);
	}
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
	bg_diag_log("lm36273 set raw=%d ret=%d en=%d lsb=%d msb=%d\n",
		    raw, ret, rd8(&bl, 0x08), rd8(&bl, 0x04), rd8(&bl, 0x05));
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
	/*
	 * Hold a wakeup source so Android system_suspend does not enter
	 * PSCI_SYSTEM_SUSPEND while MT6785 SPM wakeup IRQs are not yet
	 * configured (power key is polled and TOPRGU WDT is kicked by workqueue).
	 * Screen-off and instant power-button wake still work normally.
	 */
	bg_nosuspend_ws = wakeup_source_register(NULL, "begonia-nosuspend");
	if (bg_nosuspend_ws) {
		__pm_stay_awake(bg_nosuspend_ws);
		pr_info("begonia: holding wakeup source to prevent broken deep suspend\n");
	}
	schedule_delayed_work(&monitor,msecs_to_jiffies(250));
	return 0;
}
late_initcall(board_begin);
