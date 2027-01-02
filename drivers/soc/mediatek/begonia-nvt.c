// SPDX-License-Identifier: GPL-2.0-only
/* Begonia CSOT NT36672A G7. PIO-only transport and volatile host download
 * adapted from NetizenCore spi.rs / hostdl.rs / touch.rs and Suzaku NT36xxx.
 */
#include <linux/begonia-io.h>
#include <linux/firmware.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/cpumask.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/unaligned.h>
#include <crypto/sha2.h>
#include "begonia-sleep.h"

#define NVT_FW "novatek_nt36672a_g7_fw01.bin"
#define EVENT 0x21c00
static void __iomem *spi, *gpio, *top, *infra, *lt, *eint;
static struct input_dev *nvt_input;
static DEFINE_MUTEX(nvt_lock);
static bool nvt_irq_active;
static int nvt_irq_num;
/* The initramfs may be gone by the time the first resume runs. */
static const struct firmware *nvt_fw;
static bool nvt_paused, nvt_faulted;
static unsigned int bad_frames, irq_frames, retries;
static unsigned long rate_start, recovered_at;
static void nvt_reload(struct work_struct *work);
static DECLARE_DELAYED_WORK(reload_work, nvt_reload);

static int transfer(u8 *buf, int n)
{
	u32 v;
	int i, ret;
	u8 word[8] = {};

	if (n<=0 || n>8 || (readl(top+0x70)&BIT(15)) || (readl(infra+0xac)&BIT(26)))
		return -EIO;
	memcpy(word,buf,n);
	writel(4,spi+0x18);
	readl(spi+0x18);
	udelay(1);
	writel(0x3000,spi+0x18);
	writel(0x000b000b,spi);
	writel(0x000b000b,spi+0x28);
	readl(spi+0x1c);
	writel(((n-1)<<16)|63,spi+4);
	for (i=0; i<n; i+=4)
		writel(get_unaligned_le32(word+i),spi+0x10);
	readl(spi+4);
	writel(0x3001,spi+0x18);
	udelay(DIV_ROUND_UP((n*8+4)*12,26));
	ret = readl_poll_timeout(spi+0x1c,v,v&1,2,2000);
	if (ret)
		return ret;
	for (i=0; i<n; i+=4)
		put_unaligned_le32(readl(spi+0x14),word+i);
	memcpy(buf,word,n);
	return 0;
}

static int page(u32 a)
{
	u8 cmd[] = {0xff,a>>15,a>>7};

	return transfer(cmd,3);
}
static int read_nvt(u32 a, u8 *out, int n)
{
	if ((a&127)+n>128 || page(a))
		return -EIO;
	while (n) {
		u8 data[8] = {a&127};
		int len = min(n,6);

		if (transfer(data,len+2))
			return -EIO;
		memcpy(out,data+2,len);
		a+=len;
		out+=len;
		n-=len;
	}
	return 0;
}
static int payload(u32 a, const u8 *data, int n)
{
	u8 cmd[8] = {0x80 | (a&127)};

	if (n<1 || n>7 || (a&127)+n>128 || (a&127)==127)
		return -EINVAL;
	memcpy(cmd+1,data,n);
	return transfer(cmd,n+1);
}
static int reg_write(u32 a, u32 val, int n)
{
	u8 data[4];

	put_unaligned_le32(val,data);
	if (page(a))
		return -EIO;
	return payload(a,data,n);
}
static bool valid_info(void)
{
	u8 info[8];

	return !read_nvt(EVENT+0x78,info,8) && info[0]==26 && info[1]==229 &&
	       info[2]==18 && info[3]==36 && get_unaligned_be16(info+4)==1080 &&
	       get_unaligned_be16(info+6)==2340;
}
static bool supported(const u8 *id)
{
	return id[5]==3 && (((id[0]==10 || id[0]==11) && id[4]==0x66 &&
		(id[3]==0x72 || id[3]==0x82 || id[3]==0x70)) ||
		(id[0]==11 && id[3]==0x25 && id[4]==0x65) ||
		(id[0]==10 && id[3]==0x72 && (id[4]==0x65 || id[4]==0x67)));
}
static int reset_nvt(void)
{
	if (reg_write(0x3f0fe,0x69,1))
		return -EIO;
	msleep(5);
	return reg_write(0x3f310,0,1);
}

static int load_ram(const struct firmware *fw, bool cold)
{
	static const struct { u32 off, addr, len; } section[] = {
		{0x100,0,0xe87c},{0x11b80,0x27700,0x318},{0x1a000,0x2b800,0x800},
		{0x14800,0x24e00,0x1400},{0xe97c,0xe87c,0x11ff},{0xfb7a,0x26200,0x1267},
		{0x10de0,0x20000,0xd99},{0,0x24c70,0x100}
	};
	static const u8 pin[] = {0x0b,0x57,0xdd,0x62,0x86,0x3f,0x0f,0x20,
		0xea,0x28,0x52,0x63,0xa6,0x67,0xaf,0x3f,0xdd,0x86,0xf4,0x84,0x73,
		0xe2,0x3a,0xc6,0x38,0xef,0xeb,0xa5,0xc8,0xf6,0xad,0x03};
	u8 hash[32], id[6], state;
	unsigned long end = jiffies+6*HZ;
	int i, ret;

	if (fw->size!=118784)
		return -EINVAL;
	sha256(fw->data,fw->size,hash);
	if (memcmp(hash,pin,sizeof(pin)))
		return -EINVAL;
	/* Never drive TP_RESX or send an engineering reset to a live
	 * TDDI. Stock NT36672A HW-CRC recovery uses bootloader reset.
	 */
	if (!cold) {
		if (reset_nvt())
			return -EIO;
	} else {
		/* Dedicated TP_RESX GPIO2 only, never LCM reset. */
		writel(4,gpio+0x108);
		writel(4,gpio+4);
		if (!(readl(gpio)&4) || (readl(gpio+0x100)&4)) {
			writel(4,gpio+0x104);
			return -EIO;
		}
		ret=reg_write(0x7fff80,0x5a,1);
		msleep(5);
		writel(4,gpio+0x104);
		msleep(10);
		if (ret || !(readl(gpio+0x100)&4) || reset_nvt() ||
		    read_nvt(0x1f64e,id,6) || !supported(id) || reset_nvt())
			return -ENODEV;
	}
	for (i=0; i<ARRAY_SIZE(section); i++) {
		int pos=0;

		while (pos<section[i].len) {
			u32 a=section[i].addr+pos;
			int left=min_t(int,section[i].len-pos,128-(a&127));

			if (time_after(jiffies,end) || page(a))
				return -ETIMEDOUT;
			while (left) {
				int n=min(left,7);

				if (n>1 && (a&127)+n==127 && left>n)
					n--;
				if (payload(a,fw->data+section[i].off+pos,n))
					return -EIO;
				pos+=n;
				a+=n;
				left-=n;
			}
			cond_resched();
		}
	}
	for (i=0; i<2; i++)
		if (reg_write(0x3f128+4*i,section[i].addr,3) ||
		    reg_write(i ? 0x3f130:0x3f118,section[i].len-1,2) ||
		    reg_write(0x3f100+4*i,get_unaligned_le32(fw->data+24+4*i),4))
			return -EIO;
	if (read_nvt(0x3f30e,&state,1) || reg_write(0x3f30e,state|128,1) ||
	    reg_write(EVENT+0x60,0,1) || reg_write(EVENT+0x50,0xae,1) ||
	    reg_write(0x3f10d,1,1))
		return -EIO;
	for (i=0; i<100; i++) {
		msleep(5);
		if (read_nvt(EVENT+0x60,&state,1))
			return -EIO;
		if (state>=0xa2 && state<=0xaf && valid_info())
			return 0;
	}
	pr_warn("begonia-nvt: FW state %#x after download\n", state);
	return -ETIMEDOUT;
}


static void nvt_arm_eint1(void)
{
	if (!eint)
		return;
	/* GPIO1 as input (DIR_CLR bit 1, MODE0[7:4] = 0) */
	writel(BIT(1), gpio + 0x008);
	writel(readl(gpio + 0x300) & ~0xf0U, gpio + 0x300);
	/* MT6785 EINT1: rising edge, ack, route to AP domain 0, unmask */
	writel(BIT(1), eint + 0x1c0); /* EINT_SENS_CLR = edge */
	writel(BIT(1), eint + 0x340); /* EINT_POL_SET = rising */
	writel(BIT(1), eint + 0x040); /* EINT_ACK */
	writel(readl(eint + 0x400) | BIT(1), eint + 0x400); /* EINT_DOM_EN */
	writel(BIT(1), eint + 0x100); /* EINT_MASK_CLR = unmask */
}

static void nvt_mask(void)
{
	if (eint && nvt_irq_num > 0) {
		writel(BIT(1), eint + 0xc0);
		writel(BIT(1), eint + 0x40);
	}
}

static void nvt_release(struct input_dev *in)
{
	input_mt_sync_frame(in);
	input_sync(in);
}

static void nvt_reload(struct work_struct *work)
{
	int ret;

	guard(mutex)(&nvt_lock);
	if (!bg_screen_is_on() || !nvt_paused)
		return;

	ret = load_ram(nvt_fw, false);
	if (ret) {
		pr_warn("begonia-nvt: SRAM reload failed %d, attempt %u\n",
			ret, retries + 1);
		if (++retries < 3)
			schedule_delayed_work(&reload_work, HZ);
		return;
	}
	bad_frames = irq_frames = 0;
	rate_start = jiffies;
	recovered_at = jiffies;
	nvt_faulted = false;
	nvt_paused = false;
	if (nvt_irq_num > 0 && bg_screen_is_on())
		nvt_arm_eint1();
	pr_info("begonia-nvt: SRAM ready after resume/recovery\n");
}

static bool nvt_fault(const u8 *p)
{
	int i;

	if (!memchr_inv(p, 0x77, 6))
		return true;
	for (i = 0; i < 6; i++)
		if (p[i] != 0xfd && p[i] != 0xfe)
			return false;
	return true;
}

static void read_and_report_nvt(struct input_dev *in, bool from_irq)
{
	u8 frame[60];
	int i, ret;
	unsigned int seen = 0;

	guard(mutex)(&nvt_lock);
	if (!bg_screen_is_on() || nvt_paused)
		return;
	if (time_after_eq(jiffies, rate_start + HZ)) {
		irq_frames = 0;
		rate_start = jiffies;
	}
	ret = read_nvt(EVENT, frame, sizeof(frame));
	if (from_irq && ++irq_frames > 400) {
		pr_warn_ratelimited("begonia-nvt: EINT1 storm, resetting controller\n");
		goto recover;
	}
	if (ret || nvt_fault(frame)) {
		if (++bad_frames < 10)
			goto out;
		if (ret)
			pr_warn_ratelimited("begonia-nvt: SPI read failed %d\n", ret);
		else
			pr_info_ratelimited("begonia-nvt: FW recovery marker %02x\n",
					    frame[0]);
		goto recover;
	}
	bad_frames = 0;
	for (i=0; i<10; i++) {
		u8 *p=frame+i*6;
		int id=p[0]>>3, ev=p[0]&7;
		int x=(p[1]<<4)|(p[3]>>4), y=(p[2]<<4)|(p[3]&15);

		if (!id || id>10 || (seen&BIT(id)) || (ev!=1 && ev!=2) ||
		    x>=1080 || y>=2340)
			continue;
		seen |= BIT(id);
		input_mt_slot(in,id-1);
		input_mt_report_slot_state(in,MT_TOOL_FINGER,true);
		input_report_abs(in,ABS_MT_POSITION_X,x);
		input_report_abs(in,ABS_MT_POSITION_Y,y);
	}
	input_mt_sync_frame(in);
	input_sync(in);
out:
	if (from_irq && bg_screen_is_on())
		writel(BIT(1), eint + 0x100);
	return;
recover:
	nvt_faulted = true;
	nvt_mask();
	nvt_release(in);
	nvt_paused = true;
	retries = 0;
	/* Recover immediately on first fault. Throttle a new fault from a
	 * controller that has just passed the firmware check.
	 */
	mod_delayed_work(system_wq, &reload_work,
			 recovered_at && time_before(jiffies, recovered_at + HZ) ? HZ : 0);
}

static irqreturn_t nvt_eint_hardirq(int irq, void *dev_id)
{
	if (!eint || !(readl(eint + 0x000) & BIT(1)))
		return IRQ_NONE;
	writel(BIT(1), eint + 0x0c0); /* EINT_MASK_SET */
	writel(BIT(1), eint + 0x040); /* EINT_ACK */
	return IRQ_WAKE_THREAD;
}

static irqreturn_t nvt_eint_thread(int irq, void *dev_id)
{
	struct input_dev *in = dev_id;

	if (!READ_ONCE(nvt_irq_active)) {
		WRITE_ONCE(nvt_irq_active, true);
		pr_info("begonia-nvt: hardware EINT1 touch IRQ active!\n");
	}
	read_and_report_nvt(in, true);
	return IRQ_HANDLED;
}

void begonia_nvt_set_screen(bool on)
{
	if (!nvt_input)
		return;
	cancel_delayed_work_sync(&reload_work);
	guard(mutex)(&nvt_lock);
	nvt_mask();
	nvt_paused = true;
	/* The LK port keeps panel bias and reset asserted high. It lacks
	 * the stock LCM reset sequence needed to leave TP deep sleep.
	 * Retain SRAM across blanking and reset only on a detected fault.
	 */
	if (!on) {
		nvt_release(nvt_input);
	} else if (nvt_faulted) {
		retries = 0;
		mod_delayed_work(system_wq, &reload_work, 0);
	} else {
		nvt_paused = false;
		bad_frames = irq_frames = 0;
		rate_start = jiffies;
		if (nvt_irq_num > 0)
			nvt_arm_eint1();
	}
}
EXPORT_SYMBOL(begonia_nvt_set_screen);

static void poll_nvt(struct input_dev *in)
{
	read_and_report_nvt(in, false);
}

static void nvt_free_fw(void *data)
{
	release_firmware(data);
}

static int nvt_probe(struct platform_device *pdev)
{
	struct device *dev=&pdev->dev;
	struct resource *r=platform_get_resource(pdev,IORESOURCE_MEM,0);
	struct input_dev *in;
	int ret, i;
	u32 mux, lcm;

	if (!bg_csot_ready() || !r || r->start!=0x11019000 || resource_size(r)!=4096)
		return -ENODEV;
	gpio=bg_gpio();
	top=bg_top();
	infra=bg_infra();
	lt=bg_bank("/iocfg_lt@11f20000","mediatek,iocfg_lt",0x11f20000);
	if (!top || !gpio || !infra || !lt)
		return -ENODEV;
	lcm=(readl(gpio+0x350)>>16)&15;
	if ((lcm!=1 && (lcm || !(readl(gpio+16)&4096) || !(readl(gpio+0x110)&4096))) ||
	    (readl(gpio+0x300)&0xf00))
		return -EBUSY;
	mux=(readl(gpio+0x340)>>12)&0xffff;
	for (i=0; i<4; i++)
		if (((mux>>(4*i))&15)!=0 && ((mux>>(4*i))&15)!=5)
			return -EBUSY;
	if (readl(top+0x70)&BIT(15))
		writel(BIT(15),top+0x78);
	if ((readl(top+0x70)&BIT(15)) || bg_enable(infra,0xac,BIT(26)))
		return -EIO;
	spi=devm_platform_ioremap_resource(pdev,0);
	if (IS_ERR(spi))
		return PTR_ERR(spi);
	if ((readl(spi+0x18)&0xc17) || readl(spi+0x24))
		return -EBUSY;
	if (!(readl(lt+0x50)&BIT(5)))
		writel(BIT(5),lt+0x54);
	if (mux!=0x5555)
		writel(0x0dddd000,gpio+0x34c);
	if (!(readl(lt+0x50)&BIT(5)) || ((readl(gpio+0x340)>>12)&0xffff)!=0x5555)
		return -EIO;
	ret = request_firmware_direct(&nvt_fw, NVT_FW, dev);
	if (!ret)
		ret = devm_add_action_or_reset(dev, nvt_free_fw, (void *)nvt_fw);
	if (ret)
		return ret;
	if (!(readl(gpio)&4) || !(readl(gpio+0x100)&4) || !valid_info()) {
		ret = load_ram(nvt_fw, false);
		if (ret)
			return dev_err_probe(dev,ret,"NVT SRAM startup failed\n");
	}
	in=devm_input_allocate_device(dev);
	if (!in)
		return -ENOMEM;
	in->name="Begonia NT36672A";
	in->id.bustype=BUS_SPI;
	input_set_abs_params(in,ABS_MT_POSITION_X,0,1079,0,0);
	input_set_abs_params(in,ABS_MT_POSITION_Y,0,2339,0,0);
	ret=input_mt_init_slots(in,10,INPUT_MT_DIRECT|INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	eint = bg_bank("/apirq@1000b000", "mediatek,apirq", 0x1000b000);
	if (eint) {
		struct device_node *np = of_find_compatible_node(NULL, NULL, "mediatek,apirq");

		if (np) {
			int irq = of_irq_get(np, 0);

			of_node_put(np);
			if (irq > 0 && !devm_request_threaded_irq(dev, irq, nvt_eint_hardirq,
							     nvt_eint_thread,
							     IRQF_SHARED | IRQF_ONESHOT,
							     "begonia-nvt-eint1", in)) {
				nvt_irq_num = irq;
				{
					cpumask_t big_mask;
					cpumask_clear(&big_mask);
					cpumask_set_cpu(6, &big_mask);
					cpumask_set_cpu(7, &big_mask);
					irq_set_affinity_and_hint(irq, &big_mask);
				}
				pr_info("begonia-nvt: EINT1 IRQ %d armed on big cores 6-7\n", irq);
			}
		}
	}
	if (nvt_irq_num <= 0) {
		ret=input_setup_polling(in,poll_nvt);
		if (ret)
			return ret;
		input_set_poll_interval(in,8);
	}
	ret=input_register_device(in);
	if (ret)
		return ret;
	nvt_input = in;
	if (nvt_irq_num > 0 && bg_screen_is_on())
		nvt_arm_eint1();
	return 0;
}
static const struct of_device_id nvt_match[] = {
	{ .compatible="mediatek,mt6765-spi" }, {}
};
static struct platform_driver nvt_driver = {
	.probe=nvt_probe,
	.driver={ .name="begonia-nvt", .of_match_table=nvt_match, .suppress_bind_attrs=true },
};
/* Firmware is available after the initramfs unpack completes. */
static int __init nvt_begin(void)
{
	return platform_driver_register(&nvt_driver);
}
late_initcall(nvt_begin);
