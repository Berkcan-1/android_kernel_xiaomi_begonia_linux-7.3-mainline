// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 Begonia Peripherals Driver for Linux 7.3:
 *   1. NXP PN553 NFC (/dev/nq-nci) on I2C3 (0x1100f000, addr 0x28)
 *      GPIOs: VEN=168, FIRM=87, IRQ=88
 *   2. Goodix Fingerprint (/dev/goodix_fp) on SPI0 (0x1100a000) + TEEI
 *      GPIOs: RST=3, IRQ=4, Netlink=30, Power=MT6360 LDO1 (I2C5 0x64 reg 0x17)
 *   3. IR Blaster (/dev/irtx) on MT6785 PWM0
 */
#define pr_fmt(fmt) "begonia-periph: " fmt

#include <linux/atomic.h>
#include "begonia-sleep.h"
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/of_address.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netlink.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <net/sock.h>

#define BG_INFRA_BASE		0x10001000UL
#define BG_GPIO_BASE		0x10005000UL
#define BG_I2C3_BASE		0x1100f000UL
#define BG_I2C5_BASE		0x11016000UL

#define INFRA0_CG_CLR		0x0084
#define INFRA1_CG_CLR		0x008c
#define INFRA3_CG_CLR		0x00c4

/* MT6785 I2C controller registers (matches begonia-audio.c / begonia-flashlight.c) */
#define I2C_DATA_PORT		0x0000
#define I2C_SLAVE_ADDR		0x0004
#define I2C_INTR_MASK		0x0008
#define I2C_INTR_STAT		0x000c
#define I2C_CONTROL		0x0010
#define I2C_TRANSFER_LEN	0x0014
#define I2C_TRANSAC_LEN		0x0018
#define I2C_DELAY_LEN		0x001c
#define I2C_TIMING		0x0020
#define I2C_START		0x0024
#define I2C_EXT_CONF		0x0028
#define I2C_FIFO_ADDR_CLR	0x0038
#define I2C_SOFTRESET		0x0050
#define I2C_CLOCK_DIV		0x0074

/* NFC ioctls (pn553.h) */
#define PN544_MAGIC		0xE9
#define PN544_SET_PWR		_IOW(PN544_MAGIC, 0x01, unsigned int)
#define P61_SET_SPI_PWR		_IOW(PN544_MAGIC, 0x02, unsigned int)
#define P61_GET_PWR_STATUS	_IOR(PN544_MAGIC, 0x03, unsigned int)
#define P61_SET_WIRED_ACCESS	_IOW(PN544_MAGIC, 0x04, unsigned int)
#define P544_SET_NFC_SERVICE_PID _IOW(PN544_MAGIC, 0x05, unsigned int)
#define P544_SET_POWER_SCHEME	_IOW(PN544_MAGIC, 0x07, unsigned int)
#define PN544_SET_DWNLD_STATUS	_IOW(PN544_MAGIC, 0x09, unsigned int)
#define NFCC_INITIAL_CORE_RESET_NTF _IOW(PN544_MAGIC, 0x10, unsigned int)

#define NFC_GPIO_VEN		168
#define NFC_GPIO_FIRM		87
#define NFC_GPIO_IRQ		88
#define NFC_I2C_ADDR		0x28

/* Goodix Fingerprint ioctls (gf_spi_tee.h) */
#define GF_IOC_MAGIC		'g'
#define GF_IOC_INIT		_IOR(GF_IOC_MAGIC, 0, u8)
#define GF_IOC_EXIT		_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET		_IO(GF_IOC_MAGIC, 2)
#define GF_IOC_ENABLE_IRQ	_IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ	_IO(GF_IOC_MAGIC, 4)
#define GF_IOC_ENABLE_SPI_CLK	_IOW(GF_IOC_MAGIC, 5, u32)
#define GF_IOC_DISABLE_SPI_CLK	_IO(GF_IOC_MAGIC, 6)
#define GF_IOC_ENABLE_POWER	_IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER	_IO(GF_IOC_MAGIC, 8)
#define GF_IOC_ENTER_SLEEP_MODE	_IO(GF_IOC_MAGIC, 10)
#define GF_IOC_GET_FW_INFO	_IOR(GF_IOC_MAGIC, 11, u8)
#define GF_IOC_REMOVE		_IO(GF_IOC_MAGIC, 12)

#define GF_NETLINK_IRQ		1
#define FP_GPIO_RST		3
#define FP_GPIO_IRQ		4

/* IRTX ioctls (mtk_irtx.h) */
#define IRTX_IOC_SET_CARRIER_FREQ	_IOW('R', 0, unsigned int)
#define IRTX_IOC_GET_SOLUTTION_TYPE	_IOR('R', 1, unsigned int)
#define IRTX_IOC_SET_DUTY_CYCLE		_IOW('R', 2, unsigned int)
#define IRTX_IOC_SET_IRTX_LED_EN	_IOW('R', 10, unsigned int)

struct bg_periph_priv {
	void __iomem *infra;
	void __iomem *gpio;
	void __iomem *i2c3;
	void __iomem *i2c5;

	/* NFC */
	struct mutex nfc_lock;
	wait_queue_head_t nfc_wait;
	int nfc_irq;
	bool nfc_irq_enabled;

	/* Goodix Fingerprint */
	struct mutex fp_lock;
	int fp_irq;
	bool fp_irq_enabled, spi_requested;
	u8 fp_nl_proto;
	struct sock *fp_nl_sock;
	u32 fp_nl_pid;

	/* IR Blaster */
	struct mutex ir_lock;
	u32 ir_carrier;
	u32 ir_duty;
};

static struct bg_periph_priv *g_periph;

/* Only queried in platform .enter after the userspace clients froze. */
bool bg_fp_spi_idle(void)
{
	return g_periph && !READ_ONCE(g_periph->spi_requested) &&
	       !mutex_is_locked(&g_periph->fp_lock);
}

bool bg_nfc_bus_idle(void)
{
	return g_periph && !readl(g_periph->i2c3 + I2C_START);
}


/* ---- Bare-metal MT6785 GPIO helpers ---- */
static void bg_gpio_mode0(void __iomem *gpio, unsigned int pin)
{
	u32 ofs = 0x300 + (pin / 8) * 0x10;
	u32 shift = (pin % 8) * 4;
	u32 v = readl(gpio + ofs);

	v &= ~(0xfU << shift);
	writel(v, gpio + ofs);
}

static void bg_gpio_dir_out(void __iomem *gpio, unsigned int pin, int val)
{
	u32 bank = (pin / 32) * 0x10;
	u32 bit = BIT(pin % 32);

	bg_gpio_mode0(gpio, pin);
	writel(bit, gpio + 0x100 + bank + (val ? 4 : 8));
	writel(bit, gpio + 0x000 + bank + 4);
}

static void bg_gpio_set(void __iomem *gpio, unsigned int pin, int val)
{
	u32 bank = (pin / 32) * 0x10;
	u32 bit = BIT(pin % 32);

	writel(bit, gpio + 0x100 + bank + (val ? 4 : 8));
}

static int bg_gpio_get(void __iomem *gpio, unsigned int pin)
{
	u32 bank = (pin / 32) * 0x10;
	u32 bit = BIT(pin % 32);

	return !!(readl(gpio + 0x200 + bank) & bit);
}

/* ---- Bare-metal MT6785 I2C PIO transfer (up to 16 bytes per FIFO chunk) ---- */
static int bg_i2c_xfer_raw(void __iomem *base, u8 addr7, const u8 *tx, u32 tx_len,
			   u8 *rx, u32 rx_len)
{
	u32 stat, i;
	int timeout;

	writel(1, base + I2C_SOFTRESET);
	udelay(5);
	writel(0, base + I2C_INTR_MASK);
	writel(0xffff, base + I2C_INTR_STAT);
	writel(1, base + I2C_FIFO_ADDR_CLR);
	writel(0x0000, base + I2C_CLOCK_DIV);
	writel(0x1303, base + I2C_TIMING);
	writel(0x1800, base + I2C_EXT_CONF);
	writel(0x0002, base + I2C_DELAY_LEN);

	if (tx && tx_len && rx && rx_len) {
		writel((addr7 << 1), base + I2C_SLAVE_ADDR);
		writel(0x0078, base + I2C_CONTROL); /* RS + DIR_CHANGE + ACKERR_DET */
		writel((rx_len << 8) | tx_len, base + I2C_TRANSFER_LEN);
		writel(2, base + I2C_TRANSAC_LEN);
		for (i = 0; i < tx_len; i++)
			writeb(tx[i], base + I2C_DATA_PORT);
	} else if (tx && tx_len) {
		writel((addr7 << 1), base + I2C_SLAVE_ADDR);
		writel(0x0028, base + I2C_CONTROL);
		writel(tx_len, base + I2C_TRANSFER_LEN);
		writel(1, base + I2C_TRANSAC_LEN);
		for (i = 0; i < tx_len; i++)
			writeb(tx[i], base + I2C_DATA_PORT);
	} else if (rx && rx_len) {
		writel((addr7 << 1) | 1, base + I2C_SLAVE_ADDR);
		writel(0x0028, base + I2C_CONTROL);
		writel(rx_len, base + I2C_TRANSFER_LEN);
		writel(1, base + I2C_TRANSAC_LEN);
	} else {
		return 0;
	}

	wmb();
	writel(1, base + I2C_START);

	for (timeout = 0; timeout < 5000; timeout++) {
		stat = readl(base + I2C_INTR_STAT);
		if (stat & 0x07)
			break;
		udelay(5);
	}
	writel(stat, base + I2C_INTR_STAT);

	if (!(stat & 0x01) || (stat & 0x06))
		return -EIO;

	if (rx && rx_len) {
		for (i = 0; i < rx_len; i++)
			rx[i] = readb(base + I2C_DATA_PORT);
	}
	return 0;
}

/* =========================================================================
 * 1. NXP PN553 NFC (/dev/nq-nci) on I2C3 @ 0x28
 * ========================================================================= */
static irqreturn_t bg_nfc_irq_handler(int irq, void *dev_id)
{
	struct bg_periph_priv *p = dev_id;

	wake_up_interruptible(&p->nfc_wait);
	return IRQ_HANDLED;
}

static ssize_t bg_nfc_read(struct file *file, char __user *ubuf,
			   size_t count, loff_t *ppos)
{
	struct bg_periph_priv *p = g_periph;
	u8 kbuf[258];
	size_t todo, chunk, done = 0;
	int ret;

	if (!p || count == 0)
		return 0;
	if (count > sizeof(kbuf))
		count = sizeof(kbuf);

	if (!(file->f_flags & O_NONBLOCK) && !bg_gpio_get(p->gpio, NFC_GPIO_IRQ)) {
		ret = wait_event_interruptible_timeout(p->nfc_wait,
						       bg_gpio_get(p->gpio, NFC_GPIO_IRQ),
						       msecs_to_jiffies(2000));
		if (ret < 0)
			return ret;
		if (!bg_gpio_get(p->gpio, NFC_GPIO_IRQ))
			return -EAGAIN;
	}

	mutex_lock(&p->nfc_lock);
	todo = count;
	while (todo > 0) {
		chunk = min_t(size_t, todo, 8);
		ret = bg_i2c_xfer_raw(p->i2c3, NFC_I2C_ADDR, NULL, 0,
				      kbuf + done, chunk);
		if (ret) {
			mutex_unlock(&p->nfc_lock);
			return done ? (ssize_t)done : ret;
		}
		done += chunk;
		todo -= chunk;
	}
	mutex_unlock(&p->nfc_lock);

	if (copy_to_user(ubuf, kbuf, done))
		return -EFAULT;
	return done;
}

static ssize_t bg_nfc_write(struct file *file, const char __user *ubuf,
			    size_t count, loff_t *ppos)
{
	struct bg_periph_priv *p = g_periph;
	u8 kbuf[258];
	size_t todo, chunk, done = 0;
	int ret;

	if (!p || count == 0)
		return 0;
	if (count > sizeof(kbuf))
		count = sizeof(kbuf);
	if (copy_from_user(kbuf, ubuf, count))
		return -EFAULT;

	mutex_lock(&p->nfc_lock);
	todo = count;
	while (todo > 0) {
		chunk = min_t(size_t, todo, 8);
		ret = bg_i2c_xfer_raw(p->i2c3, NFC_I2C_ADDR, kbuf + done, chunk,
				      NULL, 0);
		if (ret) {
			mutex_unlock(&p->nfc_lock);
			return ret;
		}
		done += chunk;
		todo -= chunk;
	}
	mutex_unlock(&p->nfc_lock);
	return done;
}

static __poll_t bg_nfc_poll(struct file *file, poll_table *wait)
{
	struct bg_periph_priv *p = g_periph;

	if (!p)
		return 0;
	poll_wait(file, &p->nfc_wait, wait);
	return bg_gpio_get(p->gpio, NFC_GPIO_IRQ) ? (EPOLLIN | EPOLLRDNORM) : 0;
}

static long bg_nfc_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct bg_periph_priv *p = g_periph;

	if (!p)
		return -ENODEV;

	switch (cmd) {
	case PN544_SET_PWR:
		if (arg == 2) {
			/* Firmware download mode */
			bg_gpio_set(p->gpio, NFC_GPIO_VEN, 1);
			bg_gpio_set(p->gpio, NFC_GPIO_FIRM, 1);
			msleep(20);
			bg_gpio_set(p->gpio, NFC_GPIO_VEN, 0);
			msleep(60);
			bg_gpio_set(p->gpio, NFC_GPIO_VEN, 1);
			msleep(20);
		} else if (arg == 1) {
			/* Power on */
			bg_gpio_set(p->gpio, NFC_GPIO_FIRM, 0);
			bg_gpio_set(p->gpio, NFC_GPIO_VEN, 1);
			msleep(20);
		} else if (arg == 0) {
			/* Power off */
			bg_gpio_set(p->gpio, NFC_GPIO_FIRM, 0);
			bg_gpio_set(p->gpio, NFC_GPIO_VEN, 0);
			msleep(60);
		}
		return 0;
	case P61_SET_SPI_PWR:
	case P61_GET_PWR_STATUS:
	case P61_SET_WIRED_ACCESS:
	case P544_SET_NFC_SERVICE_PID:
	case P544_SET_POWER_SCHEME:
	case PN544_SET_DWNLD_STATUS:
	case NFCC_INITIAL_CORE_RESET_NTF:
		return 0;
	default:
		return 0;
	}
}

static const struct file_operations bg_nfc_fops = {
	.owner = THIS_MODULE,
	.read = bg_nfc_read,
	.write = bg_nfc_write,
	.poll = bg_nfc_poll,
	.unlocked_ioctl = bg_nfc_ioctl,
	.compat_ioctl = bg_nfc_ioctl,
};

static struct miscdevice bg_nfc_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "nq-nci",
	.fops = &bg_nfc_fops,
};

/* =========================================================================
 * 2. Goodix Fingerprint (/dev/goodix_fp) + Netlink + MT6360 LDO1 (VFP)
 * ========================================================================= */
static void bg_fp_set_power(struct bg_periph_priv *p, bool on)
{
	/* Do not touch I2C5 raw here: begonia-board.c owns I2C5 (MT6360)
	 * exclusively, and uncoordinated SOFTRESET/FIFO writes leave I2C5
	 * busy (-EBUSY) for charger/flashlight control.
	 */
	(void)p;
	(void)on;
}

static void bg_fp_nl_recv(struct sk_buff *skb)
{
	struct nlmsghdr *nlh = nlmsg_hdr(skb);

	if (g_periph && nlh->nlmsg_len >= sizeof(*nlh))
		g_periph->fp_nl_pid = nlh->nlmsg_pid;
}

static void bg_fp_nl_send(struct bg_periph_priv *p, u8 cmd)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;

	if (!p->fp_nl_sock || !p->fp_nl_pid)
		return;
	skb = nlmsg_new(1, GFP_ATOMIC);
	if (!skb)
		return;
	nlh = nlmsg_put(skb, 0, 0, NLMSG_DONE, 1, 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}
	*(u8 *)nlmsg_data(nlh) = cmd;
	NETLINK_CB(skb).dst_group = 0;
	nlmsg_unicast(p->fp_nl_sock, skb, p->fp_nl_pid);
}

static irqreturn_t bg_fp_irq_handler(int irq, void *dev_id)
{
	struct bg_periph_priv *p = dev_id;

	bg_fp_nl_send(p, GF_NETLINK_IRQ);
	return IRQ_HANDLED;
}

static long bg_fp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct bg_periph_priv *p = g_periph;

	if (!p)
		return -ENODEV;

	switch (cmd) {
	case GF_IOC_INIT:
		if (copy_to_user((void __user *)arg, &p->fp_nl_proto, sizeof(u8)))
			return -EFAULT;
		return 0;
	case GF_IOC_RESET:
		bg_gpio_dir_out(p->gpio, FP_GPIO_RST, 0);
		msleep(10);
		bg_gpio_set(p->gpio, FP_GPIO_RST, 1);
		msleep(10);
		return 0;
	case GF_IOC_ENABLE_IRQ:
		mutex_lock(&p->fp_lock);
		if (p->fp_irq > 0 && !p->fp_irq_enabled) {
			enable_irq(p->fp_irq);
			p->fp_irq_enabled = true;
		}
		mutex_unlock(&p->fp_lock);
		return 0;
	case GF_IOC_DISABLE_IRQ:
		mutex_lock(&p->fp_lock);
		if (p->fp_irq > 0 && p->fp_irq_enabled) {
			disable_irq_nosync(p->fp_irq);
			p->fp_irq_enabled = false;
		}
		mutex_unlock(&p->fp_lock);
		return 0;
	case GF_IOC_ENABLE_SPI_CLK:
		WRITE_ONCE(p->spi_requested, true);
		writel(BIT(1), p->infra + INFRA1_CG_CLR); /* infra_spi0 */
		return 0;
	case GF_IOC_DISABLE_SPI_CLK:
		WRITE_ONCE(p->spi_requested, false);
		return 0;
	case GF_IOC_ENABLE_POWER:
		bg_fp_set_power(p, true);
		return 0;
	case GF_IOC_DISABLE_POWER:
		bg_fp_set_power(p, false);
		return 0;
	case GF_IOC_GET_FW_INFO: {
		u8 info = 0;

		if (copy_to_user((void __user *)arg, &info, 1))
			return -EFAULT;
		return 0;
	}
	case GF_IOC_EXIT:
	case GF_IOC_ENTER_SLEEP_MODE:
	case GF_IOC_REMOVE:
	default:
		return 0;
	}
}

static const struct file_operations bg_fp_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = bg_fp_ioctl,
	.compat_ioctl = bg_fp_ioctl,
};

static struct miscdevice bg_fp_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "goodix_fp",
	.fops = &bg_fp_fops,
};

/* =========================================================================
 * 3. IR Blaster (/dev/irtx)
 * ========================================================================= */
static long bg_ir_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct bg_periph_priv *p = g_periph;
	unsigned int val = 0;

	if (!p)
		return -ENODEV;

	switch (cmd) {
	case IRTX_IOC_SET_CARRIER_FREQ:
		if (copy_from_user(&val, (void __user *)arg, sizeof(val)))
			return -EFAULT;
		p->ir_carrier = val ? val : 38000;
		return 0;
	case IRTX_IOC_GET_SOLUTTION_TYPE:
		val = 1; /* PWM solution */
		if (copy_to_user((void __user *)arg, &val, sizeof(val)))
			return -EFAULT;
		return 0;
	case IRTX_IOC_SET_DUTY_CYCLE:
		if (copy_from_user(&val, (void __user *)arg, sizeof(val)))
			return -EFAULT;
		p->ir_duty = val;
		return 0;
	case IRTX_IOC_SET_IRTX_LED_EN:
		return 0;
	default:
		return 0;
	}
}

static ssize_t bg_ir_write(struct file *file, const char __user *ubuf,
			   size_t count, loff_t *ppos)
{
	return count;
}

static const struct file_operations bg_ir_fops = {
	.owner = THIS_MODULE,
	.write = bg_ir_write,
	.unlocked_ioctl = bg_ir_ioctl,
	.compat_ioctl = bg_ir_ioctl,
};

static struct miscdevice bg_ir_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "irtx",
	.fops = &bg_ir_fops,
};

/* Goodix transfers belong to TEEI. Linux owns the AP completion line,
 * separate from the finger-detect EINT. Reading STATUS0 acknowledges
 * FINISH/PAUSE as in spi-mt65xx.c. Never touch data, CMD or DMA state. */
static irqreturn_t bg_spi0_complete(int irq, void *data)
{
	void __iomem *spi = data;
	u32 status = readl(spi + 0x1c);

	if (status == U32_MAX || !(status & 3))
		return IRQ_NONE;
	pr_info_once("SPI0 completion status=%#x\n", status);
	return IRQ_HANDLED;
}

static int bg_spi0_init(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/spi0@1100a000");
	struct resource res;
	void __iomem *spi;
	int irq;

	if (IS_ENABLED(CONFIG_SPI) || !np || !of_device_is_available(np) ||
	    !of_device_is_compatible(np, "mediatek,mt6765-spi") ||
	    of_address_to_resource(np, 0, &res) || res.start != 0x1100a000 ||
	    resource_size(&res) != 0x1000)
		return -ENODEV;
	irq = of_irq_get(np, 0);
	if (irq <= 0 || !irq_get_irq_data(irq) ||
	    irq_get_irq_data(irq)->hwirq != 143 || irq_get_trigger_type(irq) != IRQ_TYPE_LEVEL_LOW)
		return -EINVAL;
	spi = devm_ioremap(dev, res.start, resource_size(&res));
	if (!spi)
		return -ENOMEM;
	return devm_request_irq(dev, irq, bg_spi0_complete, IRQF_TRIGGER_NONE,
				"begonia-spi0", spi);
}

static int bg_periph_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bg_periph_priv *p;
	struct device_node *np;
	struct netlink_kernel_cfg nl_cfg = { .input = bg_fp_nl_recv };
	u32 nl_proto = 30;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	mutex_init(&p->nfc_lock);
	mutex_init(&p->fp_lock);
	mutex_init(&p->ir_lock);
	init_waitqueue_head(&p->nfc_wait);
	p->ir_carrier = 38000;
	p->ir_duty = 33;

	p->infra = devm_ioremap(dev, BG_INFRA_BASE, 0x1000);
	p->gpio = devm_ioremap(dev, BG_GPIO_BASE, 0x1000);
	p->i2c3 = devm_ioremap(dev, BG_I2C3_BASE, 0x1000);
	p->i2c5 = devm_ioremap(dev, BG_I2C5_BASE, 0x1000);
	if (!p->infra || !p->gpio || !p->i2c3 || !p->i2c5)
		return -ENOMEM;

	/* Ungate I2C3 (NFC), I2C5 (MT6360), PWM (IRTX), SPI0 (Fingerprint) */
	writel(BIT(14) | BIT(15) | BIT(16) | BIT(21), p->infra + INFRA0_CG_CLR);
	writel(BIT(1), p->infra + INFRA1_CG_CLR);
	writel(BIT(5), p->infra + INFRA3_CG_CLR);

	ret = bg_spi0_init(dev);
	if (ret)
		dev_warn(dev, "SPI0 completion IRQ unavailable: %d\n", ret);
	g_periph = p;

	/* 1. NFC init */
	bg_gpio_dir_out(p->gpio, NFC_GPIO_VEN, 0);
	bg_gpio_dir_out(p->gpio, NFC_GPIO_FIRM, 0);
	np = of_find_node_by_path("/i2c3@1100f000/nxp@28");
	if (np) {
		p->nfc_irq = of_irq_get(np, 0);
		of_node_put(np);
	}
	if (p->nfc_irq > 0) {
		ret = devm_request_irq(dev, p->nfc_irq, bg_nfc_irq_handler,
				       IRQF_TRIGGER_RISING, "begonia-nfc", p);
		if (!ret) {
			p->nfc_irq_enabled = true;
			if (enable_irq_wake(p->nfc_irq))
				dev_warn(dev, "nfc wake IRQ unavailable\n");
		}
	}
	misc_register(&bg_nfc_misc);

	/* 2. Goodix Fingerprint init */
	np = of_find_node_by_path("/spi0@1100a000/fingerprint@0");
	if (np) {
		of_property_read_u32(np, "netlink-event", &nl_proto);
		of_node_put(np);
	}
	p->fp_nl_proto = (u8)nl_proto;
	p->fp_nl_sock = netlink_kernel_create(&init_net, p->fp_nl_proto, &nl_cfg);
	bg_fp_set_power(p, true);
	bg_gpio_dir_out(p->gpio, FP_GPIO_RST, 1);

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-fpc");
	if (!np)
		np = of_find_compatible_node(NULL, NULL, "goodix,goodix-fp");
	if (np) {
		p->fp_irq = of_irq_get(np, 0);
		of_node_put(np);
	}
	if (p->fp_irq > 0) {
		ret = devm_request_irq(dev, p->fp_irq, bg_fp_irq_handler,
				       IRQF_TRIGGER_RISING, "begonia-fp", p);
		if (!ret) {
			p->fp_irq_enabled = true;
			if (enable_irq_wake(p->fp_irq))
				dev_warn(dev, "fp wake IRQ unavailable\n");
		}
	}
	misc_register(&bg_fp_misc);

	/* 3. IR Blaster init */
	misc_register(&bg_ir_misc);

	pr_info("registered /dev/nq-nci (irq=%d), /dev/goodix_fp (nl=%u, irq=%d), /dev/irtx\n",
		p->nfc_irq, p->fp_nl_proto, p->fp_irq);
	return 0;
}

static struct platform_driver bg_periph_driver = {
	.probe = bg_periph_probe,
	.driver = {
		.name = "begonia-periph",
	},
};

static int __init bg_periph_init(void)
{
	struct platform_device *pdev;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	ret = platform_driver_register(&bg_periph_driver);
	if (ret)
		return ret;

	pdev = platform_device_register_simple("begonia-periph",
					       PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&bg_periph_driver);
		return PTR_ERR(pdev);
	}
	return 0;
}
late_initcall(bg_periph_init);
