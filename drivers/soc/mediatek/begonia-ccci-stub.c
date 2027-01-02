// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal idle-blocking CCCI char device stubs for Begonia Lab 48.
 *
 * When the cellular modem (CCCI) is not booted yet, Android's audio HAL
 * (SpeechMessengerNormal) tight-loops every 10 ms retrying open("/dev/ccci_aud"),
 * and wfca crashes every 5 s failing open("/dev/ccci_imsa"). Providing quiet
 * devices whose read() sleeps interruptibly lets both daemons park at 0% CPU.
 */
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define BG_CCCI_SHM_ORDER	6 /* 256 KiB */
#define BG_CCCI_SHM_SIZE	(PAGE_SIZE << BG_CCCI_SHM_ORDER)
#define CCCI_IOC_MAGIC		'C'
#define CCCI_IOC_GET_MD_STATE	_IOR(CCCI_IOC_MAGIC, 1, unsigned int)
#define CCCI_IOC_SMEM_BASE	_IOR(CCCI_IOC_MAGIC, 48, unsigned int)
#define CCCI_IOC_SMEM_LEN	_IOR(CCCI_IOC_MAGIC, 49, unsigned int)
#define CCCI_IOC_SMEM_GET_STATE	_IOR(CCCI_IOC_MAGIC, 53, unsigned int)

static DECLARE_WAIT_QUEUE_HEAD(bg_ccci_wq);
static void *bg_ccci_shm;

static ssize_t bg_ccci_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *ppos)
{
	if (filp->f_flags & O_NONBLOCK)
		return -EAGAIN;
	return wait_event_interruptible(bg_ccci_wq, false) ? -ERESTARTSYS : 0;
}

static ssize_t bg_ccci_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	return count;
}

static __poll_t bg_ccci_poll(struct file *filp, poll_table *wait)
{
	poll_wait(filp, &bg_ccci_wq, wait);
	return 0;
}

static long bg_ccci_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	unsigned int val;

	switch (cmd) {
	case CCCI_IOC_SMEM_LEN:
		val = BG_CCCI_SHM_SIZE;
		return put_user(val, (unsigned int __user *)arg) ? -EFAULT : 0;
	case CCCI_IOC_SMEM_BASE:
		val = 0;
		return put_user(val, (unsigned int __user *)arg) ? -EFAULT : 0;
	case CCCI_IOC_GET_MD_STATE:
	case CCCI_IOC_SMEM_GET_STATE:
		val = 2; /* READY */
		return put_user(val, (unsigned int __user *)arg) ? -EFAULT : 0;
	default:
		return 0;
	}
}

static int bg_ccci_mmap(struct file *filp, struct vm_area_struct *vma)
{
	unsigned long size = vma->vm_end - vma->vm_start;

	if (!bg_ccci_shm || size > BG_CCCI_SHM_SIZE)
		return -EINVAL;
	return remap_pfn_range(vma, vma->vm_start,
			       virt_to_phys(bg_ccci_shm) >> PAGE_SHIFT,
			       size, vma->vm_page_prot);
}

static const struct file_operations bg_ccci_fops = {
	.owner = THIS_MODULE,
	.read = bg_ccci_read,
	.write = bg_ccci_write,
	.poll = bg_ccci_poll,
	.unlocked_ioctl = bg_ccci_ioctl,
	.compat_ioctl = bg_ccci_ioctl,
	.mmap = bg_ccci_mmap,
	.llseek = noop_llseek,
};

static struct miscdevice bg_ccci_aud_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ccci_aud",
	.fops = &bg_ccci_fops,
	.mode = 0666,
};

static struct miscdevice bg_ccci_raw_aud_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ccci_raw_audio",
	.fops = &bg_ccci_fops,
	.mode = 0666,
};

static struct miscdevice bg_ccci_imsa_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ccci_imsa",
	.fops = &bg_ccci_fops,
	.mode = 0666,
};

static int __init bg_ccci_stub_init(void)
{
	int ret;

	bg_ccci_shm = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO,
					       BG_CCCI_SHM_ORDER);
	ret = misc_register(&bg_ccci_aud_dev);
	if (ret)
		pr_warn("begonia-ccci: failed to register /dev/ccci_aud (%d)\n", ret);
	ret = misc_register(&bg_ccci_raw_aud_dev);
	if (ret)
		pr_warn("begonia-ccci: failed to register /dev/ccci_raw_audio (%d)\n", ret);
	ret = misc_register(&bg_ccci_imsa_dev);
	if (ret)
		pr_warn("begonia-ccci: failed to register /dev/ccci_imsa (%d)\n", ret);
	return 0;
}
late_initcall(bg_ccci_stub_init);
