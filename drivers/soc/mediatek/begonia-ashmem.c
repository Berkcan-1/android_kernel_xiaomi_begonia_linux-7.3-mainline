// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal Android /dev/ashmem compatibility driver for Begonia on Linux 7.3.10.
 *
 * Vendor gralloc4 (android.hardware.graphics.allocator@4.0-service-mediatek)
 * and legacy HIDL FMQ HALs allocate shared metadata via /dev/ashmem. Back each
 * open fd with an anonymous shmem_file_setup() file so mmap, dup, binder fd
 * passing, and standard ASHMEM_* ioctls work cleanly on Linux 7.3.10.
 */
#define pr_fmt(fmt) "begonia-ashmem: " fmt

#include <linux/compat.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mman.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/shmem_fs.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/uio.h>

#define ASHMEM_NAME_LEN		256
#define ASHMEM_PROT_MASK	(PROT_EXEC | PROT_READ | PROT_WRITE)
#define ASHMEM_NAME_PREFIX	"dev/ashmem/"
#define ASHMEM_NAME_PREFIX_LEN	(sizeof(ASHMEM_NAME_PREFIX) - 1)
#define ASHMEM_FULL_NAME_LEN	(ASHMEM_NAME_LEN + ASHMEM_NAME_PREFIX_LEN)

#define ASHMEM_NOT_PURGED	0
#define ASHMEM_WAS_PURGED	1
#define ASHMEM_IS_UNPINNED	0
#define ASHMEM_IS_PINNED	1

struct ashmem_pin {
	__u32 offset;
	__u32 len;
};

#define __ASHMEMIOC		0x77
#define ASHMEM_SET_NAME		_IOW(__ASHMEMIOC, 1, char[ASHMEM_NAME_LEN])
#define ASHMEM_GET_NAME		_IOR(__ASHMEMIOC, 2, char[ASHMEM_NAME_LEN])
#define ASHMEM_SET_SIZE		_IOW(__ASHMEMIOC, 3, size_t)
#define ASHMEM_GET_SIZE		_IO(__ASHMEMIOC, 4)
#define ASHMEM_SET_PROT_MASK	_IOW(__ASHMEMIOC, 5, unsigned long)
#define ASHMEM_GET_PROT_MASK	_IO(__ASHMEMIOC, 6)
#define ASHMEM_PIN		_IOW(__ASHMEMIOC, 7, struct ashmem_pin)
#define ASHMEM_UNPIN		_IOW(__ASHMEMIOC, 8, struct ashmem_pin)
#define ASHMEM_GET_PIN_STATUS	_IO(__ASHMEMIOC, 9)
#define ASHMEM_PURGE_ALL_CACHES	_IO(__ASHMEMIOC, 10)
#ifdef CONFIG_COMPAT
#define COMPAT_ASHMEM_SET_SIZE		_IOW(__ASHMEMIOC, 3, compat_size_t)
#define COMPAT_ASHMEM_SET_PROT_MASK	_IOW(__ASHMEMIOC, 5, unsigned int)
#endif

struct bg_ashmem_area {
	char name[ASHMEM_FULL_NAME_LEN];
	struct file *file;
	size_t size;
	unsigned long prot_mask;
	struct mutex lock;
};

static int bg_ashmem_open(struct inode *inode, struct file *file)
{
	struct bg_ashmem_area *asma;

	asma = kzalloc(sizeof(*asma), GFP_KERNEL);
	if (!asma)
		return -ENOMEM;
	memcpy(asma->name, ASHMEM_NAME_PREFIX, ASHMEM_NAME_PREFIX_LEN);
	asma->prot_mask = ASHMEM_PROT_MASK;
	mutex_init(&asma->lock);
	file->private_data = asma;
	return 0;
}

static int bg_ashmem_release(struct inode *inode, struct file *file)
{
	struct bg_ashmem_area *asma = file->private_data;

	if (asma) {
		if (asma->file)
			fput(asma->file);
		kfree(asma);
	}
	return 0;
}

static int bg_ashmem_ensure_file_locked(struct bg_ashmem_area *asma)
{
	struct file *vmfile;

	if (asma->file)
		return 0;
	if (!asma->size)
		return -EINVAL;
	vmfile = shmem_file_setup(asma->name, asma->size, mk_vma_flags(VMA_NORESERVE_BIT));
	if (IS_ERR(vmfile))
		return PTR_ERR(vmfile);
	vmfile->f_mode |= FMODE_LSEEK;
	asma->file = vmfile;
	return 0;
}

static ssize_t bg_ashmem_read_iter(struct kiocb *iocb, struct iov_iter *iter)
{
	struct bg_ashmem_area *asma = iocb->ki_filp->private_data;
	struct file *vmfile;
	ssize_t ret;

	mutex_lock(&asma->lock);
	vmfile = asma->file;
	if (vmfile)
		get_file(vmfile);
	mutex_unlock(&asma->lock);
	if (!vmfile)
		return 0;
	ret = vfs_iter_read(vmfile, iter, &iocb->ki_pos, 0);
	fput(vmfile);
	return ret;
}

static loff_t bg_ashmem_llseek(struct file *file, loff_t offset, int origin)
{
	struct bg_ashmem_area *asma = file->private_data;
	loff_t ret;

	mutex_lock(&asma->lock);
	if (!asma->size || !asma->file) {
		mutex_unlock(&asma->lock);
		return -EINVAL;
	}
	ret = vfs_llseek(asma->file, offset, origin);
	if (ret >= 0)
		file->f_pos = asma->file->f_pos;
	mutex_unlock(&asma->lock);
	return ret;
}

static int bg_ashmem_mmap_prepare(struct vm_area_desc *desc)
{
	struct file *orig = desc->file;
	struct bg_ashmem_area *asma = orig->private_data;
	int ret;

	mutex_lock(&asma->lock);
	if (!asma->size) {
		ret = -EINVAL;
		goto out;
	}
	if (unlikely((!(asma->prot_mask & PROT_READ) && vma_flags_test(&desc->vma_flags, VMA_READ_BIT)) ||
		     (!(asma->prot_mask & PROT_WRITE) && vma_flags_test(&desc->vma_flags, VMA_WRITE_BIT)) ||
		     (!(asma->prot_mask & PROT_EXEC) && vma_flags_test(&desc->vma_flags, VMA_EXEC_BIT)))) {
		ret = -EPERM;
		goto out;
	}
	if (!(asma->prot_mask & PROT_READ))
		vma_flags_clear(&desc->vma_flags, VMA_MAYREAD_BIT);
	if (!(asma->prot_mask & PROT_WRITE))
		vma_flags_clear(&desc->vma_flags, VMA_MAYWRITE_BIT);
	if (!(asma->prot_mask & PROT_EXEC))
		vma_flags_clear(&desc->vma_flags, VMA_MAYEXEC_BIT);

	ret = bg_ashmem_ensure_file_locked(asma);
	if (ret)
		goto out;

	desc->vm_file = get_file(asma->file);
	desc->file = asma->file;
	ret = asma->file->f_op->mmap_prepare(desc);
	desc->file = orig;
	if (ret) {
		fput(desc->vm_file);
		desc->vm_file = NULL;
	}
out:
	mutex_unlock(&asma->lock);
	return ret;
}

static long bg_ashmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct bg_ashmem_area *asma = file->private_data;
	long ret = -ENOTTY;

	switch (cmd) {
	case ASHMEM_SET_NAME: {
		char local[ASHMEM_NAME_LEN];

		if (strncpy_from_user(local, (const char __user *)arg, ASHMEM_NAME_LEN) < 0)
			return -EFAULT;
		local[ASHMEM_NAME_LEN - 1] = '\0';
		mutex_lock(&asma->lock);
		if (asma->file) {
			ret = -EINVAL;
		} else {
			strscpy(asma->name + ASHMEM_NAME_PREFIX_LEN, local, ASHMEM_NAME_LEN);
			ret = 0;
		}
		mutex_unlock(&asma->lock);
		return ret;
	}
	case ASHMEM_GET_NAME: {
		char local[ASHMEM_NAME_LEN];

		mutex_lock(&asma->lock);
		if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0')
			strscpy(local, asma->name + ASHMEM_NAME_PREFIX_LEN, sizeof(local));
		else
			strscpy(local, "none", sizeof(local));
		mutex_unlock(&asma->lock);
		return copy_to_user((void __user *)arg, local, sizeof(local)) ? -EFAULT : 0;
	}
	case ASHMEM_SET_SIZE:
#ifdef CONFIG_COMPAT
	case COMPAT_ASHMEM_SET_SIZE:
#endif
		mutex_lock(&asma->lock);
		if (asma->file)
			ret = -EINVAL;
		else {
			asma->size = (size_t)arg;
			ret = 0;
		}
		mutex_unlock(&asma->lock);
		return ret;
	case ASHMEM_GET_SIZE:
		return asma->size;
	case ASHMEM_SET_PROT_MASK:
#ifdef CONFIG_COMPAT
	case COMPAT_ASHMEM_SET_PROT_MASK:
#endif
		mutex_lock(&asma->lock);
		if ((asma->prot_mask & arg) != arg)
			ret = -EINVAL;
		else {
			asma->prot_mask = arg;
			ret = 0;
		}
		mutex_unlock(&asma->lock);
		return ret;
	case ASHMEM_GET_PROT_MASK:
		return asma->prot_mask;
	case ASHMEM_PIN:
	case ASHMEM_UNPIN:
		return ASHMEM_NOT_PURGED;
	case ASHMEM_GET_PIN_STATUS:
		return ASHMEM_IS_PINNED;
	case ASHMEM_PURGE_ALL_CACHES:
		return 0;
	}
	return ret;
}

static const struct file_operations bg_ashmem_fops = {
	.owner		= THIS_MODULE,
	.open		= bg_ashmem_open,
	.release	= bg_ashmem_release,
	.read_iter	= bg_ashmem_read_iter,
	.llseek		= bg_ashmem_llseek,
	.mmap_prepare	= bg_ashmem_mmap_prepare,
	.unlocked_ioctl	= bg_ashmem_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= bg_ashmem_ioctl,
#endif
};

static struct miscdevice bg_ashmem_misc = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "ashmem",
	.fops	= &bg_ashmem_fops,
	.mode	= 0666,
};

static int __init begonia_ashmem_init(void)
{
	int ret = misc_register(&bg_ashmem_misc);

	if (!ret)
		pr_info("registered /dev/ashmem\n");
	return ret;
}
device_initcall(begonia_ashmem_init);
