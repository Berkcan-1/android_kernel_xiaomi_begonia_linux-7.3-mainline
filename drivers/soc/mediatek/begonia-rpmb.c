// SPDX-License-Identifier: GPL-2.0-only
/* Microtrust Beanpod /dev/rpmb0 ioctl bridge on top of Linux 7.3.10 upstream
 * CONFIG_RPMB + drivers/ufs/core/ufs-rpmb.c.
 * ABI reference: Suzaku drivers/char/rpmb/rpmb-mtk.c (rpmb_ioctl_ufs).
 */
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/random.h>
#include <linux/rpmb.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#define RPMB_IOCTL_SOTER_WRITE_DATA	5
#define RPMB_IOCTL_SOTER_READ_DATA	6
#define RPMB_IOCTL_SOTER_GET_CNT	7
#define RPMB_IOCTL_SOTER_GET_WR_SIZE	8
#define RPMB_IOCTL_SOTER_SET_KEY	9

#define RPMB_ONE_FRAME_SIZE		512U
#define MAX_RPMB_TRANSFER_BLK		16U
#define MAX_RPMB_DATA_SIZE		(RPMB_ONE_FRAME_SIZE * MAX_RPMB_TRANSFER_BLK)

static DEFINE_MUTEX(begonia_rpmb_lock);

static int match_ufs_rpmb(struct device *dev, const void *data)
{
	struct rpmb_dev *rdev = to_rpmb_dev(dev);

	return rdev->descr.type == RPMB_TYPE_UFS;
}

static struct rpmb_dev *get_ufs_rpmb_dev(void)
{
	return rpmb_dev_find_device(NULL, NULL, match_ufs_rpmb);
}

static int begonia_rpmb_route(struct rpmb_dev *rdev, u8 *req,
			      unsigned int req_len, u8 *resp,
			      unsigned int resp_len)
{
	int attempt, ret = -EIO;

	for (attempt = 0; attempt < 4; attempt++) {
		ret = rpmb_route_frames(rdev, req, req_len, resp, resp_len);
		if (!ret)
			return 0;
		/* UFS RPMB WLUN returns SAM_STAT_CHECK_CONDITION (2) on the
		 * initial UNIT ATTENTION after link startup; retry clears it.
		 */
		if (ret != 2)
			break;
		pr_info("begonia-rpmb: retrying after SCSI CHECK_CONDITION (attempt %d)\n",
			attempt + 1);
	}
	pr_warn_ratelimited("begonia-rpmb: route failed ret=%d\n", ret);
	return ret > 0 ? -EIO : ret;
}

static int soter_get_wc(struct rpmb_dev *rdev, u32 *wc_out)
{
	struct rpmb_frame *req, *resp;
	u8 nonce[16];
	int ret;

	req = kzalloc(sizeof(*req), GFP_KERNEL);
	resp = kzalloc(sizeof(*resp), GFP_KERNEL);
	if (!req || !resp) {
		kfree(req);
		kfree(resp);
		return -ENOMEM;
	}

	get_random_bytes(nonce, sizeof(nonce));
	req->req_resp = cpu_to_be16(RPMB_GET_WRITE_COUNTER);
	memcpy(req->nonce, nonce, sizeof(nonce));

	ret = begonia_rpmb_route(rdev, (u8 *)req, sizeof(*req),
				 (u8 *)resp, sizeof(*resp));
	if (!ret) {
		if (memcmp(nonce, resp->nonce, sizeof(nonce)) != 0)
			ret = -EBADMSG;
		else if (resp->result)
			ret = be16_to_cpu(resp->result);
		else
			*wc_out = be32_to_cpu(resp->write_counter);
	}

	kfree(req);
	kfree(resp);
	return ret;
}

static long begonia_rpmb_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	void __user *uarg = (void __user *)arg;
	struct rpmb_dev *rdev;
	u8 *buf = NULL, *resp = NULL;
	u32 size = 0, val = 0;
	int ret = 0;

	rdev = get_ufs_rpmb_dev();
	if (!rdev)
		return -ENODEV;

	guard(mutex)(&begonia_rpmb_lock);

	switch (cmd) {
	case RPMB_IOCTL_SOTER_GET_WR_SIZE:
		val = rdev->descr.reliable_wr_count;
		if (!val)
			val = 1;
		if (copy_to_user(uarg, &val, sizeof(val)))
			ret = -EFAULT;
		break;

	case RPMB_IOCTL_SOTER_GET_CNT:
		ret = soter_get_wc(rdev, &val);
		if (!ret && copy_to_user(uarg, &val, sizeof(val)))
			ret = -EFAULT;
		break;

	case RPMB_IOCTL_SOTER_WRITE_DATA:
	case RPMB_IOCTL_SOTER_READ_DATA:
	case RPMB_IOCTL_SOTER_SET_KEY:
		if (copy_from_user(&size, uarg, sizeof(size))) {
			ret = -EFAULT;
			break;
		}
		if (!size || (size % RPMB_ONE_FRAME_SIZE) ||
		    size > MAX_RPMB_DATA_SIZE) {
			ret = -EINVAL;
			break;
		}
		if (cmd == RPMB_IOCTL_SOTER_SET_KEY &&
		    size != RPMB_ONE_FRAME_SIZE) {
			ret = -EINVAL;
			break;
		}

		buf = kmalloc(size, GFP_KERNEL);
		resp = kzalloc(cmd == RPMB_IOCTL_SOTER_READ_DATA ?
			       size : RPMB_ONE_FRAME_SIZE, GFP_KERNEL);
		if (!buf || !resp) {
			ret = -ENOMEM;
			break;
		}
		if (copy_from_user(buf, uarg + sizeof(size), size)) {
			ret = -EFAULT;
			break;
		}

		if (cmd == RPMB_IOCTL_SOTER_READ_DATA) {
			struct rpmb_frame *f = (struct rpmb_frame *)buf;
			u16 blk_cnt = size / RPMB_ONE_FRAME_SIZE;

			/* UFS requires block_count set in request frame. */
			f->block_count = cpu_to_be16(blk_cnt);
			ret = begonia_rpmb_route(rdev, buf, RPMB_ONE_FRAME_SIZE,
						 resp, size);
			if (!ret)
				memcpy(buf, resp, size);
		} else {
			ret = begonia_rpmb_route(rdev, buf, size,
						 resp, RPMB_ONE_FRAME_SIZE);
			if (!ret) {
				struct rpmb_frame *r = (struct rpmb_frame *)resp;

				/* Microtrust TEE reads response in frame 0. */
				memcpy(buf, resp, RPMB_ONE_FRAME_SIZE);
				if (r->result)
					ret = -EIO;
			}
		}

		if (!ret && copy_to_user(uarg + sizeof(size), buf, size))
			ret = -EFAULT;
		break;

	default:
		ret = -ENOTTY;
		break;
	}

	kfree(resp);
	kfree(buf);
	rpmb_dev_put(rdev);
	return ret;
}

static const struct file_operations begonia_rpmb_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= begonia_rpmb_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= begonia_rpmb_ioctl,
#endif
};

static struct miscdevice begonia_rpmb_dev = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "rpmb0",
	.fops	= &begonia_rpmb_fops,
};

static int __init begonia_rpmb_init(void)
{
	return misc_register(&begonia_rpmb_dev);
}
device_initcall(begonia_rpmb_init);
