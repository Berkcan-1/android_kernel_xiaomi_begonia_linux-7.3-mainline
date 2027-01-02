// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 SCP + Google Nanohub + Android Sensors-1.0 Bridge for Begonia (Linux 7.3)
 *
 * Boots the preloaded SCP Cortex-M4 co-processor (0x10500000 SRAM, 0x105c0000 CFGREG,
 * 0x9fc00000 reserved DRAM), communicates over MTK SCP IPI (IPI_SENSOR / IPI_CHRE /
 * IPI_CHREX), and exposes the exact Android sensors.mt6785.so ABI:
 *   - /dev/sensorlist
 *   - /dev/m_{acc,gyro,mag,als,ps,baro,fusion,step_c,situ}_misc
 *   - /sys/class/sensor/m_*_misc/{*active,*batch,*flush,*devnum,maglibinfo}
 *   - /proc/begonia_scp diagnostic status
 */
#define pr_fmt(fmt) "begonia-scp: " fmt

#include <linux/atomic.h>
#include <linux/begonia-io.h>
#include <linux/suspend.h>
#include <linux/sched/clock.h>
#include "begonia-sleep.h"
#include <linux/begonia-pm.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <asm/arch_timer.h>

/* Hardware physical bases */
#define BG_SCP_SRAM_BASE		0x10500000UL
#define BG_SCP_SRAM_SIZE		0x000c0000UL
#define BG_SCP_CFG_BASE			0x105c0000UL
#define BG_SCP_CFG_SIZE			0x00004000UL
#define BG_SCP_DRAM_PHYS		0x9fc00000UL
#define BG_SCP_DRAM_SIZE		0x00300000UL
#define BG_SENS_FIFO_SIZE		0x00100000UL

/* SCP CFGREG offsets */
#define SCP_SW_RSTN			0x0000
#define SCP_A_TO_HOST_REG		0x001c
#define SCP_IRQ_SCP2HOST		BIT(0)
#define SCP_IRQ_WDT			BIT(8)
#define SCP_TO_SPM_REG			0x0020
#define SCP_GIPC_IN_REG			0x0028
#define HOST_TO_SCP_A			BIT(0)
#define SCP_A_IPI_AWAKE_BIT		BIT(2)

/* SCP SRAM layout */
#define SCP_REGION_INFO_OFFSET		0x0400
#define SCP_RTOS_START			0x0800
#define SCP_SHARE_BUF_SIZE		288
#define SCP_A_SHARE_OFFSET		(SCP_RTOS_START - SCP_SHARE_BUF_SIZE * 2)

/* SCP IPI IDs (must match MT6785 SCP firmware) */
enum bg_scp_ipi_id {
	IPI_WDT = 0,
	IPI_LOGGER_INIT_A = 4,
	IPI_SENSOR		= 8,
	IPI_TIME_SYNC		= 9,
	IPI_SCP_A_READY		= 12,
	IPI_DVFS_SLEEP		= 21,
	IPI_DVFS_SET_FREQ	= 23,
	IPI_CHRE		= 24,
	IPI_CHREX		= 25,
	IPI_SCP_TIMER		= 30,
	IPI_SCP_ERROR_INFO	= 31,
	SCP_NR_IPI		= 34,
};

struct bg_share_obj {
	u32 id;
	u32 len;
	u8 reserve[8];
	u8 share_buf[SCP_SHARE_BUF_SIZE - 16];
};

/* Sensor types & handles (matches hwmsensor.h) */
#define ID_ACCELEROMETER		0
#define ID_MAGNETIC			1
#define ID_ORIENTATION			2
#define ID_GYROSCOPE			3
#define ID_LIGHT			4
#define ID_PRESSURE			5
#define ID_PROXIMITY			7
#define ID_GRAVITY			8
#define ID_LINEAR_ACCELERATION		9
#define ID_ROTATION_VECTOR		10
#define ID_MAGNETIC_UNCALIBRATED	13
#define ID_GAME_ROTATION_VECTOR		14
#define ID_GYROSCOPE_UNCALIBRATED	15
#define ID_SIGNIFICANT_MOTION		16
#define ID_STEP_DETECTOR		17
#define ID_STEP_COUNTER			18
#define ID_GEOMAGNETIC_ROTATION_VECTOR	19
#define ID_TILT_DETECTOR		21
#define ID_WAKE_GESTURE			22
#define ID_GLANCE_GESTURE		23
#define ID_PICK_UP_GESTURE		24
#define ID_DEVICE_ORIENTATION		26
#define ID_STATIONARY_DETECT		28
#define ID_MOTION_DETECT		29
#define ID_ACCELEROMETER_UNCALIBRATED	34
#define ID_SAR				71
#define ID_SENSOR_MAX_HANDLE		76

/* SCP sensorHub actions & notify events */
#define SENSOR_HUB_ACTIVATE		0
#define SENSOR_HUB_SET_DELAY		1
#define SENSOR_HUB_GET_DATA		2
#define SENSOR_HUB_BATCH		3
#define SENSOR_HUB_SET_CONFIG		4
#define SENSOR_HUB_SET_CUST		5
#define SENSOR_HUB_NOTIFY		6
#define SENSOR_HUB_BATCH_TIMEOUT	7
#define SENSOR_HUB_SET_TIMESTAMP	8

#define SCP_INIT_DONE			0
#define SCP_FIFO_FULL			1
#define SCP_NOTIFY			2
#define SCP_BATCH_TIMEOUT		3
#define SCP_DIRECT_PUSH			4

#define CUST_ACTION_GET_SENSOR_INFO	12

#define DATA_ACTION			0
#define FLUSH_ACTION			1
#define BIAS_ACTION			2

/* Nanohub framing */
#define COMMS_SYNC			0x31
#define CMD_COMMS_ACK			0x00000000
#define CMD_COMMS_NACK			0x00000001
#define CMD_COMMS_BUSY			0x00000002
#define CMD_COMMS_WRITE			0x00001091
#define EVT_NO_SENSOR_CONFIG_EVENT	0x00000300
#define SENSOR_RATE_ONCHANGE		0xFFFFFF01U
#define SENSOR_RATE_ONESHOT		0xFFFFFF02U

enum {
	CONFIG_CMD_DISABLE	= 0,
	CONFIG_CMD_ENABLE	= 1,
	CONFIG_CMD_FLUSH	= 2,
};

struct bg_nanohub_pkt {
	u8 sync;
	u32 seq;
	u32 reason;
	u8 len;
	u8 data[];
} __packed;

struct bg_config_cmd {
	u32 evtType;
	u64 latency;
	u32 rate;
	u8 sensorType;
	u8 cmd;
	u16 flags;
} __packed;

struct bg_data_unit {
	u8 sensor_type;
	u8 flush_action;
	u8 reserve[2];
	u64 time_stamp;
	s32 data[8];
} __packed;

struct bg_sensor_fifo {
	u32 rp;
	u32 wp;
	u32 fifo_size;
	u32 reserve;
	struct bg_data_unit data[];
};

struct bg_sensor_event {
	s64 time_stamp;
	s8 handle;
	s8 flush_action;
	s8 status;
	s8 reserved;
	s32 word[6];
} __packed;

struct bg_sensor_hub_pkt {
	u8 sensorType;
	u8 action;
	u8 err_or_evt;
	u8 reserve;
	u32 payload[11];
} __packed;

struct bg_sensor_hub_cfg_req {
	u8 sensorType;
	u8 action;
	u8 reserve[2];
	u32 bufferBase;
	u32 bufferSize;
	u64 ap_timestamp;
	u64 arch_counter;
} __packed;

struct bg_sensor_hub_notify {
	u8 sensorType;
	u8 action;
	u8 event;
	u8 reserve;
	u32 currWp;
	u64 scp_timestamp;
	u64 arch_counter;
} __packed;

struct bg_mag_dev_info {
	char libname[16];
	s8 layout;
	s8 deviceid;
};

struct bg_sensor_info {
	char name[16];
	struct bg_mag_dev_info mag_dev_info;
};

struct bg_sensorlist_info {
	char name[16];
};

/* Event ringbuffer per char device */
#define BG_EV_BUF_SIZE			512 /* power of 2 */

struct bg_ev_queue {
	spinlock_t lock;
	wait_queue_head_t wait;
	u32 head;
	u32 tail;
	struct bg_sensor_event buf[BG_EV_BUF_SIZE];
};

enum bg_dev_slot {
	DEV_ACC = 0,
	DEV_GYRO,
	DEV_MAG,
	DEV_ALS,
	DEV_PS,
	DEV_BARO,
	DEV_FUSION,
	DEV_STEP_C,
	DEV_SITU,
	DEV_COUNT,
};

struct bg_sensor_state {
	bool enabled;
	u32 rate;
	u64 latency;
};

struct bg_scp_priv {
	struct device *dev;
	void __iomem *sram;
	void __iomem *cfg, *clkctrl, *scpsys;
	void *dram;
	dma_addr_t dram_phys;
	int irq;

	struct bg_share_obj __iomem *rcv_obj;
	struct bg_share_obj __iomem *send_obj;
	struct mutex ipi_tx_lock;

	/* Synchronous IPI_SENSOR response */
	struct mutex sensor_cmd_lock;
	struct completion sensor_rsp_comp;
	struct bg_sensor_hub_pkt sensor_rsp;

	/* Synchronous IPI_CHRE response */
	struct mutex chre_lock;
	struct completion chre_rx_comp;
	u8 chre_rx_buf[280];
	int chre_rx_len;
	u32 chre_seq;

	/* Ready state & worker */
	atomic_t scp_ready;
	atomic_t chre_ready;
	atomic_t hub_ready;
	struct work_struct init_work;
	struct work_struct fifo_work;

	/* Shared DRAM sensor FIFO */
	struct bg_sensor_fifo *fifo;
	u32 pending_wp;
	s64 time_offset;

	/* Sensor list (accel, gyro, mag, als, ps, baro, sar) */
	struct bg_sensorlist_info sensorlist[7];
	struct bg_mag_dev_info mag_info;
	spinlock_t list_lock;

	/* Per-sensor state */
	struct bg_sensor_state states[ID_SENSOR_MAX_HANDLE + 1];

	/* Event queues & char class */
	struct bg_ev_queue queues[DEV_COUNT];
	struct class *sensor_class;
	int sensor_major;
	struct device *sensor_devs[DEV_COUNT];

	/* Stats */
	struct work_struct log_work;
	u32 *log_ctrl;
	dma_addr_t log_dma;
	int log_rc;
	bool log_sent;
	u32 log_info[5], log_len, seen_ipi;
	u32 ipi_rx_cnt;
	u32 ipi_tx_cnt;
	u32 fifo_ev_cnt;
};

static struct bg_scp_priv *g_scp;

static const u8 bg_dev_minors[DEV_COUNT] = {
	[DEV_ACC]    = ID_ACCELEROMETER,
	[DEV_GYRO]   = ID_GYROSCOPE,
	[DEV_MAG]    = ID_MAGNETIC,
	[DEV_ALS]    = ID_LIGHT,
	[DEV_PS]     = ID_PROXIMITY,
	[DEV_BARO]   = ID_PRESSURE,
	[DEV_FUSION] = ID_GAME_ROTATION_VECTOR,
	[DEV_STEP_C] = ID_STEP_COUNTER,
	[DEV_SITU]   = ID_WAKE_GESTURE,
};

static const char *const bg_dev_names[DEV_COUNT] = {
	[DEV_ACC]    = "m_acc_misc",
	[DEV_GYRO]   = "m_gyro_misc",
	[DEV_MAG]    = "m_mag_misc",
	[DEV_ALS]    = "m_als_misc",
	[DEV_PS]     = "m_ps_misc",
	[DEV_BARO]   = "m_baro_misc",
	[DEV_FUSION] = "m_fusion_misc",
	[DEV_STEP_C] = "m_step_c_misc",
	[DEV_SITU]   = "m_situ_misc",
};

static int bg_handle_to_slot(int handle)
{
	switch (handle) {
	case ID_ACCELEROMETER:
		return DEV_ACC;
	case ID_GYROSCOPE:
		return DEV_GYRO;
	case ID_MAGNETIC:
		return DEV_MAG;
	case ID_LIGHT:
		return DEV_ALS;
	case ID_PROXIMITY:
		return DEV_PS;
	case ID_PRESSURE:
		return DEV_BARO;
	case ID_ORIENTATION:
	case ID_GRAVITY:
	case ID_LINEAR_ACCELERATION:
	case ID_ROTATION_VECTOR:
	case ID_MAGNETIC_UNCALIBRATED:
	case ID_GAME_ROTATION_VECTOR:
	case ID_GYROSCOPE_UNCALIBRATED:
	case ID_GEOMAGNETIC_ROTATION_VECTOR:
	case ID_ACCELEROMETER_UNCALIBRATED:
		return DEV_FUSION;
	case ID_STEP_COUNTER:
	case ID_STEP_DETECTOR:
	case ID_SIGNIFICANT_MOTION:
		return DEV_STEP_C;
	case ID_TILT_DETECTOR:
	case ID_WAKE_GESTURE:
	case ID_GLANCE_GESTURE:
	case ID_PICK_UP_GESTURE:
	case ID_DEVICE_ORIENTATION:
	case ID_STATIONARY_DETECT:
	case ID_MOTION_DETECT:
	case ID_SAR:
		return DEV_SITU;
	default:
		return -1;
	}
}

/* ---- Word-aligned SCP SRAM copy helpers ---- */
static void bg_memcpy_to_scp(void __iomem *dst, const void *src, size_t len)
{
	u32 __iomem *d = dst;
	const u32 *s = src;
	size_t i;

	for (i = 0; i < (len + 3) / 4; i++)
		writel(s[i], d + i);
}

static void bg_memcpy_from_scp(void *dst, const void __iomem *src, size_t len)
{
	u32 *d = dst;
	const u32 __iomem *s = src;
	size_t i;

	for (i = 0; i < (len + 3) / 4; i++)
		d[i] = readl(s + i);
}

/* mt6785/scp_awake.c. The TX mutex serializes the AP lock pair.
 * Do not clear unrelated INFRA IRQs, even on a timeout. */
static int bg_hub_awake(struct bg_scp_priv *scp, bool lock)
{
	void __iomem *set = scp->scpsys + 0xb14;
	u32 bit = lock ? BIT(0) : BIT(1), v;
	int ret;

	if (readl(set) & 0xff)
		return -EBUSY;
	writel(0xa0 | bit, set);
	ret = readl_poll_timeout(set, v, (v & 0xff) == 0xa0, 10, 10000);
	if ((v & 0xf0) == 0xa0)
		writel(v & (0xa0 | bit), scp->scpsys + 0xb18);
	return ret;
}

/* ---- Low-level SCP IPI TX ---- */
static int bg_scp_ipi_send(struct bg_scp_priv *scp, u32 id, const void *buf, u32 len)
{
	bool awake;
	int retry;

	if (len > sizeof(scp->send_obj->share_buf))
		return -EINVAL;

	mutex_lock(&scp->ipi_tx_lock);
	for (retry = 0; retry < 500; retry++) {
		if (!(readl(scp->cfg + SCP_GIPC_IN_REG) & HOST_TO_SCP_A))
			break;
		udelay(50);
	}
	if (readl(scp->cfg + SCP_GIPC_IN_REG) & HOST_TO_SCP_A) {
		mutex_unlock(&scp->ipi_tx_lock);
		return -EBUSY;
	}

	/* Once the logger handshake releases the firmware wake lock,
	 * protect subsequent SRAM accesses just as stock v01/scp_ipi.c. */
	awake = id == IPI_SCP_TIMER || id == IPI_LOGGER_INIT_A || scp->log_sent;
	if (awake) {
		int ret = scp->scpsys ? bg_hub_awake(scp, true) : -ENODEV;

		if (ret) {
			if (ret == -ETIMEDOUT)
				bg_hub_awake(scp, false);
			mutex_unlock(&scp->ipi_tx_lock);
			return ret;
		}
	}
	bg_memcpy_to_scp(scp->send_obj->share_buf, buf, len);
	writel(len, &scp->send_obj->len);
	writel(id, &scp->send_obj->id);
	wmb();
	writel(HOST_TO_SCP_A, scp->cfg + SCP_GIPC_IN_REG);
	scp->ipi_tx_cnt++;
	if (id == IPI_LOGGER_INIT_A)
		scp->log_sent = true;
	if (awake && bg_hub_awake(scp, false)) {
		pr_err("SCP awake release not acknowledged\n");
		mutex_unlock(&scp->ipi_tx_lock);
		return -EIO;
	}
	mutex_unlock(&scp->ipi_tx_lock);
	return 0;
}

/* MT6785 v01/scp_logger.c. No userspace log reader, no AP wakeup
 * requests. Keep the DMA ring separate from the Android sensor FIFO. */
#define BG_LOG_RING 0x100000
#define BG_LOG_ALLOC 0x180000
#define BG_LOG_SLOT 0x93ac8

static void bg_logger_notify(struct work_struct *w)
{
	struct bg_scp_priv *scp = container_of(w, struct bg_scp_priv, log_work);
	u32 magic = 0x5a5a5a5a, v;
	int rc;

	rc = bg_scp_ipi_send(scp, IPI_LOGGER_INIT_A, &magic, sizeof(magic));
	if (!rc)
		rc = readl_poll_timeout(scp->cfg + SCP_GIPC_IN_REG, v,
					!(v & HOST_TO_SCP_A), 50, 10000);
	if (!rc)
		WRITE_ONCE(scp->log_ctrl[2], 1);
	WRITE_ONCE(scp->log_rc, rc);
}

static void bg_logger_offer(struct bg_scp_priv *scp, const void *buf, u32 len)
{
	/* Exact layout observed on begonia. Never write a firmware-supplied
	 * arbitrary offset. Reject other firmware versions and repeated offers. */
	static const u32 layout[] = { BG_LOG_SLOT, 0x93aec, 0x93ae8, 0x93ae4, 0x400 };
	void __iomem *slot = scp->sram + BG_LOG_SLOT;

	BUILD_BUG_ON(BG_LOG_SLOT + sizeof(u32) > BG_SCP_SRAM_SIZE);
	if (scp->log_len)
		return;
	scp->log_len = len;
	if (len != sizeof(layout))
		return;
	memcpy(scp->log_info, buf, len);
	if (!scp->log_ctrl || memcmp(buf, layout, len) || readl(slot))
		return;
	dma_wmb();
	writel(lower_32_bits(scp->log_dma), slot);
	if (readl(slot) == scp->log_dma)
		schedule_work(&scp->log_work);
}

/* ---- Nanohub CRC32 & packet TX/RX over IPI_CHRE ---- */
static const u32 bg_nano_crc_tbl[16] = {
	0x00000000, 0x04C11DB7, 0x09823B6E, 0x0D4326D9,
	0x130476DC, 0x17C56B6B, 0x1A864DB2, 0x1E475005,
	0x2608EDB8, 0x22C9F00F, 0x2F8AD6D6, 0x2B4BCB61,
	0x350C9B64, 0x31CD86D3, 0x3C8EA00A, 0x384FBDBD,
};

static u32 bg_nano_crc32_word(u32 crc, u32 data)
{
	int i;

	crc ^= data;
	for (i = 0; i < 8; i++)
		crc = (crc << 4) ^ bg_nano_crc_tbl[crc >> 28];
	return crc;
}

static u32 bg_nano_crc32(const u8 *buf, int len)
{
	u32 crc = ~0U;
	int i;

	for (i = 0; i < (len >> 2); i++) {
		u32 w;

		memcpy(&w, buf + i * 4, 4);
		crc = bg_nano_crc32_word(crc, w);
	}
	if (len & 3) {
		u32 w = 0;
		int j;

		for (j = (len & ~3); j < len; j++)
			w |= (u32)buf[j] << ((j & 3) * 8);
		crc = bg_nano_crc32_word(crc, w);
	}
	return crc;
}

static int bg_nanohub_write_cmd(struct bg_scp_priv *scp, const void *payload, u8 plen)
{
	u8 txbuf[64];
	struct bg_nanohub_pkt *pkt = (struct bg_nanohub_pkt *)txbuf;
	u32 crc, seq;
	int tot = sizeof(*pkt) + plen + 4;
	int retry, ret = -ETIMEDOUT;

	if (!atomic_read(&scp->hub_ready) || tot > sizeof(txbuf))
		return -ENODEV;

	mutex_lock(&scp->chre_lock);
	for (retry = 0; retry < 5; retry++) {
		seq = ++scp->chre_seq;
		pkt->sync = COMMS_SYNC;
		pkt->seq = seq;
		pkt->reason = CMD_COMMS_WRITE;
		pkt->len = plen;
		memcpy(pkt->data, payload, plen);
		crc = bg_nano_crc32(txbuf, sizeof(*pkt) + plen);
		memcpy(pkt->data + plen, &crc, 4);

		reinit_completion(&scp->chre_rx_comp);
		ret = bg_scp_ipi_send(scp, IPI_CHRE, txbuf, tot);
		if (ret) {
			usleep_range(1000, 2000);
			continue;
		}
		if (wait_for_completion_timeout(&scp->chre_rx_comp,
						msecs_to_jiffies(100))) {
			struct bg_nanohub_pkt *rsp =
				(struct bg_nanohub_pkt *)scp->chre_rx_buf;
			int token = scp->chre_rx_len;

			bg_scp_ipi_send(scp, IPI_CHREX, &token, sizeof(token));
			if (scp->chre_rx_len >= (int)(sizeof(*rsp) + 4) &&
			    rsp->sync == COMMS_SYNC &&
			    rsp->reason == CMD_COMMS_ACK) {
				ret = 0;
				break;
			}
		}
		usleep_range(2000, 4000);
		ret = -EAGAIN;
	}
	mutex_unlock(&scp->chre_lock);
	return ret;
}

static int bg_sensor_send_cfg(struct bg_scp_priv *scp, int handle, u8 cmd_type)
{
	struct bg_config_cmd cmd;
	struct bg_sensor_state *st;

	if (handle < 0 || handle > ID_SENSOR_MAX_HANDLE)
		return -EINVAL;
	st = &scp->states[handle];
	memset(&cmd, 0, sizeof(cmd));
	cmd.evtType = EVT_NO_SENSOR_CONFIG_EVENT;
	cmd.sensorType = (u8)(handle + 1);
	cmd.cmd = cmd_type;
	cmd.latency = st->latency;
	if (handle == ID_LIGHT || handle == ID_PROXIMITY || handle == ID_STEP_COUNTER)
		cmd.rate = SENSOR_RATE_ONCHANGE;
	else if (handle == ID_SIGNIFICANT_MOTION || handle == ID_WAKE_GESTURE ||
		 handle == ID_PICK_UP_GESTURE || handle == ID_GLANCE_GESTURE ||
		 handle == ID_TILT_DETECTOR)
		cmd.rate = SENSOR_RATE_ONESHOT;
	else
		cmd.rate = st->rate ? st->rate : (50 * 1024); /* default 50Hz */

	return bg_nanohub_write_cmd(scp, &cmd, sizeof(cmd));
}

/* ---- Synchronous IPI_SENSOR request ---- */
static int bg_sensor_ipi_req(struct bg_scp_priv *scp, void *req, u32 len,
			     struct bg_sensor_hub_pkt *rsp_out)
{
	int ret;

	mutex_lock(&scp->sensor_cmd_lock);
	reinit_completion(&scp->sensor_rsp_comp);
	ret = bg_scp_ipi_send(scp, IPI_SENSOR, req, len);
	if (ret) {
		mutex_unlock(&scp->sensor_cmd_lock);
		return ret;
	}
	if (!wait_for_completion_timeout(&scp->sensor_rsp_comp,
					 msecs_to_jiffies(200))) {
		mutex_unlock(&scp->sensor_cmd_lock);
		return -ETIMEDOUT;
	}
	if (rsp_out)
		*rsp_out = scp->sensor_rsp;
	ret = (s8)scp->sensor_rsp.err_or_evt;
	mutex_unlock(&scp->sensor_cmd_lock);
	return ret;
}

/* ---- Event Queue Push / Pop ---- */
static void bg_ev_push(struct bg_scp_priv *scp, int slot,
		       const struct bg_sensor_event *ev)
{
	struct bg_ev_queue *q;
	unsigned long flags;
	u32 next;

	if (slot < 0 || slot >= DEV_COUNT)
		return;
	q = &scp->queues[slot];
	spin_lock_irqsave(&q->lock, flags);
	next = (q->head + 1) & (BG_EV_BUF_SIZE - 1);
	if (next == q->tail)
		q->tail = (q->tail + 1) & (BG_EV_BUF_SIZE - 1); /* drop oldest */
	q->buf[q->head] = *ev;
	q->head = next;
	spin_unlock_irqrestore(&q->lock, flags);
	wake_up_interruptible(&q->wait);
}

static void bg_dispatch_unit(struct bg_scp_priv *scp, const struct bg_data_unit *u)
{
	struct bg_sensor_event ev;
	int handle = u->sensor_type;
	int slot = bg_handle_to_slot(handle);

	if (slot < 0)
		return;

	memset(&ev, 0, sizeof(ev));
	ev.time_stamp = (s64)u->time_stamp + scp->time_offset;
	ev.handle = (s8)handle;
	ev.flush_action = (s8)u->flush_action;
	ev.status = (s8)u->data[7]; /* sensor_vec_t.status */

	if (u->flush_action == FLUSH_ACTION) {
		bg_ev_push(scp, slot, &ev);
		return;
	}

	switch (handle) {
	case ID_ACCELEROMETER:
	case ID_GYROSCOPE:
	case ID_MAGNETIC:
	case ID_GRAVITY:
	case ID_LINEAR_ACCELERATION:
		ev.word[0] = u->data[0];
		ev.word[1] = u->data[1];
		ev.word[2] = u->data[2];
		break;
	case ID_ROTATION_VECTOR:
	case ID_GAME_ROTATION_VECTOR:
	case ID_GEOMAGNETIC_ROTATION_VECTOR:
	case ID_ORIENTATION:
		ev.word[0] = u->data[0];
		ev.word[1] = u->data[1];
		ev.word[2] = u->data[2];
		ev.word[3] = u->data[3];
		break;
	case ID_ACCELEROMETER_UNCALIBRATED:
	case ID_GYROSCOPE_UNCALIBRATED:
	case ID_MAGNETIC_UNCALIBRATED:
		ev.word[0] = u->data[0];
		ev.word[1] = u->data[1];
		ev.word[2] = u->data[2];
		ev.word[3] = u->data[3];
		ev.word[4] = u->data[4];
		ev.word[5] = u->data[5];
		break;
	case ID_LIGHT:
	case ID_PRESSURE:
	case ID_STEP_COUNTER:
	case ID_STEP_DETECTOR:
	case ID_SIGNIFICANT_MOTION:
	case ID_TILT_DETECTOR:
	case ID_WAKE_GESTURE:
	case ID_GLANCE_GESTURE:
	case ID_PICK_UP_GESTURE:
	case ID_DEVICE_ORIENTATION:
	case ID_STATIONARY_DETECT:
	case ID_MOTION_DETECT:
		ev.word[0] = u->data[0];
		ev.status = 3;
		break;
	case ID_PROXIMITY:
		ev.word[0] = u->data[1]; /* proximity_vec_t.oneshot */
		ev.status = 3;
		break;
	default:
		ev.word[0] = u->data[0];
		ev.word[1] = u->data[1];
		ev.word[2] = u->data[2];
		break;
	}
	bg_ev_push(scp, slot, &ev);
	scp->fifo_ev_cnt++;
}

/* ---- Shared DRAM FIFO Reader Work ---- */
static void bg_fifo_work_fn(struct work_struct *work)
{
	struct bg_scp_priv *scp = container_of(work, struct bg_scp_priv, fifo_work);
	struct bg_sensor_fifo *fifo = scp->fifo;
	struct bg_data_unit unit;
	u32 rp, wp, fsize;
	int guard = 0;

	if (!fifo)
		return;

	rmb();
	fsize = READ_ONCE(fifo->fifo_size);
	if (!fsize || fsize > BG_SENS_FIFO_SIZE - 16)
		return;

	rp = READ_ONCE(fifo->rp);
	wp = READ_ONCE(fifo->wp);
	if (wp > fsize || rp > fsize)
		return;

	while (rp != wp && guard++ < 4096) {
		if (rp + sizeof(unit) > fsize)
			rp = 0;
		memcpy(&unit, (u8 *)fifo->data + rp, sizeof(unit));
		bg_dispatch_unit(scp, &unit);
		rp += sizeof(unit);
		if (rp >= fsize)
			rp = 0;
	}
	wmb();
	WRITE_ONCE(fifo->rp, rp);
	if (rp != READ_ONCE(fifo->wp))
		schedule_work(&scp->fifo_work);
}

/* MT6785 scp_request_freq, idle sensor workload only. The two SSHUB
 * rails are owned by firmware. Check DA selectors, never raise voltage.
 * Parent 1 is the temporary DFS source, not the final MCU oscillator. */
static void bg_scp_idle_opp(struct bg_scp_priv *scp)
{
	void __iomem *top;
	u32 old, target, msg = 0, val;
	int vc, vs, i, ret = -EAGAIN;

	if (atomic_read(&scp->hub_ready) || pm_suspend_target_state != PM_SUSPEND_ON)
		return;
	top = bg_top();
	if (!top)
		return;
	bg_sleep_block(BG_SCP_DFS, true);
	old = readl(scp->cfg + 0x60);
	target = readl(scp->cfg + 0x5c);
	vc = bg_pmic_read(0x1526);
	vs = bg_pmic_read(0x1f0e);
	if (old != 0xffff || target || vc < 0 || vs < 0 ||
	    vc == 0xffff || vs == 0xffff || (vc & 127) < 28 ||
	    ((vs >> 8) & 127) < 48 ||
	    (readl(top + 0x20) & 0x870000) ||
	    readl_poll_timeout(scp->cfg + SCP_GIPC_IN_REG, val,
			       !(val & HOST_TO_SCP_A), 50, 10000))
		goto out;

	writel(BIT(16), top + 0x24);
	writel(BIT(2), top + 4);
	udelay(3);
	if ((readl(top + 0x20) & 0x870000) != BIT(16))
		goto restore;
	writel(110, scp->cfg + 0x5c);
	for (i = 0; i < 5; i++) {
		ret = bg_scp_ipi_send(scp, IPI_DVFS_SET_FREQ, &msg, sizeof(msg));
		if (ret)
			break;
		usleep_range(2000, 2300);
		ret = readl_poll_timeout(scp->cfg + SCP_GIPC_IN_REG, val,
					 !(val & HOST_TO_SCP_A), 100, 10000);
		if (ret || readl(scp->cfg + 0x60) == 110)
			break;
		ret = -ETIMEDOUT;
	}
	if (ret && readl(scp->cfg + 0x60) == old)
		writel(target, scp->cfg + 0x5c);
restore:
	writel(BIT(16), top + 0x28);
	writel(BIT(2), top + 4);
	udelay(3);
	if (readl(top + 0x20) & 0x870000)
		ret = -EIO;
out:
	pr_info("idle DFS ret=%d DA=%x/%x old=%u current=%u target=%u mux=%x\n",
		ret, vc, vs, old, readl(scp->cfg + 0x60), readl(scp->cfg + 0x5c),
		readl(top + 0x20));
	bg_sleep_block(BG_SCP_DFS, false);
	iounmap(top);
}

/* ---- SCP Init Work (after SCP_A_READY + SCP_INIT_DONE) ---- */
static void bg_scp_init_work_fn(struct work_struct *work)
{
	struct bg_scp_priv *scp = container_of(work, struct bg_scp_priv, init_work);
	struct bg_sensor_hub_cfg_req cfg;
	struct bg_sensor_hub_pkt req, rsp;
	static const int list_sensors[7] = {
		ID_ACCELEROMETER, ID_GYROSCOPE, ID_MAGNETIC,
		ID_LIGHT, ID_PROXIMITY, ID_PRESSURE, ID_SAR,
	};
	int i, ret;

	/* 1. Initialize shared DRAM FIFO header (in <0x80000000 coherent DMA memory) */
	scp->fifo = (struct bg_sensor_fifo *)scp->dram;
	memset(scp->fifo, 0, sizeof(*scp->fifo));
	scp->fifo->fifo_size = ((BG_SENS_FIFO_SIZE - 16) / sizeof(struct bg_data_unit)) *
			       sizeof(struct bg_data_unit);
	wmb();

	/* 2. Send DRAM FIFO base address to SCP */
	memset(&cfg, 0, sizeof(cfg));
	cfg.action = SENSOR_HUB_SET_CONFIG;
	cfg.bufferBase = (u32)(scp->dram_phys & 0xffffffffU);
	cfg.bufferSize = BG_SENS_FIFO_SIZE;
	for (i = 0; i < 5; i++) {
		ret = bg_sensor_ipi_req(scp, &cfg, sizeof(cfg), NULL);
		if (!ret)
			break;
		msleep(20);
	}
	pr_info("SET_CONFIG dram=%#x ret=%d\n", cfg.bufferBase, ret);

	/* 3. Sync AP boottime timestamp to SCP */
	memset(&cfg, 0, sizeof(cfg));
	cfg.action = SENSOR_HUB_SET_TIMESTAMP;
	cfg.ap_timestamp = ktime_get_boottime_ns();
	cfg.arch_counter = __arch_counter_get_cntvct();
	bg_sensor_ipi_req(scp, &cfg, sizeof(cfg), NULL);

	/* 4. Query sensor list from SCP */
	for (i = 0; i < 7; i++) {
		struct bg_sensor_info info;

		memset(&req, 0, sizeof(req));
		req.sensorType = (u8)list_sensors[i];
		req.action = SENSOR_HUB_SET_CUST;
		req.payload[0] = CUST_ACTION_GET_SENSOR_INFO;
		ret = bg_sensor_ipi_req(scp, &req, sizeof(req), &rsp);
		if (!ret) {
			memcpy(&info, &rsp.payload[1], sizeof(info));
			info.name[15] = '\0';
			spin_lock(&scp->list_lock);
			strscpy(scp->sensorlist[i].name, info.name,
				sizeof(scp->sensorlist[i].name));
			if (list_sensors[i] == ID_MAGNETIC)
				scp->mag_info = info.mag_dev_info;
			spin_unlock(&scp->list_lock);
			pr_info("sensor[%d] = %s\n", list_sensors[i], info.name);
		}
	}

	/* MT6785 SCP DVFS sleep mode 1 permits wake-capable normal sleep.
	 * Configure once after firmware startup, never force the MCU down. */
	{
		u32 normal = 1;

		ret = bg_scp_ipi_send(scp, IPI_DVFS_SLEEP, &normal, sizeof(normal));
		pr_info("normal sleep IPI tx=%d\n", ret);
		if (!ret)
			bg_scp_idle_opp(scp);
	}
	atomic_set(&scp->hub_ready, 1);
	pr_info("SCP Nanohub ready!\n");
}

/* MT6785 v01/scp_timesync.c: six u32, high word first. Run only
 * from sleepable begin/end, never while the last CPU has IRQs off. */
int bg_scp_pm_sync(void)
{
	struct bg_scp_priv *scp = READ_ONCE(g_scp);
	u64 ts, clk;
	u32 msg[6] = {}, v;
	int ret;

	if (!scp || !atomic_read(&scp->hub_ready))
		return -ENODEV;
	ts = sched_clock();
	clk = __arch_counter_get_cntvct();
	msg[2] = upper_32_bits(ts);
	msg[3] = lower_32_bits(ts);
	msg[4] = upper_32_bits(clk);
	msg[5] = lower_32_bits(clk);
	ret = bg_scp_ipi_send(scp, IPI_SCP_TIMER, msg, sizeof(msg));
	if (ret)
		return ret;
	return readl_poll_timeout(scp->cfg + SCP_GIPC_IN_REG, v,
				  !(v & HOST_TO_SCP_A), 50, 10000);
}

/* Independent of the AP's software vote. Snapshot MCU status without
 * sending a wake IPI. The owner of the SCP source mux is the SPM path. */
int bg_scp_clk_snapshot(u32 *v)
{
	struct bg_scp_priv *scp = READ_ONCE(g_scp);

	if (!scp || !scp->clkctrl || !atomic_read(&scp->hub_ready))
		return -ENODEV;
	v[0] = readl(scp->clkctrl);
	v[1] = readl(scp->clkctrl + 4);
	v[2] = readl(scp->clkctrl + 0x28);
	v[3] = readl(scp->cfg + 0x94);
	v[4] = readl(scp->cfg + 0x114);
	v[5] = readl(scp->cfg + SCP_GIPC_IN_REG);
	v[6] = readl(scp->cfg + SCP_A_TO_HOST_REG);
	if (v[0] == U32_MAX || v[1] == U32_MAX || v[2] == U32_MAX ||
	    v[3] == U32_MAX || v[4] == U32_MAX || !(v[4] & 3) || v[5] || v[6] ||
	    readl(scp->cfg + 0x60) != 110 || readl(scp->cfg + 0x5c) != 110)
		return -EBUSY;
	return 0;
}

void bg_scp_sample(u32 *now, u32 *target, u32 *state)
{
	struct bg_scp_priv *scp = READ_ONCE(g_scp);

	*now = *target = *state = U32_MAX;
	if (!scp || !atomic_read(&scp->hub_ready))
		return;
	*now = readl(scp->cfg + 0x60);
	*target = readl(scp->cfg + 0x5c);
	*state = readl(scp->cfg + 0x114);
}

/* ---- SCP IRQ Handler ---- */
static irqreturn_t bg_scp_irq_handler(int irq, void *dev_id)
{
	struct bg_scp_priv *scp = dev_id;
	u32 reg = readl(scp->cfg + SCP_A_TO_HOST_REG);

	if (reg & SCP_IRQ_WDT) {
		writel(SCP_IRQ_WDT, scp->cfg + SCP_A_TO_HOST_REG);
		pr_warn("SCP WDT interrupt!\n");
	}
	if (reg & SCP_IRQ_SCP2HOST) {
		u32 id = readl(&scp->rcv_obj->id);
		u32 len = readl(&scp->rcv_obj->len);
		u8 buf[SCP_SHARE_BUF_SIZE];

		if (len > sizeof(buf) - 16)
			len = sizeof(buf) - 16;
		bg_memcpy_from_scp(buf, scp->rcv_obj->share_buf, len);
		scp->ipi_rx_cnt++;

		if (id < 32)
			scp->seen_ipi |= BIT(id);
		if (id == IPI_LOGGER_INIT_A) {
			bg_logger_offer(scp, buf, len);
		} else if (id == IPI_SCP_A_READY) {
			atomic_set(&scp->scp_ready, 1);
			pr_info("IPI_SCP_A_READY received!\n");
			if (atomic_read(&scp->chre_ready))
				schedule_work(&scp->init_work);
		} else if (id == IPI_SENSOR && len >= 4) {
			struct bg_sensor_hub_pkt *pkt =
				(struct bg_sensor_hub_pkt *)buf;

			if (pkt->action == SENSOR_HUB_NOTIFY) {
				struct bg_sensor_hub_notify *n =
					(struct bg_sensor_hub_notify *)buf;

				if (n->event == SCP_INIT_DONE) {
					atomic_set(&scp->chre_ready, 1);
					pr_info("SCP_INIT_DONE received!\n");
					if (atomic_read(&scp->scp_ready))
						schedule_work(&scp->init_work);
				} else if (n->event == SCP_DIRECT_PUSH ||
					   n->event == SCP_FIFO_FULL) {
					WRITE_ONCE(scp->pending_wp, n->currWp);
					if (n->scp_timestamp)
						scp->time_offset =
							(s64)ktime_get_boottime_ns() -
							(s64)n->scp_timestamp;
					schedule_work(&scp->fifo_work);
				}
			} else {
				memcpy(&scp->sensor_rsp, buf,
				       min_t(size_t, len, sizeof(scp->sensor_rsp)));
				complete(&scp->sensor_rsp_comp);
			}
		} else if (id == IPI_CHRE) {
			int clen = min_t(int, len, sizeof(scp->chre_rx_buf));

			memcpy(scp->chre_rx_buf, buf, clen);
			scp->chre_rx_len = clen;
			complete(&scp->chre_rx_comp);
		}

		/* Clear IRQ & awake SCP */
		writel(SCP_A_IPI_AWAKE_BIT, scp->cfg + SCP_GIPC_IN_REG);
		writel(0x1, scp->cfg + SCP_TO_SPM_REG);
		writel(SCP_IRQ_SCP2HOST, scp->cfg + SCP_A_TO_HOST_REG);
	}
	return IRQ_HANDLED;
}

/* ---- Char Device File Ops for /dev/m_*_misc ---- */
static int bg_sensor_slot_from_minor(int minor)
{
	int i;

	for (i = 0; i < DEV_COUNT; i++)
		if (bg_dev_minors[i] == minor)
			return i;
	return -1;
}

static int bg_sensor_open(struct inode *inode, struct file *file)
{
	int slot = bg_sensor_slot_from_minor(iminor(inode));

	if (slot < 0)
		return -ENODEV;
	file->private_data = (void *)(long)slot;
	return nonseekable_open(inode, file);
}

static ssize_t bg_sensor_read(struct file *file, char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	struct bg_scp_priv *scp = g_scp;
	int slot = (int)(long)file->private_data;
	struct bg_ev_queue *q;
	struct bg_sensor_event ev;
	size_t done = 0;
	unsigned long flags;

	if (!scp || slot < 0 || slot >= DEV_COUNT)
		return -ENODEV;
	if (count < sizeof(ev))
		return -EINVAL;

	q = &scp->queues[slot];
	while (done + sizeof(ev) <= count) {
		bool have = false;

		spin_lock_irqsave(&q->lock, flags);
		if (q->head != q->tail) {
			ev = q->buf[q->tail];
			q->tail = (q->tail + 1) & (BG_EV_BUF_SIZE - 1);
			have = true;
		}
		spin_unlock_irqrestore(&q->lock, flags);
		if (!have)
			break;
		if (copy_to_user(ubuf + done, &ev, sizeof(ev)))
			return -EFAULT;
		done += sizeof(ev);
	}
	return done;
}

static __poll_t bg_sensor_poll(struct file *file, poll_table *wait)
{
	struct bg_scp_priv *scp = g_scp;
	int slot = (int)(long)file->private_data;
	struct bg_ev_queue *q;

	if (!scp || slot < 0 || slot >= DEV_COUNT)
		return 0;
	q = &scp->queues[slot];
	poll_wait(file, &q->wait, wait);
	return (q->head != q->tail) ? (EPOLLIN | EPOLLRDNORM) : 0;
}

static const struct file_operations bg_sensor_fops = {
	.owner = THIS_MODULE,
	.open = bg_sensor_open,
	.read = bg_sensor_read,
	.poll = bg_sensor_poll,
};

/* ---- /dev/sensorlist ---- */
static ssize_t bg_sensorlist_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct bg_scp_priv *scp = g_scp;
	struct bg_sensorlist_info tmp[7];

	if (!scp || !atomic_read(&scp->hub_ready))
		return -EINVAL;
	if (count < sizeof(tmp[0]))
		return -EINVAL;
	if (count > sizeof(tmp))
		count = sizeof(tmp);

	spin_lock(&scp->list_lock);
	memcpy(tmp, scp->sensorlist, sizeof(tmp));
	spin_unlock(&scp->list_lock);

	if (copy_to_user(ubuf, tmp, count))
		return -EFAULT;
	return count;
}

static const struct file_operations bg_sensorlist_fops = {
	.owner = THIS_MODULE,
	.read = bg_sensorlist_read,
};

static struct miscdevice bg_sensorlist_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "sensorlist",
	.fops = &bg_sensorlist_fops,
};

/* ---- Sysfs Helpers for /sys/class/sensor/m_*_misc ---- */
static ssize_t bg_single_active_store(int default_handle, const char *buf, size_t count)
{
	int handle = default_handle, en = 0;

	if (!g_scp)
		return -ENODEV;
	if (sscanf(buf, "%d,%d", &handle, &en) != 2) {
		handle = default_handle;
		if (kstrtoint(buf, 10, &en))
			return -EINVAL;
	}
	if (handle < 0 || handle > ID_SENSOR_MAX_HANDLE)
		return -EINVAL;
	g_scp->states[handle].enabled = !!en;
	bg_sensor_send_cfg(g_scp, handle, en ? CONFIG_CMD_ENABLE : CONFIG_CMD_DISABLE);
	return count;
}

static ssize_t bg_single_batch_store(int default_handle, const char *buf, size_t count)
{
	int handle = default_handle, flag = 0;
	long long period_ns = 0, latency_ns = 0;

	if (!g_scp)
		return -ENODEV;
	if (sscanf(buf, "%d,%d,%lld,%lld", &handle, &flag, &period_ns, &latency_ns) != 4) {
		handle = default_handle;
		if (sscanf(buf, "%d,%lld,%lld", &flag, &period_ns, &latency_ns) != 3)
			return -EINVAL;
	}
	if (handle < 0 || handle > ID_SENSOR_MAX_HANDLE)
		return -EINVAL;
	if (period_ns > 0)
		g_scp->states[handle].rate =
			(u32)div64_u64(1024000000000ULL, (u64)period_ns);
	g_scp->states[handle].latency = latency_ns > 0 ? (u64)latency_ns : 0;
	if (g_scp->states[handle].enabled)
		bg_sensor_send_cfg(g_scp, handle, CONFIG_CMD_ENABLE);
	return count;
}

static ssize_t bg_single_flush_store(int default_handle, const char *buf, size_t count)
{
	int handle = default_handle;

	if (!g_scp)
		return -ENODEV;
	if (kstrtoint(buf, 10, &handle) || handle < 0 || handle > ID_SENSOR_MAX_HANDLE)
		handle = default_handle;
	bg_sensor_send_cfg(g_scp, handle, CONFIG_CMD_FLUSH);
	return count;
}

static ssize_t bg_multi_active_store(const char *buf, size_t count)
{
	int handle = 0, en = 0;

	if (!g_scp)
		return -ENODEV;
	if (sscanf(buf, "%d,%d", &handle, &en) != 2 &&
	    sscanf(buf, "%d : %d", &handle, &en) != 2 &&
	    sscanf(buf, "%d:%d", &handle, &en) != 2)
		return -EINVAL;
	if (handle < 0 || handle > ID_SENSOR_MAX_HANDLE)
		return -EINVAL;
	g_scp->states[handle].enabled = !!en;
	bg_sensor_send_cfg(g_scp, handle, en ? CONFIG_CMD_ENABLE : CONFIG_CMD_DISABLE);
	return count;
}

static ssize_t bg_multi_batch_store(const char *buf, size_t count)
{
	int handle = 0, flag = 0;
	long long period_ns = 0, latency_ns = 0;

	if (!g_scp ||
	    sscanf(buf, "%d,%d,%lld,%lld", &handle, &flag, &period_ns, &latency_ns) != 4)
		return -EINVAL;
	if (handle < 0 || handle > ID_SENSOR_MAX_HANDLE)
		return -EINVAL;
	if (period_ns > 0)
		g_scp->states[handle].rate =
			(u32)div64_u64(1024000000000ULL, (u64)period_ns);
	g_scp->states[handle].latency = latency_ns > 0 ? (u64)latency_ns : 0;
	if (g_scp->states[handle].enabled)
		bg_sensor_send_cfg(g_scp, handle, CONFIG_CMD_ENABLE);
	return count;
}

static ssize_t bg_multi_flush_store(const char *buf, size_t count)
{
	int handle = 0;

	if (!g_scp || kstrtoint(buf, 10, &handle))
		return -EINVAL;
	if (handle < 0 || handle > ID_SENSOR_MAX_HANDLE)
		return -EINVAL;
	bg_sensor_send_cfg(g_scp, handle, CONFIG_CMD_FLUSH);
	return count;
}

static ssize_t bg_zero_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0\n");
}

static ssize_t bg_div1000_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1000\n");
}

static ssize_t bg_fusion_active_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1000,1000000,1000000,1000000,1000,1000,1000,1000000,100,1000\n");
}

static ssize_t bg_maglibinfo_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	if (!g_scp)
		return 0;
	memcpy(buf, &g_scp->mag_info, sizeof(g_scp->mag_info));
	return sizeof(g_scp->mag_info);
}

#define DEFINE_SINGLE_ATTRS(pfx, hdl, active_show_fn) \
static ssize_t pfx##active_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
{ return bg_single_active_store(hdl, b, c); } \
static ssize_t pfx##batch_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
{ return bg_single_batch_store(hdl, b, c); } \
static ssize_t pfx##flush_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
{ return bg_single_flush_store(hdl, b, c); } \
static DEVICE_ATTR(pfx##active, 0644, active_show_fn, pfx##active_store); \
static DEVICE_ATTR(pfx##batch, 0644, bg_zero_show, pfx##batch_store); \
static DEVICE_ATTR(pfx##flush, 0644, bg_zero_show, pfx##flush_store); \
static DEVICE_ATTR(pfx##devnum, 0444, bg_zero_show, NULL)

DEFINE_SINGLE_ATTRS(acc,  ID_ACCELEROMETER, bg_div1000_show);
DEFINE_SINGLE_ATTRS(gyro, ID_GYROSCOPE,     bg_div1000_show);
DEFINE_SINGLE_ATTRS(mag,  ID_MAGNETIC,      bg_div1000_show);
DEFINE_SINGLE_ATTRS(als,  ID_LIGHT,         bg_zero_show);
DEFINE_SINGLE_ATTRS(ps,   ID_PROXIMITY,     bg_zero_show);
DEFINE_SINGLE_ATTRS(baro, ID_PRESSURE,      bg_div1000_show);
static DEVICE_ATTR(maglibinfo, 0444, bg_maglibinfo_show, NULL);

#define DEFINE_MULTI_ATTRS(pfx, active_show_fn) \
static ssize_t pfx##active_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
{ return bg_multi_active_store(b, c); } \
static ssize_t pfx##batch_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
{ return bg_multi_batch_store(b, c); } \
static ssize_t pfx##flush_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
{ return bg_multi_flush_store(b, c); } \
static DEVICE_ATTR(pfx##active, 0644, active_show_fn, pfx##active_store); \
static DEVICE_ATTR(pfx##batch, 0644, bg_zero_show, pfx##batch_store); \
static DEVICE_ATTR(pfx##flush, 0644, bg_zero_show, pfx##flush_store); \
static DEVICE_ATTR(pfx##devnum, 0444, bg_zero_show, NULL)

DEFINE_MULTI_ATTRS(fusion, bg_fusion_active_show);
DEFINE_MULTI_ATTRS(step_c, bg_zero_show);
DEFINE_MULTI_ATTRS(situ,   bg_zero_show);

static struct attribute *bg_acc_attrs[] = {
	&dev_attr_accactive.attr, &dev_attr_accbatch.attr,
	&dev_attr_accflush.attr, &dev_attr_accdevnum.attr, NULL
};
static struct attribute *bg_gyro_attrs[] = {
	&dev_attr_gyroactive.attr, &dev_attr_gyrobatch.attr,
	&dev_attr_gyroflush.attr, &dev_attr_gyrodevnum.attr, NULL
};
static struct attribute *bg_mag_attrs[] = {
	&dev_attr_magactive.attr, &dev_attr_magbatch.attr,
	&dev_attr_magflush.attr, &dev_attr_magdevnum.attr,
	&dev_attr_maglibinfo.attr, NULL
};
static struct attribute *bg_als_attrs[] = {
	&dev_attr_alsactive.attr, &dev_attr_alsbatch.attr,
	&dev_attr_alsflush.attr, &dev_attr_alsdevnum.attr, NULL
};
static struct attribute *bg_ps_attrs[] = {
	&dev_attr_psactive.attr, &dev_attr_psbatch.attr,
	&dev_attr_psflush.attr, &dev_attr_psdevnum.attr, NULL
};
static struct attribute *bg_baro_attrs[] = {
	&dev_attr_baroactive.attr, &dev_attr_barobatch.attr,
	&dev_attr_baroflush.attr, &dev_attr_barodevnum.attr, NULL
};
static struct attribute *bg_fusion_attrs[] = {
	&dev_attr_fusionactive.attr, &dev_attr_fusionbatch.attr,
	&dev_attr_fusionflush.attr, &dev_attr_fusiondevnum.attr, NULL
};
static struct attribute *bg_step_c_attrs[] = {
	&dev_attr_step_cactive.attr, &dev_attr_step_cbatch.attr,
	&dev_attr_step_cflush.attr, &dev_attr_step_cdevnum.attr, NULL
};
static struct attribute *bg_situ_attrs[] = {
	&dev_attr_situactive.attr, &dev_attr_situbatch.attr,
	&dev_attr_situflush.attr, &dev_attr_situdevnum.attr, NULL
};

static const struct attribute_group bg_slot_groups[DEV_COUNT] = {
	[DEV_ACC]    = { .attrs = bg_acc_attrs },
	[DEV_GYRO]   = { .attrs = bg_gyro_attrs },
	[DEV_MAG]    = { .attrs = bg_mag_attrs },
	[DEV_ALS]    = { .attrs = bg_als_attrs },
	[DEV_PS]     = { .attrs = bg_ps_attrs },
	[DEV_BARO]   = { .attrs = bg_baro_attrs },
	[DEV_FUSION] = { .attrs = bg_fusion_attrs },
	[DEV_STEP_C] = { .attrs = bg_step_c_attrs },
	[DEV_SITU]   = { .attrs = bg_situ_attrs },
};

/* ---- /proc/begonia_scp diagnostics ---- */
static int bg_scp_proc_show(struct seq_file *m, void *v)
{
	struct bg_scp_priv *scp = g_scp;
	int i;

	if (!scp)
		return 0;
	seq_printf(m, "scp_ready=%d chre_ready=%d hub_ready=%d irq=%d\n",
		   atomic_read(&scp->scp_ready), atomic_read(&scp->chre_ready),
		   atomic_read(&scp->hub_ready), scp->irq);
	seq_printf(m, "ipi_rx=%u ipi_tx=%u fifo_ev=%u rstn=0x%x to_host=0x%x gipc=0x%x\n",
		   scp->ipi_rx_cnt, scp->ipi_tx_cnt, scp->fifo_ev_cnt,
		   readl(scp->cfg + SCP_SW_RSTN),
		   readl(scp->cfg + SCP_A_TO_HOST_REG),
		   readl(scp->cfg + SCP_GIPC_IN_REG));
	seq_printf(m, "logger len=%u words=%#x/%#x/%#x/%#x/%#x seen=%#x\n",
		   scp->log_len, scp->log_info[0], scp->log_info[1], scp->log_info[2],
		   scp->log_info[3], scp->log_info[4], scp->seen_ipi);
	if (scp->log_ctrl)
		seq_printf(m, "log_rc=%d enable=%u wp=%u\n",
			   READ_ONCE(scp->log_rc), READ_ONCE(scp->log_ctrl[2]),
			   READ_ONCE(scp->log_ctrl[7]));
	if (scp->fifo)
		seq_printf(m, "fifo rp=%u wp=%u size=%u dram=0x%llx\n",
			   READ_ONCE(scp->fifo->rp), READ_ONCE(scp->fifo->wp),
			   READ_ONCE(scp->fifo->fifo_size), (u64)scp->dram_phys);
	seq_puts(m, "sensorlist:");
	for (i = 0; i < 7; i++)
		seq_printf(m, " [%d]=%s", i, scp->sensorlist[i].name);
	seq_putc(m, '\n');
	return 0;
}

static int bg_scp_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, bg_scp_proc_show, NULL);
}

static const struct proc_ops bg_scp_proc_ops = {
	.proc_open = bg_scp_proc_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int bg_scp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bg_scp_priv *scp;
	struct device_node *np;
	int i, ret;

	scp = devm_kzalloc(dev, sizeof(*scp), GFP_KERNEL);
	if (!scp)
		return -ENOMEM;
	scp->dev = dev;
	mutex_init(&scp->ipi_tx_lock);
	mutex_init(&scp->sensor_cmd_lock);
	mutex_init(&scp->chre_lock);
	init_completion(&scp->sensor_rsp_comp);
	init_completion(&scp->chre_rx_comp);
	spin_lock_init(&scp->list_lock);
	INIT_WORK(&scp->init_work, bg_scp_init_work_fn);
	INIT_WORK(&scp->fifo_work, bg_fifo_work_fn);

	for (i = 0; i < 7; i++)
		strscpy(scp->sensorlist[i].name, "NULL", sizeof(scp->sensorlist[i].name));
	for (i = 0; i < DEV_COUNT; i++) {
		spin_lock_init(&scp->queues[i].lock);
		init_waitqueue_head(&scp->queues[i].wait);
	}

	/* SCP remapped DRAM window is 0x40000000..0x8fffffff (31-bit DMA) */
	dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(31));

	scp->sram = devm_ioremap(dev, BG_SCP_SRAM_BASE, BG_SCP_SRAM_SIZE);
	scp->cfg = devm_ioremap(dev, BG_SCP_CFG_BASE, BG_SCP_CFG_SIZE);
	scp->scpsys = bg_infra();
	scp->clkctrl = devm_ioremap(dev, 0x105c4000, 0x1000);
	scp->dram = dmam_alloc_coherent(dev, BG_SENS_FIFO_SIZE,
					&scp->dram_phys, GFP_KERNEL);
	if (!scp->sram || !scp->cfg || !scp->dram)
		return -ENOMEM;

	scp->rcv_obj = (struct bg_share_obj __iomem *)(scp->sram + SCP_A_SHARE_OFFSET);
	scp->send_obj = scp->rcv_obj + 1;
	memset_io(scp->send_obj, 0, SCP_SHARE_BUF_SIZE);

	/* Find SCP IPC2HOST IRQ from DT /scp@10500000 */
	np = of_find_node_by_path("/scp@10500000");
	if (np) {
		u32 size;

		scp->irq = of_irq_get(np, 0);
		if (!of_property_read_u32(np, "scp_sramSize", &size) &&
		    size == BG_SCP_SRAM_SIZE && scp->scpsys) {
			u32 *ctl = dmam_alloc_coherent(dev, BG_LOG_ALLOC,
						       &scp->log_dma, GFP_KERNEL);

			if (ctl && scp->log_dma >= 0x40000000 &&
			    scp->log_dma <= 0x80000000 - BG_LOG_ALLOC) {
				memset(ctl, 0, BG_LOG_ALLOC);
				ctl[0] = 0x504c5402;
				ctl[1] = ctl[3] = 6 * sizeof(u32);
				ctl[4] = 8 * sizeof(u32);
				ctl[5] = BG_LOG_RING;
				scp->log_rc = -ENODATA;
				INIT_WORK(&scp->log_work, bg_logger_notify);
				scp->log_ctrl = ctl;
			}
		}
		of_node_put(np);
	}
	if (scp->irq <= 0) {
		pr_err("SCP IRQ not found in DT (%d)\n", scp->irq);
		return -ENODEV;
	}

	g_scp = scp;

	/* Register /dev/sensorlist and /sys/class/sensor/m_*_misc */
	ret = misc_register(&bg_sensorlist_misc);
	if (ret)
		pr_warn("sensorlist misc_register failed (%d)\n", ret);

	scp->sensor_class = class_create("sensor");
	if (IS_ERR(scp->sensor_class)) {
		ret = PTR_ERR(scp->sensor_class);
		return ret;
	}
	scp->sensor_major = register_chrdev(0, "sensor", &bg_sensor_fops);
	if (scp->sensor_major < 0)
		return scp->sensor_major;

	for (i = 0; i < DEV_COUNT; i++) {
		struct device *sdev;

		/* parent=NULL places devices in /sys/devices/virtual/sensor/m_*_misc
		 * so SELinux genfscon labels them u:object_r:sysfs_sensor:s0
		 */
		sdev = device_create(scp->sensor_class, NULL,
				     MKDEV(scp->sensor_major, bg_dev_minors[i]),
				     NULL, "%s", bg_dev_names[i]);
		if (IS_ERR(sdev))
			continue;
		if (sysfs_create_group(&sdev->kobj, &bg_slot_groups[i]))
			pr_warn("sysfs_create_group failed for %s\n", bg_dev_names[i]);
		scp->sensor_devs[i] = sdev;
	}

	ret = devm_request_irq(dev, scp->irq, bg_scp_irq_handler,
			       IRQF_TRIGGER_NONE, "begonia-scp", scp);
	if (ret) {
		pr_err("SCP IRQ %d request failed (%d)\n", scp->irq, ret);
		return ret;
	}

	proc_create("begonia_scp", 0444, NULL, &bg_scp_proc_ops);

	/* Release SCP Cortex-M4 out of reset! */
	writel(1, scp->cfg + SCP_SW_RSTN);
	dsb(sy);

	pr_info("released SCP from reset (irq=%d, dram=%pa)\n",
		scp->irq, &scp->dram_phys);
	return 0;
}

static struct platform_driver bg_scp_driver = {
	.probe = bg_scp_probe,
	.driver = {
		.name = "begonia-scp-sensors",
	},
};

static int __init bg_scp_init(void)
{
	struct platform_device *pdev;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return 0;

	ret = platform_driver_register(&bg_scp_driver);
	if (ret)
		return ret;

	pdev = platform_device_register_simple("begonia-scp-sensors",
					       PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&bg_scp_driver);
		return PTR_ERR(pdev);
	}
	return 0;
}
late_initcall(bg_scp_init);
