// SPDX-License-Identifier: GPL-2.0
/*
 * Client for the "pcie_drv" service of the audio DSP on Qualcomm SoCs.
 *
 * The DSP can look after a PCIe link while the application processors sleep.
 * It then holds the clocks and rails that the link needs, only for as long as
 * the link needs them, which lets the rest of the SoC power down.
 *
 * The message format follows Qualcomm's downstream pci-msm driver.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rpmsg.h>
#include <linux/spinlock.h>

#include "pcie-qcom-drv.h"

#define DRV_VERSION_MAJOR		1
#define DRV_VERSION_MINOR		0

#define DRV_MSG_ACK			0xa
#define DRV_MSG_CMD			0xc

#define DRV_CMD_ENABLE			0xc0000000
#define DRV_CMD_DISABLE			0xc0000001
#define DRV_CMD_ENABLE_L1SS_SLEEP	0xc0000005
#define DRV_CMD_DISABLE_L1SS_SLEEP	0xc0000006

#define DRV_SEQ_RESERVED		0xffff
#define DRV_TIMEOUT_MS			250
#define DRV_SEND_RETRIES		5
#define DRV_L1SS_TIMEOUT_MS		5

struct drv_header {
	__le16 major;
	__le16 minor;
	__le16 msg_id;
	__le16 seq;
	__le16 reply_seq;
	__le16 payload_size;
	__le32 dev_id;
	u8 reserved[8];
} __packed;

struct drv_cmd {
	struct drv_header hdr;
	__le32 payload[4];
} __packed;

struct drv_ack {
	struct drv_header hdr;
	__le32 status;
} __packed;

/* The DSP offers one channel for all controllers. */
static DEFINE_MUTEX(drv_mutex);		/* one command at a time, and drv_rpdev */
static struct rpmsg_device *drv_rpdev;
static DECLARE_COMPLETION(drv_acked);
static DEFINE_SPINLOCK(drv_reply_lock);	/* the variables below */
static bool drv_waiting;
static u16 drv_seq;
static u32 drv_rc;
static u32 drv_status;

static int qcom_pcie_drv_send(u32 rc, u32 command, u32 arg)
{
	struct drv_cmd cmd = {
		.hdr = {
			.major = cpu_to_le16(DRV_VERSION_MAJOR),
			.minor = cpu_to_le16(DRV_VERSION_MINOR),
			.msg_id = cpu_to_le16(DRV_MSG_CMD),
			.payload_size = cpu_to_le16(sizeof(cmd.payload)),
			.dev_id = cpu_to_le32(rc),
		},
		.payload = {
			cpu_to_le32(command), cpu_to_le32(rc), cpu_to_le32(arg),
		},
	};
	int retries = DRV_SEND_RETRIES;
	int ret;

	guard(mutex)(&drv_mutex);

	if (!drv_rpdev)
		return -ENODEV;

	scoped_guard(spinlock_irqsave, &drv_reply_lock) {
		reinit_completion(&drv_acked);
		if (++drv_seq == DRV_SEQ_RESERVED)
			drv_seq = 0;
		cmd.hdr.seq = cpu_to_le16(drv_seq);
		drv_rc = rc;
		drv_waiting = true;
	}

	/* The channel has no free buffer for a moment after earlier messages. */
	while ((ret = rpmsg_trysend(drv_rpdev->ept, &cmd, sizeof(cmd)))) {
		if ((ret != -EBUSY && ret != -EAGAIN) || !retries--)
			break;
		usleep_range(5000, 5500);
	}

	if (!ret && !wait_for_completion_timeout(&drv_acked,
						 msecs_to_jiffies(DRV_TIMEOUT_MS)))
		ret = -ETIMEDOUT;

	scoped_guard(spinlock_irqsave, &drv_reply_lock) {
		drv_waiting = false;
		if (!ret && drv_status)
			ret = -EIO;
	}

	if (ret)
		dev_err(&drv_rpdev->dev, "command %#x for controller %u failed: %d\n",
			command, rc, ret);

	return ret;
}

/* Let the DSP hold the resources of the link next to this processor. */
int qcom_pcie_drv_enable(u32 rc)
{
	return qcom_pcie_drv_send(rc, DRV_CMD_ENABLE, 0);
}

/* End the DSP's part. This processor must hold all resources again. */
int qcom_pcie_drv_disable(u32 rc)
{
	return qcom_pcie_drv_send(rc, DRV_CMD_DISABLE, 0);
}

/* Allow the DSP to turn the resources off while the link is in L1 substates. */
int qcom_pcie_drv_enable_l1ss_sleep(u32 rc)
{
	return qcom_pcie_drv_send(rc, DRV_CMD_ENABLE_L1SS_SLEEP,
				  DRV_L1SS_TIMEOUT_MS);
}

int qcom_pcie_drv_disable_l1ss_sleep(u32 rc)
{
	return qcom_pcie_drv_send(rc, DRV_CMD_DISABLE_L1SS_SLEEP, 0);
}

static int qcom_pcie_drv_callback(struct rpmsg_device *rpdev, void *data,
				  int len, void *priv, u32 addr)
{
	const struct drv_ack *ack = data;

	if (len < sizeof(*ack) || le16_to_cpu(ack->hdr.msg_id) != DRV_MSG_ACK ||
	    le16_to_cpu(ack->hdr.payload_size) != sizeof(ack->status)) {
		dev_warn_ratelimited(&rpdev->dev, "unknown message of %d bytes\n",
				     len);
		return 0;
	}

	guard(spinlock_irqsave)(&drv_reply_lock);

	/* An answer that came after its timeout belongs to no one. */
	if (!drv_waiting || le16_to_cpu(ack->hdr.reply_seq) != drv_seq ||
	    le32_to_cpu(ack->hdr.dev_id) != drv_rc)
		return 0;

	drv_status = le32_to_cpu(ack->status);
	drv_waiting = false;
	complete(&drv_acked);

	return 0;
}

static int qcom_pcie_drv_probe(struct rpmsg_device *rpdev)
{
	guard(mutex)(&drv_mutex);

	if (drv_rpdev)
		return -EBUSY;

	drv_rpdev = rpdev;

	return 0;
}

static void qcom_pcie_drv_remove(struct rpmsg_device *rpdev)
{
	guard(mutex)(&drv_mutex);

	drv_rpdev = NULL;
}

static const struct rpmsg_device_id qcom_pcie_drv_match[] = {
	{ .name = "pcie_drv" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, qcom_pcie_drv_match);

static struct rpmsg_driver qcom_pcie_drv_driver = {
	.probe = qcom_pcie_drv_probe,
	.remove = qcom_pcie_drv_remove,
	.callback = qcom_pcie_drv_callback,
	.id_table = qcom_pcie_drv_match,
	.drv = {
		.name = "qcom-pcie-drv",
	},
};
module_rpmsg_driver(qcom_pcie_drv_driver);
