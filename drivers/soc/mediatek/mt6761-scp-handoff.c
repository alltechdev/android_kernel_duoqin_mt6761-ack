// SPDX-License-Identifier: GPL-2.0-only
/*
 * F21 Pro CM4 preload check. Layout from MediaTek MT6761 LK mt_scp.c,
 * verify_load_scp_image(), and the F21 USA 6.1.3 tinysys partition.
 * Boot only from a verified TCM handoff. Release the boot clock after
 * CM4 calibration as in MediaTek cm4/v01/scp_helper.c (scp_A_notify_ws).
 */
#include <clocksource/arm_arch_timer.h>
#include <crypto/sha2.h>
#include <linux/math64.h>
#include <dt-bindings/clock/mt6761-clk.h>
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/iio/iio.h>
#include <linux/iio/buffer.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/completion.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/workqueue.h>
#include <linux/hex.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/sizes.h>

#include "mt6761-scp-abi.h"
#include "mt6761-scp-chre.h"
#include "mt6761-scp-mpu.h"
#include "mt6761-scp-sensor.h"

static bool __init scp_image_matches(const void __iomem *src, size_t len,
				     const char *hex, const char *alternate)
{
	u8 expected[SHA256_DIGEST_SIZE], digest[SHA256_DIGEST_SIZE], buf[256];
	struct sha256_ctx ctx;

	if (hex2bin(expected, hex, sizeof(expected)))
		return false;

	sha256_init(&ctx);
	while (len) {
		size_t n = min(len, sizeof(buf));

		memcpy_fromio(buf, src, n);
		sha256_update(&ctx, buf, n);
		src += n;
		len -= n;
	}
	sha256_final(&ctx, digest);
	if (!memcmp(digest, expected, sizeof(digest)))
		return true;

	return alternate && !hex2bin(expected, alternate, sizeof(expected)) &&
	       !memcmp(digest, expected, sizeof(digest));
}

#define CM4_HOST_IRQ	0x1c
#define CM4_SPM_IRQ	0x20
#define CM4_DOORBELL	0x28
#define CM4_IPC		BIT(0)
#define CM4_WDT		BIT(8)
#define CM4_EMI_SMC	MTK_SIP_SMC_CMD(0x50b)

struct cm4_notice {
	u64 host;
	u64 hub;
	u32 wp;
};

struct cm4 {
	struct work_struct drain;
	struct cm4_notice notices[64];
	unsigned int head;
	unsigned int queued;
	struct iio_dev *iio[2];
	bool streaming[2];
	bool direct[2];
	struct completion sample[2];
	u32 values[2][2];
	u64 since[2];
	void __iomem *tcm;
	void __iomem *cfg;
	struct work_struct calibrated;
	struct device *dev;
	struct wakeup_source *ps_wake;
	struct clk *boot_clk;
	int irq;
	bool ready;
	bool sensors;
	bool fault;
	bool started;
	struct regmap *infra;
	struct delayed_work configure;
	struct completion reply;
	struct mutex transaction;
	bool needs_stop[2];
	struct mutex stream_lock[2];
	struct mutex tx_lock;
	struct completion packet;
	struct work_struct release_packet;
	enum { CM4_IDLE, CM4_ACK, CM4_REPLY } phase;
	u32 sequence;
	u32 frame[CM4_PAYLOAD_MAX / 4];
	u32 received;
	int status;
	spinlock_t lock;
	u32 pending;
	u32 expired;
	bool release_failed;
	int result;
	u32 response[CM4_SENSOR_PACKET / 4];
	void __iomem *fifo;
	u32 shared;
};

static u32 cm4_region_field(unsigned int field, unsigned int group)
{
	struct arm_smccc_res res;

	arm_smccc_smc(CM4_EMI_SMC, 2, field, CM4_REGION, group, 0, 0, 0, &res);
	return res.a0;
}

static int cm4_region_status(u32 base)
{
	struct cm4_policy policy = {
		.first = cm4_region_field(0, 0),
		.last = cm4_region_field(1, 0),
		.permissions = { cm4_region_field(2, 0), cm4_region_field(2, 1) },
	};

	return cm4_policy_check(&policy, base);
}

static int cm4_protect(u32 base)
{
	const u32 permissions[] = { CM4_AP_AND_SCP, CM4_FORBID_ALL };
	struct arm_smccc_res res;
	int i, ret = cm4_region_status(base);

	/* Never replace an occupied region or relax its existing policy. */
	if (ret != -ENOENT)
		return ret;
	for (i = 1; i >= 0; i--) {
		u32 first = base >> 16;
		u32 last = first + 47;

		arm_smccc_smc(CM4_EMI_SMC, 0, first | (CM4_REGION << 24),
			      last | (i << 24), permissions[i], 0, 0, 0, &res);
		if (res.a0)
			return -EIO;
	}
	return cm4_region_status(base);
}

/* The infrastructure register is shared. Only clear bits from our own
 * request, and reject a pre-existing transaction or a missing cookie.
 */
static int cm4_awake(struct cm4 *scp, unsigned int bit)
{
	unsigned int value;
	int ret;

	ret = regmap_read(scp->infra, 0xb14, &value);
	if (ret || (value & 0xff))
		return ret ?: -EBUSY;
	ret = regmap_write(scp->infra, 0xb14, 0xa0 | bit);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(scp->infra, 0xb14, value,
				       !(value & bit) || (value & 0xf0) != 0xa0,
				       10, 1000000);
	if (!ret && (value & 0xf0) != 0xa0)
		ret = -EPROTO;
	if (regmap_write(scp->infra, 0xb18, 0xa0 | bit))
		return -EIO;
	return ret;
}

static int cm4_send(struct cm4 *scp, u32 id, const u32 *request, u32 bytes,
		    bool *submitted)
{
	void __iomem *tx = scp->tcm + CM4_TX_OFFSET;
	u32 busy;
	int ret, unlock;

	if (submitted)
		*submitted = false;
	if (READ_ONCE(scp->fault))
		return -EIO;
	if (bytes > CM4_PAYLOAD_MAX)
		return -EINVAL;
	mutex_lock(&scp->tx_lock);
	ret = cm4_awake(scp, BIT(0));
	if (ret)
		goto out;
	ret = readl_poll_timeout(scp->cfg + CM4_DOORBELL, busy, !(busy & BIT(0)),
				 150, 20000);
	if (ret)
		goto release;
	if (READ_ONCE(scp->fault)) {
		ret = -EIO;
		goto release;
	}
	__iowrite32_copy(tx + 16, request, DIV_ROUND_UP(bytes, 4));
	writel(bytes, tx + 4);
	writel(id, tx);
	if (readl(tx) != id) {
		ret = -EIO;
		goto release;
	}
	mb();
	writel(BIT(0), scp->cfg + CM4_DOORBELL);
	if (submitted)
		*submitted = true;
	readl(scp->cfg + CM4_DOORBELL);
release:
	unlock = cm4_awake(scp, BIT(1));
	if (!ret)
		ret = unlock;
out:
	mutex_unlock(&scp->tx_lock);
	return ret;
}

static int cm4_query(struct cm4 *scp, u32 type, u32 action, u32 arg)
{
	u32 request[CM4_SENSOR_PACKET / 4] = { type | (action << 8), arg };
	unsigned long flags;
	bool submitted;
	int ret;

	spin_lock_irqsave(&scp->lock, flags);
	/* SENSOR has no sequence number. Drain a late response before
	 * allowing another request with the same type and action.
	 */
	if (scp->expired) {
		spin_unlock_irqrestore(&scp->lock, flags);
		return -EAGAIN;
	}
	reinit_completion(&scp->reply);
	scp->result = -EINPROGRESS;
	scp->pending = request[0];
	spin_unlock_irqrestore(&scp->lock, flags);
	ret = cm4_send(scp, CM4_SENSOR, request, sizeof(request), &submitted);
	if (!ret && !wait_for_completion_timeout(&scp->reply, msecs_to_jiffies(500)))
		ret = -ETIMEDOUT;
	spin_lock_irqsave(&scp->lock, flags);
	/* A failure before the doorbell cannot produce a late reply. */
	if (ret && submitted)
		scp->expired = scp->pending;
	scp->pending = 0;
	if (!ret)
		ret = scp->fault ? -EIO : scp->result;
	spin_unlock_irqrestore(&scp->lock, flags);
	if (ret)
		synchronize_irq(scp->irq);
	if (!ret && !cm4_sensor_response(sizeof(scp->response), scp->response[0],
					 type, action))
		ret = -EPROTO;
	return ret;
}

static bool cm4_sensor_reply(struct cm4 *scp, void __iomem *payload, u32 length, u32 first)
{
	unsigned long flags;
	bool matched = false;

	spin_lock_irqsave(&scp->lock, flags);
	if (scp->expired && length >= 2 && (first & 0xffff) == scp->expired)
		scp->expired = 0;
	if (scp->pending && length >= 2 && (first & 0xffff) == scp->pending) {
		if (length == sizeof(scp->response)) {
			__ioread32_copy(scp->response, payload, ARRAY_SIZE(scp->response));
			scp->result = 0;
		} else {
			scp->result = -EPROTO;
		}
		scp->pending = 0;
		matched = true;
	}
	spin_unlock_irqrestore(&scp->lock, flags);
	return matched;
}

/* The hub waits for a CHREX byte count after every inbound packet.
 * Release even stale packets, but only advance the matching transaction.
 * Firmware cannot send the next frame until the token is returned.
 */
static void cm4_release_packet(struct work_struct *work)
{
	struct cm4 *scp = container_of(work, struct cm4, release_packet);
	u8 *frame = (u8 *)scp->frame;
	unsigned long flags;
	u32 len, seq, reason;
	int ret, release;

	spin_lock_irqsave(&scp->lock, flags);
	len = scp->received;
	seq = scp->sequence;
	reason = len >= 10 ? cm4_chre_read(frame + 5) : ~0U;
	if (!cm4_chre_valid(frame, len, seq))
		ret = -ESTALE;
	/* F21 also returns a single WRITE status without a separate ACK. */
	else if (scp->phase == CM4_ACK && reason == CM4_CHRE_WRITE && frame[9] == 1)
		ret = frame[10] ? 0 : -EREMOTEIO;
	else if (scp->phase == CM4_ACK && !reason)
		ret = -EINPROGRESS;
	else if (scp->phase == CM4_ACK && reason == 1)
		ret = -EAGAIN;
	else if (scp->phase == CM4_ACK && reason == 2)
		ret = -EBUSY;
	/* Stock nanohub_comms_tx_rx() truncates a validated message to
	 * the requested status byte. The reason identifies the ACK only.
	 */
	else if (scp->phase == CM4_REPLY && frame[9])
		ret = frame[10] ? 0 : -EREMOTEIO;
	else
		ret = -EPROTO;
	spin_unlock_irqrestore(&scp->lock, flags);

	/* Store the current result before the next IRQ reuses the RX slot. */
	release = cm4_send(scp, CM4_CHREX, &len, sizeof(len), NULL);

	spin_lock_irqsave(&scp->lock, flags);
	if (release)
		scp->release_failed = true;
	if (scp->phase != CM4_IDLE && scp->sequence == seq &&
	    (ret != -ESTALE || release)) {
		if (!release && ret == -EINPROGRESS) {
			scp->phase = CM4_REPLY;
		} else {
			scp->phase = CM4_IDLE;
			scp->status = release ?: ret;
			complete(&scp->packet);
		}
	}
	spin_unlock_irqrestore(&scp->lock, flags);
}

static int cm4_set_sensor(struct cm4 *scp, u8 type, bool enabled)
{
	u32 request[DIV_ROUND_UP(CM4_CONFIG_PACKET, 4)] = {};
	unsigned long flags;
	int ret, retries = 0, busy = 0;

	/* Retransmit only explicit NACK/BUSY responses with the same sequence. */
	spin_lock_irqsave(&scp->lock, flags);
	cm4_chre_config((u8 *)request, ++scp->sequence, type, enabled, 10240);
	spin_unlock_irqrestore(&scp->lock, flags);
retry:

	spin_lock_irqsave(&scp->lock, flags);
	if (scp->release_failed || scp->fault) {
		spin_unlock_irqrestore(&scp->lock, flags);
		return -EIO;
	}
	reinit_completion(&scp->packet);
	scp->phase = CM4_ACK;
	scp->status = -EINPROGRESS;
	spin_unlock_irqrestore(&scp->lock, flags);
	ret = cm4_send(scp, CM4_CHRE, request, CM4_CONFIG_PACKET, NULL);
	if (!ret && !wait_for_completion_timeout(&scp->packet, msecs_to_jiffies(250)))
		ret = -ETIMEDOUT;
	spin_lock_irqsave(&scp->lock, flags);
	scp->phase = CM4_IDLE;
	if (ret || scp->fault || scp->release_failed) {
		spin_unlock_irqrestore(&scp->lock, flags);
		return ret ?: -EIO;
	}
	ret = scp->status;
	spin_unlock_irqrestore(&scp->lock, flags);
	if (ret == -EAGAIN && retries++ < 10) {
		usleep_range(10, 50);
		goto retry;
	}
	if (ret == -EBUSY && busy++ < 3) {
		usleep_range(100000, 200000);
		goto retry;
	}
	return ret;
}

/* Serialize stop retries with activation under the transaction mutex. */
static int cm4_stop_sensor(struct cm4 *scp, u8 type, unsigned int index)
{
	int ret = cm4_set_sensor(scp, type, false);

	scp->needs_stop[index] = !!ret;
	return ret;
}

/* The GET_DATA reply is a level without a FIFO timestamp. Querying the
 * enabled sensor leaves the stream and its activation boundary untouched.
 */
static int cm4_read_light(struct cm4 *scp, int *val)
{
	int ret;

	lockdep_assert_held(&scp->transaction);
	ret = cm4_query(scp, CM4_LIGHT_HANDLE, CM4_SENSOR_GET, 0);
	if (ret)
		return ret;
	return cm4_light_snapshot(scp->response, sizeof(scp->response), val);
}

static int cm4_read_raw(struct iio_dev *indio, const struct iio_chan_spec *chan,
			int *val, int *val2, long mask)
{
	struct cm4 *scp = iio_device_get_drvdata(indio);
	unsigned int index = chan->type == IIO_PROXIMITY;
	u8 type = chan->address;
	int ret, stop = 0;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;
	if (!iio_device_claim_direct(indio)) {
		if (chan->type != IIO_LIGHT)
			return -EBUSY;
		ret = iio_device_claim_buffer_mode(indio);
		if (ret)
			return ret;
		mutex_lock(&scp->transaction);
		ret = scp->streaming[index] ? cm4_read_light(scp, val) : -EBUSY;
		mutex_unlock(&scp->transaction);
		iio_device_release_buffer_mode(indio);
		return ret ?: IIO_VAL_INT;
	}
	mutex_lock(&scp->transaction);
	if (scp->needs_stop[index]) {
		ret = cm4_stop_sensor(scp, type, index);
		if (ret)
			goto out;
	}
	/* Stock alspshub reads light via sensor_get_data_from_hub(ID_LIGHT).
	 * A steady level need not cause another FIFO event. Allow two sample
	 * periods at 10 Hz and request the level without creating an event.
	 */
	if (chan->type == IIO_LIGHT) {
		ret = cm4_set_sensor(scp, type, true);
		if (!ret) {
			msleep(200);
			ret = cm4_read_light(scp, val);
		}
		goto disable;
	}
	/* Keep the first fresh proximity record, including one queued
	 * during enable.
	 */
	mutex_lock(&scp->stream_lock[index]);
	reinit_completion(&scp->sample[index]);
	scp->since[index] = ktime_get_boottime_ns();
	scp->direct[index] = true;
	mutex_unlock(&scp->stream_lock[index]);

	ret = cm4_set_sensor(scp, type, true);
	if (!ret && !wait_for_completion_timeout(&scp->sample[index], msecs_to_jiffies(1500)))
		ret = -ETIMEDOUT;

	mutex_lock(&scp->stream_lock[index]);
	scp->direct[index] = false;
	if (READ_ONCE(scp->fault))
		ret = -EIO;
	if (!ret)
		*val = scp->values[index][chan->channel];
	mutex_unlock(&scp->stream_lock[index]);
disable:
	stop = cm4_stop_sensor(scp, type, index);
	if (ret || stop)
		dev_warn_ratelimited(scp->dev, "sensor %u read %d stop %d\n",
				     type, ret, stop);
out:
	mutex_unlock(&scp->transaction);
	iio_device_release_direct(indio);
	return ret ?: stop ?: IIO_VAL_INT;
}

static const struct iio_info cm4_info = {
	.read_raw = cm4_read_raw,
};

#define CM4_SCAN(_type, _address, _index, _sign) { \
	.type = (_type), .address = (_address), .indexed = (_type) == IIO_PROXIMITY, \
	.channel = (_index), .info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.scan_index = (_index), \
	.scan_type = { .sign = (_sign), .realbits = 32, .storagebits = 32 }, \
}

static const struct iio_chan_spec cm4_light[] = {
	CM4_SCAN(IIO_LIGHT, 5, 0, 's'),
	IIO_CHAN_SOFT_TIMESTAMP(1),
};

/* The stock ALS/PS HAL reads counts for calibration and oneshot for events. */
static const struct iio_chan_spec cm4_proximity[] = {
	CM4_SCAN(IIO_PROXIMITY, 8, 0, 'u'),
	CM4_SCAN(IIO_PROXIMITY, 8, 1, 's'),
	IIO_CHAN_SOFT_TIMESTAMP(2),
};

static int cm4_stream(struct iio_dev *indio, bool on)
{
	struct cm4 *scp = iio_device_get_drvdata(indio);
	unsigned int index = indio->channels[0].type == IIO_PROXIMITY;
	u8 type = indio->channels[0].address;
	int ret;

	mutex_lock(&scp->transaction);
	if (on && scp->needs_stop[index]) {
		ret = cm4_stop_sensor(scp, type, index);
		if (ret)
			goto out;
	}
	mutex_lock(&scp->stream_lock[index]);
	if (on)
		scp->since[index] = ktime_get_boottime_ns();
	ret = on ? cm4_set_sensor(scp, type, true) : cm4_stop_sensor(scp, type, index);
	if (on && ret)
		cm4_stop_sensor(scp, type, index);
	scp->streaming[index] = on && !ret;
	mutex_unlock(&scp->stream_lock[index]);
out:
	mutex_unlock(&scp->transaction);
	return ret;
}

static int cm4_enable(struct iio_dev *indio)
{
	return cm4_stream(indio, true);
}

static int cm4_disable(struct iio_dev *indio)
{
	return cm4_stream(indio, false);
}

static const struct iio_buffer_setup_ops cm4_buffer_ops = {
	.postenable = cm4_enable,
	.predisable = cm4_disable,
};

static int cm4_register(struct cm4 *scp, unsigned int index)
{
	static const unsigned long light_masks[] = { BIT(0), 0 };
	static const unsigned long prox_masks[] = { BIT(0) | BIT(1), 0 };
	struct iio_dev *indio;
	int ret;

	indio = devm_iio_device_alloc(scp->dev, 0);
	if (!indio)
		return -ENOMEM;
	iio_device_set_drvdata(indio, scp);
	indio->name = index ? "mt6761-proximity" : "mt6761-light";
	indio->info = &cm4_info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = index ? cm4_proximity : cm4_light;
	indio->num_channels = index ? ARRAY_SIZE(cm4_proximity) : ARRAY_SIZE(cm4_light);
	indio->available_scan_masks = index ? prox_masks : light_masks;
	ret = iio_device_set_clock(indio, CLOCK_BOOTTIME);
	if (ret)
		return ret;
	ret = devm_iio_kfifo_buffer_setup(scp->dev, indio, &cm4_buffer_ops);
	if (ret)
		return ret;
	scp->iio[index] = indio;
	return devm_iio_device_register(scp->dev, indio);
}

/* CM4 and Linux use different epochs. Measure age on the hub, then
 * include host queueing time in the clock domain chosen by IIO.
 */
static void cm4_sample(struct cm4 *scp, const struct cm4_notice *n, const u32 *record)
{
	struct {
		u32 value[2];
		s64 timestamp __aligned(8);
	} scan = {};
	u64 stamp = record[1] | (u64)record[2] << 32;
	int index = cm4_sample_index(record[0]);
	struct iio_dev *indio;
	u64 age, now;
	s64 time;

	if (index < 0)
		return;
	mutex_lock(&scp->stream_lock[index]);
	if (!scp->direct[index] && !scp->streaming[index])
		goto out;
	if (!stamp || stamp > n->hub || n->hub - stamp > n->host)
		goto out;
	age = n->hub - stamp;
	if (n->host - age < scp->since[index])
		goto out;
	if (scp->direct[index]) {
		scp->values[index][0] = record[3];
		scp->values[index][1] = record[4];
		scp->direct[index] = false;
		complete(&scp->sample[index]);
		goto out;
	}
	indio = scp->iio[index];
	time = n->host - age;
	if (iio_device_get_clock(indio) != CLOCK_BOOTTIME) {
		now = ktime_get_boottime_ns();
		time = iio_get_time_ns(indio) - (now - time);
	}
	scan.value[0] = record[3];
	if (index)
		scan.value[1] = record[4];
	if (iio_push_to_buffers_with_ts(indio, &scan, sizeof(scan), time)) {
		dev_warn_ratelimited(scp->dev, "sensor %d buffer full\n", index);
	} else if (index == 1) {
		/* Bridge proximity delivery to the Android wake-up sensor lock. */
		__pm_wakeup_event(scp->ps_wake, 100);
	}
out:
	mutex_unlock(&scp->stream_lock[index]);
}

/* Only the drain worker owns rp. Never consume beyond the write offset
 * supplied by this notification, even if the hub has already advanced wp.
 */
static void cm4_drain(struct work_struct *work)
{
	struct cm4 *scp = container_of(work, struct cm4, drain);
	unsigned long flags;
	struct cm4_notice n;
	u32 offset;
	int count;

	for (;;) {
		spin_lock_irqsave(&scp->lock, flags);
		if (!scp->queued || scp->fault) {
			spin_unlock_irqrestore(&scp->lock, flags);
			return;
		}
		n = scp->notices[scp->head];
		scp->head = (scp->head + 1) % ARRAY_SIZE(scp->notices);
		scp->queued--;
		spin_unlock_irqrestore(&scp->lock, flags);

		offset = readl(scp->fifo);
		count = cm4_fifo_count(offset, n.wp);
		if (count < 0 || readl(scp->fifo + 8) != CM4_FIFO_BYTES) {
			dev_err_ratelimited(scp->dev, "invalid sensor FIFO\n");
			continue;
		}
		if (offset == CM4_FIFO_BYTES)
			offset = 0;
		while (count--) {
			u32 record[CM4_SENSOR_RECORD / 4];

			memcpy_fromio(record, scp->fifo + CM4_FIFO_HEADER + offset,
				      sizeof(record));
			cm4_sample(scp, &n, record);
			offset = cm4_fifo_next(offset);
			cond_resched();
		}
		/* Finish reading all records before returning FIFO space to the hub. */
		mb();
		writel(n.wp, scp->fifo);
	}
}

static void cm4_enqueue(struct cm4 *scp, void __iomem *payload)
{
	struct cm4_notice n;
	unsigned long flags;
	unsigned int slot;
	u64 counter, sent, elapsed;
	u32 rate = arch_timer_get_rate();

	counter = arch_timer_read_counter();
	n.host = ktime_get_boottime_ns();
	sent = readl(payload + 24) | (u64)readl(payload + 28) << 32;
	/* Stock SCP_sensorHub_moving_average uses the shared timer to
	 * remove the mailbox transfer delay from the AP/SCP clock pair.
	 */
	if (rate && sent && counter >= sent && counter - sent < rate) {
		elapsed = div_u64((counter - sent) * NSEC_PER_SEC, rate);
		if (n.host >= elapsed)
			n.host -= elapsed;
	}
	n.wp = readl(payload + 8);
	n.hub = readl(payload + 16) | (u64)readl(payload + 20) << 32;
	if (cm4_fifo_count(0, n.wp) < 0)
		return;
	spin_lock_irqsave(&scp->lock, flags);
	/* Coalesce only the newest boundary when the worker falls behind. */
	if (scp->queued < ARRAY_SIZE(scp->notices))
		scp->queued++;
	slot = (scp->head + scp->queued - 1) % ARRAY_SIZE(scp->notices);
	scp->notices[slot] = n;
	spin_unlock_irqrestore(&scp->lock, flags);
	schedule_work(&scp->drain);
}

static void cm4_sensor_boot(struct work_struct *work)
{
	struct cm4 *scp = container_of(to_delayed_work(work), struct cm4, configure);
	static const struct {
		u32 type;
		const char *name;
	} devices[] = { { 4, "stk3311_l" }, { 7, "stk3311_p" } };
	int ret, i;

	writel(0, scp->fifo);
	writel(0, scp->fifo + 4);
	writel(CM4_FIFO_BYTES, scp->fifo + 8);
	writel(0, scp->fifo + 12);
	/* Publish the FIFO header before sending its address to the CM4. */
	wmb();
	ret = cm4_query(scp, 0, CM4_SENSOR_CONFIG, scp->shared);
	pr_info("MT6761 SCP: sensor FIFO configuration result=%d\n", ret);
	if (ret)
		return;
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		ret = cm4_query(scp, devices[i].type, 5, 12);
		if (!ret && scp->response[1] != 12)
			ret = -EPROTO;
		pr_info("MT6761 SCP: sensor %u info result=%d stock match=%d\n",
			devices[i].type, ret,
			!ret && !strncmp((char *)&scp->response[2], devices[i].name, 16));
		if (ret || strncmp((char *)&scp->response[2], devices[i].name, 16))
			return;
	}
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		ret = cm4_register(scp, i);
		if (ret)
			dev_err(scp->dev, "NanoHub channel %d failed: %d\n", i, ret);
	}
}

static void cm4_abort(struct cm4 *scp)
{
	unsigned long flags;

	spin_lock_irqsave(&scp->lock, flags);
	WRITE_ONCE(scp->fault, true);
	scp->pending = 0;
	spin_unlock_irqrestore(&scp->lock, flags);
	complete_all(&scp->reply);
	complete_all(&scp->packet);
	complete_all(&scp->sample[0]);
	complete_all(&scp->sample[1]);
}

/* MediaTek cm4/v01/scp_ipi.c and scp_irq.c use distinct awake, SPM
 * and IPC acknowledgements.
 */
static irqreturn_t cm4_receive(int irq, void *data)
{
	struct cm4 *scp = data;
	void __iomem *rx = scp->tcm + CM4_RX_OFFSET;
	u32 status = readl(scp->cfg + CM4_HOST_IRQ);
	u32 id, length, word;
	bool matched = false, packet = false;
	unsigned long flags;

	if ((status & CM4_WDT) || !(status & CM4_IPC)) {
		disable_irq_nosync(irq);
		cm4_abort(scp);
		pr_err("MT6761 SCP: IRQ stopped, watchdog=%d\n", !!(status & CM4_WDT));
		return IRQ_HANDLED;
	}

	id = readl(rx);
	length = readl(rx + 4);
	if (!cm4_valid_message(id, length)) {
		pr_warn_ratelimited("MT6761 SCP: invalid mailbox frame\n");
		goto ack;
	}

	word = length >= 2 ? readl(rx + 16) : 0;
	if (id == CM4_READY) {
		WRITE_ONCE(scp->ready, word == CM4_TCM_SIZE);
		pr_info("MT6761 SCP: READY size match=%d\n", word == CM4_TCM_SIZE);
	} else if (id == CM4_ERROR_INFO && length == 40) {
		/* MediaTek scp_err_info.h. Keep the context string private. */
		pr_warn_ratelimited("MT6761 SCP: error case=%u sensor=%u\n",
				    word, readl(rx + 20));
	} else if (id == CM4_CHRE) {
		spin_lock_irqsave(&scp->lock, flags);
		__ioread32_copy(scp->frame, rx + 16, DIV_ROUND_UP(length, 4));
		scp->received = length;
		spin_unlock_irqrestore(&scp->lock, flags);
		packet = true;
	} else if (id == CM4_SENSOR && cm4_sensor_initialized(length, word)) {
		WRITE_ONCE(scp->sensors, true);
		pr_info("MT6761 SCP: sensor runtime initialized\n");
	} else if (id == CM4_SENSOR && cm4_fifo_notification(length, word)) {
		cm4_enqueue(scp, rx + 16);
	} else if (id == CM4_SENSOR) {
		matched = cm4_sensor_reply(scp, rx + 16, length, word);
	} else {
		pr_info_ratelimited("MT6761 SCP: IPI %u length %u\n", id, length);
	}
	writel(BIT(2), scp->cfg + CM4_DOORBELL);
ack:
	writel(1, scp->cfg + CM4_SPM_IRQ);
	writel(CM4_IPC, scp->cfg + CM4_HOST_IRQ);
	if (id == CM4_READY && READ_ONCE(scp->ready))
		schedule_work(&scp->calibrated);
	if (packet) {
		readl(scp->cfg + CM4_HOST_IRQ);
		schedule_work(&scp->release_packet);
	}
	if (matched) {
		readl(scp->cfg + CM4_HOST_IRQ);
		complete(&scp->reply);
	}
	if (scp->ready && scp->sensors && !scp->started) {
		scp->started = true;
		schedule_delayed_work(&scp->configure, msecs_to_jiffies(100));
	}
	return IRQ_HANDLED;
}

static void cm4_release_clock(void *data)
{
	clk_disable_unprepare(data);
	clk_put(data);
}

static void cm4_calibrated(struct work_struct *work)
{
	struct cm4 *scp = container_of(work, struct cm4, calibrated);

	/* One boot reference, even if the firmware repeats READY. */
	if (!scp->boot_clk || READ_ONCE(scp->fault))
		return;
	devm_release_action(scp->dev, cm4_release_clock, scp->boot_clk);
	scp->boot_clk = NULL;
	pr_info("MT6761 SCP: boot clock released after READY\n");
}

static void cm4_unregister_wake(void *data)
{
	wakeup_source_unregister(data);
}

static int cm4_start(struct platform_device *pdev, void __iomem *tcm,
		     void __iomem *cfg, u32 shared, struct clk *clk)
{
	struct cm4 *scp;
	int ret;

	scp = devm_kzalloc(&pdev->dev, sizeof(*scp), GFP_KERNEL);
	if (!scp)
		return -ENOMEM;
	scp->dev = &pdev->dev;
	scp->boot_clk = clk;
	scp->ps_wake = wakeup_source_register(scp->dev, "mt6761-proximity");
	if (!scp->ps_wake)
		return -ENOMEM;
	ret = devm_add_action_or_reset(scp->dev, cm4_unregister_wake, scp->ps_wake);
	if (ret)
		return ret;
	ret = devm_work_autocancel(&pdev->dev, &scp->calibrated, cm4_calibrated);
	if (ret)
		return ret;
	scp->tcm = tcm;
	scp->cfg = cfg;
	scp->shared = shared;
	scp->infra = syscon_regmap_lookup_by_compatible("mediatek,mt6761-infracfg");
	if (IS_ERR(scp->infra))
		return PTR_ERR(scp->infra);
	scp->fifo = devm_ioremap_wc(&pdev->dev, shared, SZ_1M);
	if (!scp->fifo)
		return -ENOMEM;
	mutex_init(&scp->tx_lock);
	mutex_init(&scp->transaction);
	mutex_init(&scp->stream_lock[0]);
	mutex_init(&scp->stream_lock[1]);
	init_completion(&scp->sample[0]);
	init_completion(&scp->sample[1]);
	init_completion(&scp->packet);
	ret = devm_work_autocancel(&pdev->dev, &scp->release_packet, cm4_release_packet);
	if (ret)
		return ret;
	ret = devm_work_autocancel(&pdev->dev, &scp->drain, cm4_drain);
	if (ret)
		return ret;
	init_completion(&scp->reply);
	spin_lock_init(&scp->lock);
	ret = devm_delayed_work_autocancel(&pdev->dev, &scp->configure, cm4_sensor_boot);
	if (ret)
		return ret;
	scp->irq = platform_get_irq(pdev, 0);
	if (scp->irq < 0)
		return scp->irq;
	if (readl(cfg + CM4_HOST_IRQ) & CM4_WDT)
		return -EBUSY;
	ret = cm4_protect(shared);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "CM4 shared region\n");
	writel(CM4_IPC, cfg + CM4_HOST_IRQ);
	ret = devm_request_irq(&pdev->dev, scp->irq, cm4_receive, 0, "mt6761-cm4", scp);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, scp);
	__iowrite32_copy(tcm + CM4_TX_OFFSET, (u32[CM4_SLOT_SIZE / 4]) {},
			 CM4_SLOT_SIZE / 4);
	/* Ensure the transmit slot is empty before the CM4 leaves reset. */
	wmb();
	writel(1, cfg);
	pr_info("MT6761 SCP: shared policy verified, reset released\n");
	return 0;
}

/* LK enables the SRAM banks before copying the loader. Never power them
 * back up here, since a power loss also invalidates the loader contents.
 */
static int __init scp_check_tcm(struct platform_device *pdev, void __iomem *image,
				u32 base, u32 shared)
{
	struct of_phandle_args spec = { .args_count = 1, .args = { CLK_TOP_SCP_SEL } };
	const unsigned long start[] = { 0x10500000, 0x105c0000, 0x105c4000 };
	const unsigned int size[] = { CM4_TCM_SIZE, 0x3000, 0x1000 };
	void __iomem *map[3] = {}, *info;
	struct device_node *np = pdev->dev.of_node;
	struct resource res;
	struct clk *clk;
	bool matches = true, valid;
	int i, ret = -EINVAL;

	if (!of_device_is_available(np) || !of_node_name_eq(np, "scp"))
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(map); i++) {
		if (of_address_to_resource(np, i, &res) || res.start != start[i] ||
		    resource_size(&res) != size[i])
			return -EINVAL;
		map[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(map[i]))
			return PTR_ERR(map[i]);
	}

	spec.np = of_find_compatible_node(NULL, NULL, "mediatek,mt6761-topckgen");
	if (!spec.np)
		return -ENODEV;
	clk = of_clk_get_from_provider(&spec);
	of_node_put(spec.np);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	ret = clk_prepare_enable(clk);
	if (ret)
		goto put;
	if (clk_get_rate(clk) != 26000000) {
		ret = -ERANGE;
		goto disable;
	}
	if ((readl(map[1]) & 1) || readl(map[2] + 0x2c) ||
	    readl(map[2] + 0x80) || readl(map[2] + 0x94)) {
		ret = -EBUSY;
		goto disable;
	}

	for (i = 0; i < CM4_DESCRIPTOR; i += 4)
		if (readl(map[0] + i) != readl(image + i)) {
			matches = false;
			break;
		}

	info = map[0] + CM4_DESCRIPTOR;
	valid = cm4_valid_copy(base, readl(info), readl(info + 4),
			       readl(info + 8), readl(info + 12),
			       readl(image + CM4_DESCRIPTOR + 40),
			       readl(image + CM4_DESCRIPTOR + 44));
	pr_info("MT6761 SCP: reset held, SRAM powered, TCM loader match=%d descriptor match=%d\n",
		matches, valid);
	if (!matches || !valid) {
		ret = -ENODATA;
		goto disable;
	}
	ret = devm_add_action_or_reset(&pdev->dev, cm4_release_clock, clk);
	if (ret)
		return ret;
	return cm4_start(pdev, map[0], map[1], shared, clk);
disable:
	clk_disable_unprepare(clk);
put:
	clk_put(clk);
	return ret;
}

static int __init scp_check_preload(struct platform_device *pdev)
{
	struct device_node *np;
	struct reserved_mem *fw, *shared;
	struct resource res;
	void __iomem *image;
	bool loader, rtos;
	int ret;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return 0;

	np = of_find_compatible_node(NULL, NULL, "mediatek,SCP-reserved");
	if (!np)
		return -ENODEV;
	fw = of_reserved_mem_lookup(np);
	ret = of_address_to_resource(np, 0, &res);
	if (!of_property_read_bool(np, "no-map") || !of_device_is_available(np))
		ret = -EINVAL;
	of_node_put(np);
	if (ret || !fw || fw->base != res.start || fw->size != resource_size(&res) ||
	    fw->size != 6 * SZ_1M || !IS_ALIGNED(fw->base, SZ_1M))
		return -EINVAL;

	np = of_find_compatible_node(NULL, NULL, "mediatek,reserve-memory-scp_share");
	if (!np)
		return -ENODEV;
	if (!of_property_read_bool(np, "no-map") || !of_device_is_available(np)) {
		of_node_put(np);
		return -EINVAL;
	}
	shared = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!shared || shared->size != 3 * SZ_1M || !IS_ALIGNED(shared->base, SZ_16M) ||
	    shared->base < 0x40000000 || shared->base > 0x90000000 - shared->size ||
	    (shared->base <= res.end && shared->base + shared->size > res.start))
		return -EINVAL;

	image = ioremap_wc(fw->base, 0x800 + 0x84410);
	if (!image)
		return -ENOMEM;
	loader = scp_image_matches(image, 0x438,
			"f975f95addbe5aabab87874fbd1718dd470848e68445481c188345937b457d42", NULL);
	/* The 2021 and 2024 F21 RTOS images differ only in the build timestamp. */
	rtos = scp_image_matches(image + 0x800, 0x84410,
			"8ab9d251aeadc89577cfc5e5f1b4d589f1080ecb4e60f0883fe13105d581a93f",
			"59c650844dab8e07415f7ad33ab74bf30979700a21ef675d557ec5a8c6dfcc04");
	if (loader && rtos && res.end <= U32_MAX)
		ret = scp_check_tcm(pdev, image, fw->base, shared->base);
	else
		ret = -ENODATA;
	iounmap(image);

	pr_info("MT6761 SCP: separate shared memory, LK loader match=%d firmware match=%d\n",
		loader, rtos);
	return ret;
}

static const struct of_device_id cm4_match[] = {
	{ .compatible = "mediatek,scp" },
	{}
};

static void cm4_remove(struct platform_device *pdev)
{
	struct cm4 *scp = platform_get_drvdata(pdev);

	if (!scp)
		return;
	/* Stop producers before managed IIO devices are torn down. */
	disable_irq(scp->irq);
	cm4_abort(scp);
	cancel_delayed_work_sync(&scp->configure);
	cancel_work_sync(&scp->drain);
	cancel_work_sync(&scp->release_packet);
	cancel_work_sync(&scp->calibrated);
}

static struct platform_driver cm4_driver = {
	.remove = cm4_remove,
	.driver = {
		.name = "mt6761-cm4",
		.of_match_table = cm4_match,
		.suppress_bind_attrs = true,
	},
};

static int __init mt6761_scp_handoff(void)
{
	int ret;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return 0;
	ret = platform_driver_probe(&cm4_driver, scp_check_preload);
	if (ret)
		pr_warn("MT6761 SCP: startup unavailable (%d)\n", ret);
	return ret;
}
late_initcall(mt6761_scp_handoff);
