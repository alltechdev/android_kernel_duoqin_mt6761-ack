// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 MediaTek Inc.
 * Adapted from F21 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/connectivity/wmt/common_main/{core/stp_core.c,
 * core/include/stp_core.h,linux/stp_btif.c}.
 */
#ifdef __KERNEL__
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/kfifo.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#endif

#include "mt6761-btif-platform.h"
#include "mt6761-stp-transport.h"

#define STP_TIMEOUT_MS		180
#define STP_RETRY_LIMIT		10
#define STP_BUSY_EXTENSIONS	3
#define STP_SHORT_RETRIES	10
#define STP_SHORT_WAIT_MS	5

struct stp_slot {
	u16 len;
	u8 frame[MT6761_STP_TX_MAX];
};

struct mt6761_stp_transport {
	struct mt6761_btif_port *port;
	struct mt6761_stp_client client;
	struct mutex lifecycle;
	struct mutex parser;
	struct mutex lock;
	struct mt6761_stp codec;
	struct stp_slot slots[8];
	struct delayed_work retry;
	struct work_struct receive;
	DECLARE_KFIFO(rx, u8, 16384);
	atomic_t error;
	unsigned long deadline;
	unsigned int retries;
	unsigned int extensions;
	bool claimed;
	bool running;
	bool notify;
};

static bool stp_pending(struct mt6761_stp_transport *link)
{
	return ((link->codec.tx_acked + 1) & 7) != link->codec.tx_next;
}

static void stp_timer(struct mt6761_stp_transport *link)
{
	unsigned long delay = msecs_to_jiffies(STP_TIMEOUT_MS);

	if (!stp_pending(link)) {
		cancel_delayed_work(&link->retry);
		return;
	}
	link->deadline = jiffies + delay;
	mod_delayed_work(system_wq, &link->retry, delay);
}

static void stp_fault(void *ctx, int error)
{
	struct mt6761_stp_transport *link = ctx;

	/* Reserve -EAGAIN from transport_send for an unassigned sequence.
	 * A latched BTIF fault can arrive after a prefix reached the wire.
	 */
	if (error == -EAGAIN)
		error = -EIO;
	if (!atomic_cmpxchg(&link->error, 0, error))
		schedule_work(&link->receive);
}

/* Hold lock for the entire frame, including all accepted prefixes. The
 * BTIF IRQ threads can continue draining the PIO or DMA queues meanwhile.
 */
static int stp_write(struct mt6761_stp_transport *link, const u8 *data, unsigned int len)
{
	unsigned int attempt;
	int ret;

	for (attempt = 0; attempt <= STP_SHORT_RETRIES; attempt++) {
		if (atomic_read(&link->error))
			return atomic_read(&link->error);
		ret = mt6761_btif_write_data(link->port, data, len);
		if (ret == -EAGAIN)
			ret = 0;
		if (ret < 0 || (unsigned int)ret > len) {
			ret = ret < 0 ? ret : -EIO;
			goto fault;
		}
		data += ret;
		len -= ret;
		if (!len)
			return 0;
		if (attempt < STP_SHORT_RETRIES)
			usleep_range(STP_SHORT_WAIT_MS * 1000, STP_SHORT_WAIT_MS * 1000 + 500);
	}
	ret = -ETIMEDOUT;
fault:
	/* A partially written header cannot be followed by an unrelated frame. */
	stp_fault(link, ret);
	return ret;
}

static void stp_retry(struct work_struct *work)
{
	struct mt6761_stp_transport *link =
		container_of(to_delayed_work(work), struct mt6761_stp_transport, retry);
	static const u8 resync[] = { 0x7f, 0x7f, 0x7f, 0x7f };
	bool busy;
	u8 seq;

	mutex_lock(&link->lock);
	if (!link->running || atomic_read(&link->error) || !stp_pending(link))
		goto out;
	/* A newer send or ACK may have moved the deadline while we waited. */
	if (time_before(jiffies, link->deadline))
		goto out;
	/* Sample before retransmission, which itself makes the port busy. */
	busy = link->retries == STP_RETRY_LIMIT &&
	       (!kfifo_is_empty(&link->rx) || !mt6761_btif_port_idle(link->port));
	if (stp_write(link, resync, sizeof(resync)))
		goto out;

	for (seq = (link->codec.tx_acked + 1) & 7; seq != link->codec.tx_next;
	     seq = (seq + 1) & 7) {
		struct stp_slot *slot = &link->slots[seq];
		u8 *frame = slot->frame;

		/* BSP stp_update_tx_queue refreshes only the ACK and checksum. */
		frame[0] = (frame[0] & 0xf8) | link->codec.rx_acked;
		frame[3] = frame[0] + frame[1] + frame[2];
		if (stp_write(link, frame, slot->len))
			goto out;
	}

	if (++link->retries > STP_RETRY_LIMIT) {
		if (link->extensions >= STP_BUSY_EXTENSIONS || !busy) {
			stp_fault(link, -ETIMEDOUT);
			goto out;
		}
		link->extensions++;
		link->retries = 0;
	}
	stp_timer(link);
out:
	mutex_unlock(&link->lock);
}

int mt6761_stp_transport_send(struct mt6761_stp_transport *link, u8 channel,
			      const u8 *data, unsigned int len)
{
	struct stp_slot *slot;
	int ret;

	mutex_lock(&link->lock);
	ret = atomic_read(&link->error);
	if (!link->running || ret) {
		ret = ret ?: -ESHUTDOWN;
		goto out;
	}
	slot = &link->slots[link->codec.tx_next];
	ret = mt6761_stp_encode(&link->codec, channel, data, len, slot->frame, sizeof(slot->frame));
	if (ret < 0)
		goto out;
	slot->len = ret;
	ret = stp_write(link, slot->frame, slot->len);
	if (!ret) {
		if (link->codec.full)
			stp_timer(link);
		ret = len;
	}
out:
	mutex_unlock(&link->lock);
	return ret;
}

static void stp_reply(void *ctx, const u8 ack[MT6761_STP_ACK_SIZE])
{
	struct mt6761_stp_transport *link = ctx;

	if (link->running)
		stp_write(link, ack, MT6761_STP_ACK_SIZE);
}

static void stp_retire(void *ctx, unsigned int count)
{
	struct mt6761_stp_transport *link = ctx;

	if (!link->running || !count)
		return;
	link->retries = 0;
	link->extensions = 0;
	link->notify = true;
	stp_timer(link);
}

static void stp_packet(void *ctx, u8 channel, const u8 *data, unsigned int len)
{
	struct mt6761_stp_transport *link = ctx;

	if (!link->running || atomic_read(&link->error))
		return;
	/* The parser mutex keeps the frame intact across a reentrant TX. */
	mutex_unlock(&link->lock);
	link->client.packet(link->client.context, channel, data, len);
	mutex_lock(&link->lock);
}

static const struct mt6761_stp_ops transport_ops = {
	.packet = stp_packet,
	.reply = stp_reply,
	.retire = stp_retire,
};

static void stp_receive(void *ctx, const u8 *data, unsigned int len)
{
	struct mt6761_stp_transport *link = ctx;

	/* One BTIF RX producer and one worker consumer. Never block the IRQ
	 * thread on a sender waiting for the very same FIFO to drain.
	 */
	if (kfifo_in(&link->rx, data, len) != len)
		stp_fault(link, -ENOBUFS);
	schedule_work(&link->receive);
}

static void stp_drain(struct work_struct *work)
{
	struct mt6761_stp_transport *link =
		container_of(work, struct mt6761_stp_transport, receive);
	u8 bytes[512];
	unsigned int batches = 0;
	unsigned int len;
	int ret;

	mutex_lock(&link->parser);
	mutex_lock(&link->lock);
	while (link->running) {
		ret = atomic_read(&link->error);
		if (ret) {
			link->running = false;
			cancel_delayed_work(&link->retry);
			mutex_unlock(&link->lock);
			link->client.fault(link->client.context, ret);
			goto done;
		}
		if (++batches > 32) {
			if (!kfifo_is_empty(&link->rx))
				schedule_work(&link->receive);
			break;
		}
		len = kfifo_out(&link->rx, bytes, sizeof(bytes));
		if (!len)
			break;
		ret = mt6761_stp_receive(&link->codec, bytes, len, &transport_ops, link);
		if (ret)
			pr_warn_ratelimited("mt6761-stp: discarded corrupt input (%d)\n", ret);
		if (link->notify && link->running && !atomic_read(&link->error)) {
			link->notify = false;
			mutex_unlock(&link->lock);
			link->client.writable(link->client.context);
			mutex_lock(&link->lock);
		}
	}
	mutex_unlock(&link->lock);
done:
	mutex_unlock(&link->parser);
}

struct mt6761_stp_transport *
mt6761_stp_transport_create(struct mt6761_btif_port *port, const struct mt6761_stp_client *client)
{
	struct mt6761_stp_transport *link;

	if (IS_ERR_OR_NULL(port) || !client || !client->packet || !client->writable || !client->fault)
		return ERR_PTR(-EINVAL);
	link = kvzalloc(sizeof(*link), GFP_KERNEL);
	if (!link)
		return ERR_PTR(-ENOMEM);
	link->client = *client;
	link->port = port;
	mutex_init(&link->lifecycle);
	mutex_init(&link->parser);
	mutex_init(&link->lock);
	INIT_KFIFO(link->rx);
	INIT_WORK(&link->receive, stp_drain);
	INIT_DELAYED_WORK(&link->retry, stp_retry);
	return link;
}

int mt6761_stp_transport_open(struct mt6761_stp_transport *link, struct device *consys,
			      bool use_dma)
{
	struct mt6761_btif_client client = {
		.context = link,
		.receive = stp_receive,
		.fault = stp_fault,
	};
	int ret;

	mutex_lock(&link->lifecycle);
	mutex_lock(&link->lock);
	if (link->claimed) {
		ret = -EBUSY;
		goto out;
	}
	mt6761_stp_reset(&link->codec, false);
	kfifo_reset(&link->rx);
	atomic_set(&link->error, 0);
	link->notify = false;
	link->retries = 0;
	link->extensions = 0;
	ret = mt6761_btif_open(link->port, consys, &client, use_dma);
	link->claimed = !ret || ret == -ETIMEDOUT;
	link->running = !ret;
out:
	mutex_unlock(&link->lock);
	mutex_unlock(&link->lifecycle);
	return ret;
}

int mt6761_stp_transport_full(struct mt6761_stp_transport *link)
{
	int ret = 0;

	mutex_lock(&link->parser);
	mutex_lock(&link->lock);
	if (!link->running || atomic_read(&link->error))
		ret = -ESHUTDOWN;
	else if (link->codec.full)
		ret = -EALREADY;
	else if (link->codec.have || !kfifo_is_empty(&link->rx))
		ret = -EBUSY;
	else {
		/* WMT_SET_STP_EVT has been accepted by the WMT owner. */
		mt6761_stp_reset(&link->codec, true);
		usleep_range(10000, 11000);
	}
	mutex_unlock(&link->lock);
	mutex_unlock(&link->parser);
	return ret;
}

bool mt6761_stp_transport_idle(struct mt6761_stp_transport *link)
{
	bool idle;

	mutex_lock(&link->lock);
	idle = link->running && !atomic_read(&link->error) && !stp_pending(link) &&
	       !link->codec.have && kfifo_is_empty(&link->rx) && mt6761_btif_port_idle(link->port);
	mutex_unlock(&link->lock);
	return idle;
}

int mt6761_stp_transport_close(struct mt6761_stp_transport *link)
{
	int ret = 0;

	mutex_lock(&link->lifecycle);
	mutex_lock(&link->lock);
	link->running = false;
	mutex_unlock(&link->lock);
	if (link->claimed) {
		ret = mt6761_btif_close(link->port);
		if (!ret)
			link->claimed = false;
	}
	cancel_delayed_work_sync(&link->retry);
	cancel_work_sync(&link->receive);
	mutex_unlock(&link->lifecycle);
	return ret;
}

int mt6761_stp_transport_destroy(struct mt6761_stp_transport *link)
{
	int ret = mt6761_stp_transport_close(link);

	if (!ret)
		kvfree(link);
	return ret;
}
