// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 BTIF carries H4 on the Bluetooth channel of the shared STP link. */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/tty.h>
#include <linux/unaligned.h>
#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "hci_uart.h"
#include "../soc/mediatek/mt6761-connectivity/mt6761-bt.h"

/* Bound buffering while the seven STP sequence slots await acknowledgement. */
#define MT6761_QUEUE_LIMIT 128

struct mt6761_hci {
	struct hci_uart uart;
	struct sk_buff *partial;
	struct sk_buff_head queue;
	struct work_struct tx;
	bool tx_pending; /* Protected by queue.lock */
	unsigned int sniff_handle; /* handle + 1 while awaiting a response */
	const struct mt6761_bt_port *port;
	enum {
		MT6761_CLOSED,
		MT6761_OPENING,
		MT6761_RUNNING,
		MT6761_FLUSHING,
		MT6761_FAULTED,
	} state;
};

/*
 * F21 returns Command Status instead of Command Complete when it rejects
 * Sniff Subrating during streaming. Preserve its error and command credits.
 * H4 has already stripped the packet type and allocated a full event skb.
 */
static void mt6761_sniff_response(struct mt6761_hci *bt, struct sk_buff *skb)
{
	struct hci_event_hdr *hdr = hci_event_hdr(skb);
	struct hci_ev_cmd_status *cs;
	struct hci_ev_cmd_complete *cc;
	unsigned int pending;
	u8 credits;

	if (skb->len < sizeof(*hdr) || hdr->plen != skb->len - sizeof(*hdr))
		return;
	if (hdr->evt == HCI_EV_CMD_COMPLETE && hdr->plen >= sizeof(*cc)) {
		cc = (void *)(hdr + 1);
		if (le16_to_cpu(cc->opcode) == HCI_OP_SNIFF_SUBRATE)
			WRITE_ONCE(bt->sniff_handle, 0);
		return;
	}
	if (hdr->evt != HCI_EV_CMD_STATUS || hdr->plen != sizeof(*cs))
		return;
	cs = (void *)(hdr + 1);
	if (le16_to_cpu(cs->opcode) != HCI_OP_SNIFF_SUBRATE)
		return;
	pending = xchg(&bt->sniff_handle, 0);
	if (!pending || cs->status != HCI_ERROR_COMMAND_DISALLOWED || skb_tailroom(skb) < 2)
		return;

	credits = cs->ncmd;
	skb_put(skb, 2);
	hdr->evt = HCI_EV_CMD_COMPLETE;
	hdr->plen = sizeof(*cc) + 3;
	cc = (void *)(hdr + 1);
	cc->ncmd = credits;
	cc->opcode = cpu_to_le16(HCI_OP_SNIFF_SUBRATE);
	skb->data[5] = HCI_ERROR_COMMAND_DISALLOWED;
	put_unaligned_le16(pending - 1, skb->data + 6);
}

static int mt6761_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct hci_event_hdr *hdr = hci_event_hdr(skb);
	struct hci_ev_cmd_complete *cc;
	struct hci_rp_read_local_commands *rp;

	mt6761_sniff_response(hci_get_drvdata(hdev), skb);

	/*
	 * F21 reports both reads in its supported command bitmap but returns
	 * Unknown HCI Command for each. Correct the bitmap before delivery to
	 * either the kernel or a user channel. Leave command replies intact.
	 */
	if (skb->len == sizeof(*hdr) + sizeof(*cc) + sizeof(*rp) &&
	    hdr->evt == HCI_EV_CMD_COMPLETE &&
	    hdr->plen == sizeof(*cc) + sizeof(*rp)) {
		cc = (void *)(hdr + 1);
		rp = (void *)(cc + 1);
		if (le16_to_cpu(cc->opcode) == HCI_OP_READ_LOCAL_COMMANDS && !rp->status) {
			rp->commands[18] &= ~BIT(2); /* Read Default Erroneous Data Reporting */
			rp->commands[31] &= ~BIT(7); /* Read Synchronization Train Parameters */
		}
	}

	return hci_recv_frame(hdev, skb);
}

static const struct h4_recv_pkt mt6761_packets[] = {
	{ H4_RECV_ACL, .recv = hci_recv_frame },
	{ H4_RECV_SCO, .recv = hci_recv_frame },
	{ H4_RECV_EVENT, .recv = mt6761_event },
	{ H4_RECV_ISO, .recv = hci_recv_frame },
};

static void mt6761_receive(void *context, const u8 *data, unsigned int len)
{
	struct mt6761_hci *bt = context;
	struct hci_dev *hdev = bt->uart.hdev;

	bt->partial = h4_recv_buf(&bt->uart, bt->partial, data, len,
				  mt6761_packets, ARRAY_SIZE(mt6761_packets));
	if (IS_ERR(bt->partial)) {
		bt->partial = NULL;
		hdev->stat.err_rx++;
	} else {
		hdev->stat.byte_rx += len;
	}
}

static void mt6761_fault(void *context)
{
	struct mt6761_hci *bt = context;
	unsigned long flags;
	bool notify;

	spin_lock_irqsave(&bt->queue.lock, flags);
	notify = bt->state == MT6761_RUNNING || bt->state == MT6761_FLUSHING;
	if (notify || bt->state == MT6761_OPENING)
		WRITE_ONCE(bt->state, MT6761_FAULTED);
	spin_unlock_irqrestore(&bt->queue.lock, flags);
	if (notify)
		hci_reset_dev(bt->uart.hdev);
}

static void mt6761_writable(void *context)
{
	struct mt6761_hci *bt = context;
	unsigned long flags;

	spin_lock_irqsave(&bt->queue.lock, flags);
	if (bt->state == MT6761_RUNNING && bt->tx_pending)
		schedule_work(&bt->tx);
	spin_unlock_irqrestore(&bt->queue.lock, flags);
}

/*
 * A shared STP ACK may belong to another client. Only wake an active
 * transfer or retry. A new enqueue always schedules its own work.
 * Keep tx_pending set from dequeue through any -EAGAIN requeue, since
 * the only ACK freeing a slot can arrive while the skb is off the list.
 */
static struct sk_buff *mt6761_dequeue(struct mt6761_hci *bt)
{
	struct sk_buff *skb;

	guard(spinlock_irqsave)(&bt->queue.lock);
	skb = __skb_dequeue(&bt->queue);
	bt->tx_pending = !!skb;
	return skb;
}

static void mt6761_tx(struct work_struct *work)
{
	struct mt6761_hci *bt = container_of(work, struct mt6761_hci, tx);
	struct hci_dev *hdev = bt->uart.hdev;
	struct sk_buff *skb;
	int ret;

	while (READ_ONCE(bt->state) == MT6761_RUNNING && (skb = mt6761_dequeue(bt))) {
		bool sniff = skb->len == 4 + sizeof(struct hci_cp_sniff_subrate) &&
			     skb->data[0] == HCI_COMMAND_PKT &&
			     get_unaligned_le16(skb->data + 1) == HCI_OP_SNIFF_SUBRATE &&
			     skb->data[3] == sizeof(struct hci_cp_sniff_subrate);

		/* RX can run before send returns. HCI serializes commands. */
		if (sniff)
			WRITE_ONCE(bt->sniff_handle, get_unaligned_le16(skb->data + 4) + 1);
		ret = bt->port->send(bt->port->owner, skb->data, skb->len);
		if (sniff && ret != skb->len)
			WRITE_ONCE(bt->sniff_handle, 0);
		if (ret == -EAGAIN) {
			/* No sequence number assigned. The next ACK wakes the queue. */
			skb_queue_head(&bt->queue, skb);
			return;
		}
		if (ret != skb->len) {
			hdev->stat.err_tx++;
			kfree_skb(skb);
			mt6761_fault(bt);
			return;
		}
		hdev->stat.byte_tx += ret;
		switch (hci_skb_pkt_type(skb)) {
		case HCI_COMMAND_PKT:
			hdev->stat.cmd_tx++;
			break;
		case HCI_ACLDATA_PKT:
			hdev->stat.acl_tx++;
			break;
		case HCI_SCODATA_PKT:
			hdev->stat.sco_tx++;
			break;
		}
		consume_skb(skb);
	}
}

static int mt6761_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct mt6761_hci *bt = hci_get_drvdata(hdev);
	unsigned long flags;
	int ret = 0;

	if (skb_linearize(skb) || skb_cow_head(skb, 1))
		return -ENOMEM;
	spin_lock_irqsave(&bt->queue.lock, flags);
	if (bt->state != MT6761_RUNNING)
		ret = -ENETDOWN;
	else if (bt->queue.qlen >= MT6761_QUEUE_LIMIT)
		ret = -ENOBUFS;
	else {
		*(u8 *)skb_push(skb, 1) = hci_skb_pkt_type(skb);
		__skb_queue_tail(&bt->queue, skb);
		schedule_work(&bt->tx);
	}
	spin_unlock_irqrestore(&bt->queue.lock, flags);
	return ret;
}

static int mt6761_open(struct hci_dev *hdev)
{
	struct mt6761_hci *bt = hci_get_drvdata(hdev);
	const struct mt6761_bt_client client = {
		.context = bt,
		.receive = mt6761_receive,
		.writable = mt6761_writable,
		.fault = mt6761_fault,
	};
	bool unwind;
	int ret;

	/* The transport may report a fault as soon as it attaches the client. */
	spin_lock_irq(&bt->queue.lock);
	WRITE_ONCE(bt->state, MT6761_OPENING);
	spin_unlock_irq(&bt->queue.lock);
	ret = bt->port->open(bt->port->owner, &client);
	spin_lock_irq(&bt->queue.lock);
	unwind = !ret && bt->state == MT6761_FAULTED;
	WRITE_ONCE(bt->state, ret || unwind ? MT6761_CLOSED : MT6761_RUNNING);
	spin_unlock_irq(&bt->queue.lock);
	if (unwind) {
		ret = bt->port->close(bt->port->owner);
		kfree_skb(bt->partial);
		bt->partial = NULL;
		return ret ? ret : -EIO;
	}
	return ret;
}

static int mt6761_flush(struct hci_dev *hdev)
{
	struct mt6761_hci *bt = hci_get_drvdata(hdev);

	spin_lock_irq(&bt->queue.lock);
	if (bt->state == MT6761_RUNNING)
		WRITE_ONCE(bt->state, MT6761_FLUSHING);
	spin_unlock_irq(&bt->queue.lock);
	cancel_work_sync(&bt->tx);
	skb_queue_purge(&bt->queue);
	spin_lock_irq(&bt->queue.lock);
	bt->tx_pending = false;
	if (bt->state == MT6761_FLUSHING)
		WRITE_ONCE(bt->state, MT6761_RUNNING);
	spin_unlock_irq(&bt->queue.lock);
	return 0;
}

static int mt6761_close(struct hci_dev *hdev)
{
	struct mt6761_hci *bt = hci_get_drvdata(hdev);
	int ret;

	spin_lock_irq(&bt->queue.lock);
	WRITE_ONCE(bt->state, MT6761_CLOSED);
	spin_unlock_irq(&bt->queue.lock);
	mt6761_flush(hdev);
	ret = bt->port->close(bt->port->owner);
	WRITE_ONCE(bt->sniff_handle, 0);
	kfree_skb(bt->partial);
	bt->partial = NULL;
	return ret;
}

static int mt6761_probe(struct platform_device *pdev)
{
	struct mt6761_hci *bt;
	struct hci_dev *hdev;
	int ret;

	if (!dev_get_platdata(&pdev->dev))
		return -ENODEV;
	hdev = hci_alloc_dev_priv(sizeof(*bt));
	if (!hdev)
		return -ENOMEM;
	bt = hci_get_priv(hdev);
	bt->port = dev_get_platdata(&pdev->dev);
	bt->uart.hdev = hdev;
	skb_queue_head_init(&bt->queue);
	INIT_WORK(&bt->tx, mt6761_tx);
	hdev->bus = HCI_UART;
	hdev->open = mt6761_open;
	hdev->close = mt6761_close;
	hdev->flush = mt6761_flush;
	hdev->send = mt6761_send;
	SET_HCIDEV_DEV(hdev, &pdev->dev);
	hci_set_drvdata(hdev, bt);
	/* F21 firmware advertises the feature but rejects opcode 0x0c77. */
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_READ_SYNC_TRAIN_PARAMS);
	ret = hci_register_dev(hdev);
	if (ret < 0) {
		hci_free_dev(hdev);
		return ret;
	}
	platform_set_drvdata(pdev, hdev);
	return 0;
}

static void mt6761_remove(struct platform_device *pdev)
{
	struct hci_dev *hdev = platform_get_drvdata(pdev);

	hci_unregister_dev(hdev);
	hci_free_dev(hdev);
}

static struct platform_driver mt6761_driver = {
	.probe = mt6761_probe,
	.remove = mt6761_remove,
	.driver.name = "btmt6761",
};
module_platform_driver(mt6761_driver);

MODULE_ALIAS("platform:btmt6761");
MODULE_DESCRIPTION("MediaTek MT6761 STP Bluetooth");
MODULE_LICENSE("GPL");
