// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 has one MD1 and one shared CONSYS. Neither RX path may wait for
 * the other controller, especially while a WMT command awaits its reply.
 */
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>

#include "mt6761-idc.h"

struct idc_port {
	struct device *dev;
	enum mt6761_idc_side side;
	struct mutex *controller;
	struct sk_buff_head queue;
	struct work_struct work;
	void *data;
	int (*send)(void *data, u8 *buf, unsigned int len);
	bool ready;
};

static DEFINE_MUTEX(idc_lock);
static struct idc_port *ports[2];
static unsigned int generation;

static void idc_work(struct work_struct *work)
{
	struct idc_port *port = container_of(work, struct idc_port, work);
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&port->queue))) {
		int ret = -ESHUTDOWN;

		mutex_lock(port->controller);
		mutex_lock(&idc_lock);
		if (port->ready && skb->mark == generation)
			ret = 0;
		mutex_unlock(&idc_lock);
		if (!ret)
			ret = port->send(port->data, skb->data, skb->len);
		mutex_unlock(port->controller);
		if (ret)
			dev_warn_ratelimited(port->dev, "IDC delivery failed: %d\n", ret);
		else
			dev_info_ratelimited(port->dev, "IDC delivered %u bytes\n", skb->len);
		kfree_skb(skb);
	}
}

static void idc_remove(void *data)
{
	struct idc_port *port = data;

	mutex_lock(&idc_lock);
	ports[port->side] = NULL;
	port->ready = false;
	generation++;
	mutex_unlock(&idc_lock);
	cancel_work_sync(&port->work);
	skb_queue_purge(&port->queue);
}

int mt6761_idc_register(struct device *dev, enum mt6761_idc_side side,
			struct mutex *controller, void *data,
			int (*send)(void *data, u8 *buf, unsigned int len))
{
	struct idc_port *port;

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;
	port->dev = dev;
	port->side = side;
	port->data = data;
	port->send = send;
	port->controller = controller;
	skb_queue_head_init(&port->queue);
	INIT_WORK(&port->work, idc_work);
	mutex_lock(&idc_lock);
	if (ports[side]) {
		mutex_unlock(&idc_lock);
		return -EBUSY;
	}
	ports[side] = port;
	mutex_unlock(&idc_lock);
	return devm_add_action_or_reset(dev, idc_remove, port);
}

void mt6761_idc_ready(enum mt6761_idc_side side, void *data, bool ready)
{
	struct idc_port *port;

	mutex_lock(&idc_lock);
	port = ports[side];
	if (port && port->data == data && port->ready != ready) {
		port->ready = ready;
		generation++;
	}
	mutex_unlock(&idc_lock);
}

int mt6761_idc_receive(enum mt6761_idc_side from, void *data, const u8 *buf, size_t len)
{
	unsigned int size = from == MT6761_IDC_MD ? MT6761_IDC_WMT_MAX : MT6761_IDC_MD_MAX;
	struct idc_port *src, *dst;
	struct sk_buff *skb;
	int ret;

	mutex_lock(&idc_lock);
	src = ports[from];
	dst = ports[from == MT6761_IDC_MD ? MT6761_IDC_WMT : MT6761_IDC_MD];
	if (!src || src->data != data || !src->ready || !dst || !dst->ready) {
		ret = -ENETDOWN;
		goto out;
	}
	if (skb_queue_len(&dst->queue) >= 32) {
		ret = -ENOSPC;
		goto out;
	}
	skb = alloc_skb(size, GFP_KERNEL);
	if (!skb) {
		ret = -ENOMEM;
		goto out;
	}
	ret = from == MT6761_IDC_MD ? mt6761_idc_command(buf, len, skb->data, size) :
				      mt6761_idc_message(buf, len, skb->data, size);
	if (ret < 0) {
		kfree_skb(skb);
		goto out;
	}
	skb_put(skb, ret);
	skb->mark = generation;
	skb_queue_tail(&dst->queue, skb);
	schedule_work(&dst->work);
	ret = 0;
out:
	mutex_unlock(&idc_lock);
	return ret;
}
