// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * MD6293 userspace ABI adapted from F21 Pro 4.19
 * 032680ae0e12609682d8338738559392d79cbb1b, drivers/misc/mediatek/eccci/
 * port/{port_char,port_rpc,port_proxy,port_smem}.c, inc/ccci_core.h
 * and fsm/{ccci_fsm,ccci_fsm_ioctl}.c.
 */
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/time.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>

#include "mt6761-idc.h"
#include "mt6761-md1-controller.h"
#include "mt6761-md1-ports.h"
#include "mt6761-md1-status.h"

struct md1_status_node {
	struct miscdevice misc;
	struct mt6761_md1_ports *ports;
};

struct md1_port {
	struct miscdevice misc;
	struct mt6761_md1_ports *ports;
	const struct mt6761_md1_route *route;
	struct sk_buff_head rx;
	struct mutex reader;
	wait_queue_head_t wait;
	atomic_t opened;
	u16 seq;
	bool header;
};

struct mt6761_md1_ports {
	struct kref refs;
	struct rw_semaphore access;
	struct mt6761_md1_controller *ctrl;
	struct device *dev;
	struct md1_port port[MD1_PORT_COUNT];
	struct md1_port monitor;
	struct md1_port raw_audio;
	u32 audio_phys;
	bool audio_registered;
	struct mutex config_lock;
	u32 user_boot_mode;
	u32 sim_type;
	u16 system_seq;
	u16 ipc_seq;
	bool ipc_ready;
	int ipc_timezone;
	u32 sim_setting[3];
	struct md1_status_node status[2];
	struct list_head subscribers;
	spinlock_t events_lock;
	wait_queue_head_t events_wait;
	struct md1_event last;
	unsigned int status_registered;
	u32 holds;
	int (*control)(void *data, bool start);
	bool monitor_registered;
	unsigned int registered;
	atomic_t generation;
	bool dead;
};

static void md1_free(struct kref *ref)
{
	struct mt6761_md1_ports *p = container_of(ref, struct mt6761_md1_ports, refs);
	int i;

	for (i = 0; i < MD1_PORT_COUNT; i++)
		skb_queue_purge(&p->port[i].rx);
	skb_queue_purge(&p->monitor.rx);
	kfree(p);
}

static void md1_put(void *data)
{
	struct mt6761_md1_ports *p = data;

	kref_put(&p->refs, md1_free);
}

/* F21 4.19 ccci_util/ccci_util_broadcast.c. Both nodes see MD1 on this
 * single-modem board. Open file descriptions own their queue and reset vote.
 */
struct md1_subscriber {
	struct mt6761_md1_ports *ports;
	struct list_head node;
	struct md1_events queue;
	char comm[TASK_COMM_LEN];
	bool hold;
};

static void md1_broadcast(struct mt6761_md1_ports *p, int type, const char *reason)
{
	struct md1_event ev = { .type = type };
	struct md1_subscriber *sub;
	struct timespec64 ts;

	spin_lock(&p->events_lock);
	ktime_get_real_ts64(&ts);
	ev.sec = ts.tv_sec;
	ev.usec = ts.tv_nsec / NSEC_PER_USEC;
	strscpy(ev.reason, reason ?: "----", sizeof(ev.reason));
	if (type >= MD1_EVENT_HS1)
		p->last = ev;
	list_for_each_entry(sub, &p->subscribers, node)
		md1_event_push(&sub->queue, &ev);
	spin_unlock(&p->events_lock);
	wake_up_interruptible(&p->events_wait);
}

void mt6761_md1_ports_status(struct mt6761_md1_ports *p, int type)
{
	mt6761_idc_ready(MT6761_IDC_MD, p, type == MD1_EVENT_READY);
	WRITE_ONCE(p->ipc_ready, type == MD1_EVENT_READY);
	wake_up_interruptible_all(&p->events_wait);
	md1_broadcast(p, type, NULL);
}

static int md1_status_open(struct inode *inode, struct file *file)
{
	struct md1_status_node *node = container_of(file->private_data, struct md1_status_node, misc);
	struct mt6761_md1_ports *p = node->ports;
	struct md1_subscriber *sub;

	if (!smp_load_acquire(&p->monitor_registered) || READ_ONCE(p->dead))
		return -ENODEV;
	sub = kzalloc(sizeof(*sub), GFP_KERNEL);
	if (!sub)
		return -ENOMEM;
	kref_get(&p->refs);
	sub->ports = p;
	get_task_comm(sub->comm, current);
	spin_lock(&p->events_lock);
	if (p->last.type)
		md1_event_push(&sub->queue, &p->last);
	list_add_tail(&sub->node, &p->subscribers);
	spin_unlock(&p->events_lock);
	file->private_data = sub;
	return nonseekable_open(inode, file);
}

static int md1_status_release(struct inode *inode, struct file *file)
{
	struct md1_subscriber *sub = file->private_data;
	struct mt6761_md1_ports *p = sub->ports;

	spin_lock(&p->events_lock);
	list_del(&sub->node);
	if (sub->hold)
		p->holds--;
	spin_unlock(&p->events_lock);
	kfree(sub);
	md1_put(p);
	return 0;
}

static bool md1_status_pending(struct md1_subscriber *sub)
{
	struct mt6761_md1_ports *p = sub->ports;
	bool pending;

	spin_lock(&p->events_lock);
	pending = sub->queue.count != 0;
	spin_unlock(&p->events_lock);
	return pending;
}

static ssize_t md1_status_read(struct file *file, char __user *buf, size_t size, loff_t *pos)
{
	struct md1_subscriber *sub = file->private_data;
	struct mt6761_md1_ports *p = sub->ports;
	struct md1_compat_event compat;
	struct md1_event ev;
	bool found;
	int ret;

	for (;;) {
		if (READ_ONCE(p->dead))
			return -ENODEV;
		spin_lock(&p->events_lock);
		found = md1_event_pop(&sub->queue, &ev);
		spin_unlock(&p->events_lock);
		if (found)
			break;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(p->events_wait, READ_ONCE(p->dead) ||
					       md1_status_pending(sub));
		if (ret)
			return ret;
	}
	if (!buf)
		return -EFAULT;
	if (in_compat_syscall()) {
		if (size < sizeof(compat))
			return -EINVAL;
		md1_event_compat(&compat, &ev);
		if (copy_to_user(buf, &compat, sizeof(compat)))
			return -EFAULT;
		return sizeof(compat);
	}
	if (size < sizeof(ev))
		return -EINVAL;
	if (copy_to_user(buf, &ev, sizeof(ev)))
		return -EFAULT;
	return sizeof(ev);
}

static __poll_t md1_status_poll(struct file *file, poll_table *wait)
{
	struct md1_subscriber *sub = file->private_data;

	poll_wait(file, &sub->ports->events_wait, wait);
	if (READ_ONCE(sub->ports->dead))
		return EPOLLHUP | EPOLLERR;
	return md1_status_pending(sub) ? EPOLLIN | EPOLLRDNORM : 0;
}

static long md1_status_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct md1_subscriber *sub = file->private_data, *user;
	struct mt6761_md1_ports *p = sub->ports;
	u32 count;

	if (READ_ONCE(p->dead))
		return -ENODEV;
	spin_lock(&p->events_lock);
	switch (cmd) {
	case _IO('B', 0):
		if (!sub->hold) {
			p->holds++;
			sub->hold = true;
		}
		break;
	case _IO('B', 1):
		if (sub->hold) {
			p->holds--;
			sub->hold = false;
		}
		break;
	case _IO('B', 2):
		count = p->holds;
		spin_unlock(&p->events_lock);
		return put_user(count, (u32 __user *)arg);
	case _IO('B', 3):
		list_for_each_entry(user, &p->subscribers, node)
			if (user->hold)
				pr_info_ratelimited("MD1 reset held by %s\n", user->comm);
		break;
	default:
		spin_unlock(&p->events_lock);
		return -ENOTTY;
	}
	spin_unlock(&p->events_lock);
	return 0;
}

static const struct file_operations md1_status_ops = {
	.owner = THIS_MODULE,
	.open = md1_status_open,
	.release = md1_status_release,
	.read = md1_status_read,
	.poll = md1_status_poll,
	.unlocked_ioctl = md1_status_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};


/* The monitor file and the diagnostic sysfs switch share a modem.
 * Keep sysfs ownership for the entire powered interval, including stop.
 */
enum md1_owner {
	MD1_FREE,
	MD1_FILE,
	MD1_SYSFS,
	MD1_SWITCHING,
};

static int md1_open(struct inode *inode, struct file *file)
{
	struct md1_port *port = container_of(file->private_data, struct md1_port, misc);

	if (READ_ONCE(port->ports->dead) ||
	    !smp_load_acquire(&port->ports->monitor_registered))
		return -ENODEV;
	if (atomic_cmpxchg(&port->opened, MD1_FREE, MD1_FILE))
		return -EBUSY;
	kref_get(&port->ports->refs);
	file->private_data = port;
	return nonseekable_open(inode, file);
}

static void md1_resume(struct md1_port *port)
{
	struct mt6761_md1_ports *p = port->ports;

	down_read(&p->access);
	if (!p->dead) {
		mt6761_md1_controller_resume_rx(p->ctrl, port->route->queue);
		if (port->route->exception < 7)
			mt6761_md1_controller_resume_rx(p->ctrl, port->route->exception);
	}
	up_read(&p->access);
}

static int md1_release(struct inode *inode, struct file *file)
{
	struct md1_port *port = file->private_data;

	/* Serialize the final purge with the controller's opened check and
	 * enqueue. A new opener must not inherit a packet from this session.
	 */
	down_read(&port->ports->access);
	if (!port->ports->dead)
		mutex_lock(&port->ports->ctrl->lock);
	skb_queue_purge(&port->rx);
	atomic_set_release(&port->opened, MD1_FREE);
	if (!port->ports->dead)
		mutex_unlock(&port->ports->ctrl->lock);
	up_read(&port->ports->access);
	md1_resume(port);
	md1_put(port->ports);
	return 0;
}

int mt6761_md1_ports_frame(void *data, u32 queue, const u8 *frame, u32 bytes)
{
	struct mt6761_md1_ports *p = data;
	struct md1_port *port;
	struct sk_buff *skb;
	int index;
	u8 rx;

	lockdep_assert_held(&p->ctrl->lock);
	/* MD may publish the type before the AP finishes the handshake. */
	if (md1_sim_reply(queue, frame, bytes)) {
		WRITE_ONCE(p->sim_type, get_unaligned_le32(frame + 12));
		return 0;
	}
	index = md1_route_rx(queue, frame, bytes,
			     p->ctrl->power.shmem->state == MD1_SM_EXCEPTION);
	if (index < 0)
		return index;
	port = &p->port[index];
	rx = port->route->rx;
	if (!atomic_read(&port->opened) && rx != MD1_PORT_AUDIO && rx != 10 &&
	    rx != MD1_PORT_IPC && !md1_boot_port(port->route))
		return 0;
	if (rx == MD1_PORT_IPC && skb_queue_empty(&port->rx))
		dev_info_ratelimited(p->dev, "MD1 IPC task %u src %#x msg %#x bytes %u\n",
				     port->route->task, get_unaligned_le32(frame + 16),
				     get_unaligned_le32(frame + 28), bytes);
	if (rx == MD1_PORT_IPC && port->route->task == 3) {
		int ret = mt6761_idc_receive(MT6761_IDC_MD, p, frame, bytes);

		/* Like wmt_idc_msg_from_lte_handing(), don't replay stale
		 * coexistence messages when STP was powered off at receipt.
		 */
		if (ret == -ENETDOWN)
			dev_info_ratelimited(p->dev, "IDC peer offline, skipping WMT delivery\n");
		else if (ret)
			dev_warn_ratelimited(p->dev, "IDC command rejected: %d\n", ret);
		return 0;
	}
	if (READ_ONCE(port->header)) {
		if (get_unaligned_le32(frame) == 0xffffffff)
			bytes = MD1_PORT_HDR;
	} else {
		frame += MD1_PORT_HDR;
		bytes -= MD1_PORT_HDR;
	}
	if (!bytes)
		return 0;
	if (skb_queue_len(&port->rx) >= (rx == MD1_PORT_RPC ? 16 : 32))
		return -ENOBUFS;
	skb = alloc_skb(bytes, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_put_data(skb, frame, bytes);
	if (p->ctrl->power.shmem->state == MD1_SM_WAIT_HS2 &&
	    skb_queue_empty(&port->rx))
		dev_info_ratelimited(p->ctrl->power.res->dev,
				     "MD1 boot queue %u channel %u opened %d\n",
				     queue, rx, atomic_read(&port->opened));
	skb_queue_tail(&port->rx, skb);
	wake_up_interruptible(&port->wait);
	return 0;
}

void mt6761_md1_ports_flush(void *data)
{
	struct mt6761_md1_ports *p = data;
	int i;

	mt6761_idc_ready(MT6761_IDC_MD, p, false);
	p->ipc_seq = 0;
	p->system_seq = 0;
	WRITE_ONCE(p->sim_type, MD1_SIM_UNKNOWN);
	WRITE_ONCE(p->ipc_ready, false);
	atomic_inc(&p->generation);
	for (i = 0; i < MD1_PORT_COUNT; i++) {
		struct md1_port *port = &p->port[i];

		port->seq = 0;
		skb_queue_purge(&port->rx);
		wake_up_interruptible(&port->wait);
	}
}

static ssize_t md1_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct md1_port *port = file->private_data;
	struct mt6761_md1_ports *p = port->ports;
	int generation = atomic_read(&p->generation);
	struct sk_buff *skb;
	int ret;

	if (!count)
		return 0;
	if (!port->route->rx)
		return -EOPNOTSUPP;
	if (mutex_lock_interruptible(&port->reader))
		return -ERESTARTSYS;
	for (;;) {
		ret = -EIO;
		spin_lock_bh(&port->rx.lock);
		if (READ_ONCE(p->dead) || generation != atomic_read(&p->generation)) {
			spin_unlock_bh(&port->rx.lock);
			goto out;
		}
		skb = skb_peek(&port->rx);
		if (skb)
			skb_get(skb);
		spin_unlock_bh(&port->rx.lock);
		if (skb)
			break;
		ret = -EAGAIN;
		if (file->f_flags & O_NONBLOCK)
			goto out;
		ret = wait_event_interruptible(port->wait, READ_ONCE(p->dead) ||
					       generation != atomic_read(&p->generation) ||
					       !skb_queue_empty_lockless(&port->rx));
		if (ret)
			goto out;
	}
	/* Flush can purge the queue while userspace faults in its buffer. */
	count = min_t(size_t, count, skb->len);
	ret = -EFAULT;
	if (!copy_to_user(buf, skb->data, count)) {
		ret = -EIO;
		spin_lock_bh(&port->rx.lock);
		if (generation == atomic_read(&p->generation) && skb == skb_peek(&port->rx)) {
			ret = count;
			skb_pull(skb, count);
			if (!skb->len) {
				__skb_unlink(skb, &port->rx);
				consume_skb(skb);
			}
		}
		spin_unlock_bh(&port->rx.lock);
		if (ret > 0 && !skb->len)
			md1_resume(port);
	}
	consume_skb(skb);
out:
	mutex_unlock(&port->reader);
	return ret;
}

static int md1_send_locked(struct md1_port *port, u8 *frame, u32 bytes, bool header)
{
	struct mt6761_md1_controller *c = port->ports->ctrl;
	const struct mt6761_md1_route *r = port->route;
	u16 *seq = r->rx == MD1_PORT_IPC ? &port->ports->ipc_seq : &port->seq;
	int state = c->power.shmem->state;
	u8 queue = state == MD1_SM_EXCEPTION ? r->exception : r->queue;
	int ret;

	if (!c->active || queue >= 7 || (state != MD1_SM_READY && state != MD1_SM_EXCEPTION &&
					 (state != MD1_SM_WAIT_HS2 || !md1_boot_port(r))))
		return -ESHUTDOWN;
	ret = md1_port_encode(r, frame, bytes, header, *seq, state == MD1_SM_WAIT_HS2);
	if (ret)
		return ret;
	ret = mt6761_md1_controller_tx_locked(c, queue, frame, bytes);
	if (!ret)
		(*seq)++;
	return ret;
}

static int md1_idc_send(void *data, u8 *frame, unsigned int bytes)
{
	struct mt6761_md1_ports *p = data;
	unsigned int i;

	lockdep_assert_held(&p->ctrl->lock);
	if (p->ctrl->power.shmem->state != MD1_SM_READY)
		return -ESHUTDOWN;
	for (i = 0; i < MD1_PORT_COUNT; i++)
		if (md1_routes[i].rx == MD1_PORT_IPC && md1_routes[i].task == 3)
			return md1_send_locked(&p->port[i], frame, bytes, false);
	return -ENOENT;
}

/* Kernel and userspace share one RPC TX channel and sequence counter. */
int mt6761_md1_ports_rpc_tx_locked(struct mt6761_md1_ports *p, u8 *frame, u32 bytes)
{
	lockdep_assert_held(&p->ctrl->lock);
	if (!frame || bytes < 24 || bytes > MD1_PORT_MAX)
		return -EINVAL;
	return md1_send_locked(&p->port[19], frame, bytes, true);
}

static ssize_t md1_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct md1_port *port = file->private_data;
	struct mt6761_md1_ports *p = port->ports;
	int generation = atomic_read(&p->generation);
	bool header = READ_ONCE(port->header);
	u32 offset = header ? 0 : MD1_PORT_HDR;
	int len, ret, retries = 100;
	u8 *frame;

	if (!count)
		return 0;
	len = md1_port_count(port->route, header, count);
	if (len < 0)
		return len;
	frame = kmalloc(len + offset, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;
	ret = -EFAULT;
	if (copy_from_user(frame + offset, buf, len))
		goto out;
	for (;;) {
		down_read(&p->access);
		ret = -ENODEV;
		if (!p->dead) {
			mutex_lock(&p->ctrl->lock);
			ret = generation == atomic_read(&p->generation) ?
				md1_send_locked(port, frame, len + offset, header) : -ESHUTDOWN;
			mutex_unlock(&p->ctrl->lock);
		}
		up_read(&p->access);
		if (ret != -ENOSPC && ret != -EBUSY && ret != -EAGAIN)
			break;
		ret = -EAGAIN;
		if ((file->f_flags & O_NONBLOCK) || !retries--)
			break;
		if (msleep_interruptible(5)) {
			ret = -ERESTARTSYS;
			break;
		}
	}
out:
	kfree(frame);
	return ret ?: len;
}

static __poll_t md1_poll(struct file *file, poll_table *wait)
{
	struct md1_port *port = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &port->wait, wait);
	if (READ_ONCE(port->ports->dead))
		return EPOLLHUP | EPOLLERR;
	if (!skb_queue_empty_lockless(&port->rx))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (port->route->tx)
		mask |= EPOLLOUT | EPOLLWRNORM;
	return mask;
}

static int md1_monitor_post(struct mt6761_md1_ports *p, u32 message, u32 reserved)
{
	struct md1_port *port = &p->monitor;
	struct sk_buff *skb;

	if (READ_ONCE(p->dead) || !smp_load_acquire(&p->monitor_registered))
		return -ENODEV;
	skb = alloc_skb(MD1_PORT_HDR, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	md1_monitor_encode(skb_put(skb, MD1_PORT_HDR), message, reserved);
	spin_lock_bh(&port->rx.lock);
	if (port->rx.qlen >= 1024) {
		spin_unlock_bh(&port->rx.lock);
		kfree_skb(skb);
		return -ENOSPC;
	}
	__skb_queue_tail(&port->rx, skb);
	spin_unlock_bh(&port->rx.lock);
	wake_up_interruptible(&port->wait);
	return 0;
}

int mt6761_md1_monitor_send(struct mt6761_md1_ports *p, u32 message)
{
	return md1_monitor_post(p, message, 0);
}

/* The F21 CCCI ioctl numbers encode one word even for the array operations.
 * Slot updates carry a notification flag followed by mode, slot1 and slot2.
 * The reader takes the same lock before fetching a notified configuration.
 */
static int md1_sim_update(struct mt6761_md1_ports *p, void __user *ptr, bool slots)
{
	u32 cfg[4] = { 1 };
	int ret = 0;

	if (slots) {
		if (copy_from_user(cfg, ptr, sizeof(cfg)))
			return -EFAULT;
	} else if (get_user(cfg[1], (u32 __user *)ptr)) {
		return -EFAULT;
	}

	mutex_lock(&p->config_lock);
	if (slots || p->sim_setting[0] != cfg[1]) {
		ret = md1_monitor_post(p, MD1_MONITOR_CFG_UPDATE, cfg[0]);
		if (!ret) {
			if (slots)
				memcpy(p->sim_setting, cfg + 1, sizeof(p->sim_setting));
			else
				p->sim_setting[0] = cfg[1];
		}
	}
	mutex_unlock(&p->config_lock);
	return ret;
}

static int md1_monitor_control(struct mt6761_md1_ports *p, bool start)
{
	int ret;

	down_read(&p->access);
	if (p->dead || !smp_load_acquire(&p->monitor_registered))
		ret = -ENODEV;
	else
		ret = p->control(p->ctrl->data, start);
	up_read(&p->access);
	return ret;
}

int mt6761_md1_manual_power(struct mt6761_md1_ports *p, bool on)
{
	atomic_t *owner = &p->monitor.opened;
	int expected = on ? MD1_FREE : MD1_SYSFS;
	int ret;

	if (atomic_cmpxchg(owner, expected, MD1_SWITCHING) != expected) {
		/* Permit cleanup after a failed start, never during a file session. */
		if (on || atomic_cmpxchg(owner, MD1_FREE, MD1_SWITCHING) != MD1_FREE)
			return -EBUSY;
	}
	ret = md1_monitor_control(p, on);
	/* A failed stop may leave live DMA. Only allow another stop. */
	atomic_set_release(owner, ret ? expected : (on ? MD1_SYSFS : MD1_FREE));
	return ret;
}

static int md1_monitor_release(struct inode *inode, struct file *file)
{
	struct md1_port *port = file->private_data;
	int ret;

	ret = md1_monitor_control(port->ports, false);
	if (ret && ret != -ENODEV && ret != -ESHUTDOWN)
		pr_warn_ratelimited("MD1 monitor close: stop failed (%d)\n", ret);
	skb_queue_purge(&port->rx);
	atomic_set_release(&port->opened, MD1_FREE);
	md1_put(port->ports);
	return 0;
}

static ssize_t md1_monitor_read(struct file *file, char __user *buf, size_t count,
				loff_t *pos)
{
	struct md1_port *port = file->private_data;
	struct sk_buff *skb;
	int ret;

	if (mutex_lock_interruptible(&port->reader))
		return -EINTR;
	for (;;) {
		if (READ_ONCE(port->ports->dead)) {
			ret = -ENODEV;
			break;
		}
		skb = skb_dequeue(&port->rx);
		if (skb) {
			ret = count < skb->len || copy_to_user(buf, skb->data, skb->len) ?
				-EFAULT : (int)skb->len;
			kfree_skb(skb);
			break;
		}
		if (file->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			break;
		}
		if (wait_event_interruptible(port->wait, READ_ONCE(port->ports->dead) ||
					     !skb_queue_empty_lockless(&port->rx))) {
			ret = -EINTR;
			break;
		}
	}
	mutex_unlock(&port->reader);
	return ret;
}

static ssize_t md1_monitor_write(struct file *file, const char __user *buf, size_t count,
				 loff_t *pos)
{
	return -EACCES;
}

static __poll_t md1_monitor_poll(struct file *file, poll_table *wait)
{
	struct md1_port *port = file->private_data;

	poll_wait(file, &port->wait, wait);
	if (READ_ONCE(port->ports->dead))
		return EPOLLHUP | EPOLLERR;
	return skb_queue_empty_lockless(&port->rx) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static int md1_send_time(struct md1_port *port, int zone)
{
	struct mt6761_md1_ports *p = port->ports;
	u8 frame[MD1_IPC_TIME_BYTES] = {};
	int ret = -ENODEV;

	down_read(&p->access);
	if (!p->dead) {
		mutex_lock(&p->ctrl->lock);
		md1_ipc_time(frame, ktime_get_real_seconds(), zone, READ_ONCE(sys_tz.tz_dsttime));
		ret = md1_send_locked(port, frame, sizeof(frame), false);
		mutex_unlock(&p->ctrl->lock);
	}
	up_read(&p->access);
	return ret;
}

/* CCCI_SYSTEM_TX is queue 0 and is only available after the HS2 handshake.
 * A successful send enables reports. Only a modem reply changes sim_type.
 */
static int md1_enable_sim_reports(struct mt6761_md1_ports *p, u32 value)
{
	int generation = atomic_read(&p->generation);
	u8 frame[MD1_PORT_HDR];
	int retries = 100, ret;

	for (;;) {
		down_read(&p->access);
		if (p->dead) {
			up_read(&p->access);
			return -ENODEV;
		}
		mutex_lock(&p->ctrl->lock);
		ret = -ESHUTDOWN;
		if (generation == atomic_read(&p->generation) &&
		    p->ctrl->power.shmem->state == MD1_SM_READY) {
			md1_sim_request(frame, p->system_seq, value);
			ret = mt6761_md1_controller_tx_locked(p->ctrl, 0, frame, sizeof(frame));
			if (!ret)
				p->system_seq++;
		}
		mutex_unlock(&p->ctrl->lock);
		up_read(&p->access);
		if (ret != -ENOSPC && ret != -EBUSY && ret != -EAGAIN)
			return ret;
		if (!retries--)
			return -EAGAIN;
		if (msleep_interruptible(5))
			return -ERESTARTSYS;
	}
}

static long md1_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct md1_port *port = file->private_data;
	struct mt6761_md1_ports *p = port->ports;
	void __user *ptr = (void __user *)arg;
	u32 state = 0, request = md1_monitor_request(cmd);

	if (READ_ONCE(p->dead))
		return -ENODEV;
	/* The audio HAL needs modem state, never monitor or SIM controls. */
	if (port->route && port->route->rx == MD1_PORT_AUDIO &&
	    cmd != _IOR('C', 1, unsigned int))
		return -ENOTTY;
	if (port->route && port->route->rx == MD1_PORT_IPC) {
		int ret;

		switch (cmd) {
		case _IO('P', 0):
			skb_queue_purge(&port->rx);
			md1_resume(port);
			return 0;
		case _IO('P', 2):
			ret = wait_event_interruptible(p->events_wait,
					READ_ONCE(p->ipc_ready) || READ_ONCE(p->dead));
			if (ret == -ERESTARTSYS)
				return -EINTR;
			return ret ?: (READ_ONCE(p->dead) ? -ENODEV : 0);
		case _IO('P', 4):
		case _IO('P', 6):
			/* The argument is a signed value even on the compat ABI. */
			WRITE_ONCE(p->ipc_timezone, (int)arg);
			return _IOC_NR(cmd) == 4 ? md1_send_time(port, (int)arg) : 0;
		}
	}
	if (request) {
		int ret = mt6761_md1_monitor_send(p, request);

		if (!ret)
			md1_broadcast(p, md1_request_event(cmd), current->comm);
		return ret;
	}
	switch (cmd) {
	case _IOW('C', 58, unsigned int):
		/* Per-modem userspace selection, separate from the LK boot ID. */
		if (get_user(state, (u32 __user *)ptr))
			return -EFAULT;
		WRITE_ONCE(p->user_boot_mode, state);
		return 0;
	case _IOR('C', 59, unsigned int):
		return put_user(READ_ONCE(p->user_boot_mode), (u32 __user *)ptr);
	case _IOR('C', 60, unsigned int): {
		struct mt6761_md1_shmem *sm;
		u8 record[MD1_AT_RECORD];

		state = MD1_AT_DEFAULT;
		down_read(&p->access);
		if (p->dead) {
			up_read(&p->access);
			return -ENODEV;
		}
		mutex_lock(&p->ctrl->lock);
		sm = p->ctrl->power.shmem;
		if (sm->state == MD1_SM_READY) {
			memcpy_fromio(record, sm->nc + MT6761_CCIF_RUNTIME_OFFSET +
				      MT6761_CCIF_RUNTIME_HALF, sizeof(record));
			state = md1_at_channels(record);
		}
		mutex_unlock(&p->ctrl->lock);
		up_read(&p->access);
		return put_user(state, (u32 __user *)ptr);
	}
	case _IOW('C', 23, unsigned int):
		return md1_sim_update(p, ptr, false);
	case _IOR('C', 26, unsigned int):
		return put_user(READ_ONCE(p->sim_type), (u32 __user *)ptr);
	case _IOW('C', 27, unsigned int):
		if (get_user(state, (u32 __user *)ptr))
			return -EFAULT;
		return md1_enable_sim_reports(p, state);
	case _IOW('C', 38, unsigned int):
		return md1_sim_update(p, ptr, true);
	case _IOR('C', 24, unsigned int):
	case _IOW('C', 39, unsigned int): {
		u32 settings[3];

		mutex_lock(&p->config_lock);
		memcpy(settings, p->sim_setting, sizeof(settings));
		mutex_unlock(&p->config_lock);
		if (_IOC_NR(cmd) == 24)
			return put_user(settings[0], (u32 __user *)ptr);
		return copy_to_user(ptr, settings, sizeof(settings)) ? -EFAULT : 0;
	}
	case _IOW('C', 47, unsigned int[16]): {
		u32 words[16];
		int ret;

		if (copy_from_user(words, ptr, sizeof(words)))
			return -EFAULT;
		down_read(&p->access);
		ret = p->dead ? -ENODEV : mt6761_md1_set_boot_data(p->ctrl->data, words);
		up_read(&p->access);
		return ret;
	}
	case _IO('C', 12):
		if (port != &p->monitor)
			return -EACCES;
		if (copy_from_user(&state, ptr, sizeof(state)))
			return -EFAULT;
		/* Flight shutdown needs a separate modem sleep handshake. */
		if (state)
			return -EOPNOTSUPP;
		return md1_monitor_control(p, false);
	case _IO('C', 13):
		if (port != &p->monitor)
			return -EACCES;
		if (strncmp(current->comm, "ccci_mdinit", strlen("ccci_mdinit")))
			return -EACCES;
		return md1_monitor_control(p, true);
	case _IO('C', 112):
	case _IO('C', 113):
		if (port == &p->monitor)
			return -ENOTTY;
		WRITE_ONCE(port->header, cmd == _IO('C', 112));
		return 0;
	case _IOR('C', 42, char[16]):
		return copy_to_user(ptr, "6293", 5) ? -EFAULT : 0;
	case _IOR('C', 1, unsigned int):
		down_read(&p->access);
		if (!p->dead) {
			mutex_lock(&p->ctrl->lock);
			switch (p->ctrl->power.shmem->state) {
			case MD1_SM_WAIT_HS1:
			case MD1_SM_WAIT_HS2:
				state = 1;
				break;
			case MD1_SM_READY:
				state = 2;
				break;
			case MD1_SM_EXCEPTION:
				state = 3;
				break;
			default:
				break;
			}
			mutex_unlock(&p->ctrl->lock);
		}
		up_read(&p->access);
		return copy_to_user(ptr, &state, sizeof(state)) ? -EFAULT : 0;
	default:
		return -ENOTTY;
	}
}

/* SMEM_USER_RAW_AUDIO has no message queue. The shared VMA holds the
 * file open, including its exclusive claim, until the last unmap.
 */
static int md1_audio_release(struct inode *inode, struct file *file)
{
	struct md1_port *port = file->private_data;

	atomic_set_release(&port->opened, MD1_FREE);
	md1_put(port->ports);
	return 0;
}

static long md1_audio_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct md1_port *port = file->private_data;
	struct mt6761_md1_ports *p = port->ports;

	if (READ_ONCE(p->dead))
		return -ENODEV;
	switch (cmd) {
	case _IOR('C', 48, unsigned int):
		return put_user(p->audio_phys, (u32 __user *)arg);
	case _IOR('C', 49, unsigned int):
		return put_user(MT6761_CCIF_AUDIO_BYTES, (u32 __user *)arg);
	default:
		return -ENOTTY;
	}
}

static int md1_audio_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct md1_port *port = file->private_data;
	struct mt6761_md1_ports *p = port->ports;

	if (READ_ONCE(p->dead))
		return -ENODEV;
	if (vma->vm_pgoff || !(vma->vm_flags & VM_SHARED) || (vma->vm_flags & VM_EXEC))
		return -EINVAL;
	/* Never round into RAW_USB or the normal CCIF ring on larger pages. */
	if (!PAGE_ALIGNED(p->audio_phys) || !PAGE_ALIGNED(MT6761_CCIF_AUDIO_BYTES))
		return -EOPNOTSUPP;
	vm_flags_clear(vma, VM_MAYEXEC);
	/* Match the devm_ioremap_wc() alias of this permanent LK reservation. */
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return vm_iomap_memory(vma, p->audio_phys, MT6761_CCIF_AUDIO_BYTES);
}

static const struct file_operations md1_audio_ops = {
	.owner = THIS_MODULE,
	.open = md1_open,
	.release = md1_audio_release,
	.unlocked_ioctl = md1_audio_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.mmap = md1_audio_mmap,
};

static const struct file_operations md1_monitor_ops = {
	.owner = THIS_MODULE,
	.open = md1_open,
	.release = md1_monitor_release,
	.read = md1_monitor_read,
	.write = md1_monitor_write,
	.poll = md1_monitor_poll,
	.unlocked_ioctl = md1_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static const struct file_operations md1_port_ops = {
	.owner = THIS_MODULE,
	.open = md1_open,
	.release = md1_release,
	.read = md1_read,
	.write = md1_write,
	.poll = md1_poll,
	.unlocked_ioctl = md1_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void md1_unregister(void *data)
{
	struct mt6761_md1_ports *p = data;
	unsigned int i;

	down_write(&p->access);
	WRITE_ONCE(p->dead, true);
	up_write(&p->access);
	wake_up_interruptible(&p->events_wait);
	if (p->audio_registered)
		misc_deregister(&p->raw_audio.misc);
	while (p->status_registered)
		misc_deregister(&p->status[--p->status_registered].misc);
	if (p->monitor_registered) {
		wake_up_interruptible(&p->monitor.wait);
		misc_deregister(&p->monitor.misc);
	}
	while (p->registered) {
		i = --p->registered;
		wake_up_interruptible(&p->port[i].wait);
		if (p->port[i].route->name)
			misc_deregister(&p->port[i].misc);
	}
}

struct mt6761_md1_ports *mt6761_md1_ports_alloc(struct device *dev,
						struct mt6761_md1_controller *c)
{
	struct mt6761_md1_ports *p;
	int i, ret;

	if (!dev || !c)
		return ERR_PTR(-EINVAL);
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return ERR_PTR(-ENOMEM);
	kref_init(&p->refs);
	init_rwsem(&p->access);
	p->ctrl = c;
	p->sim_type = MD1_SIM_UNKNOWN;
	p->dev = dev;
	INIT_LIST_HEAD(&p->subscribers);
	mutex_init(&p->config_lock);
	spin_lock_init(&p->events_lock);
	init_waitqueue_head(&p->events_wait);
	for (i = 0; i < ARRAY_SIZE(p->status); i++) {
		struct md1_status_node *node = &p->status[i];

		node->ports = p;
		node->misc.name = i ? "ccci_md1_sta" : "ccci_mdx_sta";
		node->misc.parent = dev;
		node->misc.minor = MISC_DYNAMIC_MINOR;
		node->misc.fops = &md1_status_ops;
	}
	p->raw_audio.ports = p;
	p->raw_audio.misc.parent = dev;
	p->raw_audio.misc.name = "ccci_raw_audio";
	p->raw_audio.misc.minor = MISC_DYNAMIC_MINOR;
	p->raw_audio.misc.fops = &md1_audio_ops;
	p->monitor.ports = p;
	p->monitor.misc.parent = dev;
	p->monitor.misc.name = "ccci_monitor";
	p->monitor.misc.minor = MISC_DYNAMIC_MINOR;
	p->monitor.misc.fops = &md1_monitor_ops;
	skb_queue_head_init(&p->monitor.rx);
	init_waitqueue_head(&p->monitor.wait);
	mutex_init(&p->monitor.reader);
	for (i = 0; i < MD1_PORT_COUNT; i++) {
		struct md1_port *port = &p->port[i];

		port->ports = p;
		port->route = &md1_routes[i];
		port->header = port->route->header;
		port->misc.parent = dev;
		port->misc.minor = MISC_DYNAMIC_MINOR;
		port->misc.name = port->route->name;
		port->misc.fops = &md1_port_ops;
		skb_queue_head_init(&port->rx);
		init_waitqueue_head(&port->wait);
		mutex_init(&port->reader);
	}
	ret = devm_add_action_or_reset(dev, md1_put, p);
	return ret ? ERR_PTR(ret) : p;
}

int mt6761_md1_ports_register(struct mt6761_md1_ports *p, int (*control)(void *, bool))
{
	int ret;

	if (!p->ctrl->bound || p->registered || p->dead || !control)
		return -EINVAL;
	p->control = control;
	while (p->registered < MD1_PORT_COUNT) {
		if (!p->port[p->registered].route->name) {
			p->registered++;
			continue;
		}
		ret = misc_register(&p->port[p->registered].misc);
		if (ret) {
			md1_unregister(p);
			return ret;
		}
		p->registered++;
	}
	while (p->status_registered < ARRAY_SIZE(p->status)) {
		ret = misc_register(&p->status[p->status_registered].misc);
		if (ret) {
			md1_unregister(p);
			return ret;
		}
		p->status_registered++;
	}
	p->audio_phys = p->ctrl->power.shmem->audio_phys;
	ret = misc_register(&p->raw_audio.misc);
	if (ret) {
		md1_unregister(p);
		return ret;
	}
	p->audio_registered = true;
	ret = misc_register(&p->monitor.misc);
	if (ret) {
		md1_unregister(p);
		return ret;
	}
	ret = devm_add_action(p->dev, md1_unregister, p);
	if (ret) {
		misc_deregister(&p->monitor.misc);
		md1_unregister(p);
		return ret;
	}
	ret = mt6761_idc_register(p->dev, MT6761_IDC_MD, &p->ctrl->lock, p, md1_idc_send);
	if (ret) {
		misc_deregister(&p->monitor.misc);
		return ret;
	}
	smp_store_release(&p->monitor_registered, true);
	return 0;
}
