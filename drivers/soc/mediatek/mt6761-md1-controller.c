// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * Adapted from F21 Pro 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/eccci/{fsm/ccci_fsm.c,fsm/ccci_fsm_internal.h,
 * hif/ccci_hif_ccif.c,mt6761/ccif_hif_platform.h,ccci_modem.c,modem_sys1.c,
 * fsm/mdee_dumper_v3.[ch]}.
 */
#ifdef __KERNEL__
#include <linux/device.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#endif
#include "mt6761-md1-controller.h"

#include "mt6761-md1-status.h"

static void md1_status(struct mt6761_md1_controller *c, int type)
{
	if (c->ops && c->ops->status)
		c->ops->status(c->data, type);
}

#define MD1_BOOT_MS	30000
#define MD1_HS2_RECHECK_MS	250
#define MD1_FRAME_MAX	3584
#define MD1_DRAIN_MAX	32
#define MD1_QUEUES	0x7fU
#define MD1_SRAM	BIT(MT6761_CCIF_SRAM_CHANNEL)
#define MD1_EE		(GENMASK(19, 16) | BIT(21))
#define MD1_HIF_ERROR	BIT(31)

/*
 * Stay awake as long as the F21 Pro BSP does: for a delivered message, and
 * while the modem starts, reports an exception or recovers.
 */
#define MD1_FRAME_AWAKE_MS	500
#define MD1_STATE_AWAKE_MS	10000

static void md1_stay_awake(struct mt6761_md1_controller *c, unsigned int ms)
{
	pm_wakeup_event(c->power.res->dev, ms);
}

static void md1_control_notify(void *data, u32 bits)
{
	struct mt6761_md1_controller *c = data;

	atomic_or(bits, &c->pending);
	/*
	 * The work can power the modem down. Runtime PM cannot do that during
	 * system sleep, and a failed power-down is final. So wait for the thaw,
	 * which comes before user space can read a message anyway.
	 */
	mod_delayed_work(system_freezable_wq, &c->work, 0);
}

static void md1_control_fault(void *data, int line, int error)
{
	struct mt6761_md1_controller *c = data;

	dev_err(c->power.res->dev, "MD1 IRQ %d failed (%d)\n", line, error);
	md1_stay_awake(c, MD1_STATE_AWAKE_MS);
	md1_control_notify(c, MD1_HIF_ERROR);
}

static void md1_control_packet(void *data, u32 netif, const u8 *buf, u32 bytes)
{
	struct mt6761_md1_controller *c = data;

	if (c->ops && c->ops->packet)
		c->ops->packet(c->data, netif, buf, bytes);
	else
		atomic_inc(&c->dropped);
}

static void md1_control_flush(void *data)
{
	struct mt6761_md1_controller *c = data;

	if (c->ops && c->ops->flush)
		c->ops->flush(c->data);
}

static int md1_control_budget(void *data, bool on)
{
	struct mt6761_md1_controller *c = data;

	return mt6761_md1_budget_set(&c->budget, on);
}

static const struct mt6761_md1_hif_ops md1_control_ops = {
	.ccif = md1_control_notify,
	.packet = md1_control_packet,
	.fault = md1_control_fault,
	.flush = md1_control_flush,
	.power_budget = md1_control_budget,
};

/* The DBM guard and thresholds must be visible before H2D_SRAM. */
static int md1_control_hs1(struct mt6761_md1_controller *c)
{
	struct mt6761_md1_shmem *sm = c->power.shmem;
	struct mt6761_ccif_io *io = &c->power.res->ccif;
	struct mt6761_ccif_runtime reply;
	struct mt6761_ccif_hs1 hs;
	u32 i;
	int len, ret;

	if (sm->state != MD1_SM_WAIT_HS1)
		return -EPROTO;
	ret = mt6761_ccif_read_hs1(io->ap, &hs);
	if (ret)
		return ret;
	c->inputs.seconds = ktime_get_real_seconds();
	c->inputs.random_seed = get_random_u32();
	len = mt6761_ccif_build_table(sm->scratch, MT6761_CCIF_RUNTIME_HALF, &hs,
				       &sm->bank, &c->inputs, &reply);
	if (len < 0) {
		for (i = 0; i < ARRAY_SIZE(hs.features); i++) {
			u32 words[4];

			if ((hs.features[i] & 15) != 2)
				continue;
			if (!(c->inputs.ready & BIT_ULL(i)) ||
			    mt6761_ccif_payload(i, &sm->bank, &c->inputs, words) < 0)
				c->missing |= BIT_ULL(i);
		}
		return len;
	}
	ret = mt6761_ccif_wait_idle(io, MT6761_CCIF_SRAM_CHANNEL, MT6761_CCIF_BUSY_US);
	if (ret)
		return ret;
	ret = mt6761_md1_budget_hs1(&c->budget);
	if (ret)
		return ret;
	ret = mt6761_ccif_publish_hs(io, sm->nc, sm->bank.view.nc_size,
				     sm->scratch, len, &reply, MT6761_CCIF_BUSY_US);
	if (ret)
		return ret;
	sm->state = MD1_SM_WAIT_HS2;
	md1_status(c, MD1_EVENT_HS1);
	dev_info(c->power.res->dev, "MD1 HS1 replied with %d runtime bytes\n", len);
	return 0;
}

/* Service a bounded batch. Requeue a full batch even without a second IRQ. */
static int md1_control_drain(struct mt6761_md1_controller *c, u32 q)
{
	struct mt6761_md1_shmem *sm = c->power.shmem;
	u32 i;

	for (i = 0; i < MD1_DRAIN_MAX; i++) {
		bool hs2;
		int len, ret;

		len = mt6761_md1_shmem_rx(sm, q, c->frame, MD1_FRAME_MAX);
		if (len == -EAGAIN)
			return 0;
		if (len < 0) {
			dev_err(c->power.res->dev, "MD1 queue %u ring read failed: %d\n", q, len);
			return len;
		}
		hs2 = sm->hs2;
		if (!c->last_bits && sm->state == MD1_SM_WAIT_HS2)
			c->hs2_recovered |= BIT(q);
		if (!hs2) {
			if (!c->ops || !c->ops->frame) {
				dev_err(c->power.res->dev, "MD1 unbound queue %u channel %u\n",
					q, get_unaligned_le16(c->frame + 8));
				return -ENOTCONN;
			}
			ret = c->ops->frame(c->data, q, c->frame, len);
			if (ret == -ENOBUFS) {
				/* Leave the packet owned by MD until the consumer
				 * frees space. Other queues must keep draining.
				 */
				sm->pending = false;
				c->throttled |= BIT(q);
				return 0;
			}
			if (ret) {
				dev_err(c->power.res->dev,
					"MD1 queue %u channel %u length %d dispatch failed: %d\n",
					q, get_unaligned_le16(c->frame + 8), len, ret);
				return ret;
			}
			md1_stay_awake(c, MD1_FRAME_AWAKE_MS);
		}
		ret = mt6761_md1_shmem_accept(sm);
		if (ret)
			return ret;
		if (sm->state == MD1_SM_WAIT_HS2 && q == 4)
			c->fs_rx++;
		if (hs2) {
			ret = mt6761_md1_power_ready(&c->power);
			if (ret)
				return ret;
			md1_stay_awake(c, MD1_STATE_AWAKE_MS);
			md1_status(c, MD1_EVENT_READY);
			if (c->ops && c->ops->ready)
				c->ops->ready(c->data);
			dev_info(c->power.res->dev,
				 "MD1 HS2 accepted, rescan %#x q4 RX %u TX %u deferred %u last error %d\n",
				 c->hs2_recovered, c->fs_rx, c->fs_tx, c->fs_deferred, c->fs_error);
		}
	}
	atomic_or(BIT(q), &c->pending);
	return 0;
}

/* MD6293 stores the packed v3 overview in the 10 KiB MDSS debug area
 * immediately after the 2 KiB MDCCCI area. Never log strings or payloads.
 */
static void md1_exception_summary(struct mt6761_md1_controller *c)
{
	struct mt6761_md1_shmem *sm = c->power.shmem;
	const void __iomem *base;
	u32 brief, kind, line;

	if (sm->bank.view.nc_size < 12 * 1024)
		return;
	base = sm->nc + 2048;
	if ((readl(base) & 0xffff0000) != 0xab000000 || readl(base + 4) > 8)
		return;
	brief = readl(base + 0x68);
	kind = brief >> 24;
	if (kind > 2)
		return;
	line = kind ? 0 : readl(base + 0x170);
	dev_err(c->power.res->dev, "MD1 exception class %u type %#x assert line %u\n",
		kind, brief & 0xffff, line);
}

/* Keep CCIF live for the exception handshake. Firmware can coalesce the
 * INIT_DONE and CLEARQ_DONE notifications. Never acknowledge a failed stop.
 */
static int md1_exception(struct mt6761_md1_controller *c, u32 bits)
{
	struct mt6761_md1_resources *r = c->power.res;
	struct mt6761_md1_shmem *sm = c->power.shmem;
	int ret;

	md1_stay_awake(c, MD1_STATE_AWAKE_MS);
	c->ee_bits |= bits & MD1_EE;
	if (c->ee == MD1_EE_IDLE) {
		if (!(bits & BIT(16)))
			return -EIO;
		ret = mt6761_md1_hif_quiesce_dma(&c->hif);
		if (ret)
			return ret;
		md1_control_flush(c);
		c->throttled = 0;
		ret = mt6761_ccif_signal(&r->ccif, MT6761_CCIF_EXCEPTION_ACK,
					 MT6761_CCIF_BUSY_US);
		if (ret)
			return ret;
		c->ee = MD1_EE_WAIT_INIT;
		c->deadline = jiffies + msecs_to_jiffies(5000);
	}
	if (c->ee == MD1_EE_WAIT_INIT && (c->ee_bits & BIT(17))) {
		c->ee = MD1_EE_WAIT_CLEAR;
		c->deadline = jiffies + msecs_to_jiffies(5000);
	}
	if (c->ee == MD1_EE_WAIT_CLEAR && (c->ee_bits & BIT(18))) {
		c->ee = MD1_EE_FLUSH;
		c->deadline = jiffies + msecs_to_jiffies(2000);
	}
	if (c->ee == MD1_EE_FLUSH) {
		if (time_before(jiffies, c->deadline))
			return 0;
		/* A reset notification predating CLEARQ_ACK is out of order. */
		if (c->ee_bits & BIT(19))
			return -EPROTO;
		ret = mt6761_md1_reset_cldma(r->access.infra);
		if (!ret)
			ret = mt6761_md1_shmem_exception(sm);
		if (!ret)
			ret = mt6761_md1_shmem_init_bank(sm, true);
		if (!ret)
			ret = mt6761_ccif_signal(&r->ccif, MT6761_CCIF_CLEARQ_ACK,
						 MT6761_CCIF_BUSY_US);
		if (ret)
			return ret;
		md1_status(c, MD1_EVENT_EXCEPTION);
		c->ee = MD1_EE_WAIT_RESET;
		c->deadline = jiffies + msecs_to_jiffies(5000);
	}
	if (c->ee == MD1_EE_WAIT_RESET && (c->ee_bits & BIT(19))) {
		md1_exception_summary(c);
		/* The failed boot cannot resume normal traffic. */
		return -EIO;
	}
	return time_after_eq(jiffies, c->deadline) ? -ETIMEDOUT : 0;
}

static int md1_control_events(struct mt6761_md1_controller *c, u32 bits)
{
	struct mt6761_md1_shmem *sm = c->power.shmem;
	u32 signals = bits & ~(MD1_SRAM | MD1_QUEUES | MD1_HIF_ERROR);
	u32 q;
	int ret;

	if (bits & MD1_HIF_ERROR)
		return READ_ONCE(c->hif.error) ?: -EIO;
	if (signals && c->ops && c->ops->signal)
		c->ops->signal(c->data, signals);
	if (c->ee || (bits & MD1_EE))
		return md1_exception(c, bits);
	if (sm->state != MD1_SM_READY && time_after_eq(jiffies, c->deadline))
		return -ETIMEDOUT;
	if (bits & MD1_SRAM) {
		ret = md1_control_hs1(c);
		if (ret)
			return ret;
		/* An early ring notification can precede the SRAM worker. */
		bits |= MD1_QUEUES;
	}
	if (sm->state == MD1_SM_WAIT_HS1)
		return 0;
	/* Reuse the bounded HS2 worker under the TX lock. An intervening
	 * successful queue 4 send already covers earlier committed frames.
	 */
	if (sm->state == MD1_SM_WAIT_HS2 && sm->fs_notify) {
		struct mt6761_ccif_io *io = &c->power.res->ccif;

		ret = mt6761_ccif_wait_idle(io, 4, 0);
		if (!ret) {
			ret = mt6761_ccif_kick_idle(io, 4);
			if (ret)
				return ret;
			sm->fs_notify = false;
		} else if (ret != -EBUSY) {
			return ret;
		}
	}
	/* A coalesced CCIF doorbell can leave a complete boot frame in the
	 * ring. Only recheck on an idle HS2 timer, never during exceptions.
	 */
	if (!bits && sm->state == MD1_SM_WAIT_HS2)
		bits = MD1_QUEUES;
	for (q = 0; q < 7; q++) {
		if (!(bits & BIT(q)) || (c->throttled & BIT(q)))
			continue;
		ret = md1_control_drain(c, q);
		if (ret)
			return ret;
	}
	return 0;
}

static void md1_control_fail(struct mt6761_md1_controller *c, int error)
{
	md1_stay_awake(c, MD1_STATE_AWAKE_MS);
	c->active = false;
	c->error = error;
	dev_err(c->power.res->dev,
		"MD1 failure %d in phase %d, pending %#x, missing features %#llx\n",
		error, c->power.shmem->state, c->last_bits, (unsigned long long)c->missing);
	if (c->power.shmem->state == MD1_SM_WAIT_HS2)
		dev_err(c->power.res->dev,
			"MD1 HS2 rescan %#x throttled %#x q4 RX %u TX %u deferred %u last error %d\n",
			c->hs2_recovered, c->throttled, c->fs_rx, c->fs_tx,
			c->fs_deferred, c->fs_error);
	c->throttled = 0;
	c->stop_error = mt6761_md1_power_down(&c->power);
	if (!c->stop_error)
		md1_status(c, MD1_EVENT_STOP);
	else
		dev_err(c->power.res->dev, "MD1 shutdown failed (%d)\n", c->stop_error);
}

static void md1_control_work(struct work_struct *work)
{
	struct mt6761_md1_controller *c = container_of(to_delayed_work(work),
						       struct mt6761_md1_controller, work);
	unsigned long now;
	int ret;

	mutex_lock(&c->lock);
	if (!c->active)
		goto out;
	c->last_bits = atomic_xchg(&c->pending, 0);
	ret = md1_control_events(c, c->last_bits);
	if (ret) {
		md1_control_fail(c, ret);
		goto out;
	}
	now = jiffies;
	if (atomic_read(&c->pending))
		mod_delayed_work(system_freezable_wq, &c->work, 0);
	else if (c->ee || c->power.shmem->state != MD1_SM_READY) {
		unsigned long delay = time_before(now, c->deadline) ? c->deadline - now : 0;
		unsigned long recheck = msecs_to_jiffies(MD1_HS2_RECHECK_MS);

		if (!c->ee && c->power.shmem->state == MD1_SM_WAIT_HS2 && delay > recheck)
			delay = recheck;
		queue_delayed_work(system_freezable_wq, &c->work, delay);
	}
out:
	mutex_unlock(&c->lock);
}

int mt6761_md1_controller_bind(struct mt6761_md1_controller *c,
			      struct mt6761_md1_resources *r, struct mt6761_md1_shmem *sm,
			      const struct mt6761_md1_controller_ops *ops, void *data)
{
	int ret;

	if (!c || !r || !sm || c->bound)
		return -EINVAL;
	mutex_init(&c->lock);
	INIT_DELAYED_WORK(&c->work, md1_control_work);
	c->ops = ops;
	c->data = data;
	c->frame = devm_kmalloc(r->dev, MD1_FRAME_MAX, GFP_KERNEL);
	if (!c->frame)
		return -ENOMEM;
	ret = mt6761_md1_power_attach(&c->power, r, sm);
	if (ret)
		return ret;
	ret = mt6761_md1_budget_init(&c->budget, c->power.spm, sm->nc, sm->bank.view.nc_size);
	if (ret)
		return ret;
	ret = mt6761_md1_hif_bind(&c->hif, r, &md1_control_ops, c);
	if (!ret)
		c->bound = true;
	return ret;
}

int mt6761_md1_controller_start(struct mt6761_md1_controller *c,
			       const struct mt6761_ccif_inputs *inputs)
{
	int ret;

	if (!c->bound)
		return -ENODEV;
	mutex_lock(&c->lock);
	if (c->active || c->stopping || c->stop_error) {
		ret = -EBUSY;
		goto out;
	}
	c->inputs = inputs ? *inputs : (struct mt6761_ccif_inputs){};
	c->inputs.ready |= BIT_ULL(MT6761_RT_BOOT) | BIT_ULL(MT6761_RT_CCIF) |
			   BIT_ULL(MT6761_RT_CCIF_EXP) | BIT_ULL(MT6761_RT_RANDOM) |
			   BIT_ULL(MT6761_RT_TIME) | BIT_ULL(MT6761_RT_IMAGE) |
			   BIT_ULL(MT6761_RT_MTU);
	c->missing = 0;
	c->error = 0;
	c->last_bits = 0;
	c->hs2_recovered = 0;
	c->fs_rx = 0;
	c->fs_tx = 0;
	c->fs_deferred = 0;
	c->fs_error = 0;
	c->ee = MD1_EE_IDLE;
	c->ee_bits = 0;
	c->throttled = 0;
	atomic_set(&c->pending, 0);
	ret = mt6761_md1_power_up(&c->power, &mt6761_md1_hif_power_ops, &c->hif);
	if (!ret)
		ret = mt6761_md1_power_release(&c->power, mt6761_md1_hif_ready(&c->hif));
	if (ret) {
		md1_control_fail(c, ret);
		goto out;
	}
	c->active = true;
	c->deadline = jiffies + msecs_to_jiffies(MD1_BOOT_MS);
	md1_stay_awake(c, MD1_BOOT_MS);
	mod_delayed_work(system_freezable_wq, &c->work, 0);
out:
	mutex_unlock(&c->lock);
	return ret;
}

int mt6761_md1_controller_stop(struct mt6761_md1_controller *c)
{
	bool was_active;
	int ret;

	if (!c->bound)
		return -ENODEV;
	mutex_lock(&c->lock);
	if (c->stopping) {
		mutex_unlock(&c->lock);
		return -EBUSY;
	}
	was_active = c->active;

	c->stopping = true;
	c->active = false;
	c->throttled = 0;
	ret = mt6761_md1_power_down(&c->power);
	c->stop_error = ret;
	if (!ret && was_active)
		md1_status(c, MD1_EVENT_STOP);
	mutex_unlock(&c->lock);
	cancel_delayed_work_sync(&c->work);
	mutex_lock(&c->lock);
	c->stopping = false;
	mutex_unlock(&c->lock);
	return ret;
}

int mt6761_md1_controller_tx_locked(struct mt6761_md1_controller *c, u32 queue,
				   const u8 *frame, u32 bytes)
{
	int ret;

#ifdef __KERNEL__
	lockdep_assert_held(&c->lock);
#endif
	ret = c->active && !c->ee ? mt6761_md1_shmem_tx(c->power.shmem, &c->power.res->ccif,
					      queue, frame, bytes) : -ESHUTDOWN;
	if (queue == 4 && c->power.shmem->state == MD1_SM_WAIT_HS2) {
		if (ret)
			c->fs_error = ret;
		else {
			c->fs_tx++;
			if (c->power.shmem->fs_notify)
				c->fs_deferred++;
		}
	}
	if (c->active && c->power.res->ccif.tx_fault)
		md1_control_fail(c, ret ?: -EIO);
	return ret;
}

int mt6761_md1_controller_tx(struct mt6761_md1_controller *c, u32 queue,
			    const u8 *frame, u32 bytes)
{
	int ret;

	if (!c->bound)
		return -ENODEV;
	mutex_lock(&c->lock);
	ret = mt6761_md1_controller_tx_locked(c, queue, frame, bytes);
	mutex_unlock(&c->lock);
	return ret;
}

void mt6761_md1_controller_resume_rx(struct mt6761_md1_controller *c, u32 queue)
{
	if (!c->bound || queue >= 7)
		return;
	mutex_lock(&c->lock);
	if (c->active && (c->throttled & BIT(queue))) {
		c->throttled &= ~BIT(queue);
		md1_control_notify(c, BIT(queue));
	}
	mutex_unlock(&c->lock);
}
