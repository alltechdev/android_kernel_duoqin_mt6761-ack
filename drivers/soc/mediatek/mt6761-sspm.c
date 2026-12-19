// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 SSPM mailbox
 *
 * The SSPM is a small processor with firmware of its own, started by LK. The
 * F21 Pro BSP needs it to cut the power of idle cores and for deep sleep. This
 * driver checks that the firmware speaks the expected protocol, hands over the
 * shared memory, keeps its clock in step and carries messages. It changes no
 * power state by itself.
 *
 * Protocol from the F21 Pro 4.19 BSP, drivers/misc/mediatek/sspm.
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/sched/clock.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <clocksource/arm_arch_timer.h>

#include "mt6761-sspm.h"

#define SSPM_BOXES		4
#define SSPM_SHARED_BOX		3	/* the kernel writes, the SSPM reads */
#define SSPM_CLOCK_WORD		20
#define SSPM_IN			0x0	/* write: a message is there */
#define SSPM_OUT		0x4	/* read: an answer is there, write: clear */

#define SSPM_ALIVE		0xdead
#define SSPM_SHARE		0x504c5401
#define SSPM_LOG		0x504c5402
#define SSPM_SHARE_BYTES	(SZ_1K + SZ_1M)

#define SSPM_ANSWER_MS		2000
#define SSPM_POLL_US		2000000
#define SSPM_CLOCK_SECONDS	4000	/* the SSPM counts up to 4398 s */

struct sspm_pin {
	u8 box;
	u8 first;	/* number of the first message in this box */
	u8 word;
	u8 words;
};

static const struct sspm_pin sspm_pins[MT6761_SSPM_IDS] = {
	{ 0, 0, 0, 3 }, { 0, 0, 3, 4 }, { 0, 0, 7, 4 }, { 0, 0, 11, 4 }, { 0, 0, 15, 9 },
	{ 1, 5, 0, 2 }, { 1, 5, 2, 8 }, { 1, 5, 10, 5 }, { 1, 5, 15, 7 }, { 1, 5, 22, 4 },
	{ 1, 5, 26, 4 }, { 1, 5, 30, 2 },
};

/* Messages from the SSPM. Nobody here needs them, so they are only cleared. */
static const struct sspm_pin sspm_rx_pins[] = {
	{ 2, 0, 0, 3 }, { 2, 0, 3, 4 }, { 2, 0, 7, 4 }, { 2, 0, 11, 4 },
};

struct sspm_box {
	void __iomem *mem;
	void __iomem *irq;
	struct completion *answer;	/* one per message, NULL for a receive box */
	spinlock_t lock;		/* the two masks and the registers */
	u32 busy;
	u32 done;
	bool overtaken;			/* an answer was collected before its interrupt */
};

struct sspm {
	struct device *dev;
	struct sspm_box box[SSPM_BOXES];
	struct completion answer[MT6761_SSPM_IDS];
	struct delayed_work clock_work;
	u32 clock_version;
	bool dead;
};

static struct sspm *sspm_ready;

/* Takes every answer in the box, whoever waits for it. Call with the lock held. */
static u32 sspm_collect(struct sspm_box *box)
{
	u32 out = readl(box->irq + SSPM_OUT);
	u32 wanted = out & box->busy & ~box->done;
	unsigned int i;

	if (!out)
		return 0;
	writel(out, box->irq + SSPM_OUT);
	box->done |= wanted;
	for (i = 0; box->answer && wanted; i++, wanted >>= 1)
		if (wanted & 1)
			complete(&box->answer[i]);
	return out;
}

static irqreturn_t sspm_irq(int irq, void *data)
{
	struct sspm_box *box = data;
	u32 out;

	spin_lock(&box->lock);
	out = sspm_collect(box);
	if (!out && box->overtaken)
		out = 1;
	box->overtaken = false;
	spin_unlock(&box->lock);
	return out ? IRQ_HANDLED : IRQ_NONE;
}

static int sspm_post(struct sspm *s, unsigned int id, const u32 *msg, unsigned int words)
{
	const struct sspm_pin *pin = &sspm_pins[id];
	struct sspm_box *box = &s->box[pin->box];
	u32 bit = BIT(id - pin->first);
	unsigned long flags;
	unsigned int i;
	int ret = 0;

	spin_lock_irqsave(&box->lock, flags);
	if (READ_ONCE(s->dead)) {
		ret = -EIO;
	} else if ((box->busy & bit) || (readl(box->irq + SSPM_OUT) & bit)) {
		ret = -EBUSY;
	} else {
		box->busy |= bit;
		box->done &= ~bit;
		reinit_completion(&s->answer[id]);
		for (i = 0; i < words; i++)
			writel(msg[i], box->mem + 4 * (pin->word + i));
		writel(bit, box->irq + SSPM_IN);
	}
	spin_unlock_irqrestore(&box->lock, flags);
	return ret;
}

static bool sspm_poll(struct sspm *s, unsigned int id)
{
	const struct sspm_pin *pin = &sspm_pins[id];
	struct sspm_box *box = &s->box[pin->box];
	u32 bit = BIT(id - pin->first);
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&box->lock, flags);
	if (sspm_collect(box))
		box->overtaken = true;
	done = box->done & bit;
	spin_unlock_irqrestore(&box->lock, flags);
	return done;
}

static int sspm_finish(struct sspm *s, unsigned int id, u32 *reply)
{
	const struct sspm_pin *pin = &sspm_pins[id];
	struct sspm_box *box = &s->box[pin->box];
	u32 bit = BIT(id - pin->first);
	unsigned long flags;
	bool done, seen;

	spin_lock_irqsave(&box->lock, flags);
	/* An answer without its interrupt is still an answer. */
	seen = box->done & bit;
	sspm_collect(box);
	done = box->done & bit;
	if (done && reply)
		*reply = readl(box->mem + 4 * pin->word);
	/* A late answer would be taken for the next one. Send nothing any more. */
	if (!done)
		WRITE_ONCE(s->dead, true);
	box->busy &= ~bit;
	box->done &= ~bit;
	spin_unlock_irqrestore(&box->lock, flags);
	if (done && !seen)
		dev_warn_once(s->dev, "answer to message %u came without an interrupt\n", id);
	if (done)
		return 0;
	dev_err(s->dev, "no answer to message %u, the SSPM is not used any more\n", id);
	return -ETIMEDOUT;
}

static int sspm_talk(struct sspm *s, unsigned int id, const u32 *msg, unsigned int words,
		     u32 *reply, bool polled)
{
	unsigned int i;
	int ret;

	if (!s)
		return -ENODEV;
	if (id >= MT6761_SSPM_IDS || !words || words > sspm_pins[id].words)
		return -EINVAL;
	ret = sspm_post(s, id, msg, words);
	if (ret)
		return ret;
	if (polled) {
		for (i = 0; i < SSPM_POLL_US && !sspm_poll(s, id); i++)
			udelay(1);
	} else {
		wait_for_completion_timeout(&s->answer[id], msecs_to_jiffies(SSPM_ANSWER_MS));
	}
	return sspm_finish(s, id, reply);
}

int mt6761_sspm_call(enum mt6761_sspm_id id, const u32 *msg, unsigned int words, u32 *reply)
{
	might_sleep();
	/* Pairs with the release at the end of probe. */
	return sspm_talk(smp_load_acquire(&sspm_ready), id, msg, words, reply, false);
}

int mt6761_sspm_call_polled(enum mt6761_sspm_id id, const u32 *msg, unsigned int words,
			    u32 *reply)
{
	/* Pairs with the release at the end of probe. */
	return sspm_talk(smp_load_acquire(&sspm_ready), id, msg, words, reply, true);
}

/*
 * Fresh firmware marks every word that it uses with kind, number and size of
 * the message. Another layout means another protocol. The first message
 * overwrites its marks, so this works only once after a start.
 */
static bool sspm_marks_fit(struct sspm *s, const struct sspm_pin *pins, unsigned int count,
			   u32 kind)
{
	unsigned int i, j;

	for (i = 0; i < count; i++)
		for (j = 0; j < pins[i].words; j++)
			if (readl(s->box[pins[i].box].mem + 4 * (pins[i].word + j)) !=
			    (0x4d000000 | kind << 16 | i << 8 | pins[i].words))
				return false;
	return true;
}

/* The firmware answers 1, or a negative number if it refuses. */
static int sspm_platform(struct sspm *s, const u32 msg[3])
{
	u32 reply = 0;
	int ret = sspm_talk(s, MT6761_SSPM_PLATFORM, msg, 3, &reply, false);

	if (ret || reply == 1)
		return ret;
	dev_err(s->dev, "request %#x refused: %d\n", msg[0], (int)reply);
	return -EPROTO;
}

static int sspm_alive(struct sspm *s)
{
	const u32 msg[3] = { SSPM_ALIVE };

	return sspm_platform(s, msg);
}

/* The firmware writes its log there. Layout: sspm_plt.c and sspm_logger_impl.c. */
static int sspm_share_memory(struct sspm *s)
{
	const u32 head[] = {
		SSPM_SHARE, 16, SSPM_SHARE_BYTES, 16,
		SSPM_LOG, 24, 0, 24, 32, SZ_1M,
		0, 0,
	};
	struct device_node *np = of_parse_phandle(s->dev->of_node, "memory-region", 0);
	struct reserved_mem *rmem = np ? of_reserved_mem_lookup(np) : NULL;
	void __iomem *mem;
	unsigned int i;
	u32 msg[3];

	of_node_put(np);
	if (!rmem || rmem->size < SSPM_SHARE_BYTES ||
	    upper_32_bits(rmem->base + SSPM_SHARE_BYTES - 1))
		return -EINVAL;
	mem = devm_ioremap_wc(s->dev, rmem->base, SSPM_SHARE_BYTES);
	if (!mem)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(head); i++)
		writel(head[i], mem + 4 * i);
	writel(SSPM_SHARE, mem + SSPM_SHARE_BYTES - 4);
	/* The message must not overtake the write-combined memory. */
	wmb();

	msg[0] = SSPM_SHARE;
	msg[1] = lower_32_bits(rmem->base);
	msg[2] = SSPM_SHARE_BYTES;
	return sspm_platform(s, msg);
}

/* The SSPM takes a pair only if both high words carry the same version. */
static void sspm_clock(struct sspm *s, bool stopped)
{
	struct sspm_box *box = &s->box[SSPM_SHARED_BOX];
	void __iomem *mem = box->mem + 4 * SSPM_CLOCK_WORD;
	unsigned long flags;
	u64 tick, ns;
	u32 head;

	spin_lock_irqsave(&box->lock, flags);
	s->clock_version = (s->clock_version + 1) & 7;
	head = s->clock_version << 28 | (stopped ? BIT(31) : 0);
	tick = arch_timer_read_counter();
	ns = sched_clock();
	writel(upper_32_bits(tick) | head, mem);
	writel(lower_32_bits(tick), mem + 4);
	writel(lower_32_bits(ns), mem + 12);
	writel(upper_32_bits(ns) | head, mem + 8);
	spin_unlock_irqrestore(&box->lock, flags);
}

static void sspm_clock_start(struct sspm *s)
{
	sspm_clock(s, false);
	queue_delayed_work(system_freezable_power_efficient_wq, &s->clock_work,
			   SSPM_CLOCK_SECONDS * HZ);
}

static void sspm_clock_work(struct work_struct *work)
{
	sspm_clock_start(container_of(to_delayed_work(work), struct sspm, clock_work));
}

static int sspm_suspend(struct device *dev)
{
	struct sspm *s = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&s->clock_work);
	sspm_clock(s, true);
	return 0;
}

static int sspm_resume(struct device *dev)
{
	sspm_clock_start(dev_get_drvdata(dev));
	return 0;
}

static int sspm_probe(struct platform_device *pdev)
{
	static const char * const mem_names[] = { "mbox0", "mbox1", "mbox2", "mbox3" };
	static const char * const irq_names[] = { "irq0", "irq1", "irq2", "irq3" };
	struct device *dev = &pdev->dev;
	struct sspm *s;
	int i, irq, ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	for (i = 0; i < MT6761_SSPM_IDS; i++)
		init_completion(&s->answer[i]);
	for (i = 0; i < SSPM_BOXES; i++) {
		spin_lock_init(&s->box[i].lock);
		s->box[i].mem = devm_platform_ioremap_resource_byname(pdev, mem_names[i]);
		s->box[i].irq = devm_platform_ioremap_resource_byname(pdev, irq_names[i]);
		if (IS_ERR(s->box[i].mem) || IS_ERR(s->box[i].irq))
			return dev_err_probe(dev, -EINVAL, "mailbox %d missing\n", i);
	}
	s->box[0].answer = &s->answer[MT6761_SSPM_PLATFORM];
	s->box[1].answer = &s->answer[MT6761_SSPM_MCDI];
	if (!sspm_marks_fit(s, sspm_pins, ARRAY_SIZE(sspm_pins), 1) ||
	    !sspm_marks_fit(s, sspm_rx_pins, ARRAY_SIZE(sspm_rx_pins), 2))
		return dev_err_probe(dev, -EPROTO, "unknown firmware, left alone\n");

	for (i = 0; i < SSPM_SHARED_BOX; i++) {
		irq = platform_get_irq_byname(pdev, mem_names[i]);
		if (irq < 0)
			return irq;
		ret = devm_request_irq(dev, irq, sspm_irq, 0, "mt6761-sspm", &s->box[i]);
		if (ret)
			return dev_err_probe(dev, ret, "interrupt of mailbox %d\n", i);
	}
	ret = sspm_alive(s);
	if (ret)
		return dev_err_probe(dev, ret, "no sign of life\n");
	ret = sspm_share_memory(s);
	if (ret)
		return dev_err_probe(dev, ret, "shared memory refused\n");

	INIT_DELAYED_WORK(&s->clock_work, sspm_clock_work);
	platform_set_drvdata(pdev, s);
	sspm_clock_start(s);
	/* Pairs with the acquire in the two call functions. */
	smp_store_release(&sspm_ready, s);
	dev_info(dev, "ready\n");
	return 0;
}

static const struct of_device_id sspm_match[] = {
	{ .compatible = "mediatek,mt6761-sspm" },
	{ }
};

static DEFINE_SIMPLE_DEV_PM_OPS(sspm_pm_ops, sspm_suspend, sspm_resume);

static struct platform_driver sspm_driver = {
	.probe = sspm_probe,
	.driver = {
		.name = "mt6761-sspm",
		.of_match_table = sspm_match,
		.pm = pm_sleep_ptr(&sspm_pm_ops),
		/* The marks are gone after the first use, so it cannot start twice. */
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(sspm_driver);
