/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_FAST_H
#define F21_CAMERA_FAST_H

/*
 * Optional per-sensor acquisition after three full stopped captures. All
 * addresses, masks and power votes remain under the original camera lock.
 * No memory in either DMA slot is read or written by these helpers.
 */
static int f21_fast_armed(struct f21_camera *cam)
{
	struct regmap *map = dev_get_regmap(cam->dest_larb, NULL);
	unsigned int port = MTK_M4U_TO_PORT(M4U_PORT_CAM_IMGO_S);
	unsigned int i;
	unsigned int index = !cam->frames.rear;
	int id = index ? f21_front.id : f21_rear.id;

	if (!map || !cam->frames.active || !cam->frames.fast || cam->frames.sequence < 3 ||
	    !cam->timing || !cam->set_packing || cam->two_pixels ||
	    !cam->capture || !cam->exposed || !cam->baseline[index] ||
	    cam->selected != &cam->port[index] || cam->port[index].id != id ||
	    cam->samples != 3 || cam->events || cam->busy || cam->pending ||
	    cam->other_set || cam->mirror || !f21_sv_irq_isolated(cam))
		return -EBUSY;
	/* No sensor stream yet. Keep INT for the second stale-event check. */
	for (i = 0; i < 4; ++i) {
		u32 busy, pending;

		usleep_range(1000, 1050);
		if (regmap_read(map, 0, &busy) ||
		    regmap_read(map, 0x280 + port * 4, &pending) || busy || pending ||
		    readl(cam->sv + 0x44c) != 0x102 || readl(cam->sv + 0x448) ||
		    readl(cam->sv + 8) != F21_SV_FRAME_EVENTS || readl(cam->sv + 0x20c) ||
		    !f21_sv_matches(cam->sv, &cam->dest))
			return -EIO;
	}
	return f21_sv_irq_isolated(cam) ? 0 : -EIO;
}

static u32 f21_fast_complete(const struct f21_frame_stream *s)
{
	/* TG_FRMSIZE_ST measured on F21, including the extra line at DONE. */
	return s->rear ? 0x0a200799 : 0x064004b1;
}

/* Bracket the read-to-clear INT observation without consuming it twice. */
static bool f21_fast_same_start(struct f21_camera *cam, u32 state)
{
	return state == cam->frames.edge &&
	       readl(cam->sv + 0x448) == f21_fast_complete(&cam->frames) &&
	       readl(cam->sv + 0x44c) == state;
}

/*
 * Each half observes VS + SOF, a live TG bit-2 transition, then a new
 * PASS1_DONE with the measured sensor frame size. Do not synthesize a
 * completion from the TG value, WCNT or a previous status read. The
 * peripheral interrupt register is read-to-clear. Merge every successful
 * poll with its corresponding sample. Every error still takes full stop.
 */
static int f21_fast_window(struct f21_camera *cam, unsigned int n)
{
	struct f21_frame_stream *s = &cam->frames;
	struct regmap *map = dev_get_regmap(cam->dest_larb, NULL);
	unsigned int port = MTK_M4U_TO_PORT(M4U_PORT_CAM_IMGO_S);
	u64 begin = ktime_get_ns(), now = begin;
	u64 last_clear = 0;
	const u32 partial = s->rear ? 0x0a200000 : 0x06400000;
	const u32 complete = f21_fast_complete(s);
	const u64 total = 222000000, budget = 74000000;
	const unsigned int limit = budget / 500000;
	u32 seen = 0, state = 0, size = 0, status = 0;
	unsigned int polls = 0;
	bool single_done = false;
	int ret = -ETIMEDOUT;

	if (!map || n < 2 || n > 7 || !s->active || !s->fast || s->latched ||
	    !cam->capture || !cam->dest.streaming || !f21_sv_irq_isolated(cam))
		return -EIO;
	if (n == 2) {
		s->next_sof = 0;
		s->acquire = begin;
	}
	while (polls < limit && now - begin < budget && now - s->acquire < total) {
		u32 outstanding;
		bool event, following;
		u64 sampled = 0;

		state = readl(cam->sv + 0x44c);
		size = readl(cam->sv + 0x448);
		/* Bound the age of the next event from before this clear. */
		if (n == 4)
			sampled = ktime_get_ns();
		status = readl(cam->sv + 0xc);
		/*
		 * Size can settle at the next SOF. Only a distinct status read
		 * after one isolated DONE can supply the next start. Mixed
		 * 0x481 reads do not establish order, so keep waiting normally.
		 */
		following = n == 4 && single_done && status == 0x81;
		if (n == 4 && status)
			single_done = !seen && status == 0x400;
		seen |= status;
		polls++;
		if (state == U32_MAX || (seen & ~F21_SV_FRAME_EVENTS) ||
		    (size && size != partial && size != complete) ||
		    readl(cam->sv + 8) != F21_SV_FRAME_EVENTS ||
		    readl(cam->sv + 0x20c) || !f21_sv_matches(cam->sv, &cam->dest) ||
		    regmap_read(map, 0x280 + port * 4, &outstanding) || outstanding == U32_MAX) {
			ret = -EIO;
			break;
		}
		/*
		 * Consume that observed VS + SOF once, only on a fresh,
		 * empty latch with the same complete size and live TG.
		 * Discard it after two polling periods, even if preempted.
		 * The next TG transition and DONE still require new reads.
		 */
		if (n == 5 && polls == 1 && s->next_sof) {
			if (!status && s->next_sof == 0x81 && size == complete &&
			    f21_fast_same_start(cam, state) &&
			    ktime_get_ns() - s->next_sof_ns < 1000000)
				seen = s->next_sof;
			s->next_sof = 0;
		}
		if (n == 2 || n == 5)
			event = (seen & 0x81) == 0x81 && size;
		else if (n == 3 || n == 6)
			/* Prove the latch cleared before accepting another DONE. */
			event = !status && ((state ^ s->edge) & BIT(2));
		else
			event = (seen & 0x400) && size == complete;
		if (event && size && (state & ~0xff0004U) == 0x203) {
			now = ktime_get_ns();
			if (now - begin >= budget || now - s->acquire >= total)
				break;
			if (n == 2 || n == 5 || following)
				s->edge = state;
			if (following && f21_fast_same_start(cam, state)) {
				s->next_sof_ns = last_clear;
				s->next_sof = status;
			}
			ret = f21_sv_irq_isolated(cam) ? 0 : -EIO;
			break;
		}
		last_clear = sampled;
		now = ktime_get_ns();
		if (now - begin >= budget || now - s->acquire >= total)
			break;
		fsleep(500);
		now = ktime_get_ns();
	}
	if (ret)
		cam->events |= seen;
	else {
		s->latched = seen;
	}
	dev_dbg(cam->dev, "sv0-fast n=%u polls=%u ns=%llu total=%llu status=%x last=%x size=%x tg=%x rc=%d\n",
		 n, polls, now - begin, now - s->acquire, seen, status, size, state, ret);
	return ret;
}

#endif
