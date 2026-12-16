/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_BOOT_H
#define F21_CAMERA_BOOT_H

#include "f21-camera-profile.h"

/*
 * Registration and open are metadata only. A queue reserves the shared
 * controller at VB2 start with a pending request. During the cold control
 * pass the reservation remains held while IMGO and frames.active stay off.
 * Every operation runs under cam->lock and returns with the receiver stopped.
 * Only the selected sensor can remain in standby until the next request.
 */
static bool f21_boot_owner(const struct f21_video_route *route)
{
	const struct f21_camera *cam = route->cam;
	const struct f21_frame_stream *s = &cam->frames;

	return !cam->removing && cam->video && s->peer && s->reserved &&
	       route == &s->route[!s->rear] && route->rear == s->rear;
}

static int f21_boot_idle(struct f21_camera *cam)
{
	unsigned int i;

	if (cam->sleeping || cam->fault || cam->hold_power || cam->retained || cam->exposed ||
	    cam->frames.fast ||
	    cam->dest.attempted || !f21_sv_irq_isolated(cam))
		return -EIO;
	if (cam->standby_parent) {
		if (cam->standby_deadline && ktime_get_ns() >= cam->standby_deadline)
			return f21_standby_release(cam);
		return f21_standby_ready(cam);
	}
	for (i = 0; i < ARRAY_SIZE(cam->rails); ++i) {
		int ret = regulator_is_enabled(cam->rails[i].consumer);

		if (ret)
			return ret < 0 ? ret : -EBUSY;
	}
	return 0;
}

static int f21_boot_start(void *ctx)
{
	struct f21_video_route *route = ctx;
	struct f21_camera *cam = route->cam;
	struct f21_frame_stream *s = &cam->frames;
	int ret;

	guard(mutex)(&cam->lock);
	if (cam->sleeping || cam->removing || !cam->video || !s->peer || route != &s->route[!route->rear])
		return -ENODEV;
	if (s->reserved || s->active)
		return -EBUSY;
	ret = f21_boot_idle(cam);
	if (ret)
		return ret;
	if (route->qualified && !cam->baseline[!route->rear])
		return -EIO;
	s->reserved = true;
	s->rear = route->rear;
	s->active = route->qualified;
	s->cold_sequence = s->sequence;
	dev_dbg(cam->dev, "auto-start port=%u cold=%u seq=%llu\n",
		 !route->rear, !route->qualified, s->sequence);
	return 0;
}

/*
 * Never touch a peer's I2C client. f21_check still asserts both resets
 * and power-down pins and restores the shared rails and TG parent.
 * The selected packed control repeats identification, standby, receiver,
 * geometry, canary and shutdown checks with IMGO disabled.
 */
static int f21_boot_control(struct f21_video_route *route)
{
	struct f21_camera *cam = route->cam;
	unsigned int port = !route->rear;
	int id = route->rear ? f21_rear.id : f21_front.id;
	int result;
	int ret;

	if (cam->frames.active || !f21_boot_owner(route))
		return -EBUSY;
	cam->baseline[port] = false;
	ret = f21_check(cam, port, f21_read_id);
	if (ret)
		return ret;
	if (cam->port[port].id != id || cam->selected != &cam->port[port] ||
	    f21_boot_idle(cam))
		return -EIO;
	result = f21_receiver_cycle(cam->dev, port, false);
	if (result || !cam->baseline[port] || !cam->set_packing ||
	    cam->two_pixels || cam->capture || cam->targets || cam->samples != 20 ||
	    cam->busy || cam->pending || cam->other_set || cam->mirror ||
	    cam->port[port].id != id || cam->selected != &cam->port[port] ||
	    f21_boot_idle(cam))
		return result < 0 ? result : -EIO;
	dev_dbg(cam->dev, "auto-control port=%u id=%04x seq=%llu\n",
		 port, id, cam->frames.sequence);
	return 0;
}

/*
 * One cold control and two scrubbed frames, each followed by a worker
 * cancellation point. The third frame reuses the first slot and can be
 * delivered only after the same complete drain, snapshot and scrub checks.
 * Interrupted warm-up restarts on the next request, preserving slot parity.
 */
static int f21_boot_prepare(void *ctx)
{
	struct f21_video_route *route = ctx;
	struct f21_camera *cam = route->cam;
	struct f21_frame_stream *s = &cam->frames;
	u64 before, stamp;
	void *image;
	int ret;

	guard(mutex)(&cam->lock);
	if (!f21_boot_owner(route))
		return -ENODEV;
	/* A queued worker can acquire the lock after system suspend.
	 * Fail this queue without latching a permanent hardware fault.
	 */
	if (cam->sleeping)
		return -EBUSY;
	ret = f21_boot_idle(cam);
	if (ret)
		goto fail;
	if (route->qualified) {
		if (s->active && cam->baseline[!route->rear])
			return 0;
		ret = -EIO;
		goto fail;
	}
	if (!s->active) {
		ret = f21_boot_control(route);
		if (ret)
			goto fail;
		s->active = true;
		return 1;
	}
	before = s->sequence;
	if (before - s->cold_sequence == 2)
		return 0;
	if (before - s->cold_sequence > 2) {
		ret = -EIO;
		goto fail;
	}
	ret = f21_frame_step(cam, &image, &stamp);
	if (ret)
		goto fail;
	kvfree_sensitive(image, f21_frame_span(route->rear));
	if (s->sequence == before + 1 && stamp && !f21_boot_idle(cam))
		return 1;
	ret = -EIO;
fail:
	f21_standby_release(cam);
	cam->fault = true;
	return ret;
}

static int f21_boot_frame(void *ctx, void *dst, size_t capacity, u64 *stamp)
{
	struct f21_video_route *route = ctx;
	struct f21_camera *cam = route->cam;
	struct f21_frame_stream *s = &cam->frames;
	unsigned int bytes = route->rear ? F21_REAR_BYTES : F21_PACKED_BYTES;
	size_t span = f21_frame_span(route->rear);
	void *image;
	u64 before;
	int ret;

	if (!dst || !stamp || capacity < bytes)
		return -EINVAL;
	*stamp = 0;
	guard(mutex)(&cam->lock);
	if (!f21_boot_owner(route) || !s->active)
		return -ENODEV;
	before = s->sequence;
	if (!route->qualified && before - s->cold_sequence != 2)
		return -EBUSY;
	/* Recheck at admission even if the timer is queued behind this mutex. */
	if (cam->sleeping)
		return -EBUSY;
	if (cam->standby_parent) {
		if (ktime_get_ns() >= cam->standby_deadline) {
			ret = f21_standby_release(cam);
			if (ret)
				goto fail;
		} else {
			/* The idle deadline covers admission, not capture time.
			 * Rearm after packing or drop the vote on failure.
			 */
			cam->standby_deadline = 0;
			cancel_delayed_work(&cam->standby_expiry);
		}
	}
	/* Only the three completed captures on this route qualify it. */
	s->fast = route->qualified;
	ret = f21_frame_step(cam, &image, stamp);
	s->fast = false;
	if (ret)
		goto fail;
	if (!*stamp || s->sequence != before + 1 || !s->slot[0].page ||
	    !s->slot[1].page || f21_boot_idle(cam)) {
		kvfree_sensitive(image, span);
		ret = -EIO;
		goto fail;
	}
	ret = f21_pack_raw10(route->rear,
			     route->rear ? F21_REAR_PACKING : F21_FRONT_PACKING,
			     image, span, dst, capacity);
	if (ret < 0 || (unsigned int)ret != bytes) {
		kvfree_sensitive(image, span);
		goto fail;
	}
	if (cam->standby_parent) {
		memzero_explicit(image, span);
		s->snapshot = image;
		s->snapshot_size = span;
		f21_standby_arm(cam);
	} else {
		kvfree_sensitive(image, span);
	}
	route->qualified = true;
	return ret;
fail:
	f21_standby_release(cam);
	cam->fault = true;
	*stamp = 0;
	return ret < 0 ? ret : -EIO;
}

static const struct f21_capture_ops f21_boot_ops = {
	.start = f21_boot_start,
	.prepare = f21_boot_prepare,
	.frame = f21_boot_frame,
	.stop = f21_video_stop,
};

static struct f21_capture *f21_boot_node(struct f21_camera *cam, bool rear)
{
	struct f21_video_route *route = &cam->frames.route[!rear];
	struct v4l2_fract period = {
		.numerator = rear ? F21_REAR_INTERVAL_MS : F21_FRONT_INTERVAL_MS,
		.denominator = 1000,
	};

	*route = (struct f21_video_route){ .cam = cam, .rear = rear };
	return f21_capture_register(cam->dev, rear ? "F21 SP5508 rear" : "F21 OV02B10 front",
				    rear, rear ? V4L2_PIX_FMT_SGRBG10P : V4L2_PIX_FMT_SBGGR10P,
				    period, &f21_boot_ops, route);
}

static int f21_boot_register(struct f21_camera *cam)
{
	struct f21_capture *front, *rear;

	if (F21_FRONT_PACKING != F21_RAW10_LE || F21_REAR_PACKING != F21_RAW10_LE ||
	    !F21_FRONT_INTERVAL_MS || !F21_REAR_INTERVAL_MS)
		return -EOPNOTSUPP;
	front = f21_boot_node(cam, false);
	if (IS_ERR(front))
		return PTR_ERR(front);
	rear = f21_boot_node(cam, true);
	if (IS_ERR(rear)) {
		/* Neither queue can start until both pointers are committed. */
		f21_capture_unregister(front);
		return PTR_ERR(rear);
	}
	guard(mutex)(&cam->lock);
	cam->video = front;
	cam->frames.peer = rear;
	dev_info(cam->dev, "auto-ready front_ms=%u rear_ms=%u profile=%s\n",
		 F21_FRONT_INTERVAL_MS, F21_REAR_INTERVAL_MS, F21_PROFILE_SHA256);
	return 0;
}

#endif
