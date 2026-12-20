// SPDX-License-Identifier: GPL-2.0-only
/* F21 front sensor single-plane packed Bayer capture. */
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "f21-capture.h"

enum f21_state {
	F21_IDLE,	/* Accept buffers before VB2 starts the stream. */
	F21_LIVE,
	F21_ENDING,	/* STREAMOFF owns hardware shutdown. */
	F21_FAILED,	/* Worker owns hardware shutdown. */
};

struct f21_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head entry;
	struct f21_settings settings;
};

struct f21_capture {
	struct v4l2_device v4l2;
	struct video_device video;
	struct vb2_queue queue;
	/* VB2 operations and owner release. The worker never takes this. */
	struct mutex lock;
	/* Protect the FIFO and the stream state, including stop ownership. */
	struct mutex pending_lock;
	struct list_head pending;
	struct work_struct work;
	enum f21_state state;
	u32 sequence;
	u64 last_timestamp;
	u32 format;
	u32 width, height, stride, bytes;
	struct v4l2_fract interval;
	bool rear;
	struct f21_settings settings;
	struct f21_capture_ops ops;
	void *ctx;
};

static void f21_flush(struct f21_capture *cam, enum vb2_buffer_state state)
{
	struct f21_buffer *buf, *tmp;

	lockdep_assert_held(&cam->pending_lock);
	list_for_each_entry_safe(buf, tmp, &cam->pending, entry) {
		list_del(&buf->entry);
		vb2_set_plane_payload(&buf->vb.vb2_buf, 0, 0);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static void f21_work(struct work_struct *work)
{
	struct f21_capture *cam = container_of(work, struct f21_capture, work);
	struct f21_buffer *buf;
	struct vb2_buffer *vb;
	u64 timestamp;
	int ret;

	for (;;) {
		mutex_lock(&cam->pending_lock);
		if (cam->state != F21_LIVE || list_empty(&cam->pending)) {
			mutex_unlock(&cam->pending_lock);
			return;
		}
		buf = list_first_entry(&cam->pending, struct f21_buffer, entry);
		list_del(&buf->entry);
		cam->settings = buf->settings;
		mutex_unlock(&cam->pending_lock);

		vb = &buf->vb.vb2_buf;
		timestamp = 0;
		ret = cam->ops.prepare ? cam->ops.prepare(cam->ctx) : 0;
		/* STREAMOFF may have taken ownership during a successful
		 * prepare. Check admission before committing to a frame.
		 * A later stop still joins the bounded capture as usual.
		 */
		mutex_lock(&cam->pending_lock);
		if (cam->state != F21_LIVE) {
			list_add(&buf->entry, &cam->pending);
			mutex_unlock(&cam->pending_lock);
			return;
		}
		if (ret > 0) {
			/* Preserve FIFO. STREAMOFF joins us before flushing this list. */
			list_add(&buf->entry, &cam->pending);
			mutex_unlock(&cam->pending_lock);
			cond_resched();
			continue;
		}
		mutex_unlock(&cam->pending_lock);
		if (!ret)
			ret = cam->ops.frame(cam->ctx, vb2_plane_vaddr(vb, 0),
					     cam->bytes, &timestamp);
		mutex_lock(&cam->pending_lock);
		if (cam->state != F21_LIVE) {
			/* Teardown raced the copy. Discard it even on success. */
			vb2_set_plane_payload(vb, 0, 0);
			vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
			mutex_unlock(&cam->pending_lock);
			return;
		}
		if (ret != cam->bytes || timestamp <= cam->last_timestamp ||
		    timestamp > ktime_get_ns()) {
			/* Block submissions before waking any waiter. */
			cam->state = F21_FAILED;
			vb2_queue_error(&cam->queue);
			list_add_tail(&buf->entry, &cam->pending);
			f21_flush(cam, VB2_BUF_STATE_ERROR);
			mutex_unlock(&cam->pending_lock);
			cam->ops.stop(cam->ctx);
			return;
		}
		cam->last_timestamp = timestamp;
		vb->timestamp = timestamp;
		buf->vb.sequence = cam->sequence++;
		buf->vb.field = V4L2_FIELD_NONE;
		vb2_set_plane_payload(vb, 0, cam->bytes);
		vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
		mutex_unlock(&cam->pending_lock);
		cond_resched();
	}
}

static int f21_setup(struct vb2_queue *q, unsigned int *count,
		     unsigned int *planes, unsigned int sizes[], struct device *devs[])
{
	struct f21_capture *cam = vb2_get_drv_priv(q);

	if (*planes && (*planes != 1 || sizes[0] < cam->bytes))
		return -EINVAL;
	*planes = 1;
	sizes[0] = cam->bytes;
	return 0;
}

static int f21_prepare(struct vb2_buffer *vb)
{
	struct f21_capture *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->bytes || !vb2_plane_vaddr(vb, 0))
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, 0);
	return 0;
}

static void f21_queue(struct vb2_buffer *vb)
{
	struct f21_capture *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct f21_buffer *buf = container_of(to_vb2_v4l2_buffer(vb), struct f21_buffer, vb);

	mutex_lock(&cam->pending_lock);
	if (cam->state == F21_IDLE || cam->state == F21_LIVE) {
		list_add_tail(&buf->entry, &cam->pending);
		if (cam->state == F21_LIVE)
			schedule_work(&cam->work);
	} else {
		vb2_set_plane_payload(vb, 0, 0);
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
	}
	mutex_unlock(&cam->pending_lock);
}

static int f21_start(struct vb2_queue *q, unsigned int count)
{
	struct f21_capture *cam = vb2_get_drv_priv(q);
	int ret = cam->ops.start(cam->ctx);

	mutex_lock(&cam->pending_lock);
	if (ret) {
		f21_flush(cam, VB2_BUF_STATE_QUEUED);
	} else {
		cam->sequence = 0;
		cam->last_timestamp = 0;
		cam->state = F21_LIVE;
		schedule_work(&cam->work);
	}
	mutex_unlock(&cam->pending_lock);
	return ret;
}

static void f21_stop(struct vb2_queue *q)
{
	struct f21_capture *cam = vb2_get_drv_priv(q);
	bool shutdown;

	mutex_lock(&cam->pending_lock);
	shutdown = cam->state == F21_LIVE;
	cam->state = F21_ENDING;
	mutex_unlock(&cam->pending_lock);

	/* Join any fatal shutdown before releasing the callback context. */
	cancel_work_sync(&cam->work);
	if (shutdown)
		cam->ops.stop(cam->ctx);

	mutex_lock(&cam->pending_lock);
	f21_flush(cam, VB2_BUF_STATE_ERROR);
	cam->state = F21_IDLE;
	mutex_unlock(&cam->pending_lock);
}

static const struct vb2_ops f21_queue_ops = {
	.queue_setup = f21_setup,
	.buf_prepare = f21_prepare,
	.buf_queue = f21_queue,
	.start_streaming = f21_start,
	.stop_streaming = f21_stop,
};

static int f21_query(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct f21_capture *cam = video_drvdata(file);

	strscpy(cap->driver, "f21-capture");
	strscpy(cap->card, cam->video.name);
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(cam->video.dev_parent));
	return 0;
}

static int f21_enum(struct file *file, void *fh, struct v4l2_fmtdesc *desc)
{
	struct f21_capture *cam = video_drvdata(file);

	if (desc->index)
		return -EINVAL;
	desc->pixelformat = cam->format;
	return 0;
}

static int f21_sizes(struct file *file, void *fh, struct v4l2_frmsizeenum *size)
{
	struct f21_capture *cam = video_drvdata(file);

	if (size->index || size->pixel_format != cam->format)
		return -EINVAL;
	size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	size->discrete.width = cam->width;
	size->discrete.height = cam->height;
	return 0;
}

static int f21_intervals(struct file *file, void *fh, struct v4l2_frmivalenum *f)
{
	struct f21_capture *cam = video_drvdata(file);

	if (f->index || f->pixel_format != cam->format ||
	    f->width != cam->width || f->height != cam->height)
		return -EINVAL;
	f->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	f->discrete = cam->interval;
	return 0;
}

static int f21_parm(struct file *file, void *fh, struct v4l2_streamparm *p)
{
	struct f21_capture *cam = video_drvdata(file);

	if (p->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	p->parm.capture = (struct v4l2_captureparm) {
		.capability = V4L2_CAP_TIMEPERFRAME,
		.timeperframe = cam->interval,
	};
	return 0;
}

static int f21_format(struct file *file, void *fh, struct v4l2_format *f)
{
	struct f21_capture *cam = video_drvdata(file);

	f->fmt.pix = (struct v4l2_pix_format) {
		.width = cam->width,
		.height = cam->height,
		.pixelformat = cam->format,
		.field = V4L2_FIELD_NONE,
		.bytesperline = cam->stride,
		.sizeimage = cam->bytes,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	return 0;
}

static int f21_set(struct file *file, void *fh, struct v4l2_format *f)
{
	struct f21_capture *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;
	return f21_format(file, fh, f);
}

/* One handler per open, independent of the lifetime of the platform device. */
struct f21_file_controls {
	struct v4l2_ctrl_handler handler;
	struct v4l2_ctrl *pair[2];
};

static int f21_open(struct file *file)
{
	struct video_device *video = video_devdata(file);
	struct f21_capture *cam = video_get_drvdata(video);
	struct f21_file_controls *ctrl;
	struct v4l2_fh *fh;
	bool rear = cam->rear;
	int ret;

	ctrl = kzalloc(sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return -ENOMEM;
	ret = v4l2_ctrl_handler_init(&ctrl->handler, 2);
	if (ret)
		goto free;
	ctrl->pair[0] = v4l2_ctrl_new_std(&ctrl->handler, NULL, V4L2_CID_EXPOSURE,
					 rear ? 8 : 4, rear ? 1982 : 1212, 2,
					 rear ? 1590 : 538);
	ctrl->pair[1] = v4l2_ctrl_new_std(&ctrl->handler, NULL, V4L2_CID_ANALOGUE_GAIN,
					 16, rear ? 248 : 240, 1, rear ? 248 : 240);
	ret = ctrl->handler.error;
	if (ret)
		goto free;
	v4l2_ctrl_cluster(ARRAY_SIZE(ctrl->pair), ctrl->pair);

	fh = kzalloc(sizeof(*fh), GFP_KERNEL);
	if (!fh) {
		ret = -ENOMEM;
		goto free;
	}
	v4l2_fh_init(fh, video);
	fh->ctrl_handler = &ctrl->handler;
	v4l2_fh_add(fh, file);
	return 0;
free:
	v4l2_ctrl_handler_free(&ctrl->handler);
	kfree(ctrl);
	return ret;
}

static int f21_release(struct file *file)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct f21_file_controls *ctrl = container_of(fh->ctrl_handler,
						      struct f21_file_controls, handler);
	int ret;

	/* vb2 releases the queue and frees fh. The handler remains separate. */
	ret = vb2_fop_release(file);
	v4l2_ctrl_handler_free(&ctrl->handler);
	kfree(ctrl);
	return ret;
}

static int f21_qbuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	struct f21_capture *cam = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct f21_file_controls *ctrl = container_of(fh->ctrl_handler,
						      struct f21_file_controls, handler);
	struct vb2_buffer *vb;
	struct f21_buffer *buf;

	/* Freeze both committed values at QBUF, including pre-STREAMON buffers. */
	lockdep_assert_held(&cam->lock);
	if (cam->queue.owner != fh)
		return cam->queue.owner ? -EBUSY : -EINVAL;
	vb = vb2_get_buffer(&cam->queue, b->index);
	if (!vb || READ_ONCE(vb->state) != VB2_BUF_STATE_DEQUEUED)
		return -EINVAL;
	buf = container_of(to_vb2_v4l2_buffer(vb), struct f21_buffer, vb);
	mutex_lock(ctrl->handler.lock);
	buf->settings.lines = ctrl->pair[0]->cur.val;
	buf->settings.gain = ctrl->pair[1]->cur.val;
	mutex_unlock(ctrl->handler.lock);
	return vb2_ioctl_qbuf(file, priv, b);
}

int f21_capture_settings(struct f21_capture *cam, bool rear, struct f21_settings *settings)
{
	/* Only this worker may access the snapshot, including cold warmup steps. */
	if (!cam || current_work() != &cam->work || cam->rear != rear)
		return -EINVAL;
	*settings = cam->settings;
	return 0;
}

static const struct v4l2_ioctl_ops f21_ioctls = {
	.vidioc_querycap = f21_query,
	.vidioc_enum_fmt_vid_cap = f21_enum,
	.vidioc_enum_framesizes = f21_sizes,
	.vidioc_enum_frameintervals = f21_intervals,
	.vidioc_g_fmt_vid_cap = f21_format,
	.vidioc_try_fmt_vid_cap = f21_format,
	.vidioc_s_fmt_vid_cap = f21_set,
	.vidioc_g_parm = f21_parm,
	.vidioc_s_parm = f21_parm,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = f21_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations f21_fops = {
	.owner = THIS_MODULE,
	.open = f21_open,
	.release = f21_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static void f21_free(struct video_device *video)
{
	struct f21_capture *cam = video_get_drvdata(video);

	v4l2_device_unregister(&cam->v4l2);
	kfree(cam);
}

struct f21_capture *f21_capture_register(struct device *parent, const char *card,
					 bool rear, u32 format, struct v4l2_fract interval,
					 const struct f21_capture_ops *ops, void *ctx)
{
	struct f21_capture *cam;
	struct vb2_queue *q;
	struct video_device *v;
	int ret;

	if (!parent || !card || !card[0] || !ops || !ops->start || !ops->frame ||
	    !ops->stop || !interval.numerator || !interval.denominator)
		return ERR_PTR(-EINVAL);
	switch (format) {
	case V4L2_PIX_FMT_SBGGR10P:
	case V4L2_PIX_FMT_SGBRG10P:
	case V4L2_PIX_FMT_SGRBG10P:
	case V4L2_PIX_FMT_SRGGB10P:
		break;
	default:
		return ERR_PTR(-EINVAL);
	}

	cam = kzalloc(sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return ERR_PTR(-ENOMEM);
	cam->rear = rear;
	cam->ops = *ops;
	cam->ctx = ctx;
	cam->format = format;
	cam->width = rear ? 2592 : 1600;
	cam->height = rear ? 1944 : 1200;
	cam->stride = cam->width / 4 * 5;
	cam->bytes = cam->stride * cam->height;
	cam->interval = interval;
	mutex_init(&cam->lock);
	mutex_init(&cam->pending_lock);
	INIT_LIST_HEAD(&cam->pending);
	INIT_WORK(&cam->work, f21_work);
	strscpy(cam->v4l2.name, card);
	ret = v4l2_device_register(NULL, &cam->v4l2);
	if (ret)
		goto free;

	q = &cam->queue;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP;
	q->drv_priv = cam;
	q->buf_struct_size = sizeof(struct f21_buffer);
	q->ops = &f21_queue_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &cam->lock;
	q->dev = parent;
	q->min_queued_buffers = 1;
	ret = vb2_queue_init(q);
	if (ret)
		goto unregister;

	v = &cam->video;
	strscpy(v->name, card);
	v->dev_parent = parent;
	v->v4l2_dev = &cam->v4l2;
	v->fops = &f21_fops;
	v->ioctl_ops = &f21_ioctls;
	v->release = f21_free;
	v->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	v->queue = q;
	v->lock = &cam->lock;
	video_set_drvdata(v, cam);
	ret = video_register_device(v, VFL_TYPE_VIDEO, -1);
	if (!ret)
		return cam;
	vb2_queue_release(q);
unregister:
	v4l2_device_unregister(&cam->v4l2);
free:
	kfree(cam);
	return ERR_PTR(ret);
}

void f21_capture_unregister(struct f21_capture *cam)
{
	vb2_video_unregister_device(&cam->video);
}
