// SPDX-License-Identifier: GPL-2.0-only
/* F21 AAL requests live in the refcounted manager, independently of KMS. */
#include <linux/sched.h>
#include <linux/uaccess.h>
#include "mt6761_aal_service.h"

void mt6761_service_init(struct mt6761_aal_service *service, void *owner,
			 struct mutex *transfer_lock,
			 int (*run)(void *owner, struct mt6761_aal_request *request))
{
	mutex_init(&service->lock);
	init_waitqueue_head(&service->wait);
	atomic64_set(&service->samples, 0);
	atomic64_set(&service->epoch, 0);
	service->owner = owner;
	service->transfer_lock = transfer_lock;
	service->run = run;
}

/* Notify only after the interrupt has published the entire histogram. */
void mt6761_service_sample(struct mt6761_aal_service *service)
{
	atomic64_inc_return(&service->samples);
	wake_up_interruptible(&service->wait);
}

/* A close followed immediately by reopen must still cancel old waiters. */
void mt6761_service_stop(struct mt6761_aal_service *service)
{
	atomic64_inc_return(&service->epoch);
	wake_up_interruptible(&service->wait);
}

/* Call outside the DSI and CRTC locks, before releasing the route owner. */
void mt6761_service_disconnect(struct mt6761_aal_service *service)
{
	mutex_lock(&service->lock);
	service->owner = NULL;
	service->transfer_lock = NULL;
	mt6761_service_stop(service);
	mutex_unlock(&service->lock);
}

static int mt6761_service_run(struct mt6761_aal_service *service,
			       struct mt6761_aal_request *req, s64 epoch)
{
	int ret;

	mutex_lock(&service->lock);
	if (!service->owner) {
		ret = -ENODEV;
		goto out;
	}

	/* Bridge close increments epoch while holding transfer_lock. Check
	 * only after acquiring it, before the callback takes the CRTC lock.
	 */
	mutex_lock(service->transfer_lock);
	if (epoch != atomic64_read(&service->epoch))
		ret = -EHOSTDOWN;
	else
		ret = service->run(service->owner, req);
	mutex_unlock(service->transfer_lock);
out:
	mutex_unlock(&service->lock);
	return ret;
}

static long mt6761_service_hist(struct mt6761_aal_service *service,
				 struct mt6761_aal_request *req, s64 epoch,
				 void __user *arg)
{
	s64 samples;
	int ret;

	/* The route takes a nonblocking snapshot. An IRQ between snapshot
	 * and sleep changes the sequence and prevents a lost wakeup.
	 */
	for (;;) {
		samples = atomic64_read(&service->samples);
		ret = mt6761_service_run(service, req, epoch);
		if (ret != -EAGAIN)
			break;
		ret = wait_event_interruptible(service->wait,
				atomic64_read(&service->samples) != samples ||
				atomic64_read(&service->epoch) != epoch);
		if (ret)
			return ret;
	}
	if (ret)
		return ret;
	if (copy_to_user(arg, &req->hist, sizeof(req->hist)))
		return -EFAULT;

	/* The user received this sample. A close or replacement sample
	 * during the copy must not consume the next generation.
	 */
	req->ack = true;
	mt6761_service_run(service, req, epoch);
	return 0;
}

long mt6761_service_ioctl(struct mt6761_aal_service *service, unsigned int cmd,
			  void __user *arg)
{
	struct mt6761_aal_request req = { .cmd = cmd };
	s64 epoch = atomic64_read(&service->epoch);

	switch (cmd) {
	case MT6761_AAL_EVENTCTL:
	case MT6761_AAL_SMART_BACKLIGHT:
		if (copy_from_user(&req.value, arg, sizeof(req.value)))
			return -EFAULT;
		break;
	case MT6761_AAL_INIT_REG:
		if (copy_from_user(&req.init, arg, sizeof(req.init)))
			return -EFAULT;
		break;
	case MT6761_AAL_SET_PARAM:
		if (copy_from_user(&req.param, arg, sizeof(req.param)))
			return -EFAULT;
		break;
	case MT6761_AAL_GET_HIST:
		return mt6761_service_hist(service, &req, epoch, arg);
	case MT6761_AAL_GET_SIZE:
		/* The original endpoint rejects this without touching arg. */
		break;
	default:
		return -ENOTTY;
	}
	return mt6761_service_run(service, &req, epoch);
}
