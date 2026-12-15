// SPDX-License-Identifier: GPL-2.0-only
/*
 * F21 Pro GNSS byte stream over the shared MT6761 STP transport.
 * ABI reference: MediaTek 4.19 connectivity/gps/stp_chrdev_gps.c
 * at 032680ae0e12609682d8338738559392d79cbb1b and F21 USA 6.1.3 mnld.
 */
#include <dt-bindings/pinctrl/mt65xx.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/kfifo.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>

#include "mt6761-gps.h"
#include "mt6761-stp.h"

struct mt6761_gps {
	struct miscdevice misc;
	struct mt6761_gps_port port;
	struct kref refs;
	struct mutex lifecycle;
	struct mutex reader;
	struct mutex writer;
	struct kfifo rx;
	wait_queue_head_t wait;
	atomic_t error;
	atomic_t writable;
	bool opened;
	u16 hw;
	u16 rom;
	u32 lna_pin;
};

/* STP dispatch serializes producers. Never wait for a user copy or a
 * power transition on this path: the same worker delivers WMT replies.
 */
void mt6761_gps_fault(struct mt6761_gps *gps, int error)
{
	atomic_cmpxchg(&gps->error, 0, error < 0 && error != -EAGAIN ? error : -EIO);
	wake_up_interruptible_all(&gps->wait);
}

void mt6761_gps_receive(struct mt6761_gps *gps, const u8 *buf, unsigned int len)
{
	if (atomic_read(&gps->error))
		return;
	if (len > kfifo_avail(&gps->rx)) {
		mt6761_gps_fault(gps, -EOVERFLOW);
		return;
	}
	kfifo_in(&gps->rx, buf, len);
	wake_up_interruptible(&gps->wait);
}

void mt6761_gps_writable(struct mt6761_gps *gps)
{
	atomic_set(&gps->writable, 1);
	wake_up_interruptible(&gps->wait);
}

static void gps_free(struct kref *ref)
{
	kfree(container_of(ref, struct mt6761_gps, refs));
}

static int gps_open(struct inode *inode, struct file *file)
{
	struct mt6761_gps *gps = container_of(file->private_data, struct mt6761_gps, misc);
	int ret;

	mutex_lock(&gps->lifecycle);
	if (gps->opened) {
		ret = -EBUSY;
		goto out;
	}
	ret = kfifo_alloc(&gps->rx, SZ_32K, GFP_KERNEL);
	if (ret)
		goto out;
	atomic_set(&gps->error, 0);
	atomic_set(&gps->writable, 1);
	ret = gps->port.open(gps->port.owner, gps, &gps->hw, &gps->rom);
	if (ret) {
		kfifo_free(&gps->rx);
		goto out;
	}
	kref_get(&gps->refs);
	gps->opened = true;
	file->private_data = gps;
	stream_open(inode, file);
out:
	mutex_unlock(&gps->lifecycle);
	return ret;
}

static int gps_release(struct inode *inode, struct file *file)
{
	struct mt6761_gps *gps = file->private_data;
	int ret = 0;

	mutex_lock(&gps->lifecycle);
	if (gps->port.owner)
		ret = gps->port.close(gps->port.owner);
	gps->opened = false;
	kfifo_free(&gps->rx);
	mutex_unlock(&gps->lifecycle);
	kref_put(&gps->refs, gps_free);
	return ret;
}

static int gps_lock(struct file *file, struct mutex *lock)
{
	if (file->f_flags & O_NONBLOCK)
		return mutex_trylock(lock) ? 0 : -EAGAIN;
	return mutex_lock_interruptible(lock) ? -ERESTARTSYS : 0;
}

static ssize_t gps_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct mt6761_gps *gps = file->private_data;
	unsigned int copied = 0;
	int ret;

	if (!count)
		return 0;
	ret = gps_lock(file, &gps->reader);
	if (ret)
		return ret;
	for (;;) {
		ret = atomic_read(&gps->error);
		if (ret)
			break;
		if (!kfifo_is_empty(&gps->rx)) {
			ret = kfifo_to_user(&gps->rx, buf, min_t(size_t, count, SZ_32K), &copied);
			break;
		}
		if (file->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			break;
		}
		ret = wait_event_interruptible(gps->wait, atomic_read(&gps->error) ||
					       !kfifo_is_empty(&gps->rx));
		if (ret)
			break;
	}
	mutex_unlock(&gps->reader);
	return copied ? (ssize_t)copied : ret;
}

static ssize_t gps_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct mt6761_gps *gps = file->private_data;
	u8 *data;
	int ret;

	if (!count)
		return 0;
	/* One STP header and CRC per write. Return a short count for large writes. */
	count = min_t(size_t, count, MT6761_STP_TX_MAX - 6);
	data = memdup_user(buf, count);
	if (IS_ERR(data))
		return PTR_ERR(data);
	ret = gps_lock(file, &gps->writer);
	if (ret) {
		kfree(data);
		return ret;
	}
	for (;;) {
		ret = gps_lock(file, &gps->lifecycle);
		if (ret)
			break;
		ret = atomic_read(&gps->error);
		if (!ret) {
			/* Arm before send so a racing window update is retained. */
			atomic_set(&gps->writable, 0);
			ret = gps->port.send(gps->port.owner, data, count);
			if (ret != -EAGAIN)
				mt6761_gps_writable(gps);
		}
		mutex_unlock(&gps->lifecycle);
		if (ret != -EAGAIN || (file->f_flags & O_NONBLOCK))
			break;
		ret = wait_event_interruptible(gps->wait, atomic_read(&gps->error) ||
					       atomic_read(&gps->writable));
		if (ret)
			break;
	}
	mutex_unlock(&gps->writer);
	kfree(data);
	return ret;
}

static __poll_t gps_poll(struct file *file, poll_table *wait)
{
	struct mt6761_gps *gps = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &gps->wait, wait);
	if (atomic_read(&gps->error))
		return EPOLLERR | EPOLLHUP;
	if (!kfifo_is_empty(&gps->rx))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (atomic_read(&gps->writable))
		mask |= EPOLLOUT | EPOLLWRNORM;
	return mask;
}

static long gps_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct mt6761_gps *gps = file->private_data;
	u32 __user *out = (u32 __user *)arg;

	switch (cmd) {
	case 7: /* COMBO_IOC_GPS_IC_HW_VERSION */
		return put_user((u32)gps->hw, out);
	case 8: /* COMBO_IOC_GPS_IC_FW_VERSION */
		return put_user((u32)gps->rom, out);
	case 9: /* COMBO_IOC_D1_EFUSE_GET */
	case 10: /* COMBO_IOC_RTC_FLAG */
		/*
		 * The F21 GPS ABI has no D1 fuse read on MT6761 and
		 * reports no RTC loss, even on the first query. Both
		 * return a scalar without writing to the caller.
		 */
		return 0;
	case 11: /* COMBO_IOC_CO_CLOCK_FLAG */
		/* F21 WMT_SOC.cfg selects the shared XO. Unlike the pin
		 * query, this ABI returns the flag as the syscall result.
		 */
		return 1;
	case 13: /* COMBO_IOC_WMT_STATUS */
		return atomic_read(&gps->error);
	case 16: /* COMBO_IOC_GET_GPS_LNA_PIN */
		return put_user(gps->lna_pin, out);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations gps_ops = {
	.owner = THIS_MODULE,
	.open = gps_open,
	.release = gps_release,
	.read = gps_read,
	.write = gps_write,
	.poll = gps_poll,
	.unlocked_ioctl = gps_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void gps_unregister(void *data)
{
	struct mt6761_gps *gps = data;

	misc_deregister(&gps->misc);
	mutex_lock(&gps->lifecycle);
	if (gps->opened) {
		mt6761_gps_fault(gps, -ENODEV);
		gps->port.close(gps->port.owner);
	}
	gps->port.owner = NULL;
	mutex_unlock(&gps->lifecycle);
	kref_put(&gps->refs, gps_free);
}

/* Match 4.19 mtk_wcn_consys_hw.c, including its absent-pin sentinel.
 * The GPIO belongs to pinctrl. Inspect the mux without requesting it.
 */
static u32 gps_lna_pin(struct device_node *node)
{
	struct device_node *state, *pins;
	char name[24];
	int index, ret;
	u32 mux;

	index = of_property_match_string(node, "pinctrl-names", "gps_lna_state_init");
	if (index < 0)
		return U32_MAX;
	snprintf(name, sizeof(name), "pinctrl-%d", index);
	state = of_parse_phandle(node, name, 0);
	if (!state)
		return U32_MAX;
	pins = of_get_child_by_name(state, "pins_cmd_dat");
	of_node_put(state);
	if (!pins)
		return U32_MAX;
	ret = of_property_read_u32(pins, "pinmux", &mux);
	if (ret)
		ret = of_property_read_u32(pins, "pins", &mux);
	of_node_put(pins);
	return ret ? U32_MAX : MTK_GET_PIN_NO(mux);
}

int mt6761_gps_register(struct device *dev, const struct mt6761_gps_port *port)
{
	struct mt6761_gps *gps;
	int ret;

	gps = kzalloc(sizeof(*gps), GFP_KERNEL);
	if (!gps)
		return -ENOMEM;
	kref_init(&gps->refs);
	mutex_init(&gps->lifecycle);
	mutex_init(&gps->reader);
	mutex_init(&gps->writer);
	init_waitqueue_head(&gps->wait);
	gps->port = *port;
	gps->lna_pin = gps_lna_pin(dev->of_node);
	gps->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR, .name = "stpgps", .fops = &gps_ops,
		.parent = dev, .mode = 0600,
	};
	ret = misc_register(&gps->misc);
	if (ret) {
		kfree(gps);
		return ret;
	}
	return devm_add_action_or_reset(dev, gps_unregister, gps);
}
