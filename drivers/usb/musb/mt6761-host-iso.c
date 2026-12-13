// SPDX-License-Identifier: GPL-2.0-only
/* One immutable QMU fragment per host ISO service interval.
 * Copyright 2026 alltechdev
 */
#include <linux/slab.h>
#include "musb_core.h"
#include "mt6761-host-iso.h"

/* Called in ring order. The backend has checked actual against the
 * immutable descriptor length and advances retired before this call.
 */
static void packet_done(struct mt6761_qmu_request *request, u32 index,
			u32 actual, int status)
{
	struct mt6761_iso_transfer *t = request->context;
	struct usb_iso_packet_descriptor *frame =
		&t->urb->iso_frame_desc[request->fragments[index].packet_index];

	frame->actual_length = actual;
	frame->status = status;
	t->urb->actual_length += actual;
	if (status)
		t->urb->error_count++;
}

/* usbcore mapped the URB before handing it to the HCD. Do not acquire a
 * second streaming mapping or modify the caller's frame offsets. usbcore
 * rejects ISO scatterlists, including before the normal DMA map path.
 */
struct mt6761_iso_transfer *mt6761_iso_prepare(struct urb *urb, gfp_t flags)
{
	struct mt6761_iso_transfer *t;
	unsigned int maxpacket, mult, i, count;
	u64 limit = DMA_BIT_MASK(36);
	int ret;

	if (!urb || !urb->ep || !usb_pipeisoc(urb->pipe) ||
	    urb->number_of_packets < 1 || urb->number_of_packets > 65535 ||
	    urb->num_sgs || urb->sg)
		return ERR_PTR(-EINVAL);
	count = urb->number_of_packets;
	maxpacket = usb_endpoint_maxp(&urb->ep->desc);
	mult = usb_endpoint_maxp_mult(&urb->ep->desc);
	if (!maxpacket || maxpacket > 1024 || !mult || mult > 3)
		return ERR_PTR(-EMSGSIZE);
	t = kzalloc(struct_size(t, packets, count), flags);
	if (!t)
		return ERR_PTR(-ENOMEM);
	t->urb = urb;
	t->receive = !!usb_pipein(urb->pipe);
	t->request.fragments = t->packets;
	t->request.fragment_count = count;
	t->request.context = t;
	t->request.is_isochronous = true;
	t->request.fragment_done = packet_done;
	for (i = 0; i < count; i++) {
		struct usb_iso_packet_descriptor *frame = &urb->iso_frame_desc[i];
		struct mt6761_qmu_fragment *fragment = &t->packets[i];

		ret = -EMSGSIZE;
		if (frame->length > maxpacket * mult ||
		    frame->offset > urb->transfer_buffer_length ||
		    frame->length > urb->transfer_buffer_length - frame->offset)
			goto fail;
		fragment->packet_index = i;
		fragment->length = frame->length;
		if (!frame->length) {
			fragment->zlp = !t->receive;
			continue; /* QMU provides its own zero-length DMA target. */
		}
		ret = -ERANGE;
		if (urb->transfer_dma > limit || frame->offset > limit - urb->transfer_dma)
			goto fail;
		fragment->dma = urb->transfer_dma + frame->offset;
		if (frame->length - 1 > limit - fragment->dma)
			goto fail;
	}
	return t;
fail:
	kfree(t);
	return ERR_PTR(ret);
}

static int fragment_time(struct mt6761_qmu_request *request, u32 index)
{
 struct mt6761_iso_transfer *t = request->context;
 u32 packet;
 u64 deadline;

 if (!t->accepted || !t->timed || !t->classify || index >= request->fragment_count)
  return -EINVAL;
 packet = request->fragments[index].packet_index;
 if (packet >= t->slots.packets)
  return -EINVAL;
 /* time_plan checked first + packets * period against overflow. */
 deadline = t->slots.first + (u64)packet * t->slots.period;
 return t->classify(t, deadline);
}

int mt6761_iso_bind_time(struct mt6761_iso_transfer *t,
                        mt6761_iso_classifier classify)
{
 if (!classify)
  return -EINVAL;
 if (t->accepted || t->completed || t->published || t->request.queued ||
     t->request.submitted || t->request.retired)
  return -EBUSY;
 t->classify = classify;
 t->request.fragment_time = fragment_time;
 return 0;
}

/* The actual clock/release provider must establish now and lead. Do not
 * invent microframe phase from a coarse frame read. Failed planning leaves
 * the URB, stream tail and any prior plan unchanged before usbcore linkage.
 */
int mt6761_iso_plan(struct mt6761_iso_transfer *t,
 const struct mt6761_iso_timeline *timeline, u64 now, u32 lead, bool asap)
{
 struct urb *urb = t->urb;
 struct mt6761_iso_slot_plan slots;
 bool hs;
 u32 period;
 int ret;

 if (t->accepted || t->completed || t->published || t->request.queued ||
     t->request.submitted || t->request.retired)
  return -EBUSY;
 if (!urb->dev || (urb->dev->speed != USB_SPEED_HIGH &&
                    urb->dev->speed != USB_SPEED_FULL) || urb->interval < 1)
  return -EINVAL;
 hs = urb->dev->speed == USB_SPEED_HIGH;
 if ((hs && urb->interval > 8192) || (!hs && urb->interval > 1024))
  return -EINVAL;
 period = (u32)urb->interval * (hs ? 1U : 8U);
 ret = mt6761_iso_time_plan(timeline, now, lead, period,
                           urb->number_of_packets, asap, hs, &slots);
 if (ret)
  return ret;
 t->slots = slots;
 t->planned_from = *timeline;
 t->timed = true;
 return 0;
}

/* Accepted owners initialize packet accounting once before submission. Expired
 * slots have no descriptor, including zero-length slots: sending a ZLP would
 * still put an unwanted transaction on the bus. Preserve original packet
 * indices when exposing only the live suffix to the backend. This helper
 * does not observe the bus clock or decide which slots have expired.
 * Rejection leaves both the URB and the backend request unchanged.
 */
int mt6761_iso_begin(struct mt6761_iso_transfer *t, u32 skipped)
{
	struct urb *urb = t->urb;
	u32 i, count = urb->number_of_packets;

	if (t->completed || t->request.queued || t->request.submitted ||
	    t->request.retired)
		return -EBUSY;
	if (skipped >= count)
		return -EXDEV;
	urb->actual_length = 0;
	urb->error_count = skipped;
	for (i = 0; i < count; i++) {
		urb->iso_frame_desc[i].actual_length = 0;
		urb->iso_frame_desc[i].status = -EXDEV;
	}
	t->request.fragments = t->packets + skipped;
	t->request.fragment_count = count - skipped;
	return 0;
}

/* Do not lose data already retired when cancellation or a queue fault
 * terminates the remainder. usbcore gives the unlink status precedence.
 */
int mt6761_iso_finish(struct mt6761_iso_transfer *t, int status)
{
	struct urb *urb = t->urb;
	u32 i;

	if (urb->unlinked)
		status = urb->unlinked;
	if (!status && t->request.retired != t->request.fragment_count)
		status = -EIO;
	for (i = t->request.retired; i < t->request.fragment_count; i++) {
		u32 packet = t->request.fragments[i].packet_index;

		urb->iso_frame_desc[packet].actual_length = 0;
		urb->iso_frame_desc[packet].status = status;
		urb->error_count++;
	}
	return status;
}

/* The generic aligned-buffer path copies transfer_buffer_length for ISO.
 * Padding, short packets and unretired frames must preserve caller bytes.
 */
void mt6761_iso_copyback(struct urb *urb, void *dest, const void *src)
{
	int i;

	for (i = 0; i < urb->number_of_packets; i++) {
		struct usb_iso_packet_descriptor *frame = &urb->iso_frame_desc[i];
		u32 actual = frame->actual_length;

		if (!actual || actual > frame->length ||
		    frame->offset > urb->transfer_buffer_length ||
		    actual > urb->transfer_buffer_length - frame->offset)
			continue;
		memcpy((u8 *)dest + frame->offset, (const u8 *)src + frame->offset, actual);
	}
}
