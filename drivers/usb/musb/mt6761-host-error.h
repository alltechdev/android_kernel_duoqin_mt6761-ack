/* SPDX-License-Identifier: GPL-2.0-only */
/* Included by musb_host.c after musb_cleanup_urb. Copyright 2026 alltechdev */
#ifndef MT6761_HOST_ERROR_H
#define MT6761_HOST_ERROR_H

static void mt6761_host_dma_error(struct musb *m, struct dma_channel *channel,
				  u8 epnum, bool tx, int status)
{
	struct musb_hw_ep *ep;
	struct musb_qh *qh;
	struct urb *urb;
	unsigned int prior;

	lockdep_assert_held(&m->lock);
	/* All nonzero gadget endpoints belong to QMU. Never complete a
	 * gadget request or another channel's replacement URB by number.
	 */
	if (!is_host_active(m) || !epnum || epnum >= m->nr_endpoints ||
	    !channel || channel->status != MUSB_DMA_STATUS_BUS_ABORT)
		goto lost_owner;
	ep = &m->endpoints[epnum];
	if (channel != (tx ? ep->tx_channel : ep->rx_channel))
		goto lost_owner;
	qh = musb_ep_get_qh(ep, !tx);
	if (!qh || qh->hw_ep != ep || !qh->hep)
		goto lost_owner;
	urb = next_urb(qh);
	if (!urb || urb->ep != qh->hep || !!usb_pipein(urb->pipe) == tx)
		goto lost_owner;

	/* Host TX accounts completed segments in qh->offset, RX in the URB.
	 * The native cleanup adds the current channel count exactly once.
	 */
	prior = tx ? qh->offset : urb->actual_length;
	if (prior > urb->transfer_buffer_length ||
	    channel->actual_len > urb->transfer_buffer_length - prior)
		goto lost_owner;
	if (qh->type == USB_ENDPOINT_XFER_ISOC) {
		struct usb_iso_packet_descriptor *frame;

		if (urb->number_of_packets <= 0 || qh->iso_idx >= (unsigned int)urb->number_of_packets)
			goto lost_owner;
		frame = &urb->iso_frame_desc[qh->iso_idx];
		if (channel->actual_len > frame->length)
			goto lost_owner;
		frame->actual_length = channel->actual_len;
		frame->status = status;
		urb->error_count++;
	}
	urb->actual_length = prior;
	if (urb->status == -EINPROGRESS)
		urb->status = status;
	if (!musb_cleanup_urb(urb, qh))
		return; /* Giveback may have released every pointer above. */

lost_owner:
	mt6761_session_dma_fault(m, epnum, !tx, status);
}
#endif
