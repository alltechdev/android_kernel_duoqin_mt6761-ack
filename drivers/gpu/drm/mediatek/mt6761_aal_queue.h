/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AAL_QUEUE_H
#define MT6761_AAL_QUEUE_H

#include "mt6761_aal_service.h"
#include "mt6761_aal_video.h"

/* Called under hw_lock after a successful flush or channel shutdown. */
static int mt6761_reap_service(struct mtk_crtc *mtk)
{
	struct mt6761_aal_frame *frame = &mtk->f21_video.frame;

	if (smp_load_acquire(&mtk->f21_inflight))
		return -EBUSY;
	if (!frame->packet)
		return 0;
	return mt6761_aal_frame_finish(frame, &mtk->cmdq_handle,
					READ_ONCE(mtk->f21_status));
}

/*
 * The caller holds transfer_lock then hw_lock. Share the CRTC mapping,
 * never the contents of a scanout packet. The IRQ must skip all plane and
 * page-flip processing for a service packet. Keep both leases and packet
 * ownership on an unconfirmed halt, even when the callback already ran.
 */
static int mt6761_queue_service(struct mtk_crtc *mtk,
				 const struct mt6761_aal_request *req)
{
	struct mt6761_aal_video *video = &mtk->f21_video;
	struct mt6761_aal_frame *frame = &video->frame;
	struct mbox_chan *chan = mtk->cmdq_client.chan;
	struct cmdq_pkt *pkt = &mtk->cmdq_handle;
	struct device *dev;
	int ret;

	if (!chan)
		return -EOPNOTSUPP;
	if (req->cmd != MT6761_AAL_INIT_REG && req->cmd != MT6761_AAL_SET_PARAM)
		return -ENOTTY;

	ret = mbox_flush(chan, 2000);
	if (ret < 0)
		return ret;
	ret = mt6761_reap_color(mtk);
	if (ret)
		return ret;
	ret = mt6761_video_ready(video);
	if (ret)
		return ret;

	dev = chan->mbox->dev;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	dma_sync_single_for_cpu(dev, pkt->pa_base, pkt->buf_size, DMA_TO_DEVICE);
	pkt->cmd_buf_size = 0;
	ret = cmdq_pkt_clear_event(pkt, mtk->cmdq_event);
	if (!ret)
		ret = cmdq_pkt_wfe(pkt, mtk->cmdq_event, false);
	if (ret)
		goto put;

	if (req->cmd == MT6761_AAL_INIT_REG) {
		ret = mtk_aal_init_regs_f21(frame->aal, &req->init, pkt);
		if (!ret)
			frame->packet = pkt;
	} else {
		ret = mt6761_aal_frame_append(frame, &req->param, pkt);
	}
	if (ret)
		goto put;
	ret = cmdq_pkt_eoc(pkt);
	if (ret)
		goto cancel;

	dma_sync_single_for_device(dev, pkt->pa_base, pkt->cmd_buf_size, DMA_TO_DEVICE);
	WRITE_ONCE(mtk->f21_inflight, true);
	ret = mbox_send_message(chan, pkt);
	if (ret < 0) {
		WRITE_ONCE(mtk->f21_inflight, false);
		goto cancel;
	}

	/* From here the receive callback owns the runtime PM reference. */
	mbox_client_txdone(chan, 0);
	wait_event_timeout(mtk->cb_blocking_queue,
			   !smp_load_acquire(&mtk->f21_inflight),
			   msecs_to_jiffies(500));
	ret = mbox_flush(chan, 2000);
	if (ret < 0)
		return ret;
	return mt6761_reap_service(mtk);

cancel:
	mt6761_aal_frame_finish(frame, pkt, ret);
put:
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	return ret;
}

#endif
