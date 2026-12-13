/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_COLOR_FRAME_H
#define MT6761_COLOR_FRAME_H

#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include "mt6761_color.h"

/* Process context under the CRTC hardware lock. The IRQ only reports status. */
struct mt6761_color_frame {
	struct mtk_ccorr_mt6761_update *matrix;
	struct mtk_gamma_mt6761_update *lut;
};

static inline int mt6761_color_check_frame(const struct drm_crtc_state *state)
{
	int ret = mtk_ccorr_mt6761_check(state);

	return ret ?: mtk_gamma_mt6761_check(state);
}

/* Consume both handles, including after unsubmitted packet rollback. For
 * submitted frames the caller must first confirm completion or a fenced halt.
 */
static inline int mt6761_color_finish_frame(struct mt6761_color_frame *frame, bool applied)
{
	int gamma = 0, ccorr = 0;

	if (frame->lut)
		gamma = mtk_gamma_mt6761_complete(frame->lut, applied);
	if (frame->matrix)
		ccorr = mtk_ccorr_mt6761_complete(frame->matrix, applied);
	frame->lut = NULL;
	frame->matrix = NULL;
	return gamma ?: ccorr;
}

static inline int mt6761_color_append_frame(struct mt6761_color_frame *frame,
					     struct device *ccorr, struct device *gamma,
					     const struct drm_crtc_state *state,
					     struct cmdq_pkt *packet)
{
	size_t checkpoint;
	int ret;

	if (frame->matrix || frame->lut)
		return -EBUSY;
	if (!packet || !ccorr || !gamma)
		return -EINVAL;
	ret = mt6761_color_check_frame(state);
	if (ret)
		return ret;

	checkpoint = packet->cmd_buf_size;
	ret = mtk_ccorr_mt6761_prepare(ccorr, state, &frame->matrix);
	if (!ret)
		ret = mtk_gamma_mt6761_prepare(gamma, state, &frame->lut);
	if (!ret)
		ret = mtk_ccorr_mt6761_append(frame->matrix, packet);
	if (!ret)
		ret = mtk_gamma_mt6761_append(frame->lut, packet);
	if (ret) {
		packet->cmd_buf_size = checkpoint;
		mt6761_color_finish_frame(frame, false);
	}
	return ret;
}
#endif
