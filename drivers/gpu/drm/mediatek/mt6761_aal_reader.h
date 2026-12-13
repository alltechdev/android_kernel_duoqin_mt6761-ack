/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AAL_READER_H
#define MT6761_AAL_READER_H

#include "mt6761_aal.h"
#include "mt6761_aal_service.h"

/* Called by the AAL owner after histogram publication or IRQ drain. */
static inline void mt6761_reader_event(struct mt6761_aal_service *service, bool ready)
{
	if (ready)
		mt6761_service_sample(service);
	else
		mt6761_service_stop(service);
}

/* Called with a live route under the transfer and hardware locks.
 * INIT_REG and SET_PARAM need the frame owner's command packet.
 */
static inline int mt6761_reader_run(struct device *aal, struct mt6761_aal_request *req)
{
	switch (req->cmd) {
	case MT6761_AAL_GET_HIST:
		if (!req->ack)
			return mtk_aal_hist_try_f21(aal, &req->hist, &req->generation);
		mtk_aal_hist_ack_f21(aal, req->generation);
		return 0;
	case MT6761_AAL_GET_SIZE:
		/* Both stock ABIs return EFAULT without a user copy. */
		return -EFAULT;
	case MT6761_AAL_EVENTCTL:
		return mtk_aal_eventctl_f21(aal, !!req->value);
	case MT6761_AAL_SMART_BACKLIGHT:
		return mtk_aal_set_ess_level_f21(aal, req->value);
	default:
		return -ENOTTY;
	}
}

#endif
