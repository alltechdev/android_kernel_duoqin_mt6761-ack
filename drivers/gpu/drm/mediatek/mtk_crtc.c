// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/clk.h>
#include <linux/timekeeping.h>
#include <linux/dma-mapping.h>
#include <linux/mailbox_controller.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk-mutex.h>

#include <soc/mediatek/mt6761-smi.h>

#include <asm/barrier.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "mt6761-color.h"
#include "mt6761_picture.h"
#include "mt6761_color_frame.h"
#include "mt6761_aal_video.h"
#include "mt6761_primary.h"
#include "mt6761_rsz_clip.h"
#include "mt6761_scanout.h"
#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_gem.h"
#include "mtk_plane.h"

/*
 * struct mtk_crtc - MediaTek specific crtc structure.
 * @base: crtc object.
 * @enabled: records whether crtc_enable succeeded
 * @planes: array of 4 drm_plane structures, one for each overlay plane
 * @pending_planes: whether any plane has pending changes to be applied
 * @mmsys_dev: pointer to the mmsys device for configuration registers
 * @mutex: handle to one of the ten disp_mutex streams
 * @ddp_comp_nr: number of components in ddp_comp
 * @ddp_comp: array of pointers the mtk_ddp_comp structures used by this crtc
 *
 * TODO: Needs update: this header is missing a bunch of member descriptions.
 */
struct mtk_crtc {
	struct mt6761_primary *f21_primary;
	struct mt6761_aal_video f21_video;
	struct drm_crtc			base;
	bool				enabled;
	bool				f21_scanout;
	bool				rsz_valid;
	u32				rsz_w, rsz_h;
	struct mt6761_roi		rsz_lc;
	bool				f21_color_held;
	bool				f21_stop_pending;
	bool				f21_drained;

	bool				pending_needs_vblank;
	struct drm_pending_vblank_event	*event;

	struct drm_plane		*planes;
	unsigned int			layer_nr;
	bool				pending_planes;
	bool				pending_async_planes;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct cmdq_client		cmdq_client;
	struct cmdq_pkt			cmdq_handle;
	u32				cmdq_event;
	u32				cmdq_vblank_cnt;
	bool				f21_inflight;
	int				f21_status;
	struct mt6761_color_frame	f21_color;
	wait_queue_head_t		cb_blocking_queue;
#endif

	struct device			*mmsys_dev;
	struct device			*dma_dev;
	struct mtk_mutex		*mutex;
	unsigned int			ddp_comp_nr;
	struct mtk_ddp_comp		**ddp_comp;
	unsigned int			num_conn_routes;
	const struct mtk_drm_route	*conn_routes;

	/* lock for display hardware access */
	struct mutex			hw_lock;
	bool				config_updating;
	/* lock for config_updating to cmd buffer */
	spinlock_t			config_lock;
};

struct mtk_crtc_state {
	struct drm_crtc_state		base;
	struct mt6761_rsz_plan		rsz;
	bool				rsz_checked;
	bool				rsz_pending;
	bool				f21_color_pending;

	bool				pending_config;
	unsigned int			pending_width;
	unsigned int			pending_height;
	unsigned int			pending_vrefresh;
};

static inline struct mtk_crtc *to_mtk_crtc(struct drm_crtc *c)
{
	return container_of(c, struct mtk_crtc, base);
}

static inline struct mtk_crtc_state *to_mtk_crtc_state(struct drm_crtc_state *s)
{
	return container_of(s, struct mtk_crtc_state, base);
}

static void mtk_crtc_finish_page_flip(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned long flags;

	if (mtk_crtc->event) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, mtk_crtc->event);
		drm_crtc_vblank_put(crtc);
		mtk_crtc->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static void mtk_drm_finish_page_flip(struct mtk_crtc *mtk_crtc)
{
	unsigned long flags;

	drm_crtc_handle_vblank(&mtk_crtc->base);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan)
		return;
#endif

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	if (!mtk_crtc->config_updating && mtk_crtc->pending_needs_vblank) {
		mtk_crtc_finish_page_flip(mtk_crtc);
		mtk_crtc->pending_needs_vblank = false;
	}
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
#if IS_REACHABLE(CONFIG_PWM_MTK_DISP)
static int mt6761_reap_service(struct mtk_crtc *mtk);
#endif

/* Called only after a hardware flush. An IRQ can precede thread shutdown,
 * so even a completed wait is insufficient on its own for buffer reuse.
 */
static int mt6761_reap_color(struct mtk_crtc *mtk)
{
	int status, ret;

	if (smp_load_acquire(&mtk->f21_inflight))
		return -EBUSY;
#if IS_REACHABLE(CONFIG_PWM_MTK_DISP)
	if (mtk->f21_video.frame.packet)
		return mt6761_reap_service(mtk);
#endif
	if (!mtk->f21_color.matrix)
		return 0;
	status = READ_ONCE(mtk->f21_status);
	ret = mt6761_color_finish_frame(&mtk->f21_color, !status);
	return status ?: ret;
}
#endif

#if IS_REACHABLE(CONFIG_MTK_CMDQ) && IS_REACHABLE(CONFIG_PWM_MTK_DISP)
#include "mt6761_aal_queue.h"
#endif

#include "mt6761_crtc_video_native.h"
#include "mt6761_crtc_brightness.h"
#include "mt6761_crtc_manager_native.h"

static void mtk_crtc_destroy(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	int i;

	mtk_mutex_put(mtk_crtc->mutex);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan) {
		if (mtk_crtc->f21_scanout) {
			struct mbox_chan *chan = mtk_crtc->cmdq_client.chan;
			struct device *dev = get_device(chan->mbox->dev);
			struct cmdq_pkt *pkt = &mtk_crtc->cmdq_handle;

			/* Shutdown aborts remaining tasks and reports completion.
			 * Do not dereference the channel after relinquishing it.
			 */
			mbox_free_channel(chan);
			if (smp_load_acquire(&mtk_crtc->f21_inflight)) {
				dev_err(dev, "GCE shutdown unconfirmed, retaining DMA storage\n");
			} else {
				mt6761_reap_color(mtk_crtc);
				dma_unmap_single(dev, pkt->pa_base, pkt->buf_size, DMA_TO_DEVICE);
				kfree(pkt->va_base);
			}
			put_device(dev);
		} else {
			cmdq_pkt_destroy(&mtk_crtc->cmdq_client, &mtk_crtc->cmdq_handle);
			mbox_free_channel(mtk_crtc->cmdq_client.chan);
		}
		mtk_crtc->cmdq_client.chan = NULL;
	}
#endif

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp;

		comp = mtk_crtc->ddp_comp[i];
		mtk_ddp_comp_unregister_vblank_cb(comp);
	}

	drm_crtc_cleanup(crtc);
}

static void mtk_crtc_reset(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	if (crtc->state)
		__drm_atomic_helper_crtc_destroy_state(crtc->state);

	kfree(to_mtk_crtc_state(crtc->state));
	crtc->state = NULL;

	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (state)
		__drm_atomic_helper_crtc_reset(crtc, &state->base);
}

static struct drm_crtc_state *mtk_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &state->base);

	WARN_ON(state->base.crtc != crtc);
	state->base.crtc = crtc;
	state->pending_config = false;

	return &state->base;
}

static void mtk_crtc_destroy_state(struct drm_crtc *crtc,
				   struct drm_crtc_state *state)
{
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_mtk_crtc_state(state));
}

static enum drm_mode_status
mtk_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	enum drm_mode_status status = MODE_OK;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		status = mtk_ddp_comp_mode_valid(mtk_crtc->ddp_comp[i], mode);
		if (status != MODE_OK)
			break;
	}
	return status;
}

static bool mtk_crtc_mode_fixup(struct drm_crtc *crtc,
				const struct drm_display_mode *mode,
				struct drm_display_mode *adjusted_mode)
{
	/* Nothing to do here, but this callback is mandatory. */
	return true;
}

static void mtk_crtc_mode_set_nofb(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state = to_mtk_crtc_state(crtc->state);

	state->pending_width = crtc->mode.hdisplay;
	state->pending_height = crtc->mode.vdisplay;
	state->pending_vrefresh = drm_mode_vrefresh(&crtc->mode);
	wmb();	/* Make sure the above parameters are set before update */
	state->pending_config = true;
}

static void mtk_crtc_release_clock(struct mtk_crtc *mtk_crtc, int i)
{
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

	if (mtk_crtc->f21_scanout && i == 4) {
		if (mt6761_color_clk_disable(comp->dev))
			dev_err(comp->dev, "COLOR0 still busy, keeping its clock\n");
		else
			mtk_crtc->f21_color_held = false;
		return;
	}
	mtk_ddp_comp_clk_disable(comp);
}

static int mtk_crtc_ddp_clk_enable(struct mtk_crtc *mtk_crtc)
{
	int ret;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		if (mtk_crtc->f21_scanout && i == 4) {
			struct device *color = mtk_crtc->ddp_comp[i]->dev;

			ret = mtk_rdma_stop_f21(mtk_crtc->ddp_comp[3]->dev);
			if (ret)
				goto err;
			if (!mtk_crtc->f21_color_held) {
				ret = mtk_ddp_comp_clk_enable(mtk_crtc->ddp_comp[i]);
				if (ret)
					goto err;
				mtk_crtc->f21_color_held = true;
			}
			ret = mt6761_color_stop(color, true);
			if (ret)
				goto err;
			continue;
		}
		ret = mtk_ddp_comp_clk_enable(mtk_crtc->ddp_comp[i]);
		if (ret) {
			DRM_ERROR("Failed to enable clock %d: %d\n", i, ret);
			goto err;
		}
	}

	return 0;
err:
	while (--i >= 0)
		mtk_crtc_release_clock(mtk_crtc, i);
	return ret;
}

static void mtk_crtc_ddp_clk_disable(struct mtk_crtc *mtk_crtc)
{
	int i;

	if (mtk_crtc->f21_scanout) {
		for (i = mtk_crtc->ddp_comp_nr - 1; i >= 0; i--)
			mtk_crtc_release_clock(mtk_crtc, i);
		return;
	}
	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		mtk_crtc_release_clock(mtk_crtc, i);
}

static
struct mtk_ddp_comp *mtk_ddp_comp_for_plane(struct drm_crtc *crtc,
					    struct drm_plane *plane,
					    unsigned int *local_layer)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp;
	int i, count = 0;
	unsigned int local_index = plane - mtk_crtc->planes;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		comp = mtk_crtc->ddp_comp[i];
		if (local_index < (count + mtk_ddp_comp_layer_nr(comp))) {
			*local_layer = local_index - count;
			return comp;
		}
		count += mtk_ddp_comp_layer_nr(comp);
	}

	WARN(1, "Failed to find component for plane %d\n", plane->index);
	return NULL;
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
static void ddp_cmdq_cb(struct mbox_client *cl, void *mssg)
{
	struct cmdq_cb_data *data = mssg;
	struct cmdq_client *cmdq_cl = container_of(cl, struct cmdq_client, client);
	struct mtk_crtc *mtk_crtc = container_of(cmdq_cl, struct mtk_crtc, cmdq_client);
	struct mtk_crtc_state *state;
	unsigned int i;
	unsigned long flags;

	/* release GCE HW usage and start autosuspend */
	pm_runtime_mark_last_busy(cmdq_cl->chan->mbox->dev);
	pm_runtime_put_autosuspend(cmdq_cl->chan->mbox->dev);

	/* Service packets never own DRM state or a page flip. */
	if (READ_ONCE(mtk_crtc->f21_video.frame.packet))
		goto cmdq_complete;

	if (data->sta < 0) {
		if (!mtk_crtc->f21_scanout)
			return;

		/* A cancelled packet must never clear the next frame's work. */
		DRM_ERROR("F21 frame aborted: %d\n", data->sta);
		spin_lock_irqsave(&mtk_crtc->config_lock, flags);
		goto ddp_cmdq_cb_out;
	}

	state = to_mtk_crtc_state(mtk_crtc->base.state);

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	if (mtk_crtc->config_updating)
		goto ddp_cmdq_cb_out;

	state->pending_config = false;

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.config = false;
		}
		mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.async_config = false;
		}
		mtk_crtc->pending_async_planes = false;
	}

ddp_cmdq_cb_out:
	if (mtk_crtc->pending_needs_vblank &&
	    (!mtk_crtc->f21_scanout || !mtk_crtc->config_updating)) {
		mtk_crtc_finish_page_flip(mtk_crtc);
		mtk_crtc->pending_needs_vblank = false;
	}

	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

cmdq_complete:
	mtk_crtc->cmdq_vblank_cnt = 0;
	WRITE_ONCE(mtk_crtc->f21_status, data->sta);
	smp_store_release(&mtk_crtc->f21_inflight, false);
	wake_up(&mtk_crtc->cb_blocking_queue);
}
#endif

static void mtk_crtc_disconnect_path(struct mtk_crtc *mtk_crtc)
{
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		if (!mtk_ddp_comp_disconnect(mtk_crtc->ddp_comp[i], mtk_crtc->mmsys_dev,
					     mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_disconnect(mtk_crtc->mmsys_dev,
						 mtk_crtc->ddp_comp[i]->id,
						 mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_remove_comp(mtk_crtc->mutex,
					      mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
		mtk_mutex_remove_comp(mtk_crtc->mutex, mtk_crtc->ddp_comp[i]->id);
}

static int mt6761_picture_stop(struct mtk_ddp_comp **path)
{
	int ret;

	ret = mtk_gamma_mt6761_run(path[7]->dev, false);
	if (!ret)
		ret = mtk_aal_stop_f21(path[6]->dev);
	if (!ret)
		ret = mtk_ccorr_mt6761_run(path[5]->dev, false);
	return ret;
}

static int mt6761_picture_start(struct mtk_ddp_comp **path, u32 width, u32 height)
{
	const struct mt6761_aal_config aal = { .width = width, .height = height };
	int ret;

	ret = mtk_ccorr_mt6761_config(path[5]->dev, width, height, NULL);
	if (!ret)
		ret = mtk_ccorr_mt6761_run(path[5]->dev, true);
	if (!ret)
		ret = mtk_aal_config_f21(path[6]->dev, &aal, NULL);
	if (!ret)
		ret = mtk_aal_start_f21(path[6]->dev);
	if (!ret)
		ret = mtk_gamma_mt6761_config(path[7]->dev, width, height, NULL);
	if (!ret)
		ret = mtk_gamma_mt6761_run(path[7]->dev, true);
	return ret;
}

static int mtk_crtc_ddp_hw_init(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct drm_connector *connector;
	struct drm_encoder *encoder;
	struct drm_connector_list_iter conn_iter;
	unsigned int width, height, vrefresh, bpc = MTK_MAX_BPC;
	int ret;
	int i;

	if (WARN_ON(!crtc->state))
		return -EINVAL;
	if (mtk_crtc->f21_scanout &&
	    (mtk_crtc->ddp_comp_nr != 10 || mtk_crtc->ddp_comp[4]->id != DDP_COMPONENT_COLOR0 ||
	     mtk_crtc->ddp_comp[5]->id != DDP_COMPONENT_CCORR ||
	     mtk_crtc->ddp_comp[6]->id != DDP_COMPONENT_AAL0 ||
	     mtk_crtc->ddp_comp[7]->id != DDP_COMPONENT_GAMMA ||
	     mtk_crtc->ddp_comp[8]->id != DDP_COMPONENT_DITHER0))
		return -EINVAL;

	width = crtc->state->adjusted_mode.hdisplay;
	height = crtc->state->adjusted_mode.vdisplay;
	vrefresh = drm_mode_vrefresh(&crtc->state->adjusted_mode);

	drm_for_each_encoder(encoder, crtc->dev) {
		if (encoder->crtc != crtc)
			continue;

		drm_connector_list_iter_begin(crtc->dev, &conn_iter);
		drm_for_each_connector_iter(connector, &conn_iter) {
			if (connector->encoder != encoder)
				continue;
			if (connector->display_info.bpc != 0 &&
			    bpc > connector->display_info.bpc)
				bpc = connector->display_info.bpc;
		}
		drm_connector_list_iter_end(&conn_iter);
	}

	ret = pm_runtime_resume_and_get(crtc->dev->dev);
	if (ret < 0) {
		DRM_ERROR("Failed to enable power domain: %d\n", ret);
		return ret;
	}

	ret = mtk_mutex_prepare(mtk_crtc->mutex);
	if (ret < 0) {
		DRM_ERROR("Failed to enable mutex clock: %d\n", ret);
		goto err_pm_runtime_put;
	}

	if (mtk_crtc->f21_scanout && mt6761_lk_active()) {
		ret = mt6761_dsi_end_splash(mtk_crtc->ddp_comp[9]->dev);
		if (ret)
			goto err_mutex_unprepare;
	}
	ret = mtk_crtc_ddp_clk_enable(mtk_crtc);
	if (ret < 0) {
		DRM_ERROR("Failed to enable component clocks: %d\n", ret);
		goto err_mutex_unprepare;
	}

	if (mtk_crtc->f21_scanout) {
		struct mtk_ddp_comp **path = mtk_crtc->ddp_comp;

		if (mt6761_lk_active()) {
			ret = mt6761_smi_claim_display();
			if (ret) {
				dev_err(path[0]->dev, "LK display drain failed: %d\n", ret);
				goto err_clocks;
			}
			mt6761_mmsys_disconnect_splash(mtk_crtc->mmsys_dev);
			mtk_ddp_comp_bgclr_in_off(path[0]);
		}
		ret = mt6761_prepare_scanout(path[0]->dev, path[1]->dev, path[2]->dev,
					       path[3]->dev, width, height, bpc);
		if (ret)
			goto err_clocks;
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		if (!mtk_ddp_comp_connect(mtk_crtc->ddp_comp[i], mtk_crtc->mmsys_dev,
					  mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_connect(mtk_crtc->mmsys_dev,
					      mtk_crtc->ddp_comp[i]->id,
					      mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_add_comp(mtk_crtc->mutex,
					   mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
		mtk_mutex_add_comp(mtk_crtc->mutex, mtk_crtc->ddp_comp[i]->id);
	if (mtk_crtc->f21_scanout) {
		ret = mtk_dither_prepare_f21(mtk_crtc->ddp_comp[8], width, height, bpc);
		if (ret) {
			mtk_crtc_disconnect_path(mtk_crtc);
			goto err_clocks;
		}
		ret = mt6761_color_config(mtk_crtc->ddp_comp[4]->dev, width, height, NULL);
		if (!ret)
			ret = mt6761_color_start(mtk_crtc->ddp_comp[4]->dev, NULL);
		if (!ret)
			ret = mt6761_picture_start(mtk_crtc->ddp_comp, width, height);
		if (!ret)
			ret = mtk_rdma_start_f21(mtk_crtc->ddp_comp[3]->dev);
		if (ret) {
			/* RDMA has not started. Its failed start does no writes. */
			if (mt6761_picture_stop(mtk_crtc->ddp_comp))
				DRM_ERROR("F21 picture rollback failed\n");
			if (mt6761_color_stop(mtk_crtc->ddp_comp[4]->dev, true))
				DRM_ERROR("COLOR0 startup rollback failed\n");
			mtk_ddp_comp_stop(mtk_crtc->ddp_comp[8]);
			mtk_crtc_disconnect_path(mtk_crtc);
			goto err_clocks;
		}
		to_mtk_crtc_state(crtc->state)->pending_config = false;
	}
	mtk_mutex_enable(mtk_crtc->mutex);

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		if (mtk_crtc->f21_scanout && i >= 4 && i <= 8)
			continue;
		if (mtk_crtc->f21_scanout && i < 4) {
			if (i != 3)
				mtk_ddp_comp_start(comp);
			continue;
		}
		if (i == 1)
			mtk_ddp_comp_bgclr_in_on(comp);

		mtk_ddp_comp_config(comp, width, height, vrefresh, bpc, NULL);
		mtk_ddp_comp_start(comp);
	}

	/* Both F21 overlays were cleared before enabling DMA. */
	if (mtk_crtc->f21_scanout)
		return 0;

	/* Initially configure all planes */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;
		struct mtk_ddp_comp *comp;
		unsigned int local_layer;

		plane_state = to_mtk_plane_state(plane->state);

		/* should not enable layer before crtc enabled */
		plane_state->pending.enable = false;
		comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
		if (comp)
			mtk_ddp_comp_layer_config(comp, local_layer,
						  plane_state, NULL);
	}

	return 0;

err_clocks:
	dev_err(mtk_crtc->ddp_comp[0]->dev, "scanout setup failed: %d\n", ret);
	mtk_crtc_ddp_clk_disable(mtk_crtc);
err_mutex_unprepare:
	mtk_mutex_unprepare(mtk_crtc->mutex);
err_pm_runtime_put:
	pm_runtime_put(crtc->dev->dev);
	return ret;
}

static int mtk_crtc_ddp_hw_fini(struct mtk_crtc *mtk_crtc)
{
	struct drm_device *drm = mtk_crtc->base.dev;
	int i;

	if (mtk_crtc->f21_scanout) {
		int ret;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		if (mtk_crtc->cmdq_client.chan) {
			ret = mbox_flush(mtk_crtc->cmdq_client.chan, 2000);
			if (ret < 0)
				return ret;
			ret = mt6761_reap_color(mtk_crtc);
			if (ret)
				return ret;
		}
#endif
#if IS_REACHABLE(CONFIG_PWM_MTK_DISP)
		ret = mtk_crtc_video_f21(&mtk_crtc->base, mtk_crtc->ddp_comp[9]->dev, false);
		if (ret)
			return ret;
#endif
		ret = mtk_rdma_stop_f21(mtk_crtc->ddp_comp[3]->dev);
		if (ret)
			return ret;
		ret = mt6761_picture_stop(mtk_crtc->ddp_comp);
		if (ret)
			return ret;
		ret = mt6761_color_stop(mtk_crtc->ddp_comp[4]->dev, true);
		if (ret)
			return ret;
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		if (mtk_crtc->f21_scanout && i >= 3 && i <= 7)
			continue;
		mtk_ddp_comp_stop(mtk_crtc->ddp_comp[i]);
		if (i == 1)
			mtk_ddp_comp_bgclr_in_off(mtk_crtc->ddp_comp[i]);
	}

	if (!mtk_crtc->f21_scanout) {
		for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
			if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
				mtk_mutex_remove_comp(mtk_crtc->mutex,
						      mtk_crtc->ddp_comp[i]->id);
	}
	mtk_mutex_disable(mtk_crtc->mutex);
	mtk_crtc_disconnect_path(mtk_crtc);
	mtk_crtc_ddp_clk_disable(mtk_crtc);
	mtk_mutex_unprepare(mtk_crtc->mutex);

	pm_runtime_put(drm->dev);
	return 0;
}

static void mtk_crtc_finish_disable(struct drm_crtc *crtc)
{
	unsigned long flags;

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

bool mtk_crtc_can_scale(struct drm_crtc *crtc, struct drm_plane *plane)
{
	struct mtk_crtc *mtk = to_mtk_crtc(crtc);

	return mtk->f21_scanout && (plane == &mtk->planes[0] || plane == &mtk->planes[1]);
}

/* A change to either slot can move the other slot's local origin. Acquire
 * both before the helper clips planes and checks the CRTC. Never copy a
 * sibling's unlocked current state into a proposed transaction.
 */
int mtk_atomic_check(struct drm_device *dev, struct drm_atomic_state *state)
{
	struct drm_crtc *crtc;

	drm_for_each_crtc(crtc, dev) {
		struct mtk_crtc *mtk = to_mtk_crtc(crtc);
		unsigned int i;

		if (!mtk->f21_scanout ||
		    (!drm_atomic_get_new_plane_state(state, &mtk->planes[0]) &&
		     !drm_atomic_get_new_plane_state(state, &mtk->planes[1])))
			continue;

		for (i = 0; i < 2; i++) {
			struct drm_plane_state *ps;

			ps = drm_atomic_get_plane_state(state, &mtk->planes[i]);
			if (IS_ERR(ps))
				return PTR_ERR(ps);
		}
	}
	return drm_atomic_helper_check(dev, state);
}

static int mtk_crtc_check_rsz(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct mtk_crtc_state *next = to_mtk_crtc_state(cs);
	struct mtk_crtc *mtk = to_mtk_crtc(crtc);
	struct mt6761_rsz_layer layers[2] = {};
	struct mt6761_rsz_plan plan;
	unsigned int i;
	int ret;

	next->rsz_checked = false;
	if (!mtk->f21_scanout || !cs->active)
		return 0;
	if (cs->color_mgmt_changed ||
	    (drm_atomic_crtc_needs_modeset(cs) && (cs->ctm || cs->gamma_lut))) {
		ret = mt6761_color_check_frame(cs);
		if (ret)
			return ret;
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		if (!mtk->cmdq_client.chan)
			return -EOPNOTSUPP;
#else
		return -EOPNOTSUPP;
#endif
		next->f21_color_pending = true;
	} else {
		next->f21_color_pending = false;
	}
	if (!drm_atomic_crtc_needs_modeset(cs) &&
	    !drm_atomic_get_new_plane_state(state, &mtk->planes[0]) &&
	    !drm_atomic_get_new_plane_state(state, &mtk->planes[1]))
		return 0;

	for (i = 0; i < 2; i++) {
		struct drm_plane *plane = &mtk->planes[i];
		struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);

		if (!(cs->plane_mask & drm_plane_mask(plane)))
			continue;
		if (!ps || ps->crtc != crtc || !ps->fb)
			return -EINVAL;
		if (!ps->visible)
			continue;
		ret = mt6761_rsz_clip(&ps->src, &ps->dst, &layers[i]);
		if (ret)
			return ret;
	}

	ret = mt6761_plan_rsz(layers, cs->mode.hdisplay, cs->mode.vdisplay, false, &plan);
	if (ret)
		return ret;
	ret = mtk_rsz_check_scale(plan.source.w, plan.source.h, plan.lc.w, plan.lc.h, 8);
	if (ret)
		return ret;
	next->rsz = plan;
	next->rsz_checked = true;
	return 0;
}

static void mtk_crtc_stage_rsz(struct mtk_crtc *mtk, struct mtk_crtc_state *next)
{
	unsigned int i;

	if (!next->rsz_checked)
		return;

	for (i = 0; i < 2; i++) {
		struct mtk_plane_state *ps = to_mtk_plane_state(mtk->planes[i].state);
		const struct mt6761_roi *local = &next->rsz.local[i];

		if (!local->w)
			continue;
		ps->pending.x = local->x;
		ps->pending.y = local->y;
		ps->pending.width = local->w;
		ps->pending.height = local->h;
		ps->pending.dirty = true;
	}
	next->rsz_pending = true;
}

static int mtk_crtc_apply_rsz(struct mtk_crtc *mtk, struct mtk_crtc_state *next,
			      struct cmdq_pkt *packet)
{
	struct mtk_ddp_comp **path = mtk->ddp_comp;
	const struct mt6761_roi *src = &next->rsz.source;
	const struct mt6761_roi *lc = &next->rsz.lc;
	size_t checkpoint = packet ? packet->cmd_buf_size : 0;
	int ret;

	if (!next->rsz_pending)
		return 0;
	next->rsz_pending = false;

	/* Cold start installs full-frame relay. Reprogram after a modeset,
	 * a queued operation or an interrupted CPU update.
	 */
	if (!packet && mtk->rsz_valid && mtk->rsz_w == src->w && mtk->rsz_h == src->h &&
	    !memcmp(&mtk->rsz_lc, lc, sizeof(*lc)))
		return 0;
	mtk->rsz_valid = false;
	ret = mtk_ovl_mt6761_config(path[0]->dev, src->w, src->h, 8, true, packet);
	if (!ret)
		ret = mtk_rsz_config_scale(path[1]->dev, src->w, src->h, lc->w, lc->h, 8, packet);
	if (!ret)
		ret = mtk_ovl_mt6761_config_lc(path[2]->dev, true, lc->x, lc->y,
					       lc->w, lc->h, packet);
	if (ret) {
		if (packet)
			packet->cmd_buf_size = checkpoint;
		return ret;
	}
	if (!packet) {
		mtk->rsz_w = src->w;
		mtk->rsz_h = src->h;
		mtk->rsz_lc = *lc;
		mtk->rsz_valid = true;
	}
	return 0;
}

static void mtk_crtc_ddp_config(struct drm_crtc *crtc,
				struct cmdq_pkt *cmdq_handle)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_crtc_state *state = to_mtk_crtc_state(mtk_crtc->base.state);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	unsigned int i;
	unsigned int local_layer;

	/*
	 * TODO: instead of updating the registers here, we should prepare
	 * working registers in atomic_commit and let the hardware command
	 * queue update module registers on vblank.
	 */
	if (mtk_crtc->f21_scanout && mtk_crtc_apply_rsz(mtk_crtc, state, cmdq_handle)) {
		/* Never combine a failed ROI change with new fetch geometry. */
		DRM_ERROR("shared resizer update failed\n");
		for (i = 0; i < 2; i++)
			to_mtk_plane_state(mtk_crtc->planes[i].state)->pending.enable = false;
	}

	if (state->pending_config) {
		mtk_ddp_comp_config(comp, state->pending_width,
				    state->pending_height,
				    state->pending_vrefresh, 0,
				    cmdq_handle);

		if (!cmdq_handle)
			state->pending_config = false;
	}

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			if (!plane_state->pending.config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			if (!plane_state->pending.async_config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.async_config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_async_planes = false;
	}
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
/*
 * A 512-word gamma table consumes 4 KiB before synchronization, control
 * registers or any layer updates. Leave another 12 KiB for these commands.
 * The final length check is mandatory even for void DDP callbacks.
 */
#define MT6761_FRAME_BYTES	(16 * 1024)

static int mt6761_queue_frame(struct mtk_crtc *mtk)
{
	struct mbox_chan *chan = mtk->cmdq_client.chan;
	struct cmdq_pkt *pkt = &mtk->cmdq_handle;
	struct device *dev = chan->mbox->dev;
	unsigned long flags;
	int ret;

	/* Do not recycle an outstanding DMA mapping on flush failure. */
	ret = mbox_flush(chan, 2000);
	if (ret < 0)
		return ret;

	ret = mt6761_reap_color(mtk);
	if (ret)
		return ret;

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

	mtk_crtc_ddp_config(&mtk->base, pkt);
	/* A failed append advances the size counter beyond the mapping. */
	if (pkt->cmd_buf_size > pkt->buf_size) {
		ret = -ENOSPC;
		goto put;
	}
	if (to_mtk_crtc_state(mtk->base.state)->f21_color_pending) {
		ret = mt6761_color_append_frame(&mtk->f21_color, mtk->ddp_comp[5]->dev,
						 mtk->ddp_comp[7]->dev, mtk->base.state, pkt);
		if (ret)
			goto put;
	}
	ret = cmdq_pkt_eoc(pkt);
	if (ret)
		goto put;

	dma_sync_single_for_device(dev, pkt->pa_base, pkt->cmd_buf_size, DMA_TO_DEVICE);
	spin_lock_irqsave(&mtk->config_lock, flags);
	mtk->config_updating = false;
	WRITE_ONCE(mtk->f21_inflight, true);
	mtk->cmdq_vblank_cnt = 3;
	spin_unlock_irqrestore(&mtk->config_lock, flags);

	ret = mbox_send_message(chan, pkt);
	if (ret >= 0) {
		mbox_client_txdone(chan, 0);
		/* The receive callback owns the PM reference. Only color
		 * commits need synchronous publication of the staged caches.
		 */
		if (!mtk->f21_color.matrix)
			return 0;
		wait_event_timeout(mtk->cb_blocking_queue,
				   !smp_load_acquire(&mtk->f21_inflight),
				   msecs_to_jiffies(500));
		ret = mbox_flush(chan, 2000);
		if (ret < 0)
			return ret;
		ret = mt6761_reap_color(mtk);
		if (!ret)
			to_mtk_crtc_state(mtk->base.state)->f21_color_pending = false;
		return ret;
	}
	WRITE_ONCE(mtk->f21_inflight, false);
	mtk->cmdq_vblank_cnt = 0;
put:
	mt6761_color_finish_frame(&mtk->f21_color, false);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	return ret;
}
#endif

static void mtk_crtc_update_config(struct mtk_crtc *mtk_crtc, bool needs_vblank)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct cmdq_pkt *cmdq_handle = &mtk_crtc->cmdq_handle;
#endif
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct mtk_drm_private *priv = crtc->dev->dev_private;
	unsigned int pending_planes = 0, pending_async_planes = 0;
	int i;
	unsigned long flags;

	if (mtk_crtc->f21_scanout && !mtk_crtc->enabled)
		return;

	mutex_lock(&mtk_crtc->hw_lock);

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = true;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

	if (needs_vblank)
		mtk_crtc->pending_needs_vblank = true;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		if (plane_state->pending.dirty) {
			plane_state->pending.config = true;
			plane_state->pending.dirty = false;
			pending_planes |= BIT(i);
		} else if (plane_state->pending.async_dirty) {
			plane_state->pending.async_config = true;
			plane_state->pending.async_dirty = false;
			pending_async_planes |= BIT(i);
		}
	}
	if (pending_planes)
		mtk_crtc->pending_planes = true;
	if (pending_async_planes)
		mtk_crtc->pending_async_planes = true;

	/* Count one input per batch, independent of queue completion or vblank. */
	if (mtk_crtc->f21_primary && (pending_planes || pending_async_planes))
		mt6761_primary_input(mtk_crtc->f21_primary, ktime_get_ns());

	/* F21 configuration takes sleeping PM and component locks. */
	if (mtk_crtc->f21_scanout && !priv->data->shadow_register
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	    && !mtk_crtc->cmdq_client.chan
#endif
	   ) {
		if (mtk_crtc->pending_planes || mtk_crtc->pending_async_planes)
			drm_crtc_wait_one_vblank(crtc);
		mtk_crtc_ddp_config(crtc, NULL);
	}
	if (priv->data->shadow_register) {
		mtk_mutex_acquire(mtk_crtc->mutex);
		mtk_crtc_ddp_config(crtc, NULL);
		mtk_mutex_release(mtk_crtc->mutex);
	}
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->f21_scanout && mtk_crtc->cmdq_client.chan) {
		int ret = mt6761_queue_frame(mtk_crtc);

		if (ret) {
			DRM_ERROR("F21 frame queue failed: %d\n", ret);
			spin_lock_irqsave(&mtk_crtc->config_lock, flags);
			mtk_crtc->config_updating = false;
			if (mtk_crtc->pending_needs_vblank) {
				mtk_crtc_finish_page_flip(mtk_crtc);
				mtk_crtc->pending_needs_vblank = false;
			}
			spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
		}
		goto update_config_out;
	}
	if (mtk_crtc->cmdq_client.chan) {
		mbox_flush(mtk_crtc->cmdq_client.chan, 2000);
		cmdq_handle->cmd_buf_size = 0;
		cmdq_pkt_clear_event(cmdq_handle, mtk_crtc->cmdq_event);
		cmdq_pkt_wfe(cmdq_handle, mtk_crtc->cmdq_event, false);
		mtk_crtc_ddp_config(crtc, cmdq_handle);
		cmdq_pkt_eoc(cmdq_handle);
		dma_sync_single_for_device(mtk_crtc->cmdq_client.chan->mbox->dev,
					   cmdq_handle->pa_base,
					   cmdq_handle->cmd_buf_size,
					   DMA_TO_DEVICE);
		/*
		 * CMDQ command should execute in next 3 vblank.
		 * One vblank interrupt before send message (occasionally)
		 * and one vblank interrupt after cmdq done,
		 * so it's timeout after 3 vblank interrupt.
		 * If it fail to execute in next 3 vblank, timeout happen.
		 */
		mtk_crtc->cmdq_vblank_cnt = 3;

		spin_lock_irqsave(&mtk_crtc->config_lock, flags);
		mtk_crtc->config_updating = false;
		spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

		if (pm_runtime_resume_and_get(mtk_crtc->cmdq_client.chan->mbox->dev) < 0)
			goto update_config_out;

		mbox_send_message(mtk_crtc->cmdq_client.chan, cmdq_handle);
		mbox_client_txdone(mtk_crtc->cmdq_client.chan, 0);
		goto update_config_out;
	}
#endif
	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = false;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
update_config_out:
#endif
	mutex_unlock(&mtk_crtc->hw_lock);
}

static void mtk_crtc_ddp_irq(void *data)
{
	struct drm_crtc *crtc = data;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv = crtc->dev->dev_private;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (!mtk_crtc->f21_scanout && !priv->data->shadow_register &&
	    !mtk_crtc->cmdq_client.chan)
		mtk_crtc_ddp_config(crtc, NULL);
	else if (mtk_crtc->cmdq_vblank_cnt > 0 && --mtk_crtc->cmdq_vblank_cnt == 0)
		DRM_ERROR("mtk_crtc %d CMDQ execute command timeout!\n",
			  drm_crtc_index(&mtk_crtc->base));
#else
	if (!mtk_crtc->f21_scanout && !priv->data->shadow_register)
		mtk_crtc_ddp_config(crtc, NULL);
#endif
	mtk_drm_finish_page_flip(mtk_crtc);
}

static int mtk_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];

	mtk_ddp_comp_enable_vblank(comp);

	return 0;
}

static void mtk_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];

	mtk_ddp_comp_disable_vblank(comp);
}

static void mtk_crtc_update_output(struct drm_crtc *crtc,
				   struct drm_atomic_state *state)
{
	int crtc_index = drm_crtc_index(crtc);
	int i;
	struct device *dev;
	struct drm_crtc_state *crtc_state = state->crtcs[crtc_index].new_state;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv;
	unsigned int encoder_mask = crtc_state->encoder_mask;

	if (!crtc_state->connectors_changed)
		return;

	if (!mtk_crtc->num_conn_routes)
		return;

	priv = ((struct mtk_drm_private *)crtc->dev->dev_private)->all_drm_private[crtc_index];
	dev = priv->dev;

	dev_dbg(dev, "connector change:%d, encoder mask:0x%x for crtc:%d\n",
		crtc_state->connectors_changed, encoder_mask, crtc_index);

	for (i = 0; i < mtk_crtc->num_conn_routes; i++) {
		unsigned int comp_id = mtk_crtc->conn_routes[i].route_ddp;
		struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

		if (comp->encoder_index >= 0 &&
		    (encoder_mask & BIT(comp->encoder_index))) {
			mtk_crtc->ddp_comp[mtk_crtc->ddp_comp_nr - 1] = comp;
			dev_dbg(dev, "Add comp_id: %d at path index %d\n",
				comp->id, mtk_crtc->ddp_comp_nr - 1);
			break;
		}
	}
}

int mtk_crtc_plane_check(struct drm_crtc *crtc, struct drm_plane *plane,
			 struct mtk_plane_state *state)
{
	unsigned int local_layer;
	struct mtk_ddp_comp *comp;

	comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
	if (comp)
		return mtk_ddp_comp_layer_check(comp, local_layer, state);
	return 0;
}

void mtk_crtc_plane_disable(struct drm_crtc *crtc, struct drm_plane *plane)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_plane_state *plane_state = to_mtk_plane_state(plane->state);
	int i;

	/* no need to wait for disabling the plane by CPU */
	if (!mtk_crtc->cmdq_client.chan)
		return;

	if (!mtk_crtc->enabled)
		return;

	/* set pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *mtk_plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *mtk_plane_state = to_mtk_plane_state(mtk_plane->state);

		if (mtk_plane->index == plane->index) {
			memcpy(mtk_plane_state, plane_state, sizeof(*plane_state));
			break;
		}
	}
	mtk_crtc_update_config(mtk_crtc, false);

	/* wait for planes to be disabled by CMDQ */
	wait_event_timeout(mtk_crtc->cb_blocking_queue,
			   mtk_crtc->f21_scanout ?
				   !READ_ONCE(mtk_crtc->f21_inflight) :
				   mtk_crtc->cmdq_vblank_cnt == 0,
			   msecs_to_jiffies(500));
#endif
}

void mtk_crtc_async_update(struct drm_crtc *crtc, struct drm_plane *plane,
			   struct drm_atomic_state *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (!mtk_crtc->enabled)
		return;

	mtk_crtc_update_config(mtk_crtc, false);
}

static void mtk_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_state *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	int ret;

	DRM_DEBUG_DRIVER("%s %d\n", __func__, crtc->base.id);

	if (mtk_crtc->f21_stop_pending) {
		ret = mtk_crtc_ddp_hw_fini(mtk_crtc);
		if (ret) {
			dev_err(comp->dev, "display drain retry failed: %d\n", ret);
			return;
		}
		mtk_crtc->f21_stop_pending = false;
		mtk_ddp_comp_power_off(comp);
	}
	ret = mtk_ddp_comp_power_on(comp);
	if (ret < 0) {
		DRM_DEV_ERROR(comp->dev, "Failed to enable power domain: %d\n", ret);
		return;
	}

	mtk_crtc_update_output(crtc, state);

	ret = mtk_crtc_ddp_hw_init(mtk_crtc);
	if (ret) {
		mtk_ddp_comp_power_off(comp);
		return;
	}

	drm_crtc_vblank_on(crtc);
	mtk_crtc->rsz_valid = false;
	if (mtk_crtc->f21_scanout) {
		const struct drm_display_mode *mode = &crtc->state->adjusted_mode;
		struct mt6761_primary_state primary = {
			.layers = mtk_crtc->layer_nr,
			.width = mode->hdisplay,
			.height = mode->vdisplay,
			.refresh_centihz = mt6761_primary_centihz(mode->clock, mode->htotal,
							      mode->vtotal),
		};

		mt6761_crtc_publish_mode(mtk_crtc, &primary);
	}
	mtk_crtc->enabled = true;
}

static int mtk_crtc_drain_planes(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	u64 before = 0;
	long idle = 1;
	int i;

	/* Set all pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		plane_state->pending.enable = false;
		plane_state->pending.config = true;
	}
	mtk_crtc->pending_planes = true;

	mtk_crtc_update_config(mtk_crtc, false);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	/* Wait for planes to be disabled by cmdq */
	if (mtk_crtc->cmdq_client.chan)
		idle = wait_event_timeout(mtk_crtc->cb_blocking_queue,
				   mtk_crtc->f21_scanout ?
				   !READ_ONCE(mtk_crtc->f21_inflight) :
				   mtk_crtc->cmdq_vblank_cnt == 0,
				   msecs_to_jiffies(500));
#endif
	/* Wait for planes to be disabled */
	if (mtk_crtc->f21_scanout)
		before = drm_crtc_vblank_count(crtc);
	drm_crtc_wait_one_vblank(crtc);
	if (mtk_crtc->f21_scanout && (!idle || before == drm_crtc_vblank_count(crtc)))
		return -ETIMEDOUT;
	return 0;
}

/* The panel sends sleep commands in bridge post-disable, before the
 * generic CRTC disable callback. Finish the last plane update while DSI
 * can still supply vblank. Keep DDP and the DSI power references until
 * the normal teardown callbacks.
 */
int mtk_crtc_drain_f21(struct drm_crtc *crtc, struct device *dsi)
{
	struct mtk_crtc *mtk;
	int ret;

	if (!crtc || !dsi)
		return -EINVAL;
	mtk = to_mtk_crtc(crtc);
	if (!mtk->enabled || !mtk->f21_scanout || mtk->ddp_comp_nr != 10 ||
	    mtk->ddp_comp[9]->dev != dsi)
		return -ENODEV;
	if (mtk->f21_drained)
		return 0;
	mt6761_crtc_publish_mode(mtk, NULL);
	ret = mtk_crtc_drain_planes(crtc);
	if (ret)
		return ret;
	drm_crtc_vblank_off(crtc);
	mtk->f21_drained = true;
	return 0;
}

static void mtk_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];

	DRM_DEBUG_DRIVER("%s %d\n", __func__, crtc->base.id);
	if (!mtk_crtc->enabled)
		return;

	if (!mtk_crtc->f21_drained) {
		if (mtk_crtc->f21_scanout)
			mt6761_crtc_publish_mode(mtk_crtc, NULL);
		if (mtk_crtc_drain_planes(crtc))
			dev_warn(comp->dev, "final frame drain timeout\n");
		drm_crtc_vblank_off(crtc);
	}
	mtk_crtc->f21_drained = false;
	mtk_crtc->f21_stop_pending = !!mtk_crtc_ddp_hw_fini(mtk_crtc);
	if (mtk_crtc->f21_stop_pending)
		dev_err(comp->dev, "display drain failed, retaining power and clocks\n");
	else
		mtk_ddp_comp_power_off(comp);
	mtk_crtc_finish_disable(crtc);

	mtk_crtc->enabled = false;
}

static void mtk_crtc_atomic_begin(struct drm_crtc *crtc,
				  struct drm_atomic_state *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									  crtc);
	struct mtk_crtc_state *mtk_crtc_state = to_mtk_crtc_state(crtc_state);
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	unsigned long flags;

	if (mtk_crtc->event && mtk_crtc_state->base.event)
		DRM_ERROR("new event while there is still a pending event\n");

	if (mtk_crtc_state->base.event) {
		mtk_crtc_state->base.event->pipe = drm_crtc_index(crtc);
		WARN_ON(drm_crtc_vblank_get(crtc) != 0);

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		mtk_crtc->event = mtk_crtc_state->base.event;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

		mtk_crtc_state->base.event = NULL;
	}
}

static void mtk_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_state *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	int i;

	if (mtk_crtc->f21_scanout)
		mtk_crtc_stage_rsz(mtk_crtc, to_mtk_crtc_state(crtc->state));

	if (!mtk_crtc->f21_scanout && crtc->state->color_mgmt_changed)
		for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
			mtk_ddp_gamma_set(mtk_crtc->ddp_comp[i], crtc->state);
			mtk_ddp_ctm_set(mtk_crtc->ddp_comp[i], crtc->state);
		}
	mtk_crtc_update_config(mtk_crtc, !!mtk_crtc->event);
}

static const struct drm_crtc_funcs mtk_crtc_funcs = {
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.destroy		= mtk_crtc_destroy,
	.reset			= mtk_crtc_reset,
	.atomic_duplicate_state	= mtk_crtc_duplicate_state,
	.atomic_destroy_state	= mtk_crtc_destroy_state,
	.enable_vblank		= mtk_crtc_enable_vblank,
	.disable_vblank		= mtk_crtc_disable_vblank,
};

static const struct drm_crtc_helper_funcs mtk_crtc_helper_funcs = {
	.mode_fixup	= mtk_crtc_mode_fixup,
	.mode_set_nofb	= mtk_crtc_mode_set_nofb,
	.mode_valid	= mtk_crtc_mode_valid,
	.atomic_check	= mtk_crtc_check_rsz,
	.atomic_begin	= mtk_crtc_atomic_begin,
	.atomic_flush	= mtk_crtc_atomic_flush,
	.atomic_enable	= mtk_crtc_atomic_enable,
	.atomic_disable	= mtk_crtc_atomic_disable,
};

static int mtk_crtc_init(struct drm_device *drm, struct mtk_crtc *mtk_crtc,
			 unsigned int pipe)
{
	struct drm_plane *primary = NULL;
	struct drm_plane *cursor = NULL;
	int i, ret;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_PRIMARY)
			primary = &mtk_crtc->planes[i];
		else if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_CURSOR)
			cursor = &mtk_crtc->planes[i];
	}

	ret = drm_crtc_init_with_planes(drm, &mtk_crtc->base, primary, cursor,
					&mtk_crtc_funcs, NULL);
	if (ret)
		goto err_cleanup_crtc;

	drm_crtc_helper_add(&mtk_crtc->base, &mtk_crtc_helper_funcs);

	return 0;

err_cleanup_crtc:
	drm_crtc_cleanup(&mtk_crtc->base);
	return ret;
}

/* MT6761 cascades its overlays through a resizer with no memory planes. */
static bool mtk_crtc_has_rsz_cascade(const struct mtk_crtc *crtc)
{
	return crtc->ddp_comp_nr >= 3 &&
	       crtc->ddp_comp[0]->id == DDP_COMPONENT_OVL_2L0 &&
	       crtc->ddp_comp[1]->id == DDP_COMPONENT_RSZ0 &&
	       crtc->ddp_comp[2]->id == DDP_COMPONENT_OVL0;
}

static int mtk_crtc_num_comp_planes(struct mtk_crtc *mtk_crtc, int comp_idx)
{
	struct mtk_ddp_comp *comp;

	if (mtk_crtc_has_rsz_cascade(mtk_crtc)) {
		if (comp_idx != 0 && comp_idx != 2)
			return 0;
		return mtk_ddp_comp_layer_nr(mtk_crtc->ddp_comp[comp_idx]);
	}

	if (comp_idx > 1)
		return 0;

	comp = mtk_crtc->ddp_comp[comp_idx];
	if (!comp->funcs)
		return 0;

	if (comp_idx == 1 && !comp->funcs->bgclr_in_on)
		return 0;

	return mtk_ddp_comp_layer_nr(comp);
}

static inline
enum drm_plane_type mtk_crtc_plane_type(unsigned int plane_idx,
					unsigned int num_planes)
{
	if (plane_idx == 0)
		return DRM_PLANE_TYPE_PRIMARY;
	else if (plane_idx == (num_planes - 1))
		return DRM_PLANE_TYPE_CURSOR;
	else
		return DRM_PLANE_TYPE_OVERLAY;

}

static int mtk_crtc_init_comp_planes(struct drm_device *drm_dev,
				     struct mtk_crtc *mtk_crtc,
				     int comp_idx, int pipe)
{
	bool cascade = mtk_crtc_has_rsz_cascade(mtk_crtc);
	int num_planes = mtk_crtc_num_comp_planes(mtk_crtc, comp_idx);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[comp_idx];
	unsigned int total = num_planes;
	int i, ret;

	/* The cursor is the last physical plane across both overlays. */
	if (cascade)
		total = mtk_crtc_num_comp_planes(mtk_crtc, 0) +
			mtk_crtc_num_comp_planes(mtk_crtc, 2);

	for (i = 0; i < num_planes; i++) {
		ret = mtk_plane_init(drm_dev,
				&mtk_crtc->planes[mtk_crtc->layer_nr],
				BIT(pipe),
				mtk_crtc_plane_type(mtk_crtc->layer_nr, total),
				mtk_ddp_comp_supported_rotations(comp),
				mtk_ddp_comp_get_blend_modes(comp),
				mtk_ddp_comp_get_formats(comp),
				mtk_ddp_comp_get_num_formats(comp),
				mtk_ddp_comp_is_afbc_supported(comp),
				cascade ? mtk_crtc->layer_nr : i);
		if (ret)
			return ret;

		mtk_crtc->layer_nr++;
	}
	return 0;
}

struct device *mtk_crtc_dma_dev_get(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = NULL;

	if (!crtc)
		return NULL;

	mtk_crtc = to_mtk_crtc(crtc);
	if (!mtk_crtc)
		return NULL;

	return mtk_crtc->dma_dev;
}

int mtk_crtc_create(struct drm_device *drm_dev, const unsigned int *path,
		    unsigned int path_len, int priv_data_index,
		    const struct mtk_drm_route *conn_routes,
		    unsigned int num_conn_routes)
{
	struct mtk_drm_private *priv = drm_dev->dev_private;
	struct device *dev = drm_dev->dev;
	struct mtk_crtc *mtk_crtc;
	unsigned int num_comp_planes = 0;
	int ret;
	int i;
	bool has_ctm = false;
	uint gamma_lut_size = 0;
	struct drm_crtc *tmp;
	int crtc_i = 0;

	if (!path)
		return 0;

	priv = priv->all_drm_private[priv_data_index];

	drm_for_each_crtc(tmp, drm_dev)
		crtc_i++;

	for (i = 0; i < path_len; i++) {
		enum mtk_ddp_comp_id comp_id = path[i];
		struct device_node *node;
		struct mtk_ddp_comp *comp;

		node = priv->comp_node[comp_id];
		comp = &priv->ddp_comp[comp_id];

		/* Not all drm components have a DTS device node, such as ovl_adaptor,
		 * which is the drm bring up sub driver
		 */
		if (!node && comp_id != DDP_COMPONENT_DRM_OVL_ADAPTOR) {
			dev_info(dev,
				"Not creating crtc %d because component %d is disabled or missing\n",
				crtc_i, comp_id);
			return 0;
		}

		if (!comp->dev) {
			dev_err(dev, "Component %pOF not initialized\n", node);
			return -ENODEV;
		}
	}

	mtk_crtc = devm_kzalloc(dev, sizeof(*mtk_crtc), GFP_KERNEL);
	if (!mtk_crtc)
		return -ENOMEM;

	mtk_crtc->mmsys_dev = priv->mmsys_dev;
	mtk_crtc->ddp_comp_nr = path_len;
	mtk_crtc->f21_scanout = path_len >= 4 &&
		path[0] == DDP_COMPONENT_OVL_2L0 && path[1] == DDP_COMPONENT_RSZ0 &&
		path[2] == DDP_COMPONENT_OVL0 && path[3] == DDP_COMPONENT_RDMA0 &&
		priv->ddp_comp[path[0]].dev &&
		of_device_is_compatible(priv->ddp_comp[path[0]].dev->of_node,
					"mediatek,mt6761-disp-ovl-2l");
	mtk_crtc->ddp_comp = devm_kcalloc(dev,
					  mtk_crtc->ddp_comp_nr + (conn_routes ? 1 : 0),
					  sizeof(*mtk_crtc->ddp_comp),
					  GFP_KERNEL);
	if (!mtk_crtc->ddp_comp)
		return -ENOMEM;

	mtk_crtc->mutex = mtk_mutex_get(priv->mutex_dev);
	if (IS_ERR(mtk_crtc->mutex)) {
		ret = PTR_ERR(mtk_crtc->mutex);
		dev_err(dev, "Failed to get mutex: %d\n", ret);
		return ret;
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		unsigned int comp_id = path[i];
		struct mtk_ddp_comp *comp;

		comp = &priv->ddp_comp[comp_id];
		mtk_crtc->ddp_comp[i] = comp;

		if (comp->funcs) {
			if (comp->funcs->gamma_set && comp->funcs->gamma_get_lut_size) {
				unsigned int lut_sz = mtk_ddp_gamma_get_lut_size(comp);

				if (lut_sz)
					gamma_lut_size = lut_sz;
			}

			if (comp->funcs->ctm_set)
				has_ctm = true;
		}

		mtk_ddp_comp_register_vblank_cb(comp, mtk_crtc_ddp_irq,
						&mtk_crtc->base);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		num_comp_planes += mtk_crtc_num_comp_planes(mtk_crtc, i);

	mtk_crtc->planes = devm_kcalloc(dev, num_comp_planes,
					sizeof(struct drm_plane), GFP_KERNEL);
	if (!mtk_crtc->planes)
		return -ENOMEM;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_crtc_init_comp_planes(drm_dev, mtk_crtc, i, crtc_i);
		if (ret)
			return ret;
	}

	/*
	 * Default to use the first component as the dma dev.
	 * In the case of ovl_adaptor sub driver, it needs to use the
	 * dma_dev_get function to get representative dma dev.
	 */
	mtk_crtc->dma_dev = mtk_ddp_comp_dma_dev_get(&priv->ddp_comp[path[0]]);

	ret = mtk_crtc_init(drm_dev, mtk_crtc, crtc_i);
	if (ret < 0)
		return ret;

	if (gamma_lut_size)
		drm_mode_crtc_set_gamma_size(&mtk_crtc->base, gamma_lut_size);
	drm_crtc_enable_color_mgmt(&mtk_crtc->base, 0, has_ctm, gamma_lut_size);
	mutex_init(&mtk_crtc->hw_lock);
	spin_lock_init(&mtk_crtc->config_lock);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	i = priv->mbox_index++;
	mtk_crtc->cmdq_client.client.dev = mtk_crtc->mmsys_dev;
	mtk_crtc->cmdq_client.client.tx_block = false;
	mtk_crtc->cmdq_client.client.knows_txdone = true;
	mtk_crtc->cmdq_client.client.rx_callback = ddp_cmdq_cb;
	mtk_crtc->cmdq_client.chan =
			mbox_request_channel(&mtk_crtc->cmdq_client.client, i);
	if (IS_ERR(mtk_crtc->cmdq_client.chan)) {
		dev_dbg(dev, "mtk_crtc %d failed to create mailbox client, writing register by CPU now\n",
			drm_crtc_index(&mtk_crtc->base));
		mtk_crtc->cmdq_client.chan = NULL;
	}

	if (mtk_crtc->cmdq_client.chan) {
		ret = of_property_read_u32_index(priv->mutex_node,
						 "mediatek,gce-events",
						 i,
						 &mtk_crtc->cmdq_event);
		if (ret) {
			dev_dbg(dev, "mtk_crtc %d failed to get mediatek,gce-events property\n",
				drm_crtc_index(&mtk_crtc->base));
			mbox_free_channel(mtk_crtc->cmdq_client.chan);
			mtk_crtc->cmdq_client.chan = NULL;
		} else {
			ret = cmdq_pkt_create(&mtk_crtc->cmdq_client,
					      &mtk_crtc->cmdq_handle,
					      mtk_crtc->f21_scanout ? MT6761_FRAME_BYTES : PAGE_SIZE);
			if (ret) {
				dev_dbg(dev, "mtk_crtc %d failed to create cmdq packet\n",
					drm_crtc_index(&mtk_crtc->base));
				mbox_free_channel(mtk_crtc->cmdq_client.chan);
				mtk_crtc->cmdq_client.chan = NULL;
			}
		}

		/* for sending blocking cmd in crtc disable */
		init_waitqueue_head(&mtk_crtc->cb_blocking_queue);
	}
#endif

	if (conn_routes) {
		for (i = 0; i < num_conn_routes; i++) {
			unsigned int comp_id = conn_routes[i].route_ddp;
			struct device_node *node = priv->comp_node[comp_id];
			struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

			if (!comp->dev) {
				dev_dbg(dev, "comp_id:%d, Component %pOF not initialized\n",
					comp_id, node);
				/* mark encoder_index to -1, if route comp device is not enabled */
				comp->encoder_index = -1;
				continue;
			}

			mtk_ddp_comp_encoder_index_set(&priv->ddp_comp[comp_id]);
		}

		mtk_crtc->num_conn_routes = num_conn_routes;
		mtk_crtc->conn_routes = conn_routes;

		/* increase ddp_comp_nr at the end of mtk_crtc_create */
		mtk_crtc->ddp_comp_nr++;
	}

	return 0;
}
