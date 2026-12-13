/* SPDX-License-Identifier: GPL-2.0-only */
/* Native F21 AAL integration contract. Copyright 2026 alltechdev. */
#ifndef MT6761_AAL_H
#define MT6761_AAL_H
#include <linux/types.h>
#include "mt6761_aal_uapi.h"
struct device;
struct cmdq_pkt;
struct platform_driver;
extern struct platform_driver mt6761_disp_aal_driver;

/* Parent provides real endpoints and keeps their devices alive until unbind.
 * color_hist executes in hard IRQ, cannot sleep, and requires a parent-held
 * COLOR clock/PM lease across AAL IRQ lifetime. Drain AAL IRQ before releasing
 * that lease. Other callbacks run in process context and must not reenter AAL.
 * pwm_apply must append (never CPU-fallback) when packet != NULL or fail before
 * changing hardware. legacy_backlight is the fitted led_mode5 BLS-PWM route,
 * not the independent PMIC-current control. Every callback reports real errors.
 */
enum mt6761_aal_refresh_event {
	MT6761_AAL_TRIGGER = 8,
	MT6761_AAL_DELAYED_TRIGGER_33MS = 10,
};
struct mt6761_aal_ops {
	void *context;
	int (*color_hist)(void *context, u32 *value);
	int (*pwm_max)(void *context, s32 *maximum);
	int (*pwm_apply)(void *context, s32 level, struct cmdq_pkt *packet);
	int (*legacy_backlight)(void *context, s32 level);
	int (*refresh)(void *context, enum mt6761_aal_refresh_event event);
};
int mtk_aal_bind_ops_f21(struct device *dev, const struct mt6761_aal_ops *ops);
void mtk_aal_unbind_ops_f21(struct device *dev);
struct mt6761_aal_config {
	u32 width, height;
	bool force_relay;
};
int mtk_aal_config_f21(struct device *dev, const struct mt6761_aal_config *config,
			struct cmdq_pkt *packet);
int mtk_aal_bypass_f21(struct device *dev, bool bypass, struct cmdq_pkt *packet);
int mtk_aal_partial_update_f21(struct device *dev, u32 width, u32 height,
			     struct cmdq_pkt *packet);
int mtk_aal_start_f21(struct device *dev);
int mtk_aal_stop_f21(struct device *dev);
int mtk_aal_clk_disable_f21(struct device *dev);
int mtk_aal_dirty_f21(struct device *dev);
int mtk_aal_eventctl_f21(struct device *dev, bool enable);
int mtk_aal_init_regs_f21(struct device *dev, const struct mt6761_aal_init_regs *regs,
			   struct cmdq_pkt *packet);
int mtk_aal_set_param_f21(struct device *dev, const struct mt6761_aal_param *param,
			   struct cmdq_pkt *packet);
int mtk_aal_notify_backlight_f21(struct device *dev, s32 level);
int mtk_aal_request_partial_f21(struct device *dev, s32 partial);
int mtk_aal_allow_partial_f21(struct device *dev);
int mtk_aal_set_panel_f21(struct device *dev, u32 panel_type);
int mtk_aal_set_ess_level_f21(struct device *dev, s32 level);
int mtk_aal_set_ess_enable_f21(struct device *dev, s32 enable);
int mtk_aal_set_dre_enable_f21(struct device *dev, s32 enable);
/* One listener per KMS owner. notify runs under hist_lock and cannot sleep. */
struct mt6761_aal_listener {
	void (*notify)(void *context, bool ready);
	void *context;
};
int mtk_aal_listen_f21(struct device *dev, const struct mt6761_aal_listener *listener);
void mtk_aal_unlisten_f21(struct device *dev, const struct mt6761_aal_listener *listener);

/* Nonblocking. Acknowledge only the generation copied to userspace. */
int mtk_aal_hist_try_f21(struct device *dev, struct mt6761_aal_hist *hist, u64 *generation);
void mtk_aal_hist_ack_f21(struct device *dev, u64 generation);
long mtk_aal_ioctl_f21(struct device *dev, unsigned int command, void __user *argument,
			struct cmdq_pkt *packet);
/* Packet owner must submit/drain or halt, then acknowledge execution. Append
 * failures require discarding the complete failed atomic program. Pending work
 * holds genuine AAL ownership and blocks final clock release.
 */
int mtk_aal_packet_complete_f21(struct device *dev, struct cmdq_pkt *packet, int status);
#endif
