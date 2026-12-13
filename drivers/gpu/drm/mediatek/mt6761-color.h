/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_DISP_COLOR_ENGINE_H
#define MT6761_DISP_COLOR_ENGINE_H
#include <linux/types.h>
#include "mt6761-color-pq-types.h"
struct device;
struct cmdq_pkt;

int mt6761_color_config(struct device *dev, u32 width, u32 height, struct cmdq_pkt *packet);
int mt6761_color_start(struct device *dev, struct cmdq_pkt *packet);
/* Caller proves upstream EOF/drain. Failure retains all PM/clock/module votes. */
int mt6761_color_stop(struct device *dev, bool upstream_drained);
int mt6761_color_clk_disable(struct device *dev);
/* NULL table retains current table; NULL cached chooses indexed PQ parameters. */
int mt6761_color_pq(struct device *dev, const struct DISP_PQ_PARAM *param,
	const struct DISPLAY_PQ_T *table, const struct DISPLAY_COLOR_REG *cached,
	struct cmdq_pkt *packet);
int mt6761_color_window(struct device *dev, const struct DISP_PQ_WIN_PARAM *window,
	struct cmdq_pkt *packet);
/* pq_only matches ddp_color_bypass_color; false matches full wrapper relay. */
int mt6761_color_relay(struct device *dev, bool bypass, bool pq_only,
	struct cmdq_pkt *packet);
int mt6761_color_tuning_window(struct device *dev, u32 window, struct cmdq_pkt *packet);
/* Exactly once after all writes executed or packet is halted and fenced.
 * A failed submission never transfers packet ownership. A successful append
 * retains the current clock/PM/module lease until this completion then stop.
 */
int mt6761_color_packet_complete(struct device *dev, struct cmdq_pkt *packet, int status);
/* Sample status under the acquired PM vote. No invented IRQ acknowledgement. */
int mt6761_color_status(struct device *dev, u32 *status);
int mt6761_color_window_result(struct device *dev, u32 *result);
/* Hard-IRQ-safe histogram sample. Caller retains a real COLOR clock/PM lease
 * and device lifetime, and must disable/drain its IRQ before lease release.
 * Returns -EHOSTDOWN without MMIO when inaccessible; no fabricated result.
 */
int mtk_color_hist_read_irq_f21(struct device *dev, u32 *result);
/* AFTER_STREAM_EOF: caller owns global GPR R4
 * (encoded0x24) until its result is consumed. Append only to an unsubmitted
 * packet; EOF ordering must be established by the real GCE consumer. A new
 * pending packet must be completed even if it contains only this read.
 */
int mt6761_color_capture(struct device *dev, struct cmdq_pkt *packet,
 bool after_stream_eof);
/* Copies accepted cached state; offline staging is applied at next start.
 * Pending packet returns -EINPROGRESS.
 * At least one output pointer is required. This is a memory snapshot and does
 * not acquire power or read registers.
 */
int mt6761_color_get_pq(struct device *dev, struct DISP_PQ_PARAM *param,
	struct DISPLAY_PQ_T *table, struct DISPLAY_COLOR_REG *cached, bool *cached_valid);
int mt6761_color_get_window(struct device *dev, struct DISP_PQ_WIN_PARAM *window,
	u32 *tuning_window);
/* Stock caches PQ settings while clocks are off. This operation validates and
 * changes memory only; no power/clock/MMIO/CMDQ operation occurs. It requires
 * no active native lease or pending packet. Non-NULL optional pointers replace
 * their corresponding state. replace_cached also permits selecting indexed
 * mode by passing cached=NULL. Other replace flags select scalar fields.
 */
struct mt6761_color_settings {
 const struct DISP_PQ_PARAM *param;
 const struct DISPLAY_PQ_T *table;
 const struct DISPLAY_COLOR_REG *cached;
 const struct DISP_PQ_WIN_PARAM *split;
 u32 tuning_window;
 bool replace_cached, replace_tuning_window, replace_bypass, bypass;
};
int mt6761_color_stage(struct device *dev, const struct mt6761_color_settings *settings);
#endif
