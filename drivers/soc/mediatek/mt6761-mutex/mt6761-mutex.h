/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MT6761_MUTEX_H
#define _MT6761_MUTEX_H
#include <linux/types.h>

struct mtk_mutex;
#define MT6761_DISPLAY_MUTEX_COUNT 4

struct mt6761_mutex_irq_stats {
	u64 sof;
	u64 eof;
	u64 reg_update;
	u64 update_timeout;
	u64 irq_calls;
	u64 spurious;
	u32 last_status;
	u32 last_status1;
	int last_error;
	bool quarantined;
};
enum mt6761_mutex_dsi_mode {
	MT6761_MUTEX_DSI_VIDEO,
	MT6761_MUTEX_DSI_COMMAND,
	MT6761_MUTEX_DSI_COMMAND_EOF,
};

/* Caller holds the prepared display domain/digital-clock context. */
int mt6761_mutex_set_dsi_mode(struct mtk_mutex *mutex,
			    enum mt6761_mutex_dsi_mode mode);
int mt6761_mutex_set_sof_wait(struct mtk_mutex *mutex, bool wait);
int mt6761_mutex_get_irq_stats(struct mtk_mutex *mutex,
			     struct mt6761_mutex_irq_stats *stats);
/* Once per accepted enable operation, after packet execution/cancel is fenced. */
int mt6761_mutex_cmdq_complete(struct mtk_mutex *mutex);
#endif
