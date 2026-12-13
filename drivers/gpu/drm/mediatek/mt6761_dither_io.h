/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 DITHER0. Caller serializes the display path and drains GCE before stop. */
#ifndef MT6761_DITHER_IO_H
#define MT6761_DITHER_IO_H

#include "mt6761_dither.h"

struct mt6761_dither {
	bool powered;
	bool needs_config;
	bool relay;
	bool queued_relay;
	struct cmdq_pkt *pending;
};

static inline int mt6761_dither_submit(struct mt6761_dither *state, void __iomem *regs,
				       struct cmdq_client_reg *client, struct cmdq_pkt *pkt,
				       enum mt6761_dither_op op, u32 w, u32 h, u32 bpp,
				       bool relay)
{
	struct mt6761_dither_program program;
	unsigned int i;
	int ret;

	if (!state->powered)
		return -EHOSTDOWN;
	if (state->pending && state->pending != pkt)
		return -EBUSY;
	if (state->needs_config && op != MT6761_DITHER_CONFIG)
		return -EIO;
	if (op != MT6761_DITHER_RELAY)
		relay = state->pending ? state->queued_relay : state->relay;
	ret = mt6761_dither_plan(&program, op, w, h, bpp, relay);
	if (ret)
		return ret;

	if (pkt) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		size_t checkpoint = pkt->cmd_buf_size;
		size_t bytes = 0;

		if (!client->size)
			return -EOPNOTSUPP;
		for (i = 0; i < program.count; i++) {
			const struct mt6761_dither_write *c = &program.writes[i];

			if (client->offset % 4 || client->offset > 0xffff - c->offset ||
			    client->size < c->offset + 4)
				return -ERANGE;
			bytes += CMDQ_INST_SIZE * (c->mask == ~0U ? 1 : 2);
		}
		if (!pkt->va_base || checkpoint % CMDQ_INST_SIZE || checkpoint > pkt->buf_size ||
		    bytes > pkt->buf_size - checkpoint)
			return -ENOSPC;
		for (i = 0; i < program.count; i++) {
			const struct mt6761_dither_write *c = &program.writes[i];

			ret = cmdq_pkt_write_mask(pkt, client->subsys, client->offset + c->offset,
						  c->value, c->mask);
			if (ret) {
				pkt->cmd_buf_size = checkpoint;
				return ret;
			}
		}
		state->pending = pkt;
		state->queued_relay = relay;
		return 0;
#else
		return -EOPNOTSUPP;
#endif
	}

	for (i = 0; i < program.count; i++) {
		const struct mt6761_dither_write *c = &program.writes[i];
		u32 value = c->value;

		if (c->mask != ~0U)
			value = (readl(regs + c->offset) & ~c->mask) | (value & c->mask);
		writel(value, regs + c->offset);
	}
	state->relay = relay;
	state->needs_config = false;
	return 0;
}

/* A failed packet can have partially executed. Reconfigure before resuming. */
static inline int mt6761_dither_complete(struct mt6761_dither *state, struct cmdq_pkt *pkt,
					 bool success)
{
	if (!pkt || state->pending != pkt)
		return -EINVAL;
	if (success)
		state->relay = state->queued_relay;
	state->pending = NULL;
	state->needs_config = !success;
	return success ? 0 : -EIO;
}

#endif
