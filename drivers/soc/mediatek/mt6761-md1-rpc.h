/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 Pro MD6293 kernel RPC service. */
#ifndef MT6761_MD1_RPC_H
#define MT6761_MD1_RPC_H

#include <linux/types.h>

struct device;
struct mt6761_md1_ports;

struct mt6761_md1_rpc {
	struct mt6761_md1_ports *ports;
	int adc;
	u8 tx[22];
};

/* Initialize before controller start. Frame and reset run under its lock. */
int mt6761_md1_rpc_init(struct mt6761_md1_rpc *rpc, struct device *dev,
			struct mt6761_md1_ports *ports);
void mt6761_md1_rpc_reset(struct mt6761_md1_rpc *rpc);
int mt6761_md1_rpc_frame(struct mt6761_md1_rpc *rpc, u32 queue, const u8 *frame, u32 bytes);
int mt6761_md1_rpc_queue(struct mt6761_md1_rpc *rpc, u32 netif, bool ack);
#endif
