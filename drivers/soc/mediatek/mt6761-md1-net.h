/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_MD1_NET_H
#define MT6761_MD1_NET_H

#include <linux/types.h>

struct device;
struct mt6761_md1_hif;
struct mt6761_md1_net;
struct mt6761_md1_rpc;

struct mt6761_md1_net *
mt6761_md1_net_register(struct device *dev, struct mt6761_md1_hif *hif,
			struct mt6761_md1_rpc *rpc);
void mt6761_md1_net_ready(struct mt6761_md1_net *net);
void mt6761_md1_net_packet(struct mt6761_md1_net *net, u32 id,
			   const u8 *buf, u32 len);
void mt6761_md1_net_flush(struct mt6761_md1_net *net);

#endif
