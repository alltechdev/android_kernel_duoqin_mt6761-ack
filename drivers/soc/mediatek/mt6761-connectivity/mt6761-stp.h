/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 4.19 reference 032680ae0e12609682d8338738559392d79cbb1b.
 * Adapted from connectivity/wmt/common_main/{include/stp_exp.h,
 * core/include/stp_core.h,linux/stp_btif.c}.
 */
#ifndef MT6761_STP_H
#define MT6761_STP_H

#ifdef __KERNEL__
#include <linux/types.h>
#endif

#define MT6761_STP_TX_MAX	2000 /* BTIF write, including STP overhead */
#define MT6761_STP_RX_MAX	2048 /* Full-mode payload */
#define MT6761_STP_ACK_SIZE	4

enum mt6761_stp_channel {
	MT6761_STP_BT,
	MT6761_STP_FM,
	MT6761_STP_GPS,
	MT6761_STP_WIFI,
	MT6761_STP_WMT,
	MT6761_STP_FW,
	MT6761_STP_INFO, /* GPS L5 instead when explicitly enabled by WMT */
	MT6761_STP_ANT,
	MT6761_STP_COEX, /* Local dispatch only, WMT opcode 0x16 on wire */
};

struct mt6761_stp {
	u8 frame[4 + MT6761_STP_RX_MAX + 2];
	u16 have;
	u16 need;
	u8 markers;
	bool resync;
	u8 tx_next;
	u8 tx_acked;
	u8 rx_acked;
	bool full;
	bool gps_l5;
};

/*
 * Serialize the codec with the STP queues. Callbacks copy or consume their
 * arguments immediately and must not re-enter the decoder. The owner queues
 * ACKs and retains encoded frames for retransmission until retired in order.
 */
struct mt6761_stp_ops {
	void (*packet)(void *ctx, u8 channel, const u8 *data, unsigned int len);
	void (*reply)(void *ctx, const u8 ack[MT6761_STP_ACK_SIZE]);
	void (*retire)(void *ctx, unsigned int count);
};

void mt6761_stp_reset(struct mt6761_stp *stp, bool full);
int mt6761_stp_encode(struct mt6761_stp *stp, u8 channel, const u8 *data,
		      unsigned int len, u8 *frame, unsigned int capacity);
int mt6761_stp_receive(struct mt6761_stp *stp, const u8 *data, unsigned int len,
		       const struct mt6761_stp_ops *ops, void *ctx);

#endif
