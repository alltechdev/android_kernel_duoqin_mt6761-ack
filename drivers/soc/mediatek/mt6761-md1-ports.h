/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * F21 Pro 4.19, 032680ae0e12609682d8338738559392d79cbb1b
 * drivers/misc/mediatek/eccci/{inc/ccci_core.h,port/port_cfg.c,
 * port/port_proxy.c,port/port_rpc.c,port/port_char.c,hif/ccci_hif_internal.h}
 */
#ifndef MT6761_MD1_PORTS_H
#define MT6761_MD1_PORTS_H

#include <linux/errno.h>
#include <linux/ioctl.h>
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/unaligned.h>

#define MD1_PORT_MTU	3456U
#define MD1_PORT_HDR	16U
#define MD1_PORT_MAX	3584U
#define MD1_PORT_FS	14
#define MD1_PORT_RPC	32

struct mt6761_md1_route {
	const char *name;
	u8 rx;
	u8 tx;
	u8 queue;
	u8 exception;
	bool header;
};

/* Order follows the MD1 character minors 1..27. Zero RX is ioctl-only. */
static const struct mt6761_md1_route md1_routes[] = {
	{ "ccci_aud",          4,   5, 0, 0xff, true },
	{ "ccci_md_log_ctrl",  6,   8, 1, 6, false },
	{ "ttyC0",            10,  12, 5, 0xff, false },
	{ "ccci_fs",          14,  15, 4, 1, true },
	{ "ttyC2",            38,  40, 1, 0xff, false },
	{ "ttyC3",            60,  61, 1, 0xff, false },
	{ "ttyC1",            42,  43, 2, 2, false },
	{ "ccci_imsv",        53,  52, 6, 0xff, false },
	{ "ccci_imsc",        55,  54, 6, 0xff, false },
	{ "ccci_imsa",        57,  56, 6, 0xff, false },
	{ "ccci_imsdc",       59,  58, 6, 0xff, false },
	{ "ccci_ioctl0", 0, 0, 0, 0, false },
	{ "ccci_ioctl1", 0, 0, 0, 0, false },
	{ "ccci_ioctl2", 0, 0, 0, 0, false },
	{ "ccci_ioctl3", 0, 0, 0, 0, false },
	{ "ccci_ioctl4", 0, 0, 0, 0, false },
	{ "ccci_it",          50,  51, 0, 0xff, true },
	{ "ccci_lb_it",       62,  63, 0, 0xff, false },
	{ "ccci_mdl_monitor", 94,  95, 1, 0xff, false },
	{ "ccci_rpc",         32,  33, 1, 1, true },
	{ "ccci_imsem",      102, 101, 6, 0xff, false },
	{ "ccci_imsm",       169, 170, 1, 0xff, false },
	{ "ccci_woa",        171, 172, 1, 0xff, false },
	{ "ccci_c2k_ppp",    165, 166, 3, 0xff, false },
	{ "ccci_c2k_agps",   167, 168, 1, 0xff, false },
	{ "ccci_ss_xcap",    173, 174, 1, 0xff, false },
	{ "ccci_bip",        175, 176, 1, 0xff, false },
};

#define MD1_PORT_COUNT ARRAY_SIZE(md1_routes)

static inline bool md1_boot_port(const struct mt6761_md1_route *r)
{
	return r->rx == MD1_PORT_FS || r->rx == MD1_PORT_RPC;
}

static inline int md1_route_rx(u32 queue, const u8 *frame, u32 bytes, bool exception)
{
	u16 channel;
	u32 i;

	if (!frame || bytes < MD1_PORT_HDR || bytes > MD1_PORT_MAX || queue > 6)
		return -EINVAL;
	channel = get_unaligned_le16(frame + 8);
	if (!channel)
		return -ENOENT;
	if (channel == MD1_PORT_RPC) {
		/* Only IPC_RPC_QUERY_AP_SYS_PROPERTY belongs to cccirpcd. */
		if (bytes < MD1_PORT_HDR + 8)
			return -EBADMSG;
		if (get_unaligned_le32(frame + MD1_PORT_HDR) != 0x400f)
			return -ENOENT;
	}
	for (i = 0; i < MD1_PORT_COUNT; i++) {
		const struct mt6761_md1_route *r = &md1_routes[i];

		if (r->rx == channel)
			return queue == (exception ? r->exception : r->queue) ?
				(int)i : -EPROTO;
	}
	return -ENOENT;
}

static inline int md1_port_count(const struct mt6761_md1_route *r, bool header,
				 size_t count)
{
	if (!r->tx)
		return -EOPNOTSUPP;
	if (!header)
		return count > MD1_PORT_MTU ? MD1_PORT_MTU : count;
	if (count < MD1_PORT_HDR)
		return -EINVAL;
	if (count > MD1_PORT_MTU + MD1_PORT_HDR + (r->rx == MD1_PORT_FS ? 4 : 0))
		return -EMSGSIZE;
	return count;
}

/* Caller has copied the validated write into frame at offset 0 or 16. */
static inline void md1_port_encode(const struct mt6761_md1_route *r, u8 *frame,
				   u32 bytes, bool header, u16 seq, bool hs2)
{
	if (!header) {
		put_unaligned_le32(0, frame);
		put_unaligned_le32(0, frame + 12);
	}
	if (header && bytes == MD1_PORT_HDR)
		put_unaligned_le32(0xffffffff, frame);
	else
		put_unaligned_le32(bytes, frame + 4);
	put_unaligned_le16(r->tx, frame + 8);
	seq &= 0x7fff;
	if (!md1_boot_port(r) || hs2)
		seq |= 0x8000;
	put_unaligned_le16(seq, frame + 10);
}

/* The FSM monitor receives local control messages, never HIF packets.
 * MediaTek eccci/fsm/{ccci_fsm_internal.h,ccci_fsm_monitor.c,ccci_fsm_ioctl.c}.
 */
#define MD1_MONITOR_EXCEPTION	0xfaf50006U
#define MD1_MONITOR_CFG_UPDATE	0xfaf50009U

static inline u32 md1_monitor_request(unsigned int cmd)
{
	switch (cmd) {
	case _IO('C', 10):
		return 0xfaf50001;
	case _IO('C', 14):
	case _IO('C', 123):
		return 0xfaf50002;
	case _IO('C', 11):
		return 0xfaf50003;
	case _IO('C', 15):
	case _IO('C', 124):
		return 0xfaf50004;
	case _IO('C', 0):
		return 0xfaf50005;
	default:
		return 0;
	}
}

static inline void md1_monitor_encode(u8 *frame, u32 message, u32 reserved)
{
	put_unaligned_le32(0xffffffff, frame);
	put_unaligned_le32(message, frame + 4);
	put_unaligned_le32(0xf0000000, frame + 8);
	put_unaligned_le32(reserved, frame + 12);
}

#ifdef __KERNEL__
struct device;
struct mt6761_md1_controller;
struct mt6761_md1_ports;
int mt6761_md1_set_boot_data(void *data, const u32 words[16]);

struct mt6761_md1_ports *mt6761_md1_ports_alloc(struct device *dev,
						struct mt6761_md1_controller *c);
int mt6761_md1_ports_register(struct mt6761_md1_ports *p, int (*control)(void *, bool));
int mt6761_md1_monitor_send(struct mt6761_md1_ports *p, u32 message);
int mt6761_md1_ports_frame(void *data, u32 queue, const u8 *frame, u32 bytes);
int mt6761_md1_ports_rpc_tx_locked(struct mt6761_md1_ports *p, u8 *frame, u32 bytes);
void mt6761_md1_ports_flush(void *data);
void mt6761_md1_ports_status(struct mt6761_md1_ports *p, int type);
#endif
#endif
