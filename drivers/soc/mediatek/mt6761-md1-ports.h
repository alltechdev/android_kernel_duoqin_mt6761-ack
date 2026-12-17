/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2015-2019 MediaTek Inc.
 * F21 Pro 4.19, 032680ae0e12609682d8338738559392d79cbb1b
 * drivers/misc/mediatek/eccci/{inc/ccci_core.h,port/port_cfg.c,
 * ccci_ipc_task_ID.h,port/port_ipc.c,
 * ccci_common_config.h,port_ipc.h,ccci_ipc_msg_id.h,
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
#define MD1_PORT_AUDIO	4
#define MD1_PORT_FS	14
#define MD1_PORT_RPC	32

/* MTK mtk_ccci_common.h MD_SIM_TYPE and eccci/port/port_sysmsg.c. */
#define MD1_SYS_RX	2
#define MD1_SYS_TX	3
#define MD1_SIM_TYPE	0x107
#define MD1_SIM_UNKNOWN	0xeeeeeeeeU

static inline bool md1_sim_reply(u32 queue, const u8 *frame, u32 bytes)
{
	return !queue && frame && bytes == MD1_PORT_HDR &&
		get_unaligned_le16(frame + 8) == MD1_SYS_RX &&
		get_unaligned_le32(frame + 4) == MD1_SIM_TYPE;
}

static inline void md1_sim_request(u8 *frame, u16 seq, u32 value)
{
	put_unaligned_le32(0xffffffff, frame);
	put_unaligned_le32(MD1_SIM_TYPE, frame + 4);
	put_unaligned_le16(MD1_SYS_TX, frame + 8);
	put_unaligned_le16(0x8000 | seq, frame + 10);
	put_unaligned_le32(value, frame + 12);
}

#define MD1_PORT_IPC	34
#define MD1_IPC_ILM	24U
#define MD1_IPC_AP	0x80000000U

/* eccci/ccci_modem.c and fsm/ccci_fsm_ioctl.c, CCCI_IOC_GET_AT_CH_NUM.
 * The MD half contains one feature (ID 0). Stock accepts a short LE value.
 */
#define MD1_AT_DEFAULT	4U
#define MD1_AT_RECORD	12U

static inline u32 md1_at_channels(const u8 *record)
{
	u32 len = get_unaligned_le32(record + 4);
	u32 count = 0, i;

	if (record[0] || !len || len > sizeof(count))
		return MD1_AT_DEFAULT;
	for (i = 0; i < len; i++)
		count |= (u32)record[8 + i] << (8 * i);
	return count;
}

struct mt6761_md1_route {
	const char *name;
	u8 rx;
	u8 tx;
	u8 queue;
	u8 exception;
	bool header;
	u8 task;
};

/* Order follows the MD1 character minors 1..27. Zero RX is ioctl-only. */
static const struct mt6761_md1_route md1_routes[] = {
	{ "ccci_aud", MD1_PORT_AUDIO, 5, 0, 0xff, true, 0 },
	{ "ccci_md_log_ctrl",  6,   8, 1, 6, false, 0 },
	{ "ttyC0",            10,  12, 5, 0xff, false, 0 },
	{ "ccci_fs",          14,  15, 4, 1, true, 0 },
	{ "ttyC2",            38,  40, 1, 0xff, false, 0 },
	{ "ttyC3",            60,  61, 1, 0xff, false, 0 },
	{ "ttyC1",            42,  43, 2, 2, false, 0 },
	{ "ccci_imsv",        53,  52, 6, 0xff, false, 0 },
	{ "ccci_imsc",        55,  54, 6, 0xff, false, 0 },
	{ "ccci_imsa",        57,  56, 6, 0xff, false, 0 },
	{ "ccci_imsdc",       59,  58, 6, 0xff, false, 0 },
	{ "ccci_ioctl0", 0, 0, 0, 0, false, 0 },
	{ "ccci_ioctl1", 0, 0, 0, 0, false, 0 },
	{ "ccci_ioctl2", 0, 0, 0, 0, false, 0 },
	{ "ccci_ioctl3", 0, 0, 0, 0, false, 0 },
	{ "ccci_ioctl4", 0, 0, 0, 0, false, 0 },
	{ "ccci_it",          50,  51, 0, 0xff, true, 0 },
	{ "ccci_lb_it",       62,  63, 0, 0xff, false, 0 },
	{ "ccci_mdl_monitor", 94,  95, 1, 0xff, false, 0 },
	{ "ccci_rpc",         32,  33, 1, 1, true, 0 },
	{ "ccci_imsem",      102, 101, 6, 0xff, false, 0 },
	{ "ccci_imsm",       169, 170, 1, 0xff, false, 0 },
	{ "ccci_woa",        171, 172, 1, 0xff, false, 0 },
	{ "ccci_c2k_ppp",    165, 166, 3, 0xff, false, 0 },
	{ "ccci_c2k_agps",   167, 168, 1, 0xff, false, 0 },
	{ "ccci_ss_xcap",    173, 174, 1, 0xff, false, 0 },
	{ "ccci_bip",        175, 176, 1, 0xff, false, 0 },
	/* NULL names reserve kernel tasks without exposing them to userspace. */
	{ "ccci_ipc_1220_0", 34, 36, 1, 0xff, false, 0 },
	{ "ccci_ipc_2",      34, 36, 1, 0xff, false, 2 },
	{ NULL,              34, 36, 1, 0xff, false, 3 },
	{ "ccci_ipc_4",      34, 36, 1, 0xff, false, 4 },
	{ "ccci_ipc_5",      34, 36, 1, 0xff, false, 5 },
	{ NULL,              34, 36, 1, 0xff, false, 6 },
	{ NULL,              34, 36, 1, 0xff, false, 7 },
	{ NULL,              34, 36, 1, 0xff, false, 8 },
	{ "ccci_ipc_9",      34, 36, 1, 0xff, false, 9 },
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
	if (channel == MD1_PORT_IPC &&
	    (bytes < MD1_PORT_HDR + MD1_IPC_ILM || get_unaligned_le32(frame + 4) != bytes))
		return -EBADMSG;
	if (channel == MD1_PORT_RPC) {
		/* Only IPC_RPC_QUERY_AP_SYS_PROPERTY belongs to cccirpcd. */
		if (bytes < MD1_PORT_HDR + 8)
			return -EBADMSG;
		if (get_unaligned_le32(frame + MD1_PORT_HDR) != 0x400f)
			return -ENOENT;
	}
	for (i = 0; i < MD1_PORT_COUNT; i++) {
		const struct mt6761_md1_route *r = &md1_routes[i];

		if (channel == MD1_PORT_IPC &&
		    get_unaligned_le32(frame + 12) != (MD1_IPC_AP | r->task))
			continue;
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
	if (r->rx == MD1_PORT_IPC) {
		if (count < MD1_IPC_ILM + (header ? MD1_PORT_HDR : 0))
			return -EINVAL;
		if (count > MD1_PORT_MTU + (header ? MD1_PORT_HDR : 0))
			return -EMSGSIZE;
	}
	if (!header)
		return count > MD1_PORT_MTU ? MD1_PORT_MTU : count;
	if (count < MD1_PORT_HDR)
		return -EINVAL;
	if (count > MD1_PORT_MTU + MD1_PORT_HDR + (r->rx == MD1_PORT_FS ? 4 : 0))
		return -EMSGSIZE;
	return count;
}

/* Caller has copied the validated write into frame at offset 0 or 16. */
static inline int md1_port_encode(const struct mt6761_md1_route *r, u8 *frame,
				   u32 bytes, bool header, u16 seq, bool hs2)
{
	if (!header) {
		put_unaligned_le32(0, frame);
		put_unaligned_le32(0, frame + 12);
	}
	if (r->rx == MD1_PORT_IPC) {
		u32 dest;

		if (bytes < MD1_PORT_HDR + MD1_IPC_ILM)
			return -EINVAL;
		dest = get_unaligned_le32(frame + MD1_PORT_HDR + 4);
		/* USBCLASS (11) is defined but absent from the MD task map. */
		if (dest > 13 || dest == 11)
			return -EINVAL;
		put_unaligned_le32(dest, frame + 12);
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
	return 0;
}

/* MT6761 overrides the L4C range to 0x40, followed by 0x20 EL1 IDs.
 * The first valid CCCIIPC message is CLIB_TIME_REQ (base + 1).
 */
#define MD1_IPC_TIME_BYTES (MD1_PORT_HDR + MD1_IPC_ILM + 20U)

static inline void md1_ipc_time(u8 *frame, u64 seconds, int zone, int dst)
{
	u8 *ilm = frame + MD1_PORT_HDR;
	u8 *param = ilm + MD1_IPC_ILM;

	put_unaligned_le32(MD1_IPC_AP | 5, ilm);
	put_unaligned_le32(7, ilm + 4);
	put_unaligned_le32(0, ilm + 8);
	put_unaligned_le32(0x80000061U, ilm + 12);
	put_unaligned_le32(1, ilm + 16);
	put_unaligned_le32(0, ilm + 20);
	param[0] = 1;
	param[1] = 0;
	put_unaligned_le16(20, param + 2);
	put_unaligned_le32(seconds, param + 4);
	put_unaligned_le32(seconds >> 32, param + 8);
	put_unaligned_le32(zone, param + 12);
	put_unaligned_le32(dst, param + 16);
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
int mt6761_md1_manual_power(struct mt6761_md1_ports *p, bool on);
int mt6761_md1_monitor_send(struct mt6761_md1_ports *p, u32 message);
int mt6761_md1_ports_frame(void *data, u32 queue, const u8 *frame, u32 bytes);
int mt6761_md1_ports_rpc_tx_locked(struct mt6761_md1_ports *p, u8 *frame, u32 bytes);
void mt6761_md1_ports_flush(void *data);
void mt6761_md1_ports_status(struct mt6761_md1_ports *p, int type);
#endif
#endif
