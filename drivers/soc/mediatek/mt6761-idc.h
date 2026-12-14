/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2015-2019 MediaTek Inc.
 * F21 4.19 032680ae0e12609682d8338738559392d79cbb1b, drivers/misc/mediatek/
 * eccci/{port_ipc.h,ccci_common_config.h,ccci_ipc_task_ID.h,port/port_ipc.c}
 * connectivity/wmt/common_main/{linux/{wmt_idc.c,include/wmt_idc.h},
 * core/{wmt_lib.c,wmt_core.c}}. The F21 uses offset-based IDC mapping.
 */
#ifndef MT6761_IDC_H
#define MT6761_IDC_H

#include <linux/errno.h>
#include <linux/types.h>
#include <linux/kernel.h>
#ifdef __KERNEL__
#include <linux/string.h>
#else
#include <string.h>
#endif
#include <linux/unaligned.h>

#define MT6761_IDC_EL1		0x80000040U
#define MT6761_IDC_TASK		0x80000003U
#define MT6761_IDC_WMT_MAX	1994U /* 2000-byte BTIF limit minus full STP framing */
#define MT6761_IDC_MD_MAX	(44U + 1023U)

/* Input starts at the CCCI header. The IPC task is in reserved, not ILM.dest.
 * The vendor WMT wrapper copies all but the last local byte into a buffer
 * of the advertised length. Zero-fill that pad instead of reusing stale data.
 */
static inline int mt6761_idc_command(const u8 *frame, size_t bytes, u8 *out, size_t room)
{
	u32 id, payload;

	if (bytes < 45 || get_unaligned_le32(frame + 4) != bytes ||
	    get_unaligned_le16(frame + 8) != 34 ||
	    get_unaligned_le32(frame + 12) != MT6761_IDC_TASK)
		return -EBADMSG;
	id = get_unaligned_le32(frame + 28);
	if (id <= MT6761_IDC_EL1 || id > MT6761_IDC_EL1 + 32)
		return -ERANGE;
	payload = get_unaligned_le16(frame + 42);
	if (payload < 5 || payload != bytes - 40)
		return -EBADMSG;
	payload -= 4;
	if (payload + 5 > room || payload + 5 > MT6761_IDC_WMT_MAX)
		return -EMSGSIZE;
	out[0] = 1;
	out[1] = 0x10;
	put_unaligned_le16(payload + 1, out + 2);
	out[4] = id - MT6761_IDC_EL1 + 0x30 - 1;
	memcpy(out + 5, frame + 44, payload - 1);
	out[4 + payload] = 0;
	return 5 + payload;
}

/* The STP parser passes one complete WMT 0x16 event. The modem port
 * supplies the outer CCCI header and shared channel sequence at TX time.
 */
static inline int mt6761_idc_message(const u8 *event, size_t bytes, u8 *out, size_t room)
{
	u32 id, payload;

	if (bytes < 5 || event[0] != 2 || event[1] != 0x16 ||
	    get_unaligned_le16(event + 2) != bytes - 4)
		return -EBADMSG;
	if (event[4] == 2)
		return -ENOMSG; /* Local debug monitor */
	if (event[4] < 0x30 || event[4] > 0x4f)
		return -ERANGE;
	if (bytes > 1028 || room < 44 + bytes - 5)
		return -EMSGSIZE;
	id = MT6761_IDC_EL1 + event[4] - 0x30 + 1;
	payload = bytes - 5;
	put_unaligned_le32(MT6761_IDC_TASK, out + 16);
	/* Verification requests go to GMMGR. Other events go to EL1. */
	put_unaligned_le32(id == MT6761_IDC_EL1 + 32 ? 13 : 5, out + 20);
	put_unaligned_le32(0, out + 24);
	put_unaligned_le32(id, out + 28);
	put_unaligned_le32(1, out + 32);
	put_unaligned_le32(0, out + 36);
	out[40] = 1;
	out[41] = 0;
	put_unaligned_le16(payload + 4, out + 42);
	memcpy(out + 44, event + 5, payload);
	return 44 + payload;
}

#ifdef __KERNEL__
enum mt6761_idc_side {
	MT6761_IDC_MD,
	MT6761_IDC_WMT,
};

struct device;
struct mutex;

int mt6761_idc_register(struct device *dev, enum mt6761_idc_side side,
			struct mutex *controller, void *data,
			int (*send)(void *data, u8 *buf, unsigned int len));
void mt6761_idc_ready(enum mt6761_idc_side side, void *data, bool ready);
int mt6761_idc_receive(enum mt6761_idc_side from, void *data, const u8 *buf, size_t len);
#endif
#endif
