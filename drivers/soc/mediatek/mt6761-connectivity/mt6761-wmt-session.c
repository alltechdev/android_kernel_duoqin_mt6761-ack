// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 4.19 reference 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/connectivity/wmt/common_main/
 * core/{wmt_core,wmt_ic_soc}.c, core/include/{wmt_ic,wmt_lib}.h,
 * platform/mt6761.c and linux/stp_btif.c.
 */
#ifdef __KERNEL__
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#endif
#include "mt6761-wmt-session.h"

#define WMT_RX_MS		2000
#define WMT_PATCH_SKIP		(28 + 2)
#define WMT_PDA_FRAGMENT	1000

void mt6761_wmt_session_init(struct mt6761_wmt_session *s)
{
	mutex_init(&s->lock);
	init_completion(&s->reply);
	s->started = false;
	s->waiting = false;
	s->error = 0;
}

void mt6761_wmt_session_fault(struct mt6761_wmt_session *s, int error)
{
	mutex_lock(&s->lock);
	if (!s->error)
		s->error = error < 0 ? error : -EIO;
	if (s->waiting) {
		s->waiting = false;
		complete(&s->reply);
	}
	mutex_unlock(&s->lock);
}

bool mt6761_wmt_session_packet(struct mt6761_wmt_session *s, u8 channel,
			       const u8 *data, unsigned int len)
{
	if (channel != MT6761_STP_WMT)
		return false;
	mutex_lock(&s->lock);
	if (!s->waiting) {
		if (!s->error)
			s->error = -EPROTO;
	} else {
		if (len < 5 || len > sizeof(s->event) || data[0] != 2 ||
		    get_unaligned_le16(data + 2) != len - 4) {
			s->error = -EPROTO;
		} else {
			memcpy(s->event, data, len);
			s->size = len;
		}
		s->waiting = false;
		complete(&s->reply);
	}
	mutex_unlock(&s->lock);
	return true;
}

static int wmt_exchange(struct mt6761_wmt_session *s, const struct mt6761_wmt_boot *boot,
			const u8 *cmd, unsigned int len, unsigned int expected)
{
	int ret;

	mutex_lock(&s->lock);
	if (s->error) {
		ret = s->error;
		goto out;
	}
	reinit_completion(&s->reply);
	s->waiting = true;
	mutex_unlock(&s->lock);

	ret = mt6761_stp_transport_send(boot->link, MT6761_STP_WMT, cmd, len);
	if (ret >= 0 && (unsigned int)ret == len) {
		ret = wait_for_completion_timeout(&s->reply, msecs_to_jiffies(WMT_RX_MS)) ?
			0 : -ETIMEDOUT;
	} else if (ret >= 0) {
		ret = -EIO;
	}

	mutex_lock(&s->lock);
	s->waiting = false;
	if (s->error)
		ret = s->error;
	if (!ret) {
		if (s->event[1] != cmd[1])
			ret = -EPROTO;
		else if (s->event[4])
			ret = -EREMOTEIO;
		else if (s->size != expected)
			ret = -EPROTO;
	}
out:
	mutex_unlock(&s->lock);
	return ret;
}

static int wmt_read_version(struct mt6761_wmt_session *s, const struct mt6761_wmt_boot *boot,
			    u8 offset, u16 *value)
{
	const u8 cmd[] = {
		1, 8, 16, 0, 2, 1, 0, 1, offset, 0, 0, 0x80,
		0, 0, 0, 0, 0xff, 0xff, 0, 0
	};
	int ret = wmt_exchange(s, boot, cmd, sizeof(cmd), 16);

	if (ret)
		return ret;
	/* wmt_core_reg_rw_raw checks the echoed address. Only low 16 bits
	 * are covered by GEN_HCR_MASK and GEN_VER_MASK.
	 */
	if (memcmp(s->event + 8, cmd + 8, 4))
		return -EPROTO;
	*value = get_unaligned_le16(s->event + 12);
	return 0;
}

static int wmt_raw(struct mt6761_wmt_session *s, const struct mt6761_wmt_boot *boot,
		   const u8 *data, unsigned int len)
{
	unsigned int retry;
	int ret;

	for (retry = 0; retry <= 10; retry++) {
		mutex_lock(&s->lock);
		ret = s->error;
		mutex_unlock(&s->lock);
		if (ret)
			return ret;
		ret = boot->raw(boot->context, data, len);
		if (ret == -EAGAIN)
			ret = 0;
		if (ret < 0 || (unsigned int)ret > len)
			return ret < 0 ? ret : -EIO;
		data += ret;
		len -= ret;
		if (!len)
			return 0;
		if (retry < 10)
			usleep_range(5000, 5500);
	}
	return -ETIMEDOUT;
}

static int wmt_download(struct mt6761_wmt_session *s, const struct mt6761_wmt_boot *boot,
			const struct mt6761_wmt_patch *patch)
{
	static const u8 reset[] = { 1, 7, 1, 0, 4 };
	u8 cfg[] = {
		1, 1, 17, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
		0, 0, 0, 0, 0x2f, 2, 2, 0
	};
	u8 header[12] = {};
	const u8 *data = patch->file + WMT_PATCH_SKIP;
	unsigned int len = patch->size - WMT_PATCH_SKIP;
	int ret;

	memcpy(cfg + 5, patch->address, 4);
	put_unaligned_le32(len, cfg + 9);
	ret = wmt_exchange(s, boot, cfg, sizeof(cfg), 5);
	if (ret)
		return ret;
	/* Only the configuration and reset are STP-framed in PDA mode. */
	put_unaligned_le32(len + sizeof(header), header);
	ret = wmt_raw(s, boot, header, sizeof(header));
	if (ret)
		return ret;
	while (len) {
		unsigned int n = len < WMT_PDA_FRAGMENT ? len : WMT_PDA_FRAGMENT;

		ret = wmt_raw(s, boot, data, n);
		if (ret)
			return ret;
		len -= n;
		data += n;
	}
	return wmt_exchange(s, boot, reset, sizeof(reset), 5);
}

static int wmt_negotiate(struct mt6761_wmt_session *s, const struct mt6761_wmt_boot *boot)
{
	static const u8 query[] = { 1, 4, 1, 0, 4 };
	static const u8 initial[] = { 4, 0x11, 0, 0, 0 };
	static const u8 set[] = { 1, 4, 5, 0, 3, 0xdb, 0x0e, 0x68, 1 };
	static const u8 chip[] = { 1, 2, 5, 0, 0x11, 0x61, 0x67, 0, 0 };
	int ret;

	ret = wmt_exchange(s, boot, query, sizeof(query), 10);
	if (ret)
		return ret;
	if (memcmp(s->event + 5, initial, sizeof(initial)))
		return -EPROTO;
	ret = wmt_exchange(s, boot, set, sizeof(set), 6);
	if (ret)
		return ret;
	if (s->event[5] != 3)
		return -EPROTO;
	/* transport_full serializes the parser and waits the BSP's 10 ms. */
	ret = mt6761_stp_transport_full(boot->link);
	if (ret)
		return ret;
	ret = wmt_exchange(s, boot, query, sizeof(query), 10);
	if (ret)
		return ret;
	if (s->event[5] != 4 || memcmp(s->event + 6, set + 5, 4))
		return -EPROTO;
	return wmt_exchange(s, boot, chip, sizeof(chip), 5);
}

int mt6761_wmt_session_bootstrap(struct mt6761_wmt_session *s,
				 const struct mt6761_wmt_boot *boot)
{
	const struct mt6761_wmt_patch *patches = NULL;
	struct mt6761_wmt_versions versions;
	unsigned int count = 0, i;
	int ret;

	if (!boot || !boot->link || !boot->select || !boot->raw)
		return -EINVAL;
	mutex_lock(&s->lock);
	if (s->started) {
		mutex_unlock(&s->lock);
		return -EALREADY;
	}
	s->started = true;
	mutex_unlock(&s->lock);
	ret = wmt_read_version(s, boot, 8, &versions.hw_code);
	if (ret)
		return ret;
	ret = wmt_read_version(s, boot, 0, &versions.hw_version);
	if (ret)
		return ret;
	ret = wmt_read_version(s, boot, 4, &versions.rom_version);
	if (ret)
		return ret;
	ret = boot->select(boot->context, &versions, &patches, &count);
	if (ret)
		return ret;
	if (!patches || !count)
		return -ENOENT;
	for (i = 0; i < count; i++)
		if (!patches[i].file || patches[i].size <= WMT_PATCH_SKIP)
			return -EINVAL;
	for (i = 0; i < count; i++) {
		ret = wmt_download(s, boot, &patches[i]);
		if (ret)
			return ret;
	}
	return wmt_negotiate(s, boot);
}
