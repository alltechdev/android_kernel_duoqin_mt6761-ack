/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 CONNAC RXD V1, adapted from kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5 gen4m/include/nic/nic_rx.h
 * and gen4m/nic/nic_rxd_v1.c.
 */
#ifndef MT6761_WIFI_BSS_H
#define MT6761_WIFI_BSS_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#endif

struct mt6761_wifi_bss {
	const u8 *frame;
	u16 length;
	u8 channel;
	u8 rcpi;
};

struct mt6761_wifi_rates {
	u16 supported;
	u16 basic;
	u16 fixed;
	u8 phy;
};

/*
 * gen4m include/nic/wlan_def.h and nicTxUpdateStaRecDefaultRate.
 * Values on air are half-Mbps units. Firmware uses a sparse bitmap
 * with two unused DSSS slots before OFDM and separate fixed-rate codes.
 */
#ifdef __KERNEL__
static noinline int
#else
static inline int
#endif
mt6761_wifi_rates_parse(const u8 *ies, size_t len, struct mt6761_wifi_rates *out)
{
	/* Index by the seven-bit rate. Zero marks an unsupported value. */
	static const u16 mask[128] = {
		[2] = 1U << 0, [4] = 1U << 1, [11] = 1U << 2, [22] = 1U << 3,
		[12] = 1U << 6, [18] = 1U << 7, [24] = 1U << 8, [36] = 1U << 9,
		[48] = 1U << 10, [72] = 1U << 11, [96] = 1U << 12, [108] = 1U << 13,
	};
	static const u8 codes[] = { 0, 1, 2, 3, 0, 0, 0x4b, 0x4f, 0x4a, 0x4e,
				    0x49, 0x4d, 0x48, 0x4c };
	struct mt6761_wifi_rates r = {};
	unsigned int seen = 0;

	if (!ies || !out)
		return -EINVAL;
	while (len) {
		u8 id, n;

		if (len < 2 || ies[1] > len - 2)
			return -EMSGSIZE;
		id = ies[0];
		n = ies[1];
		ies += 2;
		len -= 2 + n;
		if (id == 1 || id == 50) {
			unsigned int flag = id == 1 ? 1 : 2;

			if ((seen & flag) || !n || (id == 1 && n > 8))
				return -EBADMSG;
			seen |= flag;
			for (unsigned int j = 0; j < n; j++) {
				u16 bit = mask[ies[j] & 0x7f];

				if (ies[j] & 0x80) {
					if (!bit)
						return -EOPNOTSUPP;
					r.basic |= bit;
				}
				r.supported |= bit;
			}
		}
		ies += n;
	}
	if (!(seen & 1) || !r.supported)
		return -ENODATA;
	if (r.supported & 0xf)
		r.phy |= 1;
	if (r.supported & 0x3fc0)
		r.phy |= 2;
	/* The supported set is nonempty and both sets contain only mask bits. */
	r.fixed = codes[__builtin_ctz(r.basic ? r.basic : r.supported)];
	*out = r;
	return 0;
}

/* RCPI has half-dBm resolution. cfg80211 expects hundredths of a dBm. */
static inline int mt6761_wifi_rcpi_mbm(u8 rcpi)
{
	return (int)rcpi * 50 - 11000;
}

static inline int mt6761_wifi_unicast(const u8 *addr)
{
	return !(addr[0] & 1) &&
	       (addr[0] | addr[1] | addr[2] | addr[3] | addr[4] | addr[5]);
}

/*
 * gen4m nic/nic_rxd_v1.c and include/nic/nic_rx.h. Infrastructure station
 * data path. Hardware-translated MSDUs retain the transmitter and original
 * frame control in group 4. Reject aggregates until reorder support is ready.
 */
struct mt6761_wifi_msdu {
	const u8 *ethernet;
	u16 length;
	u16 legacy_rate;
	u8 sap_index; /* Only valid on a successful AP receive. */
};

/* gen4m nic/nic_rate.c nicHwRateOfdmStr and include/nic/nic_rx.h.
 * RX vector 0 uses a hardware index, not an 802.11 supported-rate IE.
 * Return 100 kbit/s units for cfg80211, or zero for unknown formats.
 */
static inline u16 mt6761_wifi_rx_rate(u16 vector)
{
	static const u16 cck[] = { 10, 20, 55, 110 };
	static const u16 ofdm[] = { 480, 240, 120, 60, 540, 360, 180, 90 };
	u8 mode = (vector >> 12) & 7;
	u8 index = vector & 127;

	if (!mode && index < 4)
		return cck[index];
	if (mode == 1 && index >= 8 && index <= 15)
		return ofdm[index - 8];
	return 0;
}

/* Group 1 supplies the 48-bit CCMP packet number in little-endian order.
 * Keep independent receive counters for the pairwise and group traffic.
 * The non-QoS F21 station never negotiates block acknowledgment.
 */
struct mt6761_wifi_port {
	u8 pn[2][6];
	u8 group_index;
	u8 pairwise;
	u8 group;
	u8 authorized;
};

static inline int mt6761_wifi_ccmp_rx(struct mt6761_wifi_port *port, const u8 *buf,
				       const u8 *eth, u16 type, u16 fc)
{
	unsigned int group = eth[0] & 1;
	const u8 *pn = buf + 32;
	u8 *last = port->pn[group];

	if (!(fc & 0x4000) || buf[9] >> 4 != 4 || !(type & 0x200))
		return -EBADMSG;
	if (group ? !port->group || (buf[4] >> 6) != port->group_index :
		    !port->pairwise || (buf[4] >> 6))
		return -EACCES;
	for (int i = 5; i >= 0; i--) {
		if (pn[i] == last[i])
			continue;
		if (pn[i] < last[i])
			break;
		memcpy(last, pn, 6);
		return 0;
	}
	return -EBADMSG;
}

static inline int mt6761_wifi_rx_msdu(const u8 *buf, size_t bytes, const u8 *local,
				      const u8 *ap, u8 channel, struct mt6761_wifi_port *port,
				      struct mt6761_wifi_msdu *out)
{
	u16 count, type, status, fc;
	size_t off = 16 + 16; /* F21 RXD V1 and group 4 */
	size_t vector;
	const u8 *eth;

	if (!buf || !local || !ap || !out)
		return -EINVAL;
	if (bytes < 16)
		return -EMSGSIZE;
	count = get_unaligned_le16(buf);
	type = get_unaligned_le16(buf + 2);
	if ((type >> 13) != 2)
		return -ENOMSG;
	if (count > bytes || count < off)
		return -EMSGSIZE;
	if (!(type & 0x1000) || !(buf[6] & 0x80) || (buf[7] & 3))
		return -EOPNOTSUPP;
	if (!channel || channel > 13 || buf[5] != channel || (!port && (buf[9] & 0xf0)))
		return -EBADMSG;
	status = get_unaligned_le16(buf + 10);
	/* FCS, cipher, length, LLC, fragment, null and non-data indications. */
	if (!(status & 0x8000)) /* AMPDU format bit is inverted */
		return -EOPNOTSUPP;
	if (status & (port ? 0x3ffa : 0x3ffe))
		return -EBADMSG;
	fc = get_unaligned_le16(buf + 16);
	if ((fc & 0x877f) != 0x0208 || (!port && (fc & 0x4000)) ||
	    (buf[24] & 15) || memcmp(buf + 18, ap, 6))
		return -EBADMSG;
	if (type & 0x200)
		off += 16;
	if (type & 0x400)
		off += 8;
	vector = off;
	if (type & 0x800)
		off += 24;
	if (buf[6] & 0x40)
		off += 2;
	if (count < off + 14 || count > off + 1518)
		return -EMSGSIZE;
	eth = buf + off;
	if (!(eth[0] & 1) && memcmp(eth, local, 6))
		return -ENOENT;
	if (!mt6761_wifi_unicast(eth + 6) || !memcmp(eth + 6, local, 6))
		return -EBADMSG;
	if (port) {
		int control = eth[12] == 0x88 && eth[13] == 0x8e;
		int ret;

		/* gen4m nic/nic_rxd_v1.c permits a cipher mismatch for
		 * unencrypted EAPOL from the AP during authentication.
		 */
		if ((status & 4) && (!control || (fc & 0x4000) || (buf[9] & 0xf0)))
			return -EBADMSG;
		if (control && (memcmp(eth + 6, ap, 6) || memcmp(eth, local, 6)))
			return -EACCES;
		if (!control && !port->authorized)
			return -EACCES;
		if (!control || (fc & 0x4000) || (buf[9] & 0xf0)) {
			ret = mt6761_wifi_ccmp_rx(port, buf, eth, type, fc);
			if (ret)
				return ret;
		}
	}
	out->ethernet = eth;
	out->length = count - off;
	out->legacy_rate = type & 0x800 ? mt6761_wifi_rx_rate(get_unaligned_le16(buf + vector)) : 0;
	return 0;
}

/* Frame lifetime ends when the caller returns the descriptor to PDMA. */
static inline int mt6761_wifi_role_mgmt(const u8 *buf, size_t bytes,
					struct mt6761_wifi_bss *result, bool sap)
{
	u16 count, type, groups, fc;
	size_t off = 16;
	u8 rcpi;

	if (!buf || !result || bytes < off)
		return -EINVAL;
	count = get_unaligned_le16(buf);
	if (count > bytes || count < off)
		return -EMSGSIZE;
	type = get_unaligned_le16(buf + 2);
	if ((type & 0xe00f) != 0xe001)
		return -ENOMSG;
	if ((buf[6] & 0x80) || (get_unaligned_le16(buf + 10) & 2))
		return -EBADMSG;

	/* Status groups are packed in the order 4, 1, 2, 3. */
	groups = (type >> 9) & 15;
	if (groups & 8)
		off += 16;
	if (groups & 1)
		off += 16;
	if (groups & 2)
		off += 8;
	if (!(groups & 4))
		return -ENODATA;
	if (off + 24 > count)
		return -EMSGSIZE;
	rcpi = buf[off + 12]; /* RX vector DWORD 3, chain zero */
	off += 24 + ((buf[6] & 0x40) ? 2 : 0);
	if (count < off + 24)
		return -EMSGSIZE;
	fc = get_unaligned_le16(buf + off);
	if (fc & 0x0f)
		return -ENOMSG;
	if ((fc & 0xc700) || (buf[off + 22] & 0x0f) ||
	    !mt6761_wifi_unicast(buf + off + 10) ||
	    (!mt6761_wifi_unicast(buf + off + 16) &&
	     !(sap && (fc & 0xf0) == 0x40 &&
	       !memcmp(buf + off + 16, "\xff\xff\xff\xff\xff\xff", 6))) ||
	    !buf[5] || buf[5] > 14 || rcpi > 220)
		return -EBADMSG;

	result->frame = buf + off;
	result->length = count - off;
	result->channel = buf[5];
	result->rcpi = rcpi;
	return 0;
}

static inline int mt6761_wifi_mgmt_decode(const u8 *buf, size_t bytes,
					 struct mt6761_wifi_bss *result)
{
	return mt6761_wifi_role_mgmt(buf, bytes, result, false);
}

static inline int mt6761_wifi_ies_valid(const u8 *frame, size_t pos, size_t length)
{
	while (pos < length) {
		if (length - pos < 2 || frame[pos + 1] > length - pos - 2)
			return 0;
		pos += 2 + frame[pos + 1];
	}
	return pos == length;
}

static inline int mt6761_wifi_bss_decode(const u8 *buf, size_t bytes,
					 struct mt6761_wifi_bss *result)
{
	struct mt6761_wifi_bss rx;
	int ret;

	if (!result)
		return -EINVAL;
	ret = mt6761_wifi_mgmt_decode(buf, bytes, &rx);
	if (ret)
		return ret;
	if (rx.frame[0] != 0x80 && rx.frame[0] != 0x50)
		return -ENOMSG;
	if (rx.length < 36)
		return -EMSGSIZE;
	if (!mt6761_wifi_ies_valid(rx.frame, 36, rx.length))
		return -EMSGSIZE;
	*result = rx;
	return 0;
}

/* Only decoded, same-channel beacons from another BSS belong to hostapd. */
static inline bool mt6761_wifi_obss(const struct mt6761_wifi_bss *rx,
				    const u8 *local, u8 channel)
{
	static const u8 broadcast[6] = { 255, 255, 255, 255, 255, 255 };

	return rx->length >= 36 && rx->frame[0] == 0x80 && rx->channel == channel &&
	       !memcmp(rx->frame + 4, broadcast, 6) && memcmp(rx->frame + 10, local, 6) &&
	       memcmp(rx->frame + 16, local, 6);
}

/*
 * Initial infrastructure join only. Match the current exchange before
 * interpreting status. Positive returns are IEEE 802.11 rejection codes.
 * Success here is still independent of the firmware's station activation.
 */
static inline int mt6761_wifi_join_reply(const struct mt6761_wifi_bss *rx,
					const u8 *local, const u8 *ap, u8 channel,
					int associating, u16 *aid)
{
	const u8 *f;
	u16 status, id;

	if (!rx || !rx->frame || !local || !ap || !aid)
		return -EINVAL;
	if (rx->length < 30)
		return -EMSGSIZE;
	f = rx->frame;
	if (rx->channel != channel || f[0] != (associating ? 0x10 : 0xb0) ||
	    memcmp(f + 4, local, 6) || memcmp(f + 10, ap, 6) || memcmp(f + 16, ap, 6))
		return -ENOMSG;
	if (!associating) {
		if (get_unaligned_le16(f + 24) || get_unaligned_le16(f + 26) != 2)
			return -EPROTO;
		return get_unaligned_le16(f + 28);
	}
	status = get_unaligned_le16(f + 26);
	if (status)
		return status;
	id = get_unaligned_le16(f + 28) & 0x3fff;
	if (!id || id > 2007)
		return -EBADMSG;
	if (!mt6761_wifi_ies_valid(f, 30, rx->length))
		return -EMSGSIZE;
	*aid = id;
	return 0;
}

#endif
