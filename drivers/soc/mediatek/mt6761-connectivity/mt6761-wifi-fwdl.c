// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 CONNAC AXI N9 download. Adapted under GPLv2 from kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5, drivers/misc/mediatek/connectivity/
 * wlan/gen4m/{chips/common/{cmm_asic_connac,fw_dl}.c,chips/connac/connac.c,
 * include/{nic_cmd_event,nic_init_cmd_event,wsys_cmd_handler_fw,nic/connac_dmashdl}.h,
 * nic/{nic_tx,nic_cmd_event}.c,common/wlan_lib.c}.
 */
#ifdef __KERNEL__
#include <crypto/sha2.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/hex.h>
#include <linux/ieee80211.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include "mt6761-wmt-wifi.h"
#endif
#include "mt6761-wifi-fwdl.h"
#include "mt6761-wifi-bss.h"
#include "mt6761-wifi-power.h"
#include "mt6761-wifi-event.h"
#include "mt6761-wifi-nvram.h"

#define F21_N9_NAME	"WIFI_RAM_CODE_soc1_0_1_1.bin"
#define F21_N9_SIZE	622360U
#define N9_HEADER	64U
#define N9_CHUNK	2048U
#define N9_CONFIG	1
#define N9_START	2
#define N9_EMI		BIT(7)
#define N9_BYPASS	BIT(9)
#define N9_READY	(BIT(2) | BIT(1))

/* Immutable stock CONNAC v2 layout. No generic destination addresses. */
static const struct {
	u32 address;
	u32 size;
	u8 features;
} regions[] = {
	{ 0x00057000, 0x00f90, 0x07 },
	{ 0x02010000, 0x00150, 0x07 },
	{ 0x40100200, 0x02590, 0x07 },
	{ 0xf0177000, 0x72d30, N9_EMI },
	{ 0xf01fe000, 0x21a10, N9_EMI },
};

static int n9_validate(const struct firmware *fw, const struct mt6761_wmt_wifi *wifi)
{
	static const char digest[] =
		"ab2db134ae93a062dd6325b296418375c5e823e8bfc5de130dd0f9f6c5a1d0f4";
	const struct mt6761_consys_resources *res = &wifi->link->power.res;
	u8 expected[SHA256_DIGEST_SIZE], actual[SHA256_DIGEST_SIZE];
	const u8 *common, *region;
	unsigned int i, used = 0;

	if (!fw || !fw->data || fw->size != F21_N9_SIZE)
		return -EINVAL;
	common = fw->data + fw->size - 36;
	if (common[0] != 7 || common[1] || common[2] != ARRAY_SIZE(regions) ||
	    common[3] != 2 || common[4] != 1)
		return -EBADMSG;
	region = common - 40 * ARRAY_SIZE(regions);
	for (i = 0; i < ARRAY_SIZE(regions); i++, region += 40) {
		u32 address = get_unaligned_le32(region + 16);
		u32 size = get_unaligned_le32(region + 20);
		u32 off = address & 0xffffff;

		if (address != regions[i].address || size != regions[i].size ||
		    region[24] != regions[i].features)
			return -EBADMSG;
		used += size;
		if (!(region[24] & N9_EMI))
			continue;
		if (!res->emi_base || res->emi_size != SZ_4M || off + size > res->emi_size)
			return -ERANGE;
		if (wifi->wifi_size && wifi->wifi_offset < off + size &&
		    off < (u64)wifi->wifi_offset + wifi->wifi_size)
			return -EBUSY;
	}
	/* The final 124 bytes before the region table contain release info. */
	if (fw->data + used + 124 != common - 40 * ARRAY_SIZE(regions))
		return -EBADMSG;
	if ((crc32_le(~0U, fw->data, fw->size - 4) ^ ~0U) != get_unaligned_le32(common + 32))
		return -EBADMSG;
	if (hex2bin(expected, digest, sizeof(expected)))
		return -EINVAL;
	sha256(fw->data, fw->size, actual);
	return memcmp(actual, expected, sizeof(actual)) ? -EBADMSG : 0;
}

int mt6761_wifi_scheduler(struct mt6761_wifi_pdma *p)
{
	struct mt6761_wifi_hif *h = p->hif;
	unsigned int i;
	u32 val;
	int ret;

	if (!h || p->armed)
		return -EBUSY;
	ret = mt6761_wifi_hif_write(h, 0x7008, BIT(0));
	if (ret)
		return ret;
	ret = mt6761_wifi_hif_read(h, 0x601c, &val);
	if (ret)
		return ret;
	/* PLE 1 page, PSE 24 pages. Preserve the reserved nibbles. */
	ret = mt6761_wifi_hif_write(h, 0x601c, (val & 0xf000f000) | 0x00180001);
	if (ret)
		return ret;
	/* Single data ring. Only group zero refills. Preserve group 15 quota. */
	ret = mt6761_wifi_hif_write(h, 0x6010, 0xfffe0000);
	if (ret)
		return ret;
	for (i = 0; i < 15; i++) {
		ret = mt6761_wifi_hif_write(h, 0x6020 + i * 4, i ? 0 : 0x0fff0003);
		if (ret)
			return ret;
	}
	return 0;
}

struct n9_transfer {
	struct mt6761_wifi_pdma *pdma;
	const struct mt6761_wifi_pdma_ops *owner;
	void *ctx;
	u8 *packet;
	u8 *seq;
	unsigned long deadline;
	u16 slot;
	struct mt6761_wifi_caps caps;
	u8 query_seq;
	bool runtime;
	bool done;
	bool ack;
	int error;
};

/* CONNAC skips capability V1. Reject truncated or ambiguous V2 elements
 * before publishing any of the hardware and PHY fields to the owner.
 */
static int n9_caps(struct mt6761_wifi_caps *caps, const struct mt6761_wifi_event *msg)
{
	struct mt6761_wifi_caps next = {};
	const u8 *p = msg->payload;
	u32 left = msg->len;
	bool have_addr = false, have_mac_cap = false;
	u16 count;

	if (left < 4)
		return -EBADMSG;
	count = get_unaligned_le16(p);
	p += 4;
	left -= 4;
	while (count--) {
		u32 type, len;

		if (left < 8)
			return -EBADMSG;
		type = get_unaligned_le32(p);
		len = get_unaligned_le32(p + 4);
		p += 8;
		left -= 8;
		if (len > left)
			return -EBADMSG;
		switch (type) {
		case 3: /* gen4m mgmt/rlm_domain.c TAG_CAP_SINGLE_SKU */
			if (len < 5 || next.single_sku || p[4] > 1)
				return -EBADMSG;
			next.single_sku = true;
			next.efuse_country_valid = p[4];
			if (next.efuse_country_valid)
				next.efuse_country = get_unaligned_le32(p);
			break;
		case 5: /* TAG_CAP_HW_VERSION */
			if (len < 3 || next.product || !get_unaligned_le16(p))
				return -EBADMSG;
			next.product = get_unaligned_le16(p);
			next.eco = p[2];
			break;
		case 7: /* TAG_CAP_MAC_ADDR, gen4m nicCfgChipCapMacAddr */
			if (have_addr || len < sizeof(next.permanent_addr))
				return -EBADMSG;
			have_addr = true;
			/* Keep zero as the unavailable marker for unprogrammed parts. */
			if (!(p[0] & 1))
				memcpy(next.permanent_addr, p, sizeof(next.permanent_addr));
			break;
		case 8: /* TAG_CAP_PHY_CAP */
			if (len < 5 || next.nss || !p[4])
				return -EBADMSG;
			next.band5 = !!p[2];
			next.bandwidth = p[3];
			next.nss = p[4];
			break;
		case 9: /* TAG_CAP_MAC_CAP, gen4m nicCfgChipCapMacCap */
			if (have_mac_cap || len < 4)
				return -EBADMSG;
			have_mac_cap = true;
			if (p[2] && p[2] <= 32)
				next.default_wtbl = p[2] - 1;
			break;
		}
		p += len;
		left -= len;
	}
	if (!next.product || !next.nss || left)
		return -EBADMSG;
	/* gen4m common/wlan_lib.c uses WTBL_SIZE - 1 before MAC capability. */
	if (!have_mac_cap)
		next.default_wtbl = 31;
	next.valid = true;
	*caps = next;
	return 0;
}

static void n9_rx(void *ctx, bool event, const void *frame, size_t len)
{
	struct n9_transfer *x = ctx;
	const u8 *pkt = frame;

	if (x->runtime) {
		struct mt6761_wifi_event msg;

		if (!event || mt6761_wifi_event_decode(frame, len, &msg) ||
		    msg.id != 0xec || msg.seq != x->query_seq || x->ack) {
			x->owner->rx(x->ctx, event, frame, len);
			return;
		}
		if (x->error)
			return;
		x->error = n9_caps(&x->caps, &msg);
		x->ack = !x->error;
		return;
	}
	/* 16-byte RX descriptor, 8-byte INIT_WIFI_EVENT, 4-byte result. */
	if (!event || x->ack || len != 28 || pkt[20] != 1 || pkt[21] != *x->seq) {
#ifdef __KERNEL__
		dev_err_ratelimited(x->pdma->hif->dev,
				    "N9 event %d duplicate %d size %zu id %d seq %d expected %u\n",
				    event, x->ack, len, event && len > 20 ? pkt[20] : -1,
				    event && len > 21 ? pkt[21] : -1, *x->seq);
#endif
		x->error = -EPROTO;
	} else if (pkt[24])
		x->error = -EREMOTEIO;
	else
		x->ack = true;
}

static void n9_done(void *ctx, enum mt6761_wifi_ring_id ring, u16 slot)
{
	struct n9_transfer *x = ctx;

	if (x->runtime && (ring != MT6761_TX_CMD || slot != x->slot)) {
		x->owner->done(x->ctx, ring, slot);
		return;
	}
	if ((!x->runtime && ring != MT6761_TX_FWDL) || slot != x->slot || x->done) {
#ifdef __KERNEL__
		dev_err_ratelimited(x->pdma->hif->dev,
				    "N9 completion ring %u slot %u expected %u duplicate %d\n",
				    ring, slot, x->slot, x->done);
#endif
		x->error = -EPROTO;
	} else {
		x->done = true;
	}
}

static void n9_recovery(void *ctx, u32 status)
{
	struct n9_transfer *x = ctx;

	x->owner->recovery(x->ctx, status);
}

/* IRQ delivery is disabled and synchronized for the entire download.
 * Service takes one disable reference per batch and returns it on success.
 * Its error path retains that reference for pdma_stop().
 */
static int n9_poll(struct n9_transfer *x)
{
	struct mt6761_wifi_pdma *p = x->pdma;
	unsigned long end = jiffies + msecs_to_jiffies(1000);
	u32 status;
	int ret;

	do {
		ret = mt6761_wifi_hif_read(p->hif, 0x4200, &status);
		if (ret)
			return ret;
		if (status) {
			disable_irq_nosync(p->hif->irq);
			atomic_set(&p->masked, 1);
			ret = mt6761_wifi_pdma_service(p);
			if (ret || x->error)
				return ret ?: x->error;
			if (x->done && x->ack)
				return 0;
		}
		usleep_range(100, 200);
	} while (time_before(jiffies, end) && time_before(jiffies, x->deadline));
	return -ETIMEDOUT;
}

static void n9_header(u8 *cmd, u16 bytes, u8 id, bool set, u8 seq)
{
	memset(cmd, 0, N9_HEADER);
	put_unaligned_le16(bytes, cmd);
	put_unaligned_le16(0x8000, cmd + 2);
	cmd[5] = 0xa0;
	cmd[7] = 2;
	put_unaligned_le16(bytes - 32, cmd + 32);
	cmd[37] = 0xa0;
	cmd[42] = 3;
	cmd[36] = id;
	cmd[38] = set;
	cmd[39] = seq;
}

#include "mt6761-wifi-ap-beacon.h"
#include "mt6761-ap-peer-n9.h"

int mt6761_wifi_peer_submit(void *ctx, u8 *seq, u8 cid, const u8 *body, u16 len)
{
	return mt6761_ap_peer_n9(ctx, seq, cid, body, len);
}

/*
 * wlanLoadManufactureData selects the unfragmented CMD_NVRAM_SETTING
 * on F21. This set command has no firmware acknowledgment.
 */
int mt6761_wifi_nvram(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *record, size_t len)
{
	const u16 bytes = N9_HEADER + MT6761_WIFI_NVRAM_BYTES;
	u8 addr[6], *cmd;
	int ret;

	if (!p || !seq)
		return -EINVAL;
	ret = mt6761_wifi_nvram_addr(record, len, addr);
	if (ret)
		return ret;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	cmd = kmalloc(bytes, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	n9_header(cmd, bytes, 0x48, true, *seq + 1);
	memcpy(cmd + N9_HEADER, record, MT6761_WIFI_NVRAM_BYTES);
	ret = mt6761_wifi_pdma_command(p, false, cmd, bytes);
	if (!ret)
		*seq = cmd[39];
	kfree_sensitive(cmd);
	return ret;
}

/*
 * gen4m mgmt/{ais_fsm,cnm}.c, include/nic_cmd_event.h CMD_CH_PRIVILEGE
 * at 9e222acca6c03c28372ff303dbb2b50cb412dbe5. AIS 0, 20 MHz, 2.4 GHz.
 */
static int channel_request(struct mt6761_wifi_pdma *p, u8 *seq, u8 token,
			   u8 channel, u32 duration, u8 type)
{
	u8 cmd[N9_HEADER + 24] = {};
	u8 *req = cmd + N9_HEADER;
	int ret;

	if (!p || !seq || channel > 13 || !!channel != !!duration ||
	    duration > (type == MT6761_CH_GO_START_BSS ? MT6761_SAP_MS : MT6761_JOIN_MS))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, sizeof(cmd), 0x1c, true, *seq + 1);
	req[1] = token;
	req[2] = !channel;
	req[10] = 4; /* ENUM_BAND_AUTO */
	if (channel) {
		req[3] = channel;
		req[5] = 1; /* BAND_2G4 */
		req[9] = type;
		put_unaligned_le32(duration, req + 12);
	}
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

int mt6761_wifi_roc(struct mt6761_wifi_pdma *p, u8 *seq, u8 token, u8 channel, u32 duration)
{
	return channel_request(p, seq, token, channel, duration, MT6761_CH_ROC);
}

int mt6761_wifi_sap_channel(struct mt6761_wifi_pdma *p, u8 *seq, u8 token, u8 channel)
{
	return channel_request(p, seq, token, channel, MT6761_SAP_MS, MT6761_CH_GO_START_BSS);
}

int mt6761_wifi_join_channel(struct mt6761_wifi_pdma *p, u8 *seq, u8 token, u8 channel)
{
	return channel_request(p, seq, token, channel, MT6761_JOIN_MS, MT6761_CH_JOIN);
}

/*
 * gen4m mgmt/rlm_domain.c rlmDomainSendPassiveScanInfoCmd followed by
 * rlmDomainSendDomainInfoCmd. This F21 firmware does not advertise the
 * single SKU capability. Each legacy command holds six 8-byte subbands.
 * Split at holes so a disabled channel is never included in a range.
 */
static int n9_subbands(u8 *body, const struct mt6761_wifi_channel *channels,
		       size_t count, bool passive)
{
	u8 *row = NULL;
	unsigned int rows = 0;
	u8 prev = 0;

	body[2] = passive;
	body[52] = 1; /* 20 MHz only */
	body[53] = 1;
	for (size_t i = 0; i < count; i++) {
		u8 ch = channels[i].channel;
		u32 flags = channels[i].flags;

		if (channels[i].max_dbm < 0 || channels[i].max_dbm > 31)
			return -ERANGE;
		if (!ch || ch > 13 || (i && ch <= channels[i - 1].channel))
			return -EINVAL;
		if (flags & (BIT(0) | BIT(2) | BIT(3) | BIT(11)))
			return -EPERM;
		if (passive && !(flags & BIT(1))) /* IEEE80211_CHAN_NO_IR */
			continue;
		if (!row || ch != prev + 1) {
			if (rows == 6)
				return -E2BIG;
			row = body + 4 + rows++ * 8;
			row[0] = 81; /* 2.4 GHz operating class */
			row[1] = 1; /* BAND_2G4 */
			row[2] = 1; /* CHNL_SPAN_5 */
			row[3] = ch;
		}
		row[4]++;
		prev = ch;
	}
	return 0;
}

/*
 * gen4m mgmt/rlm_domain.c rlmDomainSendPwrLimitCmd. Stock CMD 0x49
 * carries an 8-byte header and a 1344-byte union. The non-HE format
 * uses 12-byte rows. Send only channels present in the 2.4 GHz map.
 */
static int n9_power_limits(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *alpha2,
			   const struct mt6761_wifi_channel *channels, size_t count)
{
	u8 cmd[N9_HEADER + 1352] = {};
	u8 *body = cmd + N9_HEADER;
	int ceiling = 63;
	int ret;

	for (size_t i = 0; i < ARRAY_SIZE(mt6761_wifi_defaults); i++) {
		const struct mt6761_wifi_power_default *def = &mt6761_wifi_defaults[i];

		if (!memcmp(def->country, alpha2, 2)) {
			body[0] = alpha2[1];
			body[1] = alpha2[0];
			ceiling = def->limit;
			break;
		}
	}
	body[3] = count;
	for (size_t i = 0; i < count; i++) {
		u8 *row = body + 8 + i * 12;
		int cap = channels[i].max_dbm;

		row[0] = channels[i].channel;
		memset(row + 1, ceiling, 9);
		for (size_t j = 0; j < ARRAY_SIZE(mt6761_wifi_overrides); j++) {
			const struct mt6761_wifi_power_override *ov = &mt6761_wifi_overrides[j];

			if (ov->channel != row[0] || memcmp(ov->country, alpha2, 2))
				continue;
			memcpy(row + 1, ov->limit, 9);
			break;
		}
		for (int j = 1; j <= 9; j++) {
			if (row[j] > cap * 2)
				row[j] = cap * 2;
		}
	}
	n9_header(cmd, sizeof(cmd), 0x49, true, *seq + 1);
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

int mt6761_wifi_domain(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *alpha2,
		       const struct mt6761_wifi_channel *channels, size_t count)
{
	u8 cmd[2][N9_HEADER + 56] = {};
	int ret;

	if (!p || !seq || !alpha2 || !channels || !count || count > 13)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	if (p->caps.single_sku)
		return -EOPNOTSUPP;
	if (alpha2[0] != '0' || alpha2[1] != '0') {
		for (int i = 0; i < 2; i++)
			if (alpha2[i] < 'A' || alpha2[i] > 'Z')
				return -EINVAL;
	}
	/* Both bodies must fit before posting either command. COUNTRY_CODE_US
	 * is 0x5553 in the legacy interface, transported little endian.
	 */
	for (int i = 0; i < 2; i++) {
		u8 *body = cmd[i] + N9_HEADER;

		body[0] = alpha2[1];
		body[1] = alpha2[0];
		ret = n9_subbands(body, channels, count, !i);
		if (ret)
			return ret;
	}
	for (int i = 0; i < 2; i++) {
		n9_header(cmd[i], sizeof(cmd[i]), 0x0f, true, *seq + 1);
		ret = mt6761_wifi_pdma_command(p, false, cmd[i], sizeof(cmd[i]));
		if (ret)
			return ret;
		*seq = cmd[i][39];
	}
	return n9_power_limits(p, seq, alpha2, channels, count);
}

/*
 * gen4m nic/nic.c nicActivateNetwork and nicDeactivateNetwork,
 * mgmt/cnm.c cnmGetBssInfoAndInit and mgmt/privacy.c secPrivacySeekForBcEntry
 * at 9e222acca6c03c28372ff303dbb2b50cb412dbe5. First AIS uses BSS 0,
 * own MAC 1 (0 reserved for MBSS) and broadcast WTBL 2 (0/1 for BIP).
 * In the exclusive wlan0 SAP role, gen4m os/linux/gl_cfg80211.c
 * mtk_cfg_change_iface releases AIS before initializing the P2P role.
 * Reuse the first free BSS, MAC and BMC slots. Both activate and
 * deactivate carry the same ENUM_NETWORK_TYPE (AIS=0, P2P=1).
 * CMD_BSS_ACTIVATE_CTRL is a set command without a firmware response.
 */
int mt6761_wifi_set_bss_active(struct mt6761_wifi_pdma *p, u8 *seq,
			       const u8 *addr, bool active, bool sap)
{
	u8 cmd[N9_HEADER + 12] = {};
	u8 *bss = cmd + N9_HEADER;
	int ret;

	if (!p || !seq || !addr)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, sizeof(cmd), 0x11, true, *seq + 1);
	bss[1] = active;
	bss[2] = sap;
	bss[3] = 1;
	if (active)
		memcpy(bss + 4, addr, 6);
	bss[10] = 2;
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * MediaTek gen4m nic/nic.c nicUpdateBss, mgmt/rlm.c rlmFillSyncCmdParam,
 * mgmt/p2p_func.c p2pFuncStartGO and mgmt/p2p_role_fsm.c at kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5. The AP has no upstream STA
 * record. Its media state follows the first client join and last leave.
 * Submit after the channel grant and before the beacon and PM creation.
 */
int mt6761_wifi_sap_info(struct mt6761_wifi_pdma *p, u8 *seq,
			 const struct mt6761_sap_bss *sap)
{
	u8 cmd[N9_HEADER + 116] = {};
	u8 *bss = cmd + N9_HEADER;
	u8 *rlm = bss + 68;
	struct mt6761_wifi_rates rates;
	int ret;

	if (!p || !seq || !sap || !sap->local || !mt6761_wifi_unicast(sap->local) ||
	    !sap->ssid || !sap->ssid_len || sap->ssid_len > 32 ||
	    !sap->channel || sap->channel > 13)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	ret = mt6761_wifi_rates_parse(sap->ies, sap->ies_len, &rates);
	if (ret)
		return ret;
	if (!rates.basic)
		return -EINVAL;

	bss[1] = !sap->clients; /* MEDIA_STATE_DISCONNECTED */
	bss[2] = 2; /* OP_MODE_ACCESS_POINT */
	bss[3] = sap->ssid_len;
	memcpy(bss + 4, sap->ssid, sap->ssid_len);
	memcpy(bss + 36, sap->local, 6);
	bss[42] = sap->qbss;
	put_unaligned_le16(rates.supported, bss + 44);
	put_unaligned_le16(rates.basic, bss + 46);
	bss[48] = 0xfe; /* STA_REC_INDEX_NOT_FOUND */
	put_unaligned_le16(rates.fixed, bss + 50);
	bss[52] = !!(rates.phy & 2);
	bss[53] = 7; /* AUTH_MODE_WPA2_PSK */
	bss[54] = 6; /* ENUM_ENCRYPTION3_ENABLED */
	bss[55] = rates.phy;
	bss[57] = 1; /* ucIsApMode */
	bss[58] = 2; /* BMC WTBL */
	bss[90] = 4; /* ENUM_BAND_AUTO */
	bss[93] = 1; /* single spatial stream */
	rlm[1] = 1; /* BAND_2G4 */
	rlm[2] = sap->channel;
	rlm[4] = sap->erp_protection;
	rlm[13] = sap->short_preamble;
	rlm[14] = sap->short_slot;
	put_unaligned_le16(rates.basic, rlm + 18);
	rlm[20] = 1;
	rlm[21] = 1;
	if (sap->ht.mcs && (!sap->qbss || !mt6761_ht20_local(&sap->ht)))
		return -EINVAL;
	mt6761_ht20_bss(bss, &sap->ht);
	n9_header(cmd, sizeof(cmd), 0x12, true, *seq + 1);
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * gen4m os/linux/gl_p2p_cfg80211.c and common/wlan_oid.c at
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5. The AP owns the BMC entry
 * and installs CCMP as authenticator. Removals leave role flags clear.
 * All command buffers belong to the caller until PDMA copies the record.
 */
int mt6761_wifi_sap_ccmp(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *addr,
			  u8 wtbl, u8 index, const u8 *key, size_t len)
{
	u8 cmd[N9_HEADER + 64] = {};
	u8 *body = cmd + N9_HEADER;
	bool pairwise = wtbl != 2;
	int ret;

	if (!p || !seq || !addr || !mt6761_wifi_unicast(addr) || index > 3 ||
	    (pairwise && (index || wtbl < 3 || wtbl > 29)) || len != (key ? 16 : 0))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	if (wtbl >= p->caps.default_wtbl)
		return -ERANGE;

	n9_header(cmd, sizeof(cmd), 0x07, true, *seq + 1);
	body[2] = pairwise;
	if (pairwise || key)
		memcpy(body + 4, addr, 6);
	body[12] = index;
	body[14] = wtbl;
	if (key) {
		body[0] = 1;
		body[1] = pairwise;
		body[3] = 1; /* authenticator */
		body[11] = 4; /* CIPHER_SUITE_CCMP */
		body[13] = len;
		memcpy(body + 16, key, len);
	}
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	memzero_explicit(cmd, sizeof(cmd));
	return ret;
}

/* gen4m include/nic_cmd_event.h CMD_DEFAULT_KEY, BSS 0 and BMC WTBL 2. */
int mt6761_wifi_sap_default(struct mt6761_wifi_pdma *p, u8 *seq, u8 index)
{
	u8 cmd[N9_HEADER + 4] = {};
	int ret;

	if (!p || !seq || index > 3)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	if (p->caps.default_wtbl <= 2)
		return -ERANGE;
	n9_header(cmd, sizeof(cmd), 0x08, true, *seq + 1);
	cmd[N9_HEADER + 1] = index;
	cmd[N9_HEADER + 2] = 2;
	cmd[N9_HEADER + 3] = 1;
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * gen4m common/wlan_oid.c wlanoidSetAddKey and wlanoidSetRemoveKey,
 * include/wsys_cmd_handler_fw.h CMD_802_11_KEY. Use the existing AIS
 * station and broadcast entries. A NULL key requests removal.
 */
int mt6761_wifi_station_ccmp(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *ap,
			      bool pairwise, u8 index, const u8 *key, size_t len)
{
	u8 cmd[N9_HEADER + 64] = {};
	u8 *body = cmd + N9_HEADER;
	int ret;

	if (!p || !seq || !ap || !mt6761_wifi_unicast(ap) ||
	    index > 3 || (pairwise && index) || len != (key ? 16 : 0))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;

	n9_header(cmd, sizeof(cmd), 0x07, true, *seq + 1);
	body[0] = !!key;
	body[1] = key && pairwise;
	body[2] = pairwise;
	if (!key && !pairwise)
		memset(body + 4, 0xff, 6);
	else
		memcpy(body + 4, ap, 6);
	body[12] = index;
	body[14] = pairwise ? 3 : 2;
	if (key) {
		body[11] = 4; /* CIPHER_SUITE_CCMP */
		body[13] = len;
		memcpy(body + 16, key, len);
	}
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	memzero_explicit(cmd, sizeof(cmd));
	return ret;
}

/*
 * gen4m mgmt/cnm_mem.c cnmStaSendUpdateCmd and cnmStaSendRemoveCmd.
 * Single AIS station 0 on BSS 0. WTBL 3 follows BIP 0/1 and broadcast 2.
 * Firmware needs an activation response only for the transition into
 * STA_STATE_3 after the AP supplies a valid association ID.
 */
int mt6761_wifi_station_peer(struct mt6761_wifi_pdma *p, u8 *seq,
			     const struct mt6761_wifi_ap *peer)
{
	u8 cmd[N9_HEADER + 168] = {};
	u8 *sta = cmd + N9_HEADER;
	u16 bytes = peer ? sizeof(cmd) : N9_HEADER + 4;
	struct mt6761_wifi_rates rates;
	int ret;

	if (!p || !seq)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	if (peer) {
		if (!mt6761_wifi_unicast(peer->bssid) || peer->rcpi > 220 ||
		    peer->aid > 2007 || (peer->aid && !peer->listen_interval))
			return -EINVAL;
		ret = mt6761_wifi_rates_parse(peer->ies, peer->ies_len, &rates);
		if (ret)
			return ret;
		sta[1] = 0x41; /* STA_TYPE_LEGACY_AP */
		memcpy(sta + 2, peer->bssid, 6);
		put_unaligned_le16(peer->aid, sta + 8);
		put_unaligned_le16(peer->listen_interval, sta + 10);
		sta[13] = rates.phy;
		put_unaligned_le16(rates.supported, sta + 14);
		put_unaligned_le16(rates.basic, sta + 16);
		sta[20] = peer->aid ? 2 : 0;
		sta[50] = peer->rcpi;
		sta[51] = !!peer->aid;
		sta[54] = 3;
		sta[55] = 0xff; /* WTBL_RESERVED_ENTRY */
		sta[68] = 3; /* RTS_POLICY_LEGACY */
		put_unaligned_le16(rates.fixed, sta + 74);
		put_unaligned_le16(0xffff, sta + 96); /* No beamforming profile */
	}
	n9_header(cmd, bytes, peer ? 0x13 : 0x14, true, *seq + 1);
	ret = mt6761_wifi_pdma_command(p, false, cmd, bytes);
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * gen4m mgmt/auth.c, nic/{nic_tx,nic_txd_v1}.c and include/nic/nic_tx.h.
 * TC4 uses a long CONNAC descriptor directly before the management header.
 * The firmware returns EVENT_TX_DONE with pid, independently of the AP reply.
 */
static void join_header(u8 *tx, size_t len, u8 subtype, u8 pid, u16 rate,
			const u8 *local, const u8 *bssid)
{
	u8 *frame = tx + 32;

	put_unaligned_le16(len, tx);
	tx[2] = (24 + 4) / 2; /* MAC header and PSE header, in words */
	tx[3] = BIT(7) | BIT(2); /* MCU, queue 1 */
	tx[4] = 3; /* AP unicast WTBL */
	tx[5] = BIT(7) | (2 << 5) | 12; /* long, normal 802.11, 24 bytes */
	tx[7] = (1 << 2) | 2; /* own MAC 1, command */
	tx[8] = subtype;
	tx[9] = BIT(1); /* RTS/CTS */
	tx[10] = 3; /* 100 ms in 32 TU units */
	tx[11] = BIT(7); /* fixed basic rate */
	put_unaligned_le16((31 << 11) | BIT(4), tx + 12);
	tx[20] = pid;
	tx[21] = BIT(1); /* TX status to MCU */
	put_unaligned_le16(rate, tx + 26);
	frame[0] = subtype << 4;
	memcpy(frame + 4, bssid, 6);
	memcpy(frame + 10, local, 6);
	memcpy(frame + 16, bssid, 6);
}

/* gen4m nicTxSetMngPacket assigns a 12-bit sequence, distinct from PID. */
static int submit_join(struct mt6761_wifi_pdma *p, u8 *tx, size_t len)
{
	u16 sn = (p->management_sn + 1) & 0xfff;
	int ret;

	put_unaligned_le16(BIT(15) | sn, tx + 14);
	ret = mt6761_wifi_pdma_command(p, false, tx, len);
	if (!ret)
		p->management_sn = sn;
	return ret;
}

/*
 * gen4m mgmt/p2p_func.c p2pFuncTxMgmtFrame and nic/nic_tx.c
 * nicTxGetWlanIdx at kernel-f21 9e222acca6c03c28372ff303dbb2b50cb412dbe5.
 * Use the unassociated WTBL slot until a peer record has been submitted.
 * PID zero suppresses the TX completion request for no-wait frames.
 */
int mt6761_wifi_sap_tx(struct mt6761_wifi_pdma *p, u8 pid, u8 peer_wtbl,
		       const u8 *local, const u8 *frame, size_t len, u16 rate, bool no_ack)
{
	static const u8 broadcast[] = { 255, 255, 255, 255, 255, 255 };
	u8 *tx, subtype, retries;
	int ret;
	bool group;

	if (!p || !local || !frame || len < 26 || len > 2352 || pid > 127 ||
	    !mt6761_wifi_unicast(local) || !memcmp(frame + 4, local, 6) ||
	    memcmp(frame + 10, local, 6) || memcmp(frame + 16, local, 6) ||
	    (frame[0] & 0xf) || frame[1] || (frame[22] & 0xf))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	if (p->caps.default_wtbl < 4 || p->caps.default_wtbl > 31 ||
	    (peer_wtbl && (peer_wtbl < 3 || peer_wtbl >= p->caps.default_wtbl)))
		return -ERANGE;

	group = !memcmp(frame + 4, broadcast, 6);
	subtype = frame[0] >> 4;
	if (group ? (peer_wtbl || (subtype != 10 && subtype != 12)) :
	    !mt6761_wifi_unicast(frame + 4))
		return -EINVAL;
	switch (subtype) {
	case 1: /* Association response */
	case 3: /* Reassociation response */
		if (len < 30 || (!peer_wtbl && !get_unaligned_le16(frame + 26)))
			return -EINVAL;
		break;
	case 5: /* Probe response */
		if (len < 36)
			return -EINVAL;
		break;
	case 11: /* Open System authentication response */
		if (len < 30 || get_unaligned_le16(frame + 24) ||
		    get_unaligned_le16(frame + 26) != 2)
			return -EINVAL;
		break;
	case 10: /* Disassociation */
	case 12: /* Deauthentication */
	case 13: /* Action */
		break;
	default:
		return -EOPNOTSUPP;
	}

	tx = kzalloc(32 + len, GFP_KERNEL);
	if (!tx)
		return -ENOMEM;
	join_header(tx, 32 + len, subtype, pid, rate, local, frame + 4);
	tx[4] = peer_wtbl ? peer_wtbl : p->caps.default_wtbl;
	tx[9] = group ? BIT(2) : 0;
	retries = subtype == 5 ? 6 : 30;
	if (group || no_ack)
		put_unaligned_le16(BIT(11) | BIT(4) | BIT(0), tx + 12);
	else
		put_unaligned_le16((retries << 11) | BIT(4), tx + 12);
	if (!pid)
		tx[21] = 0;
	memcpy(tx + 32, frame, len);
	ret = submit_join(p, tx, 32 + len);
	kfree(tx);
	return ret;
}

int mt6761_wifi_station_auth(struct mt6761_wifi_pdma *p, u8 pid, const u8 *local,
			     const struct mt6761_wifi_ap *ap)
{
	struct mt6761_wifi_rates rates;
	u8 tx[32 + 24 + 6] = {};
	int ret;

	if (!p || !pid || pid > 127 || !local || !ap || ap->aid ||
	    !mt6761_wifi_unicast(local) || !mt6761_wifi_unicast(ap->bssid) ||
	    !memcmp(local, ap->bssid, 6))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	ret = mt6761_wifi_rates_parse(ap->ies, ap->ies_len, &rates);
	if (ret)
		return ret;
	join_header(tx, sizeof(tx), 11, pid, rates.fixed, local, ap->bssid);
	tx[32 + 26] = 1; /* Open System authentication, transaction one */
	return submit_join(p, tx, sizeof(tx));
}

/*
 * gen4m os/linux/gl_init.c wlanSetMulticastListWorkQueue and
 * common/wlan_oid.c wlanoidSetPacketFilter / wlanoidSetMulticastList.
 * The firmware applies these settings to ordinary station reception.
 */
int mt6761_wifi_station_groups(struct mt6761_wifi_pdma *p, u8 *seq,
			       const struct mt6761_wifi_groups *groups)
{
	u8 cmd[N9_HEADER + 8 + MT6761_WIFI_GROUP_MAX * 6] = {};
	u8 *data = cmd + N9_HEADER;
	u32 filter;
	int ret;

	if (!p || !seq || !groups || groups->count > MT6761_WIFI_GROUP_MAX ||
	    (!groups->multicast && (groups->all || groups->count)) ||
	    (groups->all && groups->count))
		return -EINVAL;
	for (unsigned int i = 0; i < groups->count; i++)
		if (!(groups->addr[i][0] & 1))
			return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;

	filter = groups->broadcast ? BIT(3) : 0;
	if (groups->multicast)
		filter |= groups->all ? BIT(2) : BIT(1);
	n9_header(cmd, N9_HEADER + 68, 0x0a, true, *seq + 1);
	put_unaligned_le32(filter, data);
	ret = mt6761_wifi_pdma_command(p, false, cmd, N9_HEADER + 68);
	if (ret)
		return ret;
	*seq = cmd[39];
	if (!(filter & BIT(1)))
		return 0;

	/* Set the full table for BSS 0, including a zero count on last leave. */
	n9_header(cmd, sizeof(cmd), 0xc1, true, *seq + 1);
	put_unaligned_le32(groups->count, data);
	memcpy(data + 8, groups->addr, groups->count * 6);
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * gen4m common/wlan_oid.c wlanoidSetNetworkAddress. The firmware then passes on
 * only the ARP requests for these addresses. An empty list ends the filter.
 */
int mt6761_wifi_arp_filter(struct mt6761_wifi_pdma *p, u8 *seq,
			   const struct mt6761_wifi_inet *inet, u8 count)
{
	u8 cmd[N9_HEADER + 4 + MT6761_WIFI_INET_MAX * sizeof(*inet)] = {};
	u16 bytes = N9_HEADER + 4 + (count ?: 1) * sizeof(*inet);
	u8 *data = cmd + N9_HEADER;
	int ret;

	if (!p || !seq || count > MT6761_WIFI_INET_MAX || (count && !inet))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, bytes, 0x10, true, *seq + 1);
	data[1] = count;
	data[2] = 1;		/* command version */
	if (count)
		memcpy(data + 4, inet, count * sizeof(*inet));
	ret = mt6761_wifi_pdma_command(p, false, cmd, bytes);
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * gen4m common/wlan_lib.c wlanNotifyFwSuspend. Listen to every third DTIM
 * beacon while the phone sleeps, its default for a chip without WOW filters.
 */
int mt6761_wifi_suspend_mode(struct mt6761_wifi_pdma *p, u8 *seq, bool on)
{
	u8 cmd[N9_HEADER + 68] = {};
	int ret;

	if (!p || !seq)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, sizeof(cmd), 0x58, true, *seq + 1);
	cmd[N9_HEADER + 1] = on;
	cmd[N9_HEADER + 2] = 3;
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * gen4m nic/nic.c nicPmIndicateBssConnected, nicPmIndicateBssAbort
 * and nicConfigPowerSaveProfile. BSS 0 uses legacy infrastructure mode.
 * ATIM and U-APSD are absent. A zero AID with no timing aborts the link.
 */
int mt6761_wifi_pm_link(struct mt6761_wifi_pdma *p, u8 *seq, u16 aid,
			 u16 beacon_interval, u8 dtim)
{
	u8 cmd[N9_HEADER + 12] = {};
	u8 *pm = cmd + N9_HEADER;
	u16 len = N9_HEADER + (aid ? 12 : 4);
	int ret;

	if (!p || !seq || aid > 2007 || (aid && !beacon_interval) ||
	    (!aid && (beacon_interval || dtim)))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, len, aid ? 0x16 : 0x17, true, *seq + 1);
	if (aid) {
		pm[1] = dtim;
		put_unaligned_le16(aid, pm + 2);
		put_unaligned_le16(beacon_interval, pm + 4);
	}
	ret = mt6761_wifi_pdma_command(p, false, cmd, len);
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/* gen4m include/nic_cmd_event.h CMD_PS_PROFILE, BSS 0 */
int mt6761_wifi_pm_profile(struct mt6761_wifi_pdma *p, u8 *seq, enum mt6761_wifi_ps mode)
{
	u8 cmd[N9_HEADER + 4] = {};
	int ret;

	if (!p || !seq || (unsigned int)mode > MT6761_WIFI_FAST_PSP)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	cmd[N9_HEADER + 1] = mode;
	n9_header(cmd, sizeof(cmd), 0x05, true, *seq + 1);
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/* IEEE 802.11 RSN element, following gen4m mgmt/rsn.c rsnParseRsnIE()
 * and rsnPerformPolicySelection(). The AP may offer multiple suites.
 * The supplicant must select exactly one in each list.
 */
static int rsn_psk_ccmp(const u8 *ie, size_t len, u32 akm, bool request)
{
	static const u8 ccmp[] = { 0, 0x0f, 0xac, 4 };
	const u8 psk[] = { 0, 0x0f, 0xac, (u8)akm };
	u16 cap;

	if (akm != WLAN_AKM_SUITE_PSK && akm != WLAN_AKM_SUITE_PSK_SHA256)
		return -EOPNOTSUPP;
	if (len < 6)
		return -EINVAL;
	if (get_unaligned_le16(ie) != 1 || memcmp(ie + 2, ccmp, 4))
		return -EOPNOTSUPP;
	ie += 6;
	len -= 6;
	for (unsigned int list = 0; list < 2; list++) {
		bool found = false;
		u16 count;

		if (len < 2)
			return -EINVAL;
		count = get_unaligned_le16(ie);
		ie += 2;
		len -= 2;
		if (!count || count > len / 4)
			return -EINVAL;
		if (request && count != 1)
			return -EOPNOTSUPP;
		for (unsigned int i = 0; i < count; i++, ie += 4, len -= 4)
			if (!memcmp(ie, list ? psk : ccmp, 4))
				found = true;
		if (!found)
			return -EOPNOTSUPP;
	}
	if (!len)
		return 0;
	if (len < 2)
		return -EINVAL;
	cap = get_unaligned_le16(ie);
	/* Exclude pre-RSNA group-only operation and mandatory management
	 * frame protection. Do not negotiate PMF until IGTK support exists.
	 */
	if (cap & (BIT(1) | BIT(6)) || (request && (cap & BIT(7))))
		return -EOPNOTSUPP;
	if (len == 2)
		return 0;
	if (len < 4)
		return -EINVAL;
	if (get_unaligned_le16(ie + 2))
		return -EOPNOTSUPP;
	if (len == 4 || (!request && len == 8 && (cap & BIT(7))))
		return 0;
	return -EINVAL;
}

static int station_ies(const u8 *ies, size_t len, u32 akm, bool request)
{
	bool classes = false, ext = false, rsn = false;

	if ((request && len > MT6761_ASSOC_EXTRA_MAX) || (len && !ies))
		return -EINVAL;
	while (len) {
		size_t n;

		if (len < 2 || ies[1] > len - 2)
			return -EINVAL;
		n = 2 + ies[1];
		if (ies[0] == 48) {
			int ret;

			if (!akm || rsn)
				return -EOPNOTSUPP;
			ret = rsn_psk_ccmp(ies + 2, ies[1], akm, request);
			if (ret)
				return ret;
			rsn = true;
		} else if (request) {
			switch (ies[0]) {
			case 59: /* Supported Operating Classes */
				if (classes || ies[1] < 2)
					return -EINVAL;
				classes = true;
				break;
			case 127: /* Extended Capabilities */
				if (ext || !ies[1])
					return -EINVAL;
				ext = true;
				break;
			default:
				return -EOPNOTSUPP;
			}
		}
		ies += n;
		len -= n;
	}
	return akm && !rsn ? -EOPNOTSUPP : 0;
}

int mt6761_wifi_assoc_extra(const u8 *ies, size_t len, u32 akm)
{
	return station_ies(ies, len, akm, true);
}

/* gen4m mgmt/assoc.c assocBuildCapabilityInfo and assocBuildReAssocReqFrameCommonIEs.
 * The supplicant supplies the selected RSN element for protected associations.
 */
int mt6761_wifi_station_assoc(struct mt6761_wifi_pdma *p, u8 pid, const u8 *local,
			      const struct mt6761_wifi_link *link)
{
	static const u8 rate[] = { 2, 4, 11, 22, 0, 0, 12, 18, 24, 36, 48, 72, 96, 108 };
	u8 tx[32 + 24 + 4 + 34 + 10 + 6 + MT6761_ASSOC_EXTRA_MAX] = {};
	struct mt6761_wifi_rates rates;
	const struct mt6761_wifi_ap *ap;
	u8 *ie = tx + 32 + 28;
	u8 *count;
	u16 cap = BIT(0);
	int ret;

	if (!p || !pid || pid > 127 || !local || !link || !link->ap ||
	    !link->ssid || !link->ssid_len || link->ssid_len > 32 ||
	    !link->channel || link->channel > 13)
		return -EINVAL;
	ret = station_ies(link->extra, link->extra_len, link->akm, true);
	if (ret)
		return ret;
	ap = link->ap;
	if (link->akm) {
		ret = station_ies(ap->ies, ap->ies_len, link->akm, false);
		if (ret)
			return ret;
		cap |= BIT(4);
	}
	if (!ap->listen_interval || ap->aid || !mt6761_wifi_unicast(local) ||
	    !mt6761_wifi_unicast(ap->bssid) || !memcmp(local, ap->bssid, 6))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	ret = mt6761_wifi_rates_parse(ap->ies, ap->ies_len, &rates);
	if (ret)
		return ret;
	if (link->short_preamble)
		cap |= BIT(5);
	if (link->short_slot)
		cap |= BIT(10);
	put_unaligned_le16(cap, tx + 32 + 24);
	put_unaligned_le16(ap->listen_interval, tx + 32 + 26);
	*ie++ = 0;
	*ie++ = link->ssid_len;
	memcpy(ie, link->ssid, link->ssid_len);
	ie += link->ssid_len;
	*ie++ = 1;
	count = ie++;
	for (unsigned int i = 0; i < sizeof(rate); i++) {
		if (!(rates.supported & BIT(i)))
			continue;
		if (*count == 8) {
			*ie++ = 50;
			count = ie++;
		}
		*ie++ = rate[i];
		(*count)++;
	}
	memcpy(ie, link->extra, link->extra_len);
	ie += link->extra_len;
	join_header(tx, ie - tx, 0, pid, rates.fixed, local, ap->bssid);
	return submit_join(p, tx, ie - tx);
}

/*
 * gen4m nic/nic.c nicUpdateBss and mgmt/rlm.c rlmFillSyncCmdParam.
 * CMD_SET_BSS_INFO for station 0, 20 MHz and one spatial stream.
 * MEDIA_STATE_CONNECTED is zero. Keep disconnect explicit.
 */
int mt6761_wifi_station_link(struct mt6761_wifi_pdma *p, u8 *seq,
			     const struct mt6761_wifi_link *link)
{
	u8 cmd[N9_HEADER + 116] = {};
	u8 *bss = cmd + N9_HEADER;
	u8 *rlm = bss + 68;
	struct mt6761_wifi_rates rates;
	int ret;

	if (!p || !seq)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	bss[54] = 1; /* ENUM_ENCRYPTION_DISABLED */
	bss[58] = 2; /* broadcast WTBL */
	bss[90] = 4; /* ENUM_BAND_AUTO */
	bss[93] = 1;
	if (link) {
		const struct mt6761_wifi_ap *ap = link->ap;

		if (!ap || !ap->aid || ap->aid > 2007 || !mt6761_wifi_unicast(ap->bssid) ||
		    !link->ssid || !link->ssid_len || link->ssid_len > 32 ||
		    !link->channel || link->channel > 13)
			return -EINVAL;
		ret = mt6761_wifi_rates_parse(ap->ies, ap->ies_len, &rates);
		if (ret)
			return ret;
		bss[3] = link->ssid_len;
		memcpy(bss + 4, link->ssid, link->ssid_len);
		memcpy(bss + 36, ap->bssid, 6);
		put_unaligned_le16(rates.supported, bss + 44);
		put_unaligned_le16(rates.basic, bss + 46);
		put_unaligned_le16(rates.fixed, bss + 50);
		bss[52] = !!(rates.phy & 2);
		if (link->akm) {
			bss[53] = 7; /* AUTH_MODE_WPA2_PSK */
			bss[54] = 6; /* ENUM_ENCRYPTION3_ENABLED */
		}
		bss[55] = rates.phy;
		rlm[1] = 1;
		rlm[2] = link->channel;
		rlm[4] = link->erp_protection;
		rlm[13] = link->short_preamble;
		rlm[14] = link->short_slot;
		put_unaligned_le16(rates.basic, rlm + 18);
		rlm[20] = 1;
		rlm[21] = 1;
	} else {
		bss[1] = 1;
		bss[48] = 0xfe; /* STA_REC_INDEX_NOT_FOUND */
	}
	n9_header(cmd, sizeof(cmd), 0x12, true, *seq + 1);
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/*
 * F21 gen4m mgmt/scan_fsm.c scnSendScanReqV2 and include/mgmt/scan.h,
 * same revision as the download path. Send the entire CMD_SCAN_REQ_V2
 * including the reserved tail. Passive scans do not send probe frames.
 */
int mt6761_wifi_scan(struct mt6761_wifi_pdma *p, u8 *seq, u8 scan_id,
		     const u8 *channels, size_t count, bool active)
{
	const u16 bytes = N9_HEADER + 1188;
	u8 *cmd, *req;
	size_t i;
	int ret;

	if (!p || !seq || !channels || !count || count > 14)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	for (i = 0; i < count; i++)
		if (!channels[i] || channels[i] > 14)
			return -EINVAL;

	cmd = kmalloc(bytes, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	n9_header(cmd, bytes, 0x03, true, *seq + 1);
	req = cmd + N9_HEADER;
	memset(req, 0, bytes - N9_HEADER);
	req[0] = scan_id;
	req[2] = active; /* ENUM_SCAN_TYPE in gen4m/include/mgmt/scan.h */
	req[3] = BIT(0); /* wildcard SSID on BSS 0 */
	req[6] = BIT(1); /* single radio */
	req[7] = 1;
	put_unaligned_le16(120, req + 154);
	put_unaligned_le16(1000 + count * 150, req + 156);
	req[158] = 4; /* SCAN_CHANNEL_SPECIFIED */
	req[159] = count;
	for (i = 0; i < count; i++) {
		req[160 + 2 * i] = 1; /* BAND_2G4 */
		req[161 + 2 * i] = channels[i];
	}
	memset(req + 1112, 0xff, 6);
	ret = mt6761_wifi_pdma_command(p, false, cmd, bytes);
	if (!ret)
		*seq = cmd[39];
	kfree(cmd);
	return ret;
}

/*
 * gen4m mgmt/scan_fsm.c scnFsmSchedScanSetCmd and CMD_SCHED_SCAN_REQ.
 * The F21 ABI reserves space for every hidden SSID and match, even when
 * only one network is requested. BSS 0, no additional probe request IEs.
 */
int mt6761_wifi_pno_request(struct mt6761_wifi_pdma *p, u8 *seq, const struct mt6761_pno *scan)
{
	const u16 bytes = N9_HEADER + 1228;
	u8 *cmd, *req;
	int ret = -EINVAL;

	if (!p || !seq || !scan || !scan->interval ||
	    scan->n_hidden > ARRAY_SIZE(scan->hidden) ||
	    !scan->n_match || scan->n_match > ARRAY_SIZE(scan->match) ||
	    !scan->n_channels || scan->n_channels > ARRAY_SIZE(scan->channels))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	cmd = kmalloc(bytes, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	n9_header(cmd, bytes, 0x62, true, *seq + 1);
	req = cmd + N9_HEADER;
	memset(req, 0, bytes - N9_HEADER);
	req[0] = 1;
	req[1] = scan->token;
	req[3] = scan->n_hidden;
	req[4] = scan->n_match;
	for (unsigned int i = 0; i < scan->n_hidden; i++) {
		const struct mt6761_pno_ssid *ssid = &scan->hidden[i];
		u8 *dst = req + 8 + 36 * i;

		if (!ssid->data || !ssid->len || ssid->len > 32)
			goto out;
		put_unaligned_le32(ssid->len, dst);
		memcpy(dst + 4, ssid->data, ssid->len);
	}
	for (unsigned int i = 0; i < scan->n_match; i++) {
		const struct mt6761_pno_ssid *ssid = &scan->match[i];
		u8 *dst = req + 368 + 40 * i;

		if (!ssid->data || !ssid->len || ssid->len > 32)
			goto out;
		put_unaligned_le32(ssid->rssi, dst);
		memcpy(dst + 4, ssid->data, ssid->len);
		dst[36] = ssid->len;
	}
	req[1009] = scan->n_channels; /* channel type 0 = specified */
	for (unsigned int i = 0; i < scan->n_channels; i++) {
		if (!scan->channels[i] || scan->channels[i] > 14)
			goto out;
		req[1012 + 2 * i] = 1; /* BAND_2G4 */
		req[1013 + 2 * i] = scan->channels[i];
	}
	put_unaligned_le32(scan->delay, req + 1164);
	/* One repeating plan. Use the same period for both phases. */
	put_unaligned_le32(scan->interval, req + 1172);
	put_unaligned_le32(scan->interval, req + 1176);
	ret = mt6761_wifi_pdma_command(p, false, cmd, bytes);
	if (!ret)
		*seq = cmd[39];
out:
	kfree_sensitive(cmd);
	return ret;
}

int mt6761_wifi_pno_enable(struct mt6761_wifi_pdma *p, u8 *seq, bool enable)
{
	u8 cmd[N9_HEADER + 4] = {};
	int ret;

	if (!p || !seq)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, sizeof(cmd), 0x61, true, *seq + 1);
	cmd[N9_HEADER] = !enable; /* CMD_SET_SCHED_SCAN_ENABLE */
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

/* Same transaction order as wlanSendDummyCmd and wlanQueryNicCapabilityV2.
 * Keep synchronous IRQ ownership until the command slot and reply complete.
 */
static int n9_runtime_query(struct n9_transfer *x)
{
	struct mt6761_wifi_pdma *p = x->pdma;
	u8 cmd[64] = {};
	int i, ret;

	x->runtime = true;
	x->deadline = jiffies + msecs_to_jiffies(2000);
	for (i = 0; i < 2; i++) {
		x->query_seq = ++*x->seq;
		n9_header(cmd, sizeof(cmd), i ? 0x8a : 0, !i, x->query_seq);
		x->slot = p->rings[MT6761_TX_CMD].producer;
		x->done = false;
		x->ack = !i;
		ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
		if (!ret)
			ret = n9_poll(x);
		if (ret) {
			p->caps.valid = false;
#ifdef __KERNEL__
			dev_err(p->hif->dev, "WLAN command %#x seq %u TX %d reply %d failed: %d\n",
				cmd[36], cmd[39], x->done, x->ack, ret);
#endif
			return ret;
		}
	}
	p->caps = x->caps;
#ifdef __KERNEL__
	dev_info(p->hif->dev, "WLAN single SKU %d eFuse country valid %d\n",
		 p->caps.single_sku, p->caps.efuse_country_valid);
	dev_info(p->hif->dev, "WLAN capability V2 chip %#x ECO %u NSS %u bandwidth %u 5GHz %d\n",
		 p->caps.product, p->caps.eco, p->caps.nss, p->caps.bandwidth, p->caps.band5);
#endif
	return 0;
}

static int n9_send(struct n9_transfer *x, u8 cid, const void *payload, u32 size)
{
	u8 *pkt = x->packet;
	int ret;

	if (!size || size > N9_CHUNK || !IS_ALIGNED(size, 4))
		return -EINVAL;
	/* Pending hardware TXD, INIT_HIF_TX_HEADER and then payload. */
	memset(pkt, 0, N9_HEADER);
	put_unaligned_le16(N9_HEADER + size, pkt);
	put_unaligned_le16(cid ? 0x8000 : 0xf800, pkt + 2);
	pkt[5] = 0xa0;
	pkt[7] = cid ? 2 : 3;
	put_unaligned_le16(32 + size, pkt + 32);
	pkt[36] = cid;
	pkt[37] = 0xa0;
	pkt[39] = ++*x->seq;
	memcpy(pkt + N9_HEADER, payload, size);
	x->slot = x->pdma->rings[MT6761_TX_FWDL].producer;
	x->done = false;
	x->ack = !cid;
	ret = mt6761_wifi_pdma_command(x->pdma, true, pkt, N9_HEADER + size);
	return ret ?: n9_poll(x);
}

static int n9_region(struct n9_transfer *x, unsigned int id, const u8 *data)
{
	u32 size = regions[id].size, addr = regions[id].address;
	const struct mt6761_consys_resources *r = &x->pdma->hif->power->res;
	u8 config[12];
	u32 pos;
	int ret;

	if (regions[id].features & N9_EMI) {
		void __iomem *dst = ioremap(r->emi_base + (addr & 0xffffff), size);

		if (!dst)
			return -ENOMEM;
		memcpy_toio(dst, data, size);
		/* Both EMI sections must be visible to N9 before WIFI_START. */
		wmb();
		iounmap(dst);
		return 0;
	}
	put_unaligned_le32(addr, config);
	put_unaligned_le32(size, config + 4);
	/* Stock feature 7, encryption + key selection, IV reset and ACK. */
	put_unaligned_le32(BIT(31) | BIT(3) | regions[id].features, config + 8);
	ret = n9_send(x, N9_CONFIG, config, sizeof(config));
	if (ret)
		return ret;
	for (pos = 0; pos < size; pos += N9_CHUNK) {
		ret = n9_send(x, 0, data + pos, min(size - pos, N9_CHUNK));
		if (ret)
			return ret;
	}
	return 0;
}

static int n9_ready(struct mt6761_wifi_hif *h, bool *ready)
{
	u32 word;
	int ret = mt6761_wifi_hif_read(h, 0x7000, &word);

	if (ret)
		return ret;
	if (!h->driver_owned)
		return -EACCES;
	/* SW_SYNC0 belongs to the shared CONSYS MISC_ON window. */
	word = readl(h->power->misc_on + 0x140);
	if (word == 0xdeadfeed || word == U32_MAX)
		return -EIO;
	*ready = (word & N9_READY) == N9_READY;
	return 0;
}

/*
 * gen4m wlanSendNicPowerCtrlCmd and halHifPowerOffWifi. Mode 1 has
 * no command response. SW_SYNC0, not TX completion, confirms shutdown.
 */
int mt6761_wifi_power_off(struct mt6761_wifi_pdma *p, u8 *seq)
{
	u8 cmd[N9_HEADER + 4] = {};
	int ret;

	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, sizeof(cmd), 0x04, true, *seq + 1);
	cmd[N9_HEADER] = 1;
	ret = mt6761_wifi_pdma_command(p, false, cmd, sizeof(cmd));
	if (!ret)
		*seq = cmd[39];
	return ret;
}

int mt6761_wifi_wait_off(struct mt6761_wifi_hif *h)
{
	unsigned long end = jiffies + msecs_to_jiffies(1000);
	u32 word;

	/* Only the shared, always-on window is accessible under FW own. */
	if (!h->power || !h->power->misc_on || !h->power->ready || h->driver_owned)
		return -EACCES;
	for (;;) {
		word = readl(h->power->misc_on + 0x140);
		if (word == 0xdeadfeed || word == U32_MAX)
			return -EIO;
		if (!(word & N9_READY))
			return 0;
		/* Sample SW_SYNC0 on the final wake, as in wlanCheckWifiFunc. */
		if (time_after_eq(jiffies, end))
			return -ETIMEDOUT;
		usleep_range(5000, 5500);
	}
}

static int n9_bypass(struct mt6761_wifi_hif *h, bool on)
{
	u32 word;
	int ret = mt6761_wifi_hif_read(h, 0x4208, &word);

	if (ret)
		return ret;
	word = on ? word | N9_BYPASS : word & ~N9_BYPASS;
	ret = mt6761_wifi_hif_write(h, 0x4208, word);
	if (ret)
		return ret;
	ret = mt6761_wifi_hif_read(h, 0x4208, &word);
	return ret ?: (!!(word & N9_BYPASS) == on ? 0 : -EIO);
}

static int n9_run(struct n9_transfer *x, const u8 *image, bool delay_cal)
{
	struct mt6761_wifi_hif *h = x->pdma->hif;
	u8 start[8] = {};
	unsigned int i;
	bool ready;
	int ret, cleanup;

	ret = n9_ready(h, &ready);
	if (ret || ready)
		return ret ?: -EALREADY;
	ret = n9_bypass(h, true);
	for (i = 0; !ret && i < ARRAY_SIZE(regions); i++) {
		ret = n9_region(x, i, image);
		image += regions[i].size;
	}
	/* No override address in this image. N9 uses its default entry. */
	if (!ret) {
		put_unaligned_le32(delay_cal ? BIT(1) : 0, start);
		ret = n9_send(x, N9_START, start, sizeof(start));
	}
	cleanup = n9_bypass(h, false);
	if (ret || cleanup)
		return ret ?: cleanup;
	for (i = 0; i < 200 && time_before(jiffies, x->deadline); i++) {
		ret = n9_ready(h, &ready);
		if (ret || ready)
			return ret;
		usleep_range(5000, 5500);
	}
	return -ETIMEDOUT;
}

int mt6761_wifi_fwdl(struct mt6761_wifi_pdma *p, struct mt6761_wmt_wifi *wifi,
		      u8 *sequence, bool delay_cal)
{
	struct mt6761_wifi_hif *h = p->hif;
	struct mt6761_wifi_pdma_ops ops;
	bool ready;
	const struct firmware *fw;
	struct n9_transfer x = { .pdma = p, .seq = sequence, .owner = p->ops, .ctx = p->ctx };
	int ret;

	if (!h || !sequence || !wifi || !wifi->link || !wifi->calibrated ||
	    h->power != &wifi->link->power || !h->power->misc_on)
		return -EINVAL;
	ret = request_firmware(&fw, F21_N9_NAME, h->dev);
	if (ret)
		return ret;
	ret = n9_validate(fw, wifi);
	if (ret)
		goto out;
	x.packet = kmalloc(N9_HEADER + N9_CHUNK, GFP_KERNEL);
	if (!x.packet) {
		ret = -ENOMEM;
		goto out;
	}

	/* Load and validate the image before taking the shared IRQ offline. */
	/* Do not arm a fresh DMA ring under an already running N9. */
	ret = n9_ready(h, &ready);
	if (ret || ready) {
		ret = ret ?: -EALREADY;
		goto free_packet;
	}
	ret = mt6761_wifi_pdma_start_polling(p);
	if (ret)
		goto free_packet;
	if (atomic_read(&p->masked)) {
		ret = -EBUSY;
		goto enable;
	}
	ops = *p->ops;
	ops.rx = n9_rx;
	ops.done = n9_done;
	ops.recovery = n9_recovery;
	p->ops = &ops;
	p->ctx = &x;
	x.deadline = jiffies + msecs_to_jiffies(4000);
	ret = n9_run(&x, fw->data, delay_cal);
	if (!ret)
		ret = n9_runtime_query(&x);
	p->ctx = x.ctx;
	p->ops = x.owner;
enable:
	enable_irq(h->irq);
free_packet:
	kfree(x.packet);
out:
	release_firmware(fw);
	return ret;
}

MODULE_FIRMWARE(F21_N9_NAME);
