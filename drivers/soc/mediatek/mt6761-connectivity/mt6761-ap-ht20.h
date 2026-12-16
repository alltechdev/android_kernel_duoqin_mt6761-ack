/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 single-stream HT20. Reference: MediaTek gen4m os/linux/gl_init.c
 * WLAN_MCS_INFO and mgmt/rlm.c HT capability parsing in kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5. Beacon layout checked against
 * external/wpa_supplicant_8 src/ap/ieee802_11_ht.c at
 * 4d70ee052a9f65038a24ec7ea2f2bb3f92b17277.
 */
#ifndef MT6761_AP_HT20_H
#define MT6761_AP_HT20_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#endif

struct mt6761_ht20 {
	u8 mcs;		/* MCS 0..7. Zero means legacy. */
	u8 ampdu;	/* Receiver limits only, never a BA agreement. */
	u8 smps;
	u8 tx_defined;
	u8 operation;	/* AP protection, non-GF and OBSS flags. */
	bool sgi;
};

/*
 * Caller checks regulatory permission, security and WMM syntax. For beacon
 * and probe response, local is NULL. For association requests local points
 * at the validated AP result. Ignore wider peer capabilities, never promise
 * them locally. This parser does not enable HT, SGI or aggregation.
 */
static inline int
mt6761_ap_ht20_parse(const u8 *ies, size_t len, u8 channel, bool wmm,
		     const struct mt6761_ht20 *local, struct mt6761_ht20 *out)
{
	struct mt6761_ht20 temp = {};
	const u8 *cap = NULL, *op = NULL;
	unsigned int i;

	if ((!ies && len) || !out || !channel || channel > 13)
		return -EINVAL;
	while (len) {
		if (len < 2 || ies[1] > len - 2)
			return -EMSGSIZE;
		if (ies[0] == 45) {
			if (cap || ies[1] != 26)
				return -EBADMSG;
			cap = ies + 2;
		} else if (ies[0] == 61) {
			if (op || ies[1] != 22 || local)
				return -EBADMSG;
			op = ies + 2;
		}
		len -= 2 + ies[1];
		ies += 2 + ies[1];
	}
	if (!local && !!cap != !!op)
		return -EBADMSG;
	if (!cap) {
		*out = temp;
		return 0;
	}
	if (!wmm || !cap[3] || (cap[2] & 0xe0) || (cap[0] & 0x0c) == 8)
		return -EOPNOTSUPP;

	temp.smps = cap[0] & 0x0c;
	temp.tx_defined = cap[15] & 1;
	temp.ampdu = cap[2];
	temp.mcs = cap[3];
	temp.sgi = !!(cap[0] & 0x20);
	if (local) {
		/* Intersect our single-stream transmit set with the peer RX set. */
		temp.mcs &= local->mcs;
		if (!temp.mcs)
			return -EOPNOTSUPP;
		temp.sgi &= local->sgi;
	} else {
		/* One stream, optional short GI, symmetric MCS, no HT40. */
		if ((cap[0] & ~0x2c) || cap[1] || cap[3] != 0xff || cap[15] != 1)
			return -EOPNOTSUPP;
		for (i = 4; i < 26; i++)
			if (i != 15 && cap[i])
				return -EOPNOTSUPP;

		if (op[0] != channel || op[1] || (op[2] & ~0x17))
			return -EOPNOTSUPP;
		/* hostapd leaves the basic MCS set and remaining flags clear. */
		for (i = 3; i < 22; i++)
			if (op[i])
				return -EOPNOTSUPP;
		temp.operation = op[2];
	}
	*out = temp;
	return 0;
}

/* Conservative local template. One spatial stream and long GI. No HT40.
 * Do not reuse the receiver limit to enable firmware aggregation.
 */
static inline bool mt6761_ht20_local(const struct mt6761_ht20 *ht)
{
	return ht->mcs == 0xff && !ht->sgi && ht->smps == 0x0c && !ht->ampdu;
}

/* MediaTek gen4m include/wsys_cmd_handler_fw.h CMD_SET_BSS_INFO and
 * CMD_UPDATE_STA_RECORD, mgmt/{rlm,cnm_mem}.c, include/nic/wlan_def.h
 * and include/mgmt/rlm_protection.h at the same revision cited above.
 * Both callers start from zeroed commands. Leave BA sizes, TX/RX AMPDU,
 * A-MSDU, MCS32, wider channels, STBC and beamforming disabled.
 */
static inline void mt6761_ht20_bss(u8 *bss, const struct mt6761_ht20 *ht)
{
	u8 *rlm = bss + 68;

	if (!ht->mcs)
		return;
	bss[55] |= 0x10; /* PHY_TYPE_BIT_HT */
	rlm[5] = ht->operation & 3;
	rlm[6] = 2; /* GF_MODE_DISALLOWED */
	rlm[7] = 1; /* RIFS_MODE_DISALLOWED */
	rlm[10] = ht->operation;
}

static inline void mt6761_ht20_peer(u8 *sta, const struct mt6761_ht20 *ht)
{
	if (!ht->mcs)
		return;
	sta[13] |= 0x10;
	sta[21] = ht->mcs;
	sta[24] = ht->mcs;
	sta[36] = ht->tx_defined;
	sta[40] = ht->smps;
	sta[48] = ht->ampdu;
}
#endif
