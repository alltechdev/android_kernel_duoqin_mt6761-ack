/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 single-BSS CCMP state. Stock gen4m mgmt/privacy.c
 * secPrivacySeekForBcEntry, kernel-f21 9e222acca6c03c28372ff303dbb2b50cb412dbe5,
 * reuses the BMC WTBL entry for the AP regardless of GTK ID.
 * Hold the transport lock and AXI ownership for the duration of each call.
 */
#ifndef MT6761_AP_KEYS_H
#define MT6761_AP_KEYS_H

#ifdef __KERNEL__
#include <crypto/sha2.h>
#endif
#include "mt6761-ap-data.h"

/* A digest distinguishes a rekey from a duplicate without retaining CCMP
 * material in the driver. Never send duplicates to N9 or rewind counters.
 */
struct mt6761_ap_keys {
	u8 pairwise[MT6761_SAP_PEERS][SHA256_DIGEST_SIZE];
	u8 group[SHA256_DIGEST_SIZE];
	u8 index;
	bool installed;
};

static inline int
mt6761_ap_ccmp(struct mt6761_wifi_pdma *pdma, u8 *seq, struct mt6761_ap_keys *keys,
	       struct mt6761_ap_data *data, const u8 *local, struct mt6761_ap_peer *peer,
	       u8 index, const u8 *key, size_t len, const u8 *pn)
{
	u8 digest[SHA256_DIGEST_SIZE];
	u8 *previous;
	bool installed;
	int ret;

	if (!keys || !data || index > 3 || len != (key ? 16 : 0) ||
	    (peer && (index || peer->index >= MT6761_SAP_PEERS)))
		return -EINVAL;
	if (peer) {
		if (key && peer->phase != MT6761_PEER_ACTIVE)
			return -ENOLINK;
		installed = data->ports[peer->index].pairwise;
		previous = keys->pairwise[peer->index];
	} else {
		installed = keys->installed;
		previous = keys->group;
	}
	if (!key && (!installed || (!peer && keys->index != index)))
		return -ENOENT;
	if (key) {
		sha256(key, len, digest);
		if (installed && !memcmp(previous, digest, sizeof(digest))) {
			ret = -EALREADY;
			goto out;
		}
	}
	ret = mt6761_wifi_sap_ccmp(pdma, seq, peer ? peer->addr : local,
				   peer ? peer->index + 3 : 2, index, key, len);
	if (ret)
		goto out;
	if (key)
		memcpy(previous, digest, sizeof(digest));
	else
		memzero_explicit(previous, sizeof(digest));
	if (peer) {
		struct mt6761_wifi_port *port = &data->ports[peer->index];

		mt6761_ap_data_remove(data, peer->index);
		port->pairwise = !!key;
		if (!key)
			peer->authorized = false;
		else if (pn) {
			memcpy(port->pn[0], pn, 6);
			for (unsigned int i = 0; i < 8; i++)
				memcpy(data->qos_pn[peer->index][i], pn, 6);
		}
	} else {
		/* Stop multicast until hostapd selects the newly queued GTK. */
		data->group = false;
		keys->installed = !!key;
		keys->index = key ? index : 0;
	}
out:
	memzero_explicit(digest, sizeof(digest));
	return ret;
}

static inline int
mt6761_ap_default(struct mt6761_wifi_pdma *pdma, u8 *seq, struct mt6761_ap_keys *keys,
		  struct mt6761_ap_data *data, u8 index)
{
	int ret;

	if (!keys->installed || keys->index != index)
		return -ENOENT;
	if (data->group)
		return 0;
	ret = mt6761_wifi_sap_default(pdma, seq, index);
	if (!ret)
		data->group = true;
	return ret;
}
#endif
