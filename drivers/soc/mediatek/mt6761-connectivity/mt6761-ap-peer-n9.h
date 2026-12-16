/* SPDX-License-Identifier: GPL-2.0-only */
/* Include after n9_header() in mt6761-wifi-fwdl.c. Shared N9 transport
 * follows mt6761_wifi_station_peer's unacknowledged submission path.
 */
#ifndef MT6761_AP_PEER_N9_H
#define MT6761_AP_PEER_N9_H

static inline int mt6761_ap_peer_n9(void *ctx, u8 *seq, u8 cid, const u8 *body, u16 len)
{
	struct mt6761_wifi_pdma *p = ctx;
	u8 cmd[N9_HEADER + 168];
	int ret;

	if (!p || !seq || !body || !((cid == 0x13 && len == 168) || (cid == 0x14 && len == 4)))
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, N9_HEADER + len, cid, true, *seq + 1);
	memcpy(cmd + N9_HEADER, body, len);
	ret = mt6761_wifi_pdma_command(p, false, cmd, N9_HEADER + len);
	if (!ret)
		*seq = cmd[39];
	return ret;
}
#endif
