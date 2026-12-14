/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 gen4m/include/CFG_Wifi_File.h WIFI_CFG_PARAM_STRUCT and
 * gen4m/common/wlan_lib.c at kernel-f21 9e222acca6c03c28372ff303dbb2b50cb412dbe5.
 */
#ifndef MT6761_WIFI_NVRAM_H
#define MT6761_WIFI_NVRAM_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#endif

#define MT6761_WIFI_NVRAM_BYTES 2048

/* Never forward the NVRAM file trailer to N9. */
static inline int mt6761_wifi_nvram_addr(const u8 *record, size_t len, u8 *addr)
{
	static const u8 zero[6];
	const u8 *mac;

	if (!record || !addr)
		return -EINVAL;
	if (len != MT6761_WIFI_NVRAM_BYTES && len != MT6761_WIFI_NVRAM_BYTES + 2)
		return -EMSGSIZE;
	/* This F21 image uses part-one version 1, peer version 8. */
	if (get_unaligned_le16(record) != 1 || get_unaligned_le16(record + 2) != 8)
		return -EPROTONOSUPPORT;
	mac = record + 4;
	if ((mac[0] & 1) || !memcmp(mac, zero, sizeof(zero)))
		return -EADDRNOTAVAIL;
	memcpy(addr, mac, sizeof(zero));
	return 0;
}

#endif
