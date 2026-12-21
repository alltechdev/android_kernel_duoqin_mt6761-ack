/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WIFI_PDMA_H
#define MT6761_WIFI_PDMA_H

#ifdef __KERNEL__
#include <linux/atomic.h>
#endif
#include "mt6761-wifi-hif.h"

enum mt6761_wifi_ring_id {
	MT6761_TX_DATA,
	MT6761_TX_UNUSED,
	MT6761_TX_CMD,
	MT6761_TX_FWDL,
	MT6761_RX_DATA,
	MT6761_RX_EVENT,
	MT6761_WIFI_RINGS
};

struct mt6761_wifi_desc {
	__le32 ptr;
	__le32 ctrl;
	__le32 ptr1;
	__le32 info;
};

struct mt6761_wifi_ring {
	struct mt6761_wifi_desc *desc;
	dma_addr_t dma;
	u16 producer;
	u16 consumer;
	bool segmented;
};

struct mt6761_wifi_buffer {
	u8 *cpu;
	dma_addr_t dma;
};

struct mt6761_wifi_pdma_ops {
	/* Hard IRQ. Queue the serialized owner, never touch the HIF here. */
	void (*schedule)(void *ctx);
	/* Consume synchronously. The buffer returns to PDMA on return. */
	void (*rx)(void *ctx, bool event, const void *frame, size_t len);
	/* Descriptor completion alone does not release a firmware MSDU token. */
	void (*done)(void *ctx, enum mt6761_wifi_ring_id ring, u16 slot);
	void (*recovery)(void *ctx, u32 status);
};

/* Runtime firmware capabilities. Valid only after the matching 0xec event. */
struct mt6761_wifi_caps {
	u32 efuse_country;
	bool single_sku;
	bool efuse_country_valid;
	u16 product;
	u8 eco;
	u8 nss;
	u8 bandwidth;
	u8 permanent_addr[6];
	u8 default_wtbl;
	bool band5;
	bool valid;
};

struct mt6761_wifi_pdma {
	struct mt6761_wifi_caps caps;
	struct mt6761_wifi_hif *hif;
	const struct mt6761_wifi_pdma_ops *ops;
	void *ctx;
	struct mt6761_wifi_ring rings[MT6761_WIFI_RINGS];
	struct mt6761_wifi_buffer cmd;
	struct mt6761_wifi_buffer rx[2];
	struct mt6761_wifi_buffer data;
	u16 data_slot[256];
	u16 management_sn;
	bool cmd_busy[256];
	u8 data_busy[512];
	atomic_t masked;
	bool accepting;
	bool running;
	bool armed;
	u32 dropped;
	int unwind_error;
};

/*
 * Prepare before HIF start. The WMT owner serializes all subsequent calls,
 * drains queued work before freeing this object and retains power and memory
 * while armed, including after stop errors. Start after calibration, AXI
 * ownership and EMI setup. Only the IRQ schedule callback runs concurrently.
 */
int mt6761_wifi_pdma_prepare(struct mt6761_wifi_pdma *p, struct mt6761_wifi_hif *h,
			      const struct mt6761_wifi_pdma_ops *ops, void *ctx);
/* Success transfers one IRQ disable reference to the firmware loader. */
int mt6761_wifi_pdma_start_polling(struct mt6761_wifi_pdma *p);
int mt6761_wifi_pdma_stop(struct mt6761_wifi_pdma *p);
int mt6761_wifi_pdma_service(struct mt6761_wifi_pdma *p);
int mt6761_wifi_pdma_command(struct mt6761_wifi_pdma *p, bool download,
			      const void *buf, size_t len);
/* Selected by the station after association and key setup. */
struct mt6761_wifi_peer {
	u8 wlan_idx;
	u8 own_mac;
	u8 queue;
	u8 tid;
	bool protected_frame;
};

int mt6761_wifi_pdma_ethernet(struct mt6761_wifi_pdma *p, u16 token,
			       const struct mt6761_wifi_peer *peer, const u8 *frame, size_t len);
/* Caller supplies a free token and builds its 32-byte TXD and 32-byte append
 * followed by up to 1532 bytes of payload. Reuse needs both DMA and FW done.
 */
int mt6761_wifi_pdma_buffer(struct mt6761_wifi_pdma *p, u16 token,
			     struct mt6761_wifi_buffer *out);
int mt6761_wifi_pdma_data(struct mt6761_wifi_pdma *p, u16 token);
#endif
