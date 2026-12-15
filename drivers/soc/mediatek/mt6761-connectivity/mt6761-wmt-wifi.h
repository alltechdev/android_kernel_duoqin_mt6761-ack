/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WMT_WIFI_H
#define MT6761_WMT_WIFI_H

#include "mt6761-wmt-link.h"

struct mt6761_wmt_wifi {
	struct mt6761_wmt_link *link;
	struct mutex lifecycle;
	struct mutex rx;
	struct completion reply;
	int fault;
	int backup_error;
	unsigned int size;
	u8 opcode;
	u8 event[640];
	u8 *backup;
	u32 wifi_offset;
	u32 wifi_size;
	u16 bt_size;
	bool started;
	bool calibrated;
	bool active;
	bool bt_active;
	bool gps_active;
};

/*
 * Initialize before link_start. Forward upper packets and faults, passing
 * unconsumed packets to the other clients. Run calibration and the AXI
 * probe/remove callback from the owner worker, never the STP receive worker.
 * Remove WLAN before stopping the link. Release after callbacks have ceased.
 */
void mt6761_wmt_wifi_init(struct mt6761_wmt_wifi *wifi, struct mt6761_wmt_link *link);
bool mt6761_wmt_wifi_packet(struct mt6761_wmt_wifi *wifi, u8 channel,
			    const u8 *data, unsigned int len);
void mt6761_wmt_wifi_fault(struct mt6761_wmt_wifi *wifi, int error);
int mt6761_wmt_wifi_idc(struct mt6761_wmt_wifi *w, const u8 *cmd, unsigned int len);
int mt6761_wmt_wifi_calibrate(struct mt6761_wmt_wifi *wifi);
int mt6761_wmt_bt_set(struct mt6761_wmt_wifi *wifi, bool on);
int mt6761_wmt_gps_set(struct mt6761_wmt_wifi *wifi, bool on);
int mt6761_wmt_wifi_set(struct mt6761_wmt_wifi *wifi, bool on,
			 int (*transition)(void *context, bool on), void *context);
void mt6761_wmt_wifi_release(struct mt6761_wmt_wifi *wifi);

#endif
