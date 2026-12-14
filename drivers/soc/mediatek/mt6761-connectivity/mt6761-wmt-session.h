/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WMT_SESSION_H
#define MT6761_WMT_SESSION_H

#ifdef __KERNEL__
#include <linux/completion.h>
#include <linux/mutex.h>
#endif
#include "mt6761-stp-transport.h"

struct mt6761_wmt_versions {
	u16 hw_code;
	u16 hw_version;
	u16 rom_version;
};

/* Verified, ordered ROM patch files including the 28-byte header and 2-byte
 * checksum. The address is the launcher-supplied little-endian target.
 */
struct mt6761_wmt_patch {
	const u8 *file;
	unsigned int size;
	u8 address[4];
};

struct mt6761_wmt_session {
	struct mutex lock;
	struct completion reply;
	bool started;
	bool waiting;
	int error;
	unsigned int size;
	u8 event[16];
};

struct mt6761_wmt_boot {
	struct mt6761_stp_transport *link;
	void *context;
	int (*select)(void *context, const struct mt6761_wmt_versions *versions,
		      const struct mt6761_wmt_patch **patches, unsigned int *count);
	/* Return accepted bytes or a negative error. No concurrent STP TX. */
	int (*raw)(void *context, const u8 *data, unsigned int len);
};

/*
 * Initialize before opening a fresh mandatory-mode link. Forward STP packets
 * and faults here until bootstrap returns. Run bootstrap once per power cycle
 * on a separate worker with exclusive TX ownership. Quiesce the previous link
 * before reinitializing the session, including on failure.
 */
void mt6761_wmt_session_init(struct mt6761_wmt_session *session);
bool mt6761_wmt_session_packet(struct mt6761_wmt_session *session, u8 channel,
			       const u8 *data, unsigned int len);
void mt6761_wmt_session_fault(struct mt6761_wmt_session *session, int error);
int mt6761_wmt_session_bootstrap(struct mt6761_wmt_session *session,
				 const struct mt6761_wmt_boot *boot);

#endif
