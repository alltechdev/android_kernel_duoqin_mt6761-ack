/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_STP_TRANSPORT_H
#define MT6761_STP_TRANSPORT_H

#include "mt6761-stp.h"

struct device;
struct mt6761_btif_port;
struct mt6761_stp_transport;

/*
 * Callbacks run on a worker. Consume packet bytes synchronously. Sending
 * from packet or writable is supported. Schedule lifecycle operations and
 * the negotiated mode switch on a different worker.
 */
struct mt6761_stp_client {
	void *context;
	void (*packet)(void *context, u8 channel, const u8 *data, unsigned int len);
	void (*writable)(void *context);
	void (*fault)(void *context, int error);
};

struct mt6761_stp_transport *
mt6761_stp_transport_create(struct mt6761_btif_port *port, const struct mt6761_stp_client *client);
int mt6761_stp_transport_open(struct mt6761_stp_transport *link, struct device *consys,
			      bool use_dma);
int mt6761_stp_transport_full(struct mt6761_stp_transport *link);
int mt6761_stp_transport_send(struct mt6761_stp_transport *link, u8 channel,
			      const u8 *data, unsigned int len);
bool mt6761_stp_transport_idle(struct mt6761_stp_transport *link);
int mt6761_stp_transport_close(struct mt6761_stp_transport *link);
/* Stop external callers before destruction. On failure retain link and retry. */
int mt6761_stp_transport_destroy(struct mt6761_stp_transport *link);

#endif
