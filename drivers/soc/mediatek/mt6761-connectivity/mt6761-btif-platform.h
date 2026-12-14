/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_BTIF_PLATFORM_H
#define MT6761_BTIF_PLATFORM_H

#ifdef __KERNEL__
#include <linux/types.h>
#endif

struct device;
struct platform_device;
struct mt6761_btif_port;

/*
 * STP callbacks run in IRQ threads and may transmit. Consume or copy the
 * bytes before returning. Schedule recovery on a separate worker, never
 * open or close the port from a callback. Retain context until close.
 */
struct mt6761_btif_client {
	void *context;
	void (*receive)(void *context, const u8 *data, unsigned int bytes);
	void (*fault)(void *context, int error);
};

/*
 * WMT owns the consumer/supplier link to this fixed SoC device. Open only
 * after bringing CONSYS out of reset and holding its runtime power vote.
 * Drain TX before a normal close. A stop timeout requires a close retry
 * before powering CONSYS down, including after a failed open.
 */
struct mt6761_btif_port *mt6761_btif_port_get(struct platform_device *pdev);
int mt6761_btif_open(struct mt6761_btif_port *port, struct device *consys,
		     const struct mt6761_btif_client *client, bool use_dma);
int mt6761_btif_write_data(struct mt6761_btif_port *port, const u8 *data, unsigned int len);
bool mt6761_btif_port_idle(struct mt6761_btif_port *port);
int mt6761_btif_port_wake(struct mt6761_btif_port *port);
int mt6761_btif_close(struct mt6761_btif_port *port);

#endif
