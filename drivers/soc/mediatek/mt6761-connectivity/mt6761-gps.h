/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_GPS_H
#define MT6761_GPS_H

#include <linux/types.h>

struct device;
struct mt6761_gps;

/* The owner drains all receive callbacks before close returns. */
struct mt6761_gps_port {
	void *owner;
	int (*open)(void *owner, struct mt6761_gps *gps, u16 *hw, u16 *rom);
	int (*close)(void *owner);
	int (*send)(void *owner, const u8 *data, unsigned int len);
};

int mt6761_gps_register(struct device *dev, const struct mt6761_gps_port *port);
void mt6761_gps_receive(struct mt6761_gps *gps, const u8 *buf, unsigned int len);
void mt6761_gps_writable(struct mt6761_gps *gps);
void mt6761_gps_fault(struct mt6761_gps *gps, int error);

#endif
