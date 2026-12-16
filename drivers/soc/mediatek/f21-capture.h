/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAPTURE_H
#define F21_CAPTURE_H

#include <linux/videodev2.h>

struct device;
struct f21_capture;

/* Integration in even lines and analogue gain in register steps of 1/16. */
struct f21_settings {
	unsigned int lines;
	unsigned int gain;
};

int f21_capture_settings(struct f21_capture *cam, bool rear, struct f21_settings *settings);

/*
 * All callbacks may sleep and are serialized for this camera. start owns
 * sensor arbitration and rollback on failure. frame must finish in bounded
 * time, return bytes copied or negative errno, and set a monotonic EOF time
 * in ns. Copy only from a complete, CPU-synchronized DMA buffer. The logical
 * destination is vmalloc memory, never a CAMSV address. No callback may
 * retain the pointer. stop must drain DMA and release ownership synchronously.
 *
 * Each successful start has one stop. Callbacks may run on different tasks.
 * The frame timeout must also work during removal without a call to stop.
 * Never reenter VB2 or unregister from a callback. Keep ctx and the sensor,
 * DMA and power resources alive until f21_capture_unregister returns.
 */
struct f21_capture_ops {
	int (*start)(void *ctx);
	int (*frame)(void *ctx, void *dst, size_t capacity, u64 *timestamp);
	void (*stop)(void *ctx);
	/*
	 * Optional, before frame and only with a pending request. Perform
	 * one bounded step. Return positive to yield and recheck teardown,
	 * zero to deliver, or a negative error for normal failed shutdown.
	 */
	int (*prepare)(void *ctx);
};

/* Board metadata may be registered idle. Verify the live sensor before DMA. */
struct f21_capture *f21_capture_register(struct device *parent, const char *card,
					 bool rear, u32 format, struct v4l2_fract interval,
					 const struct f21_capture_ops *ops, void *ctx);
void f21_capture_unregister(struct f21_capture *cam);

#endif
