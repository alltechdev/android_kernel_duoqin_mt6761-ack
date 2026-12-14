/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2017 MediaTek Inc.
 * F21 Pro 4.19, 032680ae0e12609682d8338738559392d79cbb1b
 * drivers/misc/mediatek/{ccci_util/ccci_util_broadcast.c,eccci/inc/ccci_core.h}
 */
#ifndef MT6761_MD1_STATUS_H
#define MT6761_MD1_STATUS_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define MD1_EVENT_DEPTH 8

enum md1_event_type {
	MD1_EVENT_RESET = 1,
	MD1_EVENT_ASSERT,
	MD1_EVENT_STOP_REQUEST,
	MD1_EVENT_START_REQUEST,
	MD1_EVENT_FLIGHT_ENTER,
	MD1_EVENT_FLIGHT_LEAVE,
	MD1_EVENT_FLIGHT_ENTER_E,
	MD1_EVENT_FLIGHT_LEAVE_E,
	MD1_EVENT_HS1,
	MD1_EVENT_READY,
	MD1_EVENT_EXCEPTION,
	MD1_EVENT_STOP,
};

static inline int md1_request_event(unsigned int cmd)
{
	switch (cmd) {
	case _IO('C', 0):
		return MD1_EVENT_RESET;
	case _IO('C', 10):
		return MD1_EVENT_STOP_REQUEST;
	case _IO('C', 11):
		return MD1_EVENT_START_REQUEST;
	case _IO('C', 14):
		return MD1_EVENT_FLIGHT_ENTER;
	case _IO('C', 15):
		return MD1_EVENT_FLIGHT_LEAVE;
	case _IO('C', 123):
		return MD1_EVENT_FLIGHT_ENTER_E;
	case _IO('C', 124):
		return MD1_EVENT_FLIGHT_LEAVE_E;
	default:
		return 0;
	}
}

/* Stock timeval layout on AArch64 and AArch32, independent of kernel time_t. */
struct md1_event {
	s64 sec, usec;
	s32 md_id, type;
	char reason[32];
};

struct md1_compat_event {
	s32 sec, usec;
	s32 md_id, type;
	char reason[32];
};

/* Each open has its own FIFO. The broadcaster serializes all access. */
struct md1_events {
	struct md1_event entries[MD1_EVENT_DEPTH];
	unsigned int head, count;
};

static inline void md1_event_push(struct md1_events *q, const struct md1_event *ev)
{
	unsigned int tail = (q->head + q->count) % MD1_EVENT_DEPTH;

	q->entries[tail] = *ev;
	if (q->count == MD1_EVENT_DEPTH)
		q->head = (q->head + 1) % MD1_EVENT_DEPTH;
	else
		q->count++;
}

static inline bool md1_event_pop(struct md1_events *q, struct md1_event *ev)
{
	if (!q->count)
		return false;
	*ev = q->entries[q->head];
	q->head = (q->head + 1) % MD1_EVENT_DEPTH;
	q->count--;
	return true;
}

static inline void md1_event_compat(struct md1_compat_event *dst, const struct md1_event *ev)
{
	dst->sec = (s32)ev->sec;
	dst->usec = ev->usec;
	dst->md_id = ev->md_id;
	dst->type = ev->type;
	__builtin_memcpy(dst->reason, ev->reason, sizeof(dst->reason));
}

#endif
