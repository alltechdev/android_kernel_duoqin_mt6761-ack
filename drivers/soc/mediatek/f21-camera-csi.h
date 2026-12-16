/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_CSI_H
#define F21_CAMERA_CSI_H

#ifdef __KERNEL__
#include <linux/array_size.h>
#endif
#include <linux/errno.h>
#include "f21-camera-trim.h"

/* Offsets from the shared analog base or the SENINF base. */
struct f21_csi_io {
	void *ctx;
	int (*update)(void *ctx, bool analog, u32 offset, u32 mask, u32 value);
	int (*read)(void *ctx, u32 offset, u32 *value);
	void (*wait)(unsigned int us);
};

struct f21_phy_program {
	const struct f21_csi_io *io;
	int error;
};

static inline void f21_phy_set(struct f21_phy_program *p, u32 addr, u32 mask, u32 bits)
{
	if (!p->error)
		p->error = p->io->update(p->io->ctx, true, addr, mask, bits);
}

static inline int f21_phy_start(const struct f21_csi_io *io, bool rear,
				const u32 words[4])
{
	struct f21_phy_program p = { .io = io };
	u32 base = rear ? 0x4000 : 0;
	static const u8 offsets[2][3] = { { 0x18, 0x1c, 0x20 }, { 0x18, 0x18, 0x1c } };
	static const u8 shifts[2][3] = { { 0, 16, 16 }, { 0, 16, 0 } };
	u32 trim[2][2] = {};
	u32 offset, shift, value;
	unsigned int i, j;

	for (i = 0; i < 2; i++) {
		offset = base + 0x1000 * i;
		f21_phy_set(&p, offset, 0x20, 0);
		f21_phy_set(&p, offset, 0x40, 0x40);
		f21_phy_set(&p, offset, 0x100, 0);
		f21_phy_set(&p, offset, 0x200, 0x200);
		f21_phy_set(&p, offset, 0x800, i ? 0 : 0x800);
		f21_phy_set(&p, offset, 0x1000, 0x1000);
	}
	for (i = 0; i < 2; i++) {
		offset = base + 0x1000 * i + 0xa8;
		f21_phy_set(&p, offset, 1, 1);
		f21_phy_set(&p, offset, i && rear ? 1 : 2, i && rear ? 1 : 2);
		f21_phy_set(&p, offset, i && rear ? 1 : 4, i && rear ? 1 : 4);
	}
	for (i = 0; i < 2; i++) {
		offset = base + 0x1000 * i;
		for (j = 0; j < 3; j++) {
			shift = shifts[rear][j];
			f21_phy_set(&p, offset + offsets[rear][j], 0x30 << shift, 0x10 << shift);
			f21_phy_set(&p, offset + offsets[rear][j], 0xc0 << shift, 0x40 << shift);
		}
	}
	f21_phy_set(&p, 0x40, ~0U, 0x90);
	for (i = 0; i < 2; i++)
		f21_phy_set(&p, base + i * 0x1000 + 0x24, 0xff000000, 0x40000000);
	for (i = 0; i < 2; i++)
		f21_phy_set(&p, base + i * 0x1000 + 0x80, 0x30000, 0);

	if (f21_camera_trim(rear ? 2 : 0, words, trim)) {
		for (i = 0; i < 2; i++) {
			offset = base + 0x1000 * i;
			for (j = 0; j < 6; j++) {
				shift = (j % 4) * 8;
				value = trim[i][j / 4] & (0x1fU << shift);
				f21_phy_set(&p, offset + 8 + j / 4 * 4, 0x1fU << shift, value);
			}
		}
	}
	for (i = 0; i < 2; i++)
		f21_phy_set(&p, base + i * 0x1000, 8, 8);
	if (p.error)
		return p.error;
	io->wait(30);
	for (i = 0; i < 2; i++)
		f21_phy_set(&p, base + i * 0x1000, 4, 4);
	if (p.error)
		return p.error;
	io->wait(1);
	for (i = 0; i < 2; i++) {
		offset = base + 0x1000 * i;
		for (j = 0; j < 3; j++) {
			value = 1U << shifts[rear][j];
			f21_phy_set(&p, offset + offsets[rear][j], value, value);
		}
	}
	if (p.error)
		return p.error;
	io->wait(1);
	return p.error;
}

/* Require both status masks. Stock continues even on timeout. */
static inline int f21_phy_poll(const struct f21_csi_io *io, bool rear)
{
	u32 base = rear ? 0x4000 : 0;
	unsigned int i, attempt;
	u32 status;
	int ret;

	for (i = 0; i < 2; i++) {
		for (attempt = 0; ; attempt++) {
			ret = io->read(io->ctx, base + i * 0x1000 + 0x48, &status);
			if (ret)
				return ret;
			if (status == ~0U)
				return -EIO;
			if (status & (rear ? 0x38 : 0x39))
				break;
			if (attempt == 100)
				return -ETIMEDOUT;
			io->wait(30);
		}
	}
	return 0;
}

/* Attempt all four shutdown writes, preserving the first failure. */
static inline int f21_phy_stop(const struct f21_csi_io *io, bool rear)
{
	u32 base = rear ? 0x4000 : 0;
	unsigned int i;
	int err = 0;
	int ret;

	for (i = 0; i < 4; i++) {
		ret = io->update(io->ctx, true, base + i / 2 * 0x1000,
				 i % 2 ? 4 : 8, 0);
		if (ret && !err)
			err = ret;
	}
	return err;
}

/* Private bring-up only. Caller owns both PHY banks and the common bias. */
struct f21_phy_saved {
	u32 addr;
	u32 value;
	u32 mask;
};

struct f21_phy_session {
	struct f21_phy_saved saved[19];
	const struct f21_csi_io *bus;
	unsigned int used;
};

static inline int f21_phy_save_update(void *ctx, bool analog, u32 addr, u32 mask, u32 bits)
{
	struct f21_phy_session *session = ctx;
	const struct f21_csi_io *bus = session->bus;
	struct f21_phy_saved *slot;
	unsigned int i;
	int ret;

	if (!analog)
		return -EINVAL;
	for (i = 0; i < session->used; i++)
		if (session->saved[i].addr == addr)
			break;
	if (i >= ARRAY_SIZE(session->saved))
		return -ENOSPC;
	slot = &session->saved[i];
	if (i == session->used) {
		ret = bus->read(bus->ctx, addr, &slot->value);
		if (ret)
			return ret;
		slot->addr = addr;
		slot->mask = 0;
		session->used++;
	}
	slot->mask |= mask;
	return bus->update(bus->ctx, true, addr, mask, bits);
}

static inline int f21_phy_restore(struct f21_phy_session *session)
{
	const struct f21_csi_io *bus = session->bus;
	struct f21_phy_saved *slot;
	unsigned int i;
	int err = 0;
	u32 value;
	int ret;

	for (i = session->used; i; i--) {
		slot = &session->saved[i - 1];
		ret = bus->update(bus->ctx, true, slot->addr, slot->mask,
				  slot->value & slot->mask);
		if (!ret)
			ret = bus->read(bus->ctx, slot->addr, &value);
		if (!ret && ((value ^ slot->value) & slot->mask))
			ret = -EIO;
		if (ret && !err)
			err = ret;
	}
	if (!err)
		session->used = 0;
	return err;
}

#endif
