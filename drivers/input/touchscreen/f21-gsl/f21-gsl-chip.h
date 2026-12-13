/* SPDX-License-Identifier: GPL-2.0-only */
/* GSL3680 controller sequencing on the Qin F21 Pro. Copyright 2026 alltechdev. */
#ifndef F21_GSL_CHIP_H
#define F21_GSL_CHIP_H

#include "f21-gsl-frame.h"

#define F21_GSL_RECORDS	4884
#define F21_GSL_FW_SIZE	(F21_GSL_RECORDS * 8)
#define F21_GSL_ID_SIZE	(512 * 4)

/* All operations run in process context under the device's I/O mutex. */
struct f21_gsl_chip {
	struct f21_gsl_io io;
	const u8 *firmware;
	void (*delay)(unsigned int ms);
	int (*reset)(void *ctx, bool high);
	int (*init_id)(void *ctx);
	u32 heartbeat;
	u32 page_read_errors;
	u8 bad_memory;
	u8 bad_status;
};

static inline int f21_gsl_validate_layout(const u8 *data, unsigned long size)
{
	unsigned int i;

	if (!data || size != F21_GSL_FW_SIZE)
		return -EINVAL;
	for (i = 0; i < F21_GSL_RECORDS; i++) {
		const u8 *p = data + 8 * i;
		unsigned int reg = i % 33 ? ((i % 33) - 1) * 4 : 0xf0;

		if (p[0] != reg || p[1] || p[2] || p[3])
			return -EINVAL;
	}
	return 0;
}

static inline int f21_gsl_write(struct f21_gsl_chip *chip, u8 reg, u8 len,
				const u8 *data, unsigned int wait)
{
	int ret = chip->io.write(chip->io.ctx, reg, len, data);

	if (ret)
		return ret < 0 ? ret : -EIO;
	if (wait)
		chip->delay(wait);
	return 0;
}

static inline int f21_gsl_read_word(struct f21_gsl_chip *chip, u8 reg, u32 *word)
{
	u8 data[4];
	int ret = chip->io.read(chip->io.ctx, reg, 4, data);

	if (ret != 4)
		return ret < 0 ? ret : -EIO;
	*word = data[0] | (data[1] << 8) | (data[2] << 16) | ((u32)data[3] << 24);
	return 0;
}

static inline int f21_gsl_cmd(struct f21_gsl_chip *chip, u8 reg, u8 value, u8 wait)
{
	return f21_gsl_write(chip, reg, 1, &value, wait);
}

static inline int f21_gsl_soft_reset(struct f21_gsl_chip *chip)
{
	const u8 clear[4] = { };
	int ret;

	ret = f21_gsl_cmd(chip, 0xe0, 0x88, 20);
	if (!ret)
		ret = f21_gsl_cmd(chip, 0xe4, 4, 10);
	if (!ret)
		ret = f21_gsl_write(chip, 0xbc, 4, clear, 10);
	return ret;
}

static inline int f21_gsl_start(struct f21_gsl_chip *chip)
{
	int ret = f21_gsl_cmd(chip, 0xe0, 0, 0);

	if (!ret)
		ret = chip->init_id(chip->io.ctx);
	if (!ret)
		chip->delay(10);
	return ret;
}

static inline int f21_gsl_load(struct f21_gsl_chip *chip)
{
	u8 page;
	unsigned int i;
	int ret;

	ret = chip->reset(chip->io.ctx, false);
	if (ret)
		return ret;
	chip->delay(100);
	ret = chip->reset(chip->io.ctx, true);
	if (ret)
		return ret;
	chip->delay(100);

	/* These reads are diagnostics. Stock continues even after both
	 * fail. The page write and the post-start signature are mandatory.
	 */
	ret = chip->io.read(chip->io.ctx, 0xf0, 1, &page);
	if (ret != 1)
		chip->page_read_errors++;
	chip->delay(2);
	ret = f21_gsl_cmd(chip, 0xf0, 0x12, 2);
	if (ret)
		return ret;
	ret = chip->io.read(chip->io.ctx, 0xf0, 1, &page);
	if (ret != 1)
		chip->page_read_errors++;

	ret = f21_gsl_cmd(chip, 0xe0, 0x88, 20);
	if (!ret)
		ret = f21_gsl_cmd(chip, 0x80, 3, 5);
	if (!ret)
		ret = f21_gsl_cmd(chip, 0xe4, 4, 5);
	if (!ret)
		ret = f21_gsl_cmd(chip, 0xe0, 0, 20);
	if (!ret)
		ret = f21_gsl_soft_reset(chip);
	if (ret)
		return ret;

	/* The pinned firmware layout was checked before powering the chip. */
	for (i = 0; i < F21_GSL_RECORDS; i++) {
		const u8 *record = chip->firmware + i * 8;

		ret = f21_gsl_write(chip, record[0], 4, record + 4, 0);
		if (ret)
			return ret;
	}
	ret = f21_gsl_start(chip);
	if (!ret)
		ret = f21_gsl_soft_reset(chip);
	if (!ret)
		ret = f21_gsl_start(chip);
	return ret;
}

static inline int f21_gsl_check_memory(struct f21_gsl_chip *chip)
{
	u32 word;
	int ret;

	chip->delay(30);
	ret = f21_gsl_read_word(chip, 0xb0, &word);
	if (ret)
		return ret;
	return word == 0x5a5a5a5a ? 0 : -EILSEQ;
}

/* Probe uses two full initializations and two memory checks. Resume starts
 * the resident code first. Recheck after any final fallback upload.
 */
static inline int f21_gsl_boot(struct f21_gsl_chip *chip, bool resume)
{
	unsigned int i;
	int ret;

	if (resume) {
		ret = chip->reset(chip->io.ctx, true);
		if (ret)
			return ret;
		chip->delay(20);
		ret = f21_gsl_soft_reset(chip);
		if (!ret)
			ret = f21_gsl_start(chip);
	} else {
		ret = f21_gsl_load(chip);
		if (!ret) {
			chip->delay(100);
			ret = f21_gsl_load(chip);
		}
	}
	if (ret)
		return ret;
	for (i = 0; i < (resume ? 1U : 2U); i++) {
		ret = f21_gsl_check_memory(chip);
		if (ret == -EILSEQ) {
			ret = f21_gsl_load(chip);
			if (!ret && (resume || i == 1))
				ret = f21_gsl_check_memory(chip);
		}
		if (ret)
			return ret;
	}
	return 0;
}

/* Return 1 for a necessary reload, 0 for healthy, negative on I/O error. */
static inline int f21_gsl_monitor(struct f21_gsl_chip *chip)
{
	u32 word;
	bool stalled;
	int ret;

	ret = f21_gsl_read_word(chip, 0xb0, &word);
	if (ret)
		return ret;
	if (word == 0x5a5a5a5a) {
		chip->bad_memory = 0;
	} else if (++chip->bad_memory >= 2) {
		chip->bad_memory = 0;
		return 1;
	}

	ret = f21_gsl_read_word(chip, 0xb4, &word);
	if (ret)
		return ret;
	stalled = chip->heartbeat == word;
	chip->heartbeat = word;
	if (stalled)
		return 1;

	ret = f21_gsl_read_word(chip, 0xbc, &word);
	if (ret)
		return ret;
	if (!word) {
		chip->bad_status = 0;
	} else if (++chip->bad_status >= 2) {
		chip->bad_status = 0;
		return 1;
	}
	return 0;
}

#endif
