/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_FRAME_H
#define F21_CAMERA_FRAME_H

/*
 * Large DMA canaries need an exact yes/no answer, not the first bad
 * address. Compare eight independent aligned words per branch. Keep
 * every load inside the range. The caller owns DMA ordering and lifetime.
 */
static __attribute__((__noinline__)) bool f21_canary_changed(const void *buffer, size_t bytes)
{
	const unsigned long pattern = ~0UL / 255 * 0xa5;
	const unsigned char *p = buffer;
	unsigned long words[8];

	while (bytes && (unsigned long)p % sizeof(*words)) {
		if (*p++ != 0xa5)
			return true;
		bytes--;
	}
	while (bytes >= sizeof(words)) {
		unsigned long diff;

		/* Keep the prefetch inside the remaining guard range. */
		if (bytes > 2048)
			__builtin_prefetch(p + 2048, 0, 0);

		__builtin_memcpy(words, __builtin_assume_aligned(p, sizeof(*words)),
				 sizeof(words));
		diff = (words[0] ^ pattern) | (words[1] ^ pattern) |
		       (words[2] ^ pattern) | (words[3] ^ pattern) |
		       (words[4] ^ pattern) | (words[5] ^ pattern) |
		       (words[6] ^ pattern) | (words[7] ^ pattern);
		/* Keep the compiler from introducing one early exit per word. */
#ifdef OPTIMIZER_HIDE_VAR
		OPTIMIZER_HIDE_VAR(diff);
#endif
		if (diff)
			return true;
		p += sizeof(words);
		bytes -= sizeof(words);
	}
	while (bytes) {
		if (*p++ != 0xa5)
			return true;
		bytes--;
	}
	return false;
}

struct f21_frame_scan {
	unsigned int rows_changed;
	unsigned int first_row;
	unsigned int end_row;
	unsigned int runs;
	unsigned int odd_rows;
	unsigned int first_groups;
	unsigned int last_groups;
	unsigned int padding_rows;
	bool prefix_changed;
	bool tail_changed;
};

/*
 * Scan only after DMA has quiesced and the CPU owns the mapping. Never
 * expose pixel values. Changed bytes alone cannot establish a valid image.
 * A RAW10 group contains four samples in five bytes.
 */
static inline int f21_frame_scan(const unsigned char *buffer, size_t size,
				 size_t guard, bool rear, struct f21_frame_scan *scan)
{
	const unsigned int rows = rear ? 1944 : 1200;
	const unsigned int bytes = (rear ? 2592 : 1600) * 10 / 8;
	const unsigned int stride = (bytes + 63) & ~63U;
	const size_t span = rows * stride;
	const unsigned char *line;
	unsigned int row;

	if (!buffer || !scan || !guard || size < span || guard > (size - span) / 2)
		return -EINVAL;

	*scan = (struct f21_frame_scan){};
	scan->prefix_changed = f21_canary_changed(buffer, guard);
	line = buffer + guard;
	for (row = 0; row < rows; row++, line += stride) {
		if (memchr_inv(line, 0xa5, bytes)) {
			if (!scan->rows_changed)
				scan->first_row = row;
			if (!scan->rows_changed || scan->end_row != row)
				scan->runs++;
			scan->end_row = row + 1;
			scan->odd_rows += row & 1;
			scan->rows_changed++;
		}
		if (memchr_inv(line, 0xa5, 5))
			scan->first_groups++;
		if (memchr_inv(line + bytes - 5, 0xa5, 5))
			scan->last_groups++;
		if (memchr_inv(line + bytes, 0xa5, stride - bytes))
			scan->padding_rows++;
	}
	scan->tail_changed = f21_canary_changed(line, size - guard - span);
	if (scan->prefix_changed || scan->tail_changed || scan->padding_rows)
		return -EOVERFLOW;
	if (scan->rows_changed != rows || scan->first_groups != rows ||
	    scan->last_groups != rows)
		return -ENODATA;
	return 0;
}

#define F21_FRONT_STRIDE 2048U
#define F21_FRONT_ROWS 1200U
#define F21_FRONT_SPAN (F21_FRONT_STRIDE * F21_FRONT_ROWS)

#define F21_REAR_STRIDE 3264U
#define F21_REAR_ROWS 1944U
#define F21_REAR_SPAN (F21_REAR_STRIDE * F21_REAR_ROWS)

static inline unsigned int f21_frame_span(bool rear)
{
	return rear ? F21_REAR_SPAN : F21_FRONT_SPAN;
}

struct f21_pattern_stats {
	unsigned int changed;
	unsigned int repeated;
	unsigned int stripes;
	unsigned int missing;
	unsigned int le10;
	unsigned int be10;
	unsigned int csi10;
};

/*
 * Look for horizontal Bayer pairs ABAB in a five-byte group. Exclude
 * constant groups which cannot distinguish the packing conventions.
 */
static inline bool f21_pattern_pair(unsigned int a, unsigned int b)
{
	return a == b && (a & 1023) != (a >> 10);
}

/*
 * Compare only complete, guarded frames after power-off. Count
 * evidence for vertical bars and each candidate packing. Never log raw
 * samples or assume the test generator actually produced eight bars.
 */
static inline void f21_pattern_measure(const unsigned char *before, const unsigned char *after,
				       bool rear, struct f21_pattern_stats *s)
{
	const unsigned int stride = rear ? F21_REAR_STRIDE : F21_FRONT_STRIDE;
	const unsigned int rows = rear ? F21_REAR_ROWS : F21_FRONT_ROWS;
	const unsigned int groups = rear ? 648 : 400;
	unsigned int y, x;

	*s = (struct f21_pattern_stats){};
	for (y = 0; y < rows; y++) {
		const unsigned char *line = after + y * stride;
		bool striped = true, varied = false;

		s->changed += !!memcmp(line, before + y * stride, groups * 5);
		if (y >= 2)
			s->repeated += !memcmp(line, line - 2 * stride, groups * 5);
		for (x = 0; x < groups; x++) {
			const unsigned char *p = line + 5 * x;

			if (x && memcmp(p, p - 5, 5)) {
				varied = true;
				if (x % (groups / 8))
					striped = false;
			}
			s->missing += !memchr_inv(p, 0xa5, 5);
			s->le10 += f21_pattern_pair(p[0] | p[1] << 8 | (p[2] & 15) << 16,
						    p[2] >> 4 | p[3] << 4 | p[4] << 12);
			s->be10 += f21_pattern_pair(p[4] | p[3] << 8 | (p[2] & 15) << 16,
						    p[2] >> 4 | p[1] << 4 | p[0] << 12);
			s->csi10 += p[0] == p[2] && p[1] == p[3] && (p[4] & 15) == (p[4] >> 4) &&
				    (p[0] != p[1] || (p[4] & 3) != ((p[4] >> 2) & 3));
		}
		s->stripes += striped && varied;
	}
}

#endif
