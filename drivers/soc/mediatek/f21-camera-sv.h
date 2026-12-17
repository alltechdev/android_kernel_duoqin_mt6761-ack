/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_SV_H
#define F21_CAMERA_SV_H

/* First CAMSV timing generator. The GIC line stays masked. */
struct f21_sv {
	void __iomem *regs;
	void __iomem *route;
	u32 saved[6];
	u32 selector;
	unsigned int attempted;
	bool touched;
	bool power_on_pattern;
	bool set_packing;
	bool capture_raw10;
	bool warm;
	bool rear;
	bool packing_attempted;
	bool early_module;
	bool module_attempted;
	bool vf_attempted;
	bool imgo_attempted;
	bool pair;
	bool clock_attempted;
	u32 clock_saved;
	u32 drain_tg;
	u32 stream_tg;
	u32 packing;
};

static const struct {
	u32 reg;
	u32 mask;
} f21_sv_fields[] = {
	{ 0x418, 0x7fff7fff },
	{ 0x41c, 0x1fff1fff },
	{ 0x004, 0x0f030007 },
	{ 0x420, 0x13 },
	{ 0x414, 0x1002 },
	{ 0x410, 0x7 },
};

static inline int f21_sv_update(void __iomem *addr, u32 mask, u32 bits)
{
	u32 old = readl(addr), val, check;

	if (old == U32_MAX)
		return -EIO;
	val = (old & ~mask) | (bits & mask);

	writel(val, addr);
	check = readl(addr);
	return check == U32_MAX || ((check ^ val) & mask) ? -EIO : 0;
}

static inline int f21_sv_idle(struct f21_sv *sv)
{
	/* F21 power-on readback. IMGO (bit 4), IRQ and VF stay disabled. */
	if (readl(sv->regs) != (sv->power_on_pattern ? 0x40000000 : 0) ||
	    (sv->power_on_pattern && readl(sv->regs + 0x10) != 2) ||
	    readl(sv->regs + 8) ||
	    (readl(sv->regs + 0x414) & 1))
		return -EBUSY;
	return 0;
}

/* F21 libcam.iopipe CLK_EN and libimageio_plat_drv ISP_TOP_CTRL::_config. */
#define F21_SV_CLK_EN 0x020
#define F21_SV_CLK_STOCK 0x8005U
#define F21_SV_PAK 0x03c
/* F21 CamIOPipe::sendCommand MODULE_EN: DB, IMGO, PAK and TG. */
#define F21_SV_PACKED_IMGO 0x40000015U
/* Stock F21 CamIOPipe::sendCommand enables VS1, SOF1 and PASS1_DONE. */
#define F21_SV_FRAME_EVENTS 0x481U

static inline bool f21_sv_clock_idle(struct f21_sv *sv)
{
	return sv->power_on_pattern && !sv->touched && !f21_sv_idle(sv) &&
	       !readl(sv->regs + 0x410) && !readl(sv->regs + 0x414);
}

/*
 * MT6761 CAMSV IMGO_S. Match the stock DMAO_B RAW10 size encoding.
 * Program and disconnect only at idle. IMGO and IRQ stay off.
 */
static inline bool f21_sv_target_idle(struct f21_sv *sv)
{
	return sv->clock_attempted && f21_sv_clock_idle(sv) &&
	       readl(sv->regs + 0x44c) == 0x102 && readl(sv->regs + 0x1c) == 0x01100000 &&
	       readl(sv->regs + F21_SV_CLK_EN) == F21_SV_CLK_STOCK &&
	       !readl(sv->regs + F21_SV_PAK);
}

static const u32 f21_sv_offsets[] = { 0x210, 0x214, 0x218, 0x208 };

struct f21_sv_dest {
	u32 saved[4], values[4];
	u32 drain_fbc;
	unsigned int attempted;
	bool streaming;
	bool released;
};

static inline bool f21_sv_matches(void __iomem *regs, const struct f21_sv_dest *dst)
{
	u32 fbc = readl(regs + 0x1c);
	unsigned int i;

	/*
	 * MT6761 camera_isp.h, union CQ_RTBC_FBC. WCNT advances in
	 * bits 27:24 on a completed write. All control, drop and read
	 * fields must stay unchanged. Pin WCNT at the first drain sample.
	 */
	if (dst->streaming && !dst->drain_fbc)
		fbc = (fbc & ~0x0f000000U) | 0x01000000U;
	if (dst->released || dst->attempted != ARRAY_SIZE(f21_sv_offsets) ||
	    fbc != (dst->drain_fbc ? dst->drain_fbc : 0x01100000))
		return false;
	for (i = 0; i < ARRAY_SIZE(f21_sv_offsets); i++)
		if (readl(regs + f21_sv_offsets[i]) != dst->values[i])
			return false;
	return true;
}

static inline int f21_sv_program(struct f21_sv *sv, struct f21_sv_dest *dst,
				 u32 addr, u32 capacity, bool rear)
{
	const u32 width = rear ? 2592 : 1600;
	const u32 rows = rear ? 1944 : 1200;
	const u32 bytes = width * 10 / 8;
	const u32 stride = (bytes + 63) & ~63U;
	unsigned int i;
	int ret = 0;

	if (dst->attempted)
		return -EBUSY;
	dst->values[0] = bytes - 1;
	dst->values[1] = rows - 1;
	dst->values[2] = stride;
	dst->values[3] = addr;
	dst->released = true;
	if (!addr || (addr & 63) || capacity < rows * stride ||
	    addr > U32_MAX - (capacity - 1))
		return -EINVAL;
	if (!f21_sv_target_idle(sv))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(f21_sv_offsets); i++) {
		dst->saved[i] = readl(sv->regs + f21_sv_offsets[i]);
		if (dst->saved[i] == U32_MAX)
			return -EIO;
	}
	if (dst->saved[0] || dst->saved[1] || dst->saved[2] || dst->saved[3])
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(f21_sv_offsets); i++) {
		if (!f21_sv_target_idle(sv) ||
		    readl(sv->regs + f21_sv_offsets[i]) != dst->saved[i]) {
			ret = -EBUSY;
			break;
		}
		if (i == 3) {
			unsigned int j;

			for (j = 0; j < 3; j++)
				if (readl(sv->regs + f21_sv_offsets[j]) != dst->values[j]) {
					ret = -EIO;
					break;
				}
			if (ret)
				break;
			dst->released = false;
		}
		dst->attempted++;
		writel(dst->values[i], sv->regs + f21_sv_offsets[i]);
		if (readl(sv->regs + f21_sv_offsets[i]) != dst->values[i]) {
			ret = -EIO;
			break;
		}
	}
	return ret;
}

static inline int f21_sv_disconnect(struct f21_sv *sv, struct f21_sv_dest *dst)
{
	unsigned int i;
	int ret = 0;

	/* Disconnect the destination before restoring any geometry. */
	while (dst->attempted) {
		i = dst->attempted - 1;
		if (!f21_sv_target_idle(sv))
			return -EBUSY;
		writel(dst->saved[i], sv->regs + f21_sv_offsets[i]);
		if (readl(sv->regs + f21_sv_offsets[i]) != dst->saved[i]) {
			if (!f21_sv_target_idle(sv))
				return -EBUSY;
			ret = -EIO;
			writel(dst->saved[i], sv->regs + f21_sv_offsets[i]);
			if (readl(sv->regs + f21_sv_offsets[i]) != dst->saved[i])
				return -EIO;
		}
		dst->attempted--;
	}
	for (i = 0; i < ARRAY_SIZE(f21_sv_offsets); i++)
		if (readl(sv->regs + f21_sv_offsets[i]) != dst->saved[i])
			return -EIO;
	if (!f21_sv_target_idle(sv) || readl(sv->regs + 0x208))
		return -EIO;
	dst->released = true;
	return ret;
}

static inline int f21_sv_target(struct f21_sv *sv, u32 addr, u32 capacity,
				bool rear, bool *released)
{
	struct f21_sv_dest dst = {};
	int ret = f21_sv_program(sv, &dst, addr, capacity, rear);

	if (!ret) {
		fsleep(50000);
		if (!f21_sv_matches(sv->regs, &dst))
			ret = -EIO;
	}
	if (dst.attempted) {
		int err = f21_sv_disconnect(sv, &dst);

		if (err)
			ret = err;
	}
	*released = dst.released;
	return ret;
}

static inline int f21_sv_clock_start(struct f21_sv *sv)
{
	if (sv->clock_attempted || !f21_sv_clock_idle(sv) ||
	    readl(sv->regs + 0x44c) != 0x102)
		return -EBUSY;
	sv->clock_saved = readl(sv->regs + F21_SV_CLK_EN);
	sv->packing = readl(sv->regs + F21_SV_PAK);
	/* Never remove a clock bit supplied by the power domain. */
	if ((sv->clock_saved & ~F21_SV_CLK_STOCK) || sv->packing == U32_MAX)
		return -EBUSY;
	sv->clock_attempted = true;
	if (sv->clock_saved != F21_SV_CLK_STOCK)
		writel(F21_SV_CLK_STOCK, sv->regs + F21_SV_CLK_EN);
	if (readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
	    readl(sv->regs + F21_SV_PAK) != sv->packing || !f21_sv_clock_idle(sv))
		return -EIO;
	return 0;
}

/*
 * MT6761 camera_isp.c CAMSV SW_CTL. Bit 1 is already high at power-on,
 * so its level alone cannot demonstrate a reset. Compare the full timing
 * setup and require a stable return to idle before releasing any clock.
 */
static inline int f21_sv_reset_pulse(void __iomem *ctl, u32 *ack)
{
	unsigned int i;
	int ret = -ETIMEDOUT;

	writel(1, ctl);
	for (i = 0; i < 5; i++) {
		*ack = readl(ctl);
		if (*ack & ~3U) {
			ret = -EIO;
			break;
		}
		if (*ack & 2) {
			writel(4, ctl);
			ret = 0;
			break;
		}
		udelay(100);
	}
	writel(0, ctl);
	return ret;
}

/* Only shorten repeat samples of an already idle timing generator.
 * A cold session still qualifies both slots with the full dwell time.
 * Keep a full frame before sampling VF drain and sensor standby.
 */
static inline void f21_sv_idle_dwell(const struct f21_sv *sv)
{
	/* Bound timer slack on repeats without reducing the idle dwell. */
	if (sv->warm)
		usleep_range(5000, 5050);
	else
		fsleep(50000);
}

static inline int f21_sv_reset_checked(struct f21_sv *sv, u32 expected, u32 *ack)
{
	void __iomem *ctl = sv->regs + 0x10;
	u32 before[ARRAY_SIZE(f21_sv_fields)], route;
	unsigned int i;
	int ret;

	*ack = 0;
	if ((expected != 0x102 && expected != 0x202) || !sv->clock_attempted ||
	    !f21_sv_clock_idle(sv) || readl(sv->regs + 0x44c) != expected ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
	    readl(sv->regs + F21_SV_PAK) != sv->packing)
		return -EBUSY;
	route = readl(sv->route);
	if (route == U32_MAX)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(f21_sv_fields); i++) {
		before[i] = readl(sv->regs + f21_sv_fields[i].reg);
		if (before[i] == U32_MAX)
			return -EIO;
	}
	f21_sv_idle_dwell(sv);
	if (!f21_sv_clock_idle(sv) || readl(sv->regs + 0x44c) != expected ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK)
		return -EBUSY;

	ret = f21_sv_reset_pulse(ctl, ack);
	if (!f21_sv_clock_idle(sv) || readl(sv->regs + 0x44c) != 0x102 ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
	    readl(sv->regs + F21_SV_PAK) != sv->packing ||
	    readl(sv->route) != route)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(f21_sv_fields); i++)
		if (readl(sv->regs + f21_sv_fields[i].reg) != before[i])
			return -EIO;
	return ret;
}

static inline int f21_sv_clock_stop(struct f21_sv *sv)
{
	u32 current_clk, state;

	if (!sv->clock_attempted)
		return 0;
	if (!f21_sv_clock_idle(sv))
		return -EBUSY;
	/* Frame count in bits 23:16 may persist after stream-off. */
	state = readl(sv->regs + 0x44c);
	if ((state & ~0xff0000U) != 0x102)
		return -EBUSY;
	f21_sv_idle_dwell(sv);
	if (readl(sv->regs + 0x44c) != state || !f21_sv_clock_idle(sv))
		return -EBUSY;
	current_clk = readl(sv->regs + F21_SV_CLK_EN);
	if (current_clk != sv->clock_saved) {
		if (current_clk != F21_SV_CLK_STOCK)
			return -EIO;
		writel(sv->clock_saved, sv->regs + F21_SV_CLK_EN);
	}
	if (readl(sv->regs + F21_SV_CLK_EN) != sv->clock_saved ||
	    readl(sv->regs + F21_SV_PAK) != sv->packing || !f21_sv_clock_idle(sv))
		return -EIO;
	sv->clock_attempted = false;
	return 0;
}

/* Stock ISP_TOP_CTRL::_config orders VF, MODULE and FMT in that order. */
static inline unsigned int f21_sv_field_index(struct f21_sv *sv, unsigned int step)
{
	static const unsigned int order[] = { 0, 1, 4, 2, 3, 5 };

	return sv->early_module ? order[step] : step;
}

static inline bool f21_sv_output_off(void __iomem *regs, bool vf);
static inline bool f21_sv_mode_matches(struct f21_sv *sv);

static inline int f21_sv_select_early(struct f21_sv *sv)
{
	if (!sv->power_on_pattern || !sv->clock_attempted || !sv->touched ||
	    sv->module_attempted || sv->attempted != 3 || f21_sv_idle(sv) ||
	    readl(sv->regs + 0x44c) != 0x102 || readl(sv->regs + 0x410) ||
	    readl(sv->regs + 0x414) != 0x1000 || readl(sv->regs + 4) != sv->saved[2] ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
	    readl(sv->regs + F21_SV_PAK) != sv->packing)
		return -EBUSY;
	sv->module_attempted = true;
	writel(0x40000001, sv->regs);
	return f21_sv_output_off(sv->regs, false) ? 0 : -EIO;
}

/*
 * The stock F21 CamSVBufMgr selects format 2 for CSI datatype 0x2b.
 * Test that field in single-pixel capture. Output-off controls
 * retain the ISP_TOP_CTRL configuration default of 3.
 */
static inline u32 f21_sv_pak_value(bool raw10)
{
	return raw10 ? 2 : 3;
}

static inline int f21_sv_pack(struct f21_sv *sv)
{
	u32 pak = f21_sv_pak_value(sv->capture_raw10);

	if (!sv->early_module || !sv->module_attempted || sv->packing_attempted ||
	    !sv->clock_attempted || sv->packing || !f21_sv_output_off(sv->regs, false) ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
	    readl(sv->regs + F21_SV_PAK) || readl(sv->regs + 0x410) ||
	    readl(sv->regs + 0x44c) != 0x102)
		return -EBUSY;
	sv->packing_attempted = true;
	writel(pak, sv->regs + F21_SV_PAK);
	if (readl(sv->regs + F21_SV_PAK) != pak || !f21_sv_output_off(sv->regs, false))
		return -EIO;
	return 0;
}

static inline int f21_sv_begin(struct f21_sv *sv, bool rear, bool pair)
{
	const u32 values[] = {
		(rear ? 2592U : 1600U) << 16,
		(rear ? 1944U : 1200U) << 16,
		pair ? 0x03000000 : 0x01000000,
		0x10, 0x1000, pair ? 7 : 5,
	};
	unsigned int i;
	int ret;

	if (sv->capture_raw10 && (pair || !sv->set_packing))
		return -EINVAL;
	if (sv->set_packing && (!sv->early_module || sv->packing_attempted || sv->packing))
		return -EBUSY;
	if (sv->power_on_pattern && (readl(sv->regs + 0x44c) != 0x102 ||
				     readl(sv->regs + 0x410) || readl(sv->regs + 0x414)))
		return -EBUSY;
	if (sv->touched || f21_sv_idle(sv) || (readl(sv->regs + 0x410) & 1))
		return -EBUSY;
	sv->selector = readl(sv->route);
	if (sv->selector == U32_MAX)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(f21_sv_fields); i++) {
		sv->saved[i] = readl(sv->regs + f21_sv_fields[i].reg);
		if (sv->saved[i] == U32_MAX)
			return -EIO;
	}
	/* Slot 2 consumes mux 0. Commit sensor mode last. */
	sv->rear = rear;
	sv->pair = pair;
	sv->touched = true;
	ret = f21_sv_update(sv->route, 0xf00, 0);
	for (i = 0; !ret && i < ARRAY_SIZE(f21_sv_fields); i++) {
		unsigned int index = f21_sv_field_index(sv, i);

		if (sv->early_module && i == 3) {
			ret = f21_sv_select_early(sv);
			if (!ret && sv->set_packing)
				ret = f21_sv_pack(sv);
			if (ret)
				return ret;
		}
		sv->attempted = i + 1;
		ret = f21_sv_update(sv->regs + f21_sv_fields[index].reg,
				    f21_sv_fields[index].mask, values[index]);
	}
	if (!ret && sv->early_module)
		return f21_sv_output_off(sv->regs, false) && f21_sv_mode_matches(sv) ? 0 : -EIO;
	return ret ?: f21_sv_idle(sv);
}

static inline bool f21_sv_mode_matches(struct f21_sv *sv)
{
	u32 fmt = readl(sv->regs + 4);
	u32 pak = f21_sv_pak_value(sv->capture_raw10);

	return (!sv->set_packing || (sv->packing_attempted &&
				    readl(sv->regs + F21_SV_PAK) == pak)) &&
	       (fmt & 0x0f030007) == (sv->pair ? 0x03000000 : 0x01000000) &&
	       readl(sv->regs + 0x410) == (sv->pair ? 7 : 5);
}

/* Compare the stock CAMSV configuration selector with output still off. */
static inline int f21_sv_select(struct f21_sv *sv)
{
	if (!sv->power_on_pattern || !sv->touched || sv->module_attempted ||
	    sv->attempted != ARRAY_SIZE(f21_sv_fields) || f21_sv_idle(sv) ||
	    !f21_sv_mode_matches(sv))
		return -EBUSY;
	sv->module_attempted = true;
	writel(0x40000001, sv->regs);
	if (readl(sv->regs) != 0x40000001 || readl(sv->regs + 8) ||
	    readl(sv->regs + 0x10) != 2 || (readl(sv->regs + 0x414) & 1))
		return -EIO;
	return 0;
}

/* The stock ISP_TOP_CTRL enable path sets VF separately from IMGO. */
static inline bool f21_sv_output_off(void __iomem *regs, bool vf)
{
	return readl(regs) == 0x40000001 && !readl(regs + 8) &&
	       readl(regs + 0x10) == 2 && readl(regs + 0x414) == (0x1000U | vf);
}

/*
 * Stock MT6761 ISP_TOP_CTRL::_enable reports MODULE_EN bit 4 as IMGO.
 * This is an explicit experiment. No IRQ, FBC or secondary address writes.
 * The caller owns the mapping until reboot, even on failed enable.
 */
static inline bool f21_sv_imgo_active(struct f21_sv *sv, const struct f21_sv_dest *dst,
				      bool vf)
{
	return sv->imgo_attempted && f21_sv_matches(sv->regs, dst) &&
	       readl(sv->regs) == F21_SV_PACKED_IMGO && !readl(sv->regs + 8) &&
	       readl(sv->regs + 0x10) == 2 && !readl(sv->regs + 0x20c) &&
	       readl(sv->regs + F21_SV_CLK_EN) == F21_SV_CLK_STOCK &&
	       readl(sv->regs + 0x414) == (0x1000U | vf) && f21_sv_mode_matches(sv);
}

static inline int f21_sv_imgo_start(struct f21_sv *sv, const struct f21_sv_dest *dst)
{
	if (!sv->power_on_pattern || !sv->clock_attempted || !sv->touched ||
	    !sv->module_attempted || !sv->early_module || !sv->set_packing ||
	    sv->vf_attempted || sv->imgo_attempted || sv->pair ||
	    dst->values[0] != (sv->rear ? 3239 : 1999) ||
	    dst->values[1] != (sv->rear ? 1943 : 1199) ||
	    dst->values[2] != (sv->rear ? 3264 : 2048) ||
	    readl(sv->regs + 0x418) != (sv->rear ? 2592U : 1600U) << 16 ||
	    readl(sv->regs + 0x41c) != (sv->rear ? 1944U : 1200U) << 16 ||
	    readl(sv->route) != (sv->selector & ~0xf00U) ||
	    sv->attempted != ARRAY_SIZE(f21_sv_fields) ||
	    !f21_sv_output_off(sv->regs, false) || !f21_sv_mode_matches(sv) ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
	    !f21_sv_matches(sv->regs, dst) || readl(sv->regs + 0x20c))
		return -EBUSY;
	sv->imgo_attempted = true;
	writel(F21_SV_PACKED_IMGO, sv->regs);
	if (!f21_sv_imgo_active(sv, dst, false))
		return -EIO;
	sv->vf_attempted = true;
	writel(0x1001, sv->regs + 0x414);
	return f21_sv_imgo_active(sv, dst, true) ? 0 : -EIO;
}

/* Permit stopping a partially started output even if an active check failed. */
static inline int f21_sv_imgo_vf_off(struct f21_sv *sv)
{
	u32 vf;

	if (!sv->imgo_attempted)
		return -EINVAL;
	vf = readl(sv->regs + 0x414);
	if (vf == 0x1001)
		writel(0x1000, sv->regs + 0x414);
	if (readl(sv->regs + 0x414) != 0x1000)
		return -EIO;
	sv->vf_attempted = false;
	return 0;
}

static inline int f21_sv_imgo_disable(struct f21_sv *sv)
{
	if (!sv->imgo_attempted || sv->vf_attempted ||
	    readl(sv->regs + 0x414) != 0x1000)
		return -EBUSY;
	if (readl(sv->regs) == F21_SV_PACKED_IMGO)
		writel(0x40000001, sv->regs);
	return readl(sv->regs) == 0x40000001 ? 0 : -EIO;
}

static inline int f21_sv_imgo_stop(struct f21_sv *sv)
{
	int ret = f21_sv_imgo_disable(sv);

	if (ret)
		return ret;
	if (!f21_sv_output_off(sv->regs, false))
		return -EIO;
	sv->imgo_attempted = false;
	return 0;
}

/*
 * Single-pixel RAW10. IMGO streaming on the F21 clears SW_CTL bit 1.
 * Keep imgo_attempted set until the stock reset pulse restores bit 1.
 * An intermediate state never authorizes disconnect or clock stop.
 */
#define F21_SV_CAPTURE_RESET 2
enum f21_sv_phase {
	F21_SV_STREAM, F21_SV_DRAIN, F21_SV_DISABLED, F21_SV_STOPPED, F21_SV_RESET,
};

/*
 * MT6761 ISP_Irq_CAMSV reads TG_INTER_ST[23:16] at SOF and DONE.
 * Allow a final frame before the first VF-off drain sample. From then
 * until reset even a counter-only change must block teardown.
 */
static inline bool f21_sv_capture_tg(struct f21_sv *sv, enum f21_sv_phase phase)
{
	u32 tg = readl(sv->regs + 0x44c);

	switch (phase) {
	case F21_SV_STREAM:
		sv->stream_tg = tg;
		return !sv->drain_tg && (tg & ~0xff0000U) == 0x203;
	case F21_SV_DRAIN:
		if (!sv->drain_tg && (tg & ~0xff0000U) == 0x202)
			sv->drain_tg = tg;
		fallthrough;
	case F21_SV_DISABLED:
	case F21_SV_STOPPED:
		return sv->drain_tg && tg == sv->drain_tg;
	case F21_SV_RESET:
		return sv->drain_tg && tg == 0x102;
	default:
		return false;
	}
}

static inline bool f21_sv_capture_state(struct f21_sv *sv,
					const struct f21_sv_dest *dst,
					enum f21_sv_phase phase)
{
	void __iomem *r = sv->regs;
	bool stream = phase == F21_SV_STREAM;
	bool enabled = stream || phase == F21_SV_DRAIN;
	bool reset = phase == F21_SV_RESET;
	u32 fields[] = {
		(sv->rear ? 2592U : 1600U) << 16,
		(sv->rear ? 1944U : 1200U) << 16,
		0x01000000, 0x10, 0x1000,
		phase < F21_SV_STOPPED ? 5 : 4,
	};
	unsigned int i;

	if (!sv->power_on_pattern || !sv->clock_attempted || !sv->touched ||
	    !sv->early_module || !sv->module_attempted || !sv->imgo_attempted ||
	    !sv->set_packing || !sv->packing_attempted || sv->pair ||
	    sv->vf_attempted != stream || sv->attempted != ARRAY_SIZE(f21_sv_fields) ||
	    readl(r) != (enabled ? F21_SV_PACKED_IMGO : 0x40000001) || readl(r + 8) ||
	    readl(r + 0x10) != (reset ? 2 : 0) || readl(r + 0x20c) ||
	    readl(r + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
	    readl(r + F21_SV_PAK) != f21_sv_pak_value(sv->capture_raw10) ||
	    !f21_sv_matches(r, dst) ||
	    readl(sv->route) != (sv->selector & ~0xf00U))
		return false;

	/* Check reserved bits against the saved image and VF separately. */
	for (i = 0; i < ARRAY_SIZE(f21_sv_fields); i++) {
		u32 value = (sv->saved[i] & ~f21_sv_fields[i].mask) | fields[i];

		if (f21_sv_fields[i].reg == 0x414 && stream)
			value |= 1;
		if (readl(r + f21_sv_fields[i].reg) != value)
			return false;
	}
	return f21_sv_capture_tg(sv, phase);
}

static inline int f21_sv_capture_reset(struct f21_sv *sv,
				       struct f21_sv_dest *dst, u32 *ack)
{
	int ret;

	*ack = 0;
	if (!f21_sv_capture_state(sv, dst, F21_SV_STOPPED))
		return -EBUSY;
	ret = f21_sv_reset_pulse(sv->regs + 0x10, ack);
	if (ret)
		return ret;
	dst->streaming = false;
	dst->drain_fbc = 0;
	if (!f21_sv_capture_state(sv, dst, F21_SV_RESET))
		return -EIO;
	f21_sv_idle_dwell(sv);
	return f21_sv_capture_state(sv, dst, F21_SV_RESET) ? 0 : -EIO;
}

static inline int f21_sv_viewfinder(struct f21_sv *sv)
{
	if (!sv->power_on_pattern || !sv->touched || !sv->module_attempted ||
	    sv->vf_attempted || sv->attempted != ARRAY_SIZE(f21_sv_fields) ||
	    !f21_sv_mode_matches(sv) || !f21_sv_output_off(sv->regs, false))
		return -EBUSY;
	sv->vf_attempted = true;
	writel(0x1001, sv->regs + 0x414);
	return f21_sv_output_off(sv->regs, true) ? 0 : -EIO;
}

/* Stock ISP_TOP_CTRL::_disable clears VF bit zero independently. */
static inline int f21_sv_vf_stop(struct f21_sv *sv)
{
	if (!sv->power_on_pattern || !sv->clock_attempted || !sv->touched ||
	    !sv->module_attempted || !sv->vf_attempted ||
	    sv->attempted != ARRAY_SIZE(f21_sv_fields) || !f21_sv_mode_matches(sv) ||
	    !f21_sv_output_off(sv->regs, true) ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK)
		return -EBUSY;
	writel(0x1000, sv->regs + 0x414);
	if (!f21_sv_output_off(sv->regs, false))
		return -EIO;
	sv->vf_attempted = false;
	return 0;
}

/* Compare the MT6761 P1 VF then SEN_MODE stop order on CAMSV. */
static inline int f21_sv_mode_stop(struct f21_sv *sv)
{
	if (!sv->power_on_pattern || !sv->clock_attempted || !sv->touched ||
	    !sv->module_attempted || sv->vf_attempted ||
	    sv->attempted != ARRAY_SIZE(f21_sv_fields) || !f21_sv_mode_matches(sv) ||
	    !f21_sv_output_off(sv->regs, false) ||
	    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK)
		return -EBUSY;
	/* The normal field rollback still owns the original mode. */
	return f21_sv_update(sv->regs + 0x410, 1, 0);
}

static inline int f21_sv_end(struct f21_sv *sv)
{
	int i, ret = 0;

	if (sv->imgo_attempted)
		return -EBUSY;
	if (!sv->touched)
		return 0;
	if (sv->vf_attempted || sv->module_attempted) {
		u32 vf = readl(sv->regs + 0x414);

		if (vf == 0x1001)
			writel(0x1000, sv->regs + 0x414);
		if (readl(sv->regs + 0x414) != 0x1000)
			return -EIO;
		sv->vf_attempted = false;
	}
	if (sv->module_attempted) {
		u32 module = readl(sv->regs);

		if (module == 0x40000001)
			writel(0x40000000, sv->regs);
		else if (module != 0x40000000)
			return -EIO;
		if (f21_sv_idle(sv))
			return -EIO;
		sv->module_attempted = false;
	}
	/* Quiesce before restoring timing and disconnecting the source. */
	for (i = (int)sv->attempted - 1; i >= 0; i--) {
		unsigned int index = f21_sv_field_index(sv, i);

		if (f21_sv_update(sv->regs + f21_sv_fields[index].reg,
				  f21_sv_fields[index].mask, sv->saved[index])) {
			if (f21_sv_fields[index].reg == 0x410)
				return -EIO;
			ret = -EIO;
		}
	}
	if (sv->packing_attempted) {
		u32 value = readl(sv->regs + F21_SV_PAK);

		if (f21_sv_idle(sv) || readl(sv->regs + 0x410) ||
		    readl(sv->regs + F21_SV_CLK_EN) != F21_SV_CLK_STOCK ||
		    (value != f21_sv_pak_value(sv->capture_raw10) && value != sv->packing))
			return -EIO;
		if (value != sv->packing)
			writel(sv->packing, sv->regs + F21_SV_PAK);
		if (readl(sv->regs + F21_SV_PAK) != sv->packing)
			return -EIO;
		sv->packing_attempted = false;
	}
	if (f21_sv_update(sv->route, 0xf00, sv->selector) || f21_sv_idle(sv))
		ret = -EIO;
	if (!ret) {
		sv->attempted = 0;
		sv->touched = false;
	}
	return ret;
}

#endif
