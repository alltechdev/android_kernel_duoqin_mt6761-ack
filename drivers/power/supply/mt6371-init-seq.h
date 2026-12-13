/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2019 MediaTek Inc. */
#ifndef __MT6371_INIT_SEQ_H
#define __MT6371_INIT_SEQ_H

/* Encoded selectors, derived from validated board units by the caller. */
struct mt6371_init_values {
	unsigned int ichg, aicr, mivr, cv, ieoc;
	unsigned int safety_timer, direct_watchdog, ir_resistor, ir_clamp;
	unsigned int lbp_hysteresis, lbp_debounce;
	bool termination, disable_vlgc, fast_unknown_ta;
};

struct mt6371_init_ops {
	int (*update)(void *context, unsigned int reg, unsigned int mask,
		      unsigned int value);
	int (*read)(void *context, unsigned int reg, unsigned int *value);
	void (*delay_ms)(void *context, unsigned int milliseconds);
	int (*release_bc12)(void *context);
};

static inline int mt6371_init_sequence(const struct mt6371_init_values *v,
				      const struct mt6371_init_ops *ops,
				      void *context, unsigned int *cleanup_failures)
{
	struct {
		unsigned int reg, mask, value;
	} steps[20];
	unsigned int i, readback;
	int ret;

	if (!cleanup_failures)
		return -EINVAL;
	*cleanup_failures = 0;
	if (!v || !ops || !context || !ops->update || !ops->read ||
	    !ops->delay_ms || !ops->release_bc12)
		return -EINVAL;
	if (v->ichg < 4 || v->ichg > 63 || v->aicr > 63 ||
	    v->mivr > 127 || v->cv > 127 || v->ieoc > 15 ||
	    v->safety_timer > 7 || v->direct_watchdog > 7 ||
	    v->ir_resistor > 7 || v->ir_clamp > 7 ||
	    v->lbp_hysteresis > 1 || v->lbp_debounce > 3)
		return -EINVAL;

	steps[0] = (typeof(steps[0])) { 0x112, 0x0c, 0x08 };
	steps[1] = (typeof(steps[0])) { 0x113, 0x01, 0 };
	steps[2] = (typeof(steps[0])) { 0x117, 0xfc, v->ichg << 2 };
	steps[3] = (typeof(steps[0])) { 0x113, 0xfc, v->aicr << 2 };
	steps[4] = (typeof(steps[0])) { 0x116, 0xfe, v->mivr << 1 };
	steps[5] = (typeof(steps[0])) { 0x114, 0xfe, v->cv << 1 };
	steps[6] = (typeof(steps[0])) { 0x119, 0xf0, v->ieoc << 4 };
	steps[7] = (typeof(steps[0])) { 0x112, 0x10, v->termination ? 0x10 : 0 };
	steps[8] = (typeof(steps[0])) { 0x11c, 0xe0, v->safety_timer << 5 };
	steps[9] = (typeof(steps[0])) { 0x12e, 0x70, v->direct_watchdog << 4 };
	steps[10] = (typeof(steps[0])) { 0x11c, 0x02, 0x02 };
	steps[11] = (typeof(steps[0])) { 0x11d, 0x80, 0 };
	steps[12] = (typeof(steps[0])) { 0x120, 0x10, 0 };
	steps[13] = (typeof(steps[0])) { 0x111, 0x04, 0 };
	steps[14] = (typeof(steps[0])) { 0x12c, 0x38, v->ir_resistor << 3 };
	steps[15] = (typeof(steps[0])) { 0x12c, 0x07, v->ir_clamp };
	steps[16] = (typeof(steps[0])) { 0x122, 0x80, 0 };
	steps[17] = (typeof(steps[0])) { 0x162, 0xe0,
		(v->lbp_hysteresis << 7) | (v->lbp_debounce << 5) };
	steps[18] = (typeof(steps[0])) { 0x128, 0x80, v->disable_vlgc ? 0x80 : 0 };
	steps[19] = (typeof(steps[0])) { 0x127, 0x80, v->fast_unknown_ta ? 0 : 0x80 };

	for (i = 0; i < 20; i++) {
		if (i == 16) {
			ret = ops->release_bc12(context);
			if (ret)
				goto failed;
		}
		ret = ops->update(context, steps[i].reg, steps[i].mask, steps[i].value);
		if (ret)
			goto failed;
		if (!i)
			ops->delay_ms(context, 5);
		if (i == 2 || i == 6) {
			ret = ops->read(context, steps[i].reg, &readback);
			if (ret)
				goto failed;
			if ((readback & steps[i].mask) != steps[i].value) {
				ret = -EIO;
				goto failed;
			}
		}
	}
	return 0;
failed:
	/* Attempt every stop control; retain the first error and cleanup debt. */
	if (ops->update(context, 0x112, 0x01, 0))
		*cleanup_failures |= 1;
	if (ops->update(context, 0x11d, 0x80, 0))
		*cleanup_failures |= 2;
	if (ops->update(context, 0x111, 0x01, 0))
		*cleanup_failures |= 4;
	return ret;
}
#endif
