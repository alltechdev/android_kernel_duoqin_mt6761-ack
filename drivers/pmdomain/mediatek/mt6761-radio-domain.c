// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 MD1 and connectivity power domains. */
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "mt6761-radio-domain.h"
#include "mt6761-md1-seq.h"
#include "mt6761-conn-seq.h"

struct mt6761_radio {
	struct generic_pm_domain pd;
	struct regmap *spm;
	struct regmap *infra;
	int (*state)(struct regmap *spm);
	int (*transition)(struct regmap *spm, struct regmap *infra, bool on);
	bool uncertain;
};

/* genpd serializes transitions. A failed sequence can leave bus protection
 * asserted independently of the power status. Do not start another sequence
 * on the assumption that a status bit alone establishes a known state.
 */
static int mt6761_radio_switch(struct generic_pm_domain *pd, bool on)
{
	struct mt6761_radio *radio = container_of(pd, struct mt6761_radio, pd);
	int state, ret;

	if (radio->uncertain)
		return -EIO;
	state = radio->state(radio->spm);
	if (state < 0 || state == on) {
		radio->uncertain = true;
		return state < 0 ? state : -EUCLEAN;
	}
	ret = radio->transition(radio->spm, radio->infra, on);
	if (!ret) {
		state = radio->state(radio->spm);
		if (state != on)
			ret = state < 0 ? state : -EIO;
	}
	if (ret)
		radio->uncertain = true;
	return ret;
}

static int mt6761_radio_on(struct generic_pm_domain *pd)
{
	return mt6761_radio_switch(pd, true);
}

static int mt6761_radio_off(struct generic_pm_domain *pd)
{
	return mt6761_radio_switch(pd, false);
}

static void mt6761_radio_remove(void *data)
{
	pm_genpd_remove(data);
}

int mt6761_radio_register(struct device *dev, struct regmap *spm,
			  struct regmap *infra, struct generic_pm_domain **domains,
			  unsigned int id)
{
	struct mt6761_radio *radio;
	int state, ret;

	if (id > 1 || domains[id])
		return -EINVAL;
	radio = devm_kzalloc(dev, sizeof(*radio), GFP_KERNEL);
	if (!radio)
		return -ENOMEM;

	radio->spm = spm;
	radio->infra = infra;
	if (id == 0) {
		radio->pd.name = "mt6761-md1";
		radio->state = mt6761_md1_state;
		radio->transition = mt6761_md1_transition;
	} else {
		radio->pd.name = "mt6761-conn";
		radio->state = mt6761_conn_state;
		radio->transition = mt6761_conn_transition;
	}

	state = radio->state(spm);
	if (state < 0)
		return state;
	radio->pd.power_on = mt6761_radio_on;
	radio->pd.power_off = mt6761_radio_off;
	ret = pm_genpd_init(&radio->pd, NULL, !state);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt6761_radio_remove, &radio->pd);
	if (ret)
		return ret;
	domains[id] = &radio->pd;
	dev_info(dev, "%s inherited %s\n", radio->pd.name, state ? "on" : "off");
	return 0;
}
