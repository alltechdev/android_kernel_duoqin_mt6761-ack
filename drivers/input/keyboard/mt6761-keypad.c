// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2019 MediaTek Inc.
 * Author Terry Chang <terry.chang@mediatek.com>
 *
 * MT6761/F21 port of the vendor mtk-kpd flat scan contract to current input,
 * managed-resource and threaded-IRQ APIs. Original source provenance and
 * stock binary comparisons are in research/ack-port/keypad/.
 */
#include <linux/clk.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>

#define MT6761_KPD_NAME "mtk-kpd"
#define MT6761_KPD_MEM 0x04
#define MT6761_KPD_DEBOUNCE 0x18
#define MT6761_KPD_DEBOUNCE_MASK GENMASK(13, 0)
#define MT6761_KPD_WORDS 5
#define MT6761_KPD_KEYS 72

struct mt6761_keypad {
	void __iomem *base;
	struct input_dev *input;
	struct wakeup_source *hold;
	u32 keycodes[MT6761_KPD_KEYS];
	u16 state[MT6761_KPD_WORDS];
	int irq;
	bool irq_wake;
};

static irqreturn_t mt6761_keypad_irq(int irq, void *data)
{
	struct mt6761_keypad *keypad = data;
	u16 state[MT6761_KPD_WORDS];
	unsigned int word, bit, scan;

	for (word = 0; word < MT6761_KPD_WORDS; word++)
		state[word] = readw(keypad->base + MT6761_KPD_MEM + word * 4);

	__pm_wakeup_event(keypad->hold, 500);
	for (word = 0; word < MT6761_KPD_WORDS; word++) {
		u16 changed = state[word] ^ keypad->state[word];

		for (bit = 0; bit < 16; bit++) {
			scan = word * 16 + bit;
			if (!(changed & BIT(bit)) || scan >= MT6761_KPD_KEYS ||
			    !keypad->keycodes[scan])
				continue;
			input_report_key(keypad->input, keypad->keycodes[scan],
					 !(state[word] & BIT(bit)));
			input_sync(keypad->input);
		}
	}
	memcpy(keypad->state, state, sizeof(state));
	return IRQ_HANDLED;
}

static void mt6761_keypad_release_hold(void *data)
{
	wakeup_source_unregister(data);
}

static void mt6761_keypad_release_wakeup(void *data)
{
	device_init_wakeup(data, false);
}

static void mt6761_keypad_balance_irq_wake(void *data)
{
	struct mt6761_keypad *keypad = data;

	if (keypad->irq_wake) {
		disable_irq_wake(keypad->irq);
		keypad->irq_wake = false;
	}
}

static int mt6761_keypad_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6761_keypad *keypad;
	struct pinctrl *pinctrl;
	struct clk *clk;
	u32 debounce, count;
	unsigned int i;
	int error;

	keypad = devm_kzalloc(dev, sizeof(*keypad), GFP_KERNEL);
	if (!keypad)
		return -ENOMEM;
	keypad->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(keypad->base))
		return PTR_ERR(keypad->base);
	pinctrl = devm_pinctrl_get_select_default(dev);
	if (IS_ERR(pinctrl))
		return dev_err_probe(dev, PTR_ERR(pinctrl), "default pinctrl\n");
	clk = devm_clk_get_enabled(dev, "kpd");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "keypad clock\n");

	error = device_property_read_u32(dev, "mediatek,kpd-key-debounce", &debounce);
	if (error)
		return error;
	if (debounce > MT6761_KPD_DEBOUNCE_MASK)
		return -EINVAL;
	error = device_property_read_u32(dev, "mediatek,kpd-hw-map-num", &count);
	if (error)
		return error;
	if (!count || count > MT6761_KPD_KEYS ||
	    device_property_count_u32(dev, "mediatek,kpd-hw-init-map") != count)
		return -EINVAL;
	error = device_property_read_u32_array(dev, "mediatek,kpd-hw-init-map",
					       keypad->keycodes, count);
	if (error)
		return error;
	for (i = 0; i < count; i++)
		if (keypad->keycodes[i] > KEY_MAX)
			return -EINVAL;

	keypad->input = devm_input_allocate_device(dev);
	if (!keypad->input)
		return -ENOMEM;
	keypad->input->name = MT6761_KPD_NAME;
	keypad->input->id.bustype = BUS_HOST;
	for (i = 0; i < count; i++)
		if (keypad->keycodes[i])
			input_set_capability(keypad->input, EV_KEY, keypad->keycodes[i]);
	/* No EV_REP or MSC_SCAN: retain the stock userspace event contract. */
	memset(keypad->state, 0xff, sizeof(keypad->state));
	input_set_drvdata(keypad->input, keypad);

	keypad->hold = wakeup_source_register(dev, MT6761_KPD_NAME);
	if (!keypad->hold)
		return -ENOMEM;
	error = devm_add_action_or_reset(dev, mt6761_keypad_release_hold, keypad->hold);
	if (error)
		return error;
	error = device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));
	if (error)
		return error;
	error = devm_add_action_or_reset(dev, mt6761_keypad_release_wakeup, dev);
	if (error)
		return error;
	keypad->irq = platform_get_irq(pdev, 0);
	if (keypad->irq < 0)
		return keypad->irq;

	/* Keep inherited selection/enable registers intact, as stock does. */
	writew(debounce, keypad->base + MT6761_KPD_DEBOUNCE);
	error = input_register_device(keypad->input);
	if (error)
		return error;
	error = devm_request_threaded_irq(dev, keypad->irq, NULL, mt6761_keypad_irq,
					  IRQF_ONESHOT, MT6761_KPD_NAME, keypad);
	if (error)
		return error;
	error = devm_add_action_or_reset(dev, mt6761_keypad_balance_irq_wake, keypad);
	if (error)
		return error;
	platform_set_drvdata(pdev, keypad);
	return 0;
}

static int mt6761_keypad_suspend(struct device *dev)
{
	struct mt6761_keypad *keypad = dev_get_drvdata(dev);
	int error;

	if (keypad->irq_wake || !device_may_wakeup(dev))
		return 0;
	error = enable_irq_wake(keypad->irq);
	if (!error)
		keypad->irq_wake = true;
	return error;
}

static int mt6761_keypad_resume(struct device *dev)
{
	struct mt6761_keypad *keypad = dev_get_drvdata(dev);
	int error;

	if (!keypad->irq_wake)
		return 0;
	error = disable_irq_wake(keypad->irq);
	if (!error)
		keypad->irq_wake = false;
	return error;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6761_keypad_pm, mt6761_keypad_suspend,
				mt6761_keypad_resume);

static const struct of_device_id mt6761_keypad_of_match[] = {
	{ .compatible = "mediatek,mt6761-keypad" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6761_keypad_of_match);

static struct platform_driver mt6761_keypad_driver = {
	.probe = mt6761_keypad_probe,
	.driver = {
		.name = "mt6761-keypad",
		.of_match_table = mt6761_keypad_of_match,
		.pm = pm_sleep_ptr(&mt6761_keypad_pm),
	},
};
module_platform_driver(mt6761_keypad_driver);

MODULE_AUTHOR("MediaTek Corporation");
MODULE_DESCRIPTION("MT6761 flat matrix keypad driver");
MODULE_LICENSE("GPL");
