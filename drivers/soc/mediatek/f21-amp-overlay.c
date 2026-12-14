// SPDX-License-Identifier: GPL-2.0-only
/* Keep the stock LK overlay, but enumerate the physical F21 amplifier once. */
#include <linux/init.h>
#include <linux/of.h>

/* The overlay describes the two alternative parts as simultaneous clients
 * at 0x58. Only retire the vendor aliases when the board explicitly selects
 * the replacement ID-reading driver on the very same bus and address.
 */
static int __init f21_amp_overlay_init(void)
{
	static const char * const aliases[] = {
		"awinic,aw87xxx_pa_59", "awinic,aw87xxx_pa",
	};
	static struct property status[ARRAY_SIZE(aliases)];
	struct device_node *card, *amp, *bus;
	unsigned int i;
	u32 addr;
	int ret = 0;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return 0;
	card = of_find_compatible_node(NULL, NULL, "qin,f21-pro-mt6357-sound");
	if (!card)
		return 0;
	amp = of_parse_phandle(card, "aux-devs", 0);
	of_node_put(card);
	if (!amp)
		return 0;
	bus = of_get_parent(amp);
	if (!bus || !of_device_is_available(amp) ||
	    !of_device_is_compatible(amp, "qin,f21-pro-aw87xxx") ||
	    of_property_read_u32(amp, "reg", &addr) || addr != 0x58 ||
	    of_property_read_u32(bus, "mediatek,controller-id", &addr) || addr != 3)
		goto out;

	for (i = 0; i < ARRAY_SIZE(aliases); i++) {
		for_each_available_child_of_node_scoped(bus, node) {
			if (!of_device_is_compatible(node, aliases[i]) ||
			    of_property_read_u32(node, "reg", &addr) || addr != 0x58)
				continue;
			status[i].name = "status";
			status[i].value = "disabled";
			status[i].length = sizeof("disabled");
			ret = of_update_property(node, &status[i]);
			if (ret)
				goto out;
			break;
		}
	}
out:
	of_node_put(bus);
	of_node_put(amp);
	return ret;
}
arch_initcall(f21_amp_overlay_init);
