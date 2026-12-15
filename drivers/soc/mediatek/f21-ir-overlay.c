// SPDX-License-Identifier: GPL-2.0-only
/* LK adds a second name for the F21 Pro infrared transmitter on SPI3 CS0. */
#include <linux/init.h>
#include <linux/of.h>

static bool __init f21_ir_endpoint(struct device_node *node, const char *compatible, u32 *supply)
{
	u32 value;

	return node && of_device_is_available(node) &&
	       of_device_is_compatible(node, compatible) &&
	       of_property_count_u32_elems(node, "reg") == 1 &&
	       !of_property_read_u32(node, "reg", &value) && !value &&
	       !of_property_read_u32(node, "spi-max-frequency", &value) && value == 19200000 &&
	       !of_property_read_u32(node, "ir-supply", supply) && *supply;
}

static int __init f21_ir_overlay_init(void)
{
	static struct property status = {
		.name = "status",
		.value = "disabled",
		.length = sizeof("disabled"),
	};
	struct device_node *ir __free(device_node) = NULL;
	struct device_node *alias __free(device_node) = NULL;
	u32 ir_supply, alias_supply;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return 0;

	/* The factory DTBO uses the generic spidev alias. Only the dedicated
	 * binding manages the shared VCN33 rail. Do not rely on child order.
	 */
	ir = of_find_node_by_path("spi3/infrared@0");
	alias = of_find_node_by_path("spi3/spi-ir");
	if (!f21_ir_endpoint(ir, "qin,f21-pro-ir", &ir_supply) ||
	    !f21_ir_endpoint(alias, "ge,achc", &alias_supply) ||
	    ir_supply != alias_supply)
		return 0;

	return of_update_property(alias, &status);
}
arch_initcall(f21_ir_overlay_init);
