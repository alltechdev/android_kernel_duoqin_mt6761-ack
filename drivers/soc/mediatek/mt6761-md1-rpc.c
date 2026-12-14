// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * Adapted from F21 Pro 4.19 at 032680ae0e12609682d8338738559392d79cbb1b
 * drivers/misc/mediatek/eccci/{ccci_auxadc.c,port/port_cfg.c,port/port_rpc.[ch]}
 * and arch/arm64/boot/dts/mediatek/f21pro/cust.dtsi.
 */
#ifdef __KERNEL__
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/of.h>
#endif
#include "mt6761-md1-ports.h"
#include "mt6761-md1-rpc.h"

#define RPC_PARAM_ERROR	(-2)
#define RPC_FUNC_FAIL	(-5)
#define RPC_MAX_FRAME	2048
#define RPC_MAX_ARGS	6
#define RPC_MAX_RESULT	88
#define RPC_ADC		2

struct rpc_arg {
	u32 len;
	const u8 *data;
};

/* Match only the eight SIM pads named by the F21 GPIO usage mapping. */
static const struct {
	const char *name;
	u8 id;
} rpc_pins[] = {
	{ "GPIO_SIM2_SIO", 35 },
	{ "GPIO_SIM2_SRST", 36 },
	{ "GPIO_SIM2_SCLK", 37 },
	{ "GPIO_SIM1_SCLK", 38 },
	{ "GPIO_SIM1_SRST", 39 },
	{ "GPIO_SIM1_SIO", 40 },
	{ "GPIO_SIM2_HOT_PLUG", 46 },
	{ "GPIO_SIM1_HOT_PLUG", 47 },
};

static bool rpc_match(const u8 *data, u32 len, const char *name)
{
	size_t n = strlen(name);

	return len >= n && (len == n || !data[n]) && !memcmp(data, name, n);
}

static int rpc_pin(const u8 *data, u32 len)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rpc_pins); i++)
		if (rpc_match(data, len, rpc_pins[i].name))
			return rpc_pins[i].id;
	return RPC_FUNC_FAIL;
}

#ifdef __KERNEL__
/* Do not request or switch mux on modem-owned pins. */
static int rpc_read_pad(u32 id)
{
	struct device_node *np;
	struct gpio_device *gdev;
	struct gpio_desc *desc;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6761-pinctrl");
	if (!np)
		return RPC_FUNC_FAIL;
	gdev = gpio_device_find_by_fwnode(of_fwnode_handle(np));
	of_node_put(np);
	if (!gdev)
		return RPC_FUNC_FAIL;
	desc = gpio_device_get_desc(gdev, id);
	ret = IS_ERR(desc) ? RPC_FUNC_FAIL : gpiod_get_raw_value_cansleep(desc);
	gpio_device_put(gdev);
	return ret < 0 ? RPC_FUNC_FAIL : ret;
}

static int rpc_read_attr(u32 type, u32 *value)
{
	static const char * const props[] = {
		"interrupts", "debounce", "interrupts", "interrupts",
		"sockettype", "dedicated", "src_pin",
	};
	struct device_node *np;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "mediatek,md1_sim1_hot_plug_eint-eint");
	if (!np)
		return -11;
	ret = of_property_read_u32_index(np, props[type], type ? 1 : 0, value);
	of_node_put(np);
	return ret ? -11 : 0;
}

static void rpc_property(const u8 *name, u8 *out)
{
	struct device_node *np;
	char prop[65];
	u32 value;

	memcpy(prop, name, 64);
	prop[64] = 0;
	np = of_find_compatible_node(NULL, NULL, "mediatek,md_attr_node");
	if (np && !of_property_read_u32(np, prop, &value))
		put_unaligned_le32(value, out);
	of_node_put(np);
}

int mt6761_md1_rpc_init(struct mt6761_md1_rpc *rpc, struct device *dev,
			struct mt6761_md1_ports *ports)
{
	struct iio_channel *adc;
	int ret;

	if (!rpc || !dev || !ports)
		return -EINVAL;
	rpc->ports = ports;
	mt6761_md1_rpc_reset(rpc);
	rpc->adc = RPC_FUNC_FAIL;
	adc = iio_channel_get(dev, "md-channel");
	if (IS_ERR(adc))
		return PTR_ERR(adc);
	ret = adc->channel->channel == RPC_ADC ?
		iio_read_channel_raw(adc, &rpc->adc) : -EINVAL;
	iio_channel_release(adc);
	return ret < 0 ? ret : 0;
}
#endif

static int rpc_gpio(u32 id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rpc_pins); i++)
		if (rpc_pins[i].id == id)
			return rpc_read_pad(id);
	return RPC_FUNC_FAIL;
}

void mt6761_md1_rpc_reset(struct mt6761_md1_rpc *rpc)
{
	unsigned int i;

	/* Packed ACK and data queues. CCMNI8 is absent, 21 is CCMNI LAN. */
	for (i = 0; i < ARRAY_SIZE(rpc->tx); i++)
		WRITE_ONCE(rpc->tx[i], i == 21 ? 0 : i < 2 || i == 7 ? 0x10 : 0x22);
}

int mt6761_md1_rpc_queue(struct mt6761_md1_rpc *rpc, u32 netif, bool ack)
{
	u8 queues;

	if (netif >= ARRAY_SIZE(rpc->tx) || netif == 8)
		return -EINVAL;
	queues = READ_ONCE(rpc->tx[netif]);
	return ack ? queues >> 4 : queues & 0xf;
}

static int rpc_sim(const struct rpc_arg *arg, u32 count, u8 *out)
{
	u32 type, val;

	if (count < 3 || !arg[0].len || arg[2].len != 4)
		return RPC_PARAM_ERROR;
	type = get_unaligned_le32(arg[2].data);
	if (type >= 7)
		return -12;
	if (!rpc_match(arg[0].data, arg[0].len, "MD1_SIM1_HOT_PLUG_EINT"))
		return -11;
	if (rpc_read_attr(type, &val))
		return -11;
	if (type == 1)
		val /= 1000;
	if (type == 2 || type == 3) {
		if (val != 1 && val != 2 && val != 4 && val != 8)
			return -11;
		val = !!(val & (type == 2 ? 5 : 3));
	}
	put_unaligned_le32(val, out);
	return 0;
}

static int rpc_samples(struct mt6761_md1_rpc *rpc, const struct rpc_arg *arg, u8 *out)
{
	const u8 *input = arg->data;
	u32 mask, valid, pins, i;
	const u8 *names, *ids;
	u8 *adc;

	/* Packed v1 and v2 have different mask widths and fixed name slots. */
	if (arg->len == 2 + 3 * 38 + 33 + 8) {
		pins = 3;
		mask = input[0];
		valid = input[1];
		names = input + 2;
	} else if (arg->len == 4 + 10 * 38 + 33 + 8) {
		pins = 10;
		mask = get_unaligned_le16(input);
		valid = get_unaligned_le16(input + 2);
		names = input + 4;
	} else {
		return RPC_PARAM_ERROR;
	}
	ids = names + 34 * pins;
	for (i = 0; i < pins; i++) {
		int id, value;

		if (!(valid & (1U << i)))
			continue;
		if (mask & 1) {
			id = rpc_pin(names + 34 * i, 34);
			if (id < 0)
				continue;
			put_unaligned_le32(id, out + 4 * i);
		} else {
			id = get_unaligned_le32(ids + 4 * i);
		}
		if (mask & 2) {
			value = rpc_gpio(id);
			if (value >= 0)
				put_unaligned_le32(value, out + 4 * (pins + i));
		}
	}
	adc = out + 8 * pins;
	if (rpc->adc >= 0) {
		if (mask & 0x10)
			put_unaligned_le32(RPC_ADC, adc);
		if (mask & 0x20) {
			u32 samples = get_unaligned_le32(input + arg->len - 4);

			/* ccci_auxadc reads once at probe. Sum modulo 2^32. */
			put_unaligned_le32(samples * rpc->adc, adc + 4);
		}
	}
	return 8 * pins + 8;
}

static int rpc_decode(const u8 *frame, u32 bytes, struct rpc_arg *arg)
{
	u32 n = get_unaligned_le32(frame + 20);
	u32 off = 24, i;

	if (n > RPC_MAX_ARGS || get_unaligned_le32(frame + 12) > 2)
		return -EBADMSG;
	for (i = 0; i < n; i++) {
		u32 len;

		if (bytes - off < 4)
			return -EBADMSG;
		len = get_unaligned_le32(frame + off);
		off += 4;
		if (len > bytes - off)
			return -EBADMSG;
		arg[i].data = frame + off;
		arg[i].len = len;
		/* Only the next argument needs a four-byte aligned start. */
		if (i + 1 < n) {
			if (ALIGN(len, 4) > bytes - off)
				return -EBADMSG;
			off += ALIGN(len, 4);
		}
	}
	return n;
}

/* Each reply starts with a 32-bit scalar and at most one additional
 * structure, except the BSP's three identical EMI error words.
 */
int mt6761_md1_rpc_frame(struct mt6761_md1_rpc *rpc, u32 queue, const u8 *frame, u32 bytes)
{
	struct rpc_arg arg[RPC_MAX_ARGS] = {};
	u8 reply[36 + RPC_MAX_RESULT] = {};
	u8 *out = reply + 36;
	u32 op, size = 4, count = 2;
	int n, result = RPC_PARAM_ERROR;

	if (!rpc || !frame || bytes < 16)
		return -EINVAL;
	if (get_unaligned_le16(frame + 8) != MD1_PORT_RPC)
		return -ENOENT;
	if (bytes < 24 || bytes > RPC_MAX_FRAME || queue != 1)
		return -EBADMSG;
	op = get_unaligned_le32(frame + 16);
	if (op == 0x400f)
		return -ENOENT;
	n = rpc_decode(frame, bytes, arg);
	if (n < 0)
		return n;
	memset(out, 0x0f, RPC_MAX_RESULT);
	switch (op) {
	case 0x4001: /* TDD EINT number unavailable on F21 */
	case 0x4002:
	case 0x4003:
		if (n < 2 || !arg[0].len)
			break;
		result = RPC_FUNC_FAIL;
		if (op == 0x4002)
			result = rpc_pin(arg[0].data, arg[0].len);
		if (op == 0x4003 && rpc->adc >= 0)
			result = RPC_ADC;
		break;
	case 0x4004: /* get_dram_type_clk always fails in this BSP */
		count = 3;
		result = n ? RPC_PARAM_ERROR : RPC_FUNC_FAIL;
		break;
	case 0x4005:
		result = rpc_sim(arg, n, out);
		break;
	case 0x4006:
	case 0x4007:
		if (n == 1 && arg[0].len == 4)
			result = op == 0x4006 ? rpc_gpio(get_unaligned_le32(arg[0].data)) :
				rpc->adc;
		break;
	case 0x4009:
		if (n == 1) {
			result = rpc_samples(rpc, arg, out);
			if (result > 0) {
				size = result;
				result = 0;
			}
		}
		break;
	case 0x400d:
		if (n == 1 && arg[0].len == 8) {
			u32 id = get_unaligned_le32(arg[0].data);
			u32 q = get_unaligned_le32(arg[0].data + 4);

			if (mt6761_md1_rpc_queue(rpc, id, false) >= 0 && (q == 2 || q == 3))
				WRITE_ONCE(rpc->tx[id], q == 2 ? 0x10 : 0x33);
			/* BSP acknowledges even when no CCMNI port matched. */
			result = 0;
			put_unaligned_le32(0, out);
		}
		break;
	case 0x400e:
		if (n == 1 && arg[0].len == 66) {
			if (arg[0].data[0] == 1)
				rpc_property(arg[0].data + 2, out);
			result = 0;
			size = 68;
		}
		break;
	case 0x4321:
		result = 1;
		put_unaligned_le32(0xa5a5, out);
		break;
	default:
		result = -1;
		count = 1;
		break;
	}
	if (result < 0 || op == 0x4002 || op == 0x4003 || op == 0x4006 || op == 0x4007)
		put_unaligned_le32(result, out);
	put_unaligned_le32(get_unaligned_le32(frame), reply);
	put_unaligned_le16(33, reply + 8);
	put_unaligned_le32(get_unaligned_le32(frame + 12), reply + 12);
	put_unaligned_le32(op | 0xffff0000, reply + 16);
	put_unaligned_le32(count, reply + 20);
	put_unaligned_le32(4, reply + 24);
	put_unaligned_le32(result, reply + 28);
	bytes = 32;
	if (count > 1) {
		put_unaligned_le32(size, reply + 32);
		bytes = 36 + size;
	}
	if (count == 3) {
		put_unaligned_le32(4, reply + 40);
		put_unaligned_le32(result, reply + 44);
		bytes = 48;
	}
	put_unaligned_le32(bytes, reply + 4);
	return mt6761_md1_ports_rpc_tx_locked(rpc->ports, reply, bytes);
}
