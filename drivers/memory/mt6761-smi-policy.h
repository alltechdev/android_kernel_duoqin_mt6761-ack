/* SPDX-License-Identifier: GPL-2.0-only */
/* MediaTek MT6761 policy, Copyright (c) 2020 MediaTek Inc. */
#ifndef MT6761_SMI_POLICY_H
#define MT6761_SMI_POLICY_H

#define MT6761_SMI_COMMON_ID 3
#define MT6761_SMI_POLICY_PORTS 24

struct mt6761_smi_pair { unsigned int offset, value; };
struct mt6761_smi_policy {
	unsigned int id, scenario_count;
	struct mt6761_smi_pair scenario[MT6761_SMI_POLICY_PORTS];
};

static const struct mt6761_smi_pair mt6761_smi_config_0[] = {
	{ 0x24, 0x370223 },
	{ 0x40, 0x1 },
	{ 0x100, 0xb },
	{ 0x104, 0xb },
	{ 0x108, 0xb },
	{ 0x10c, 0xb },
	{ 0x110, 0xb },
};

static const struct mt6761_smi_pair mt6761_smi_scenario_0[] = {
	{ 0x200, 0x1f },
	{ 0x204, 0x1f },
	{ 0x208, 0xe },
	{ 0x20c, 0x7 },
	{ 0x210, 0x7 },
	{ 0x214, 0x4 },
	{ 0x218, 0x4 },
	{ 0x21c, 0x1f },
};

static const struct mt6761_smi_pair mt6761_smi_config_1[] = {
	{ 0x24, 0x370223 },
	{ 0x40, 0x1 },
};

static const struct mt6761_smi_pair mt6761_smi_scenario_1[] = {
	{ 0x200, 0x3 },
	{ 0x204, 0x1 },
	{ 0x208, 0x1 },
	{ 0x20c, 0x1 },
	{ 0x210, 0x1 },
	{ 0x214, 0x5 },
	{ 0x218, 0x3 },
	{ 0x21c, 0x1 },
	{ 0x220, 0x1 },
	{ 0x224, 0x1 },
	{ 0x228, 0x6 },
};

static const struct mt6761_smi_pair mt6761_smi_config_2[] = {
	{ 0x24, 0x370223 },
	{ 0x40, 0x1 },
};

static const struct mt6761_smi_pair mt6761_smi_scenario_2[] = {
	{ 0x200, 0x16 },
	{ 0x204, 0x14 },
	{ 0x208, 0x2 },
	{ 0x20c, 0x2 },
	{ 0x210, 0x2 },
	{ 0x214, 0x4 },
	{ 0x218, 0x4 },
	{ 0x21c, 0x2 },
	{ 0x220, 0x2 },
	{ 0x224, 0x4 },
	{ 0x228, 0x2 },
	{ 0x22c, 0x2 },
	{ 0x230, 0x4 },
	{ 0x234, 0x4 },
	{ 0x238, 0x4 },
	{ 0x23c, 0x4 },
	{ 0x240, 0x4 },
	{ 0x244, 0x2 },
	{ 0x248, 0x2 },
	{ 0x24c, 0x2 },
	{ 0x250, 0x2 },
	{ 0x254, 0x4 },
	{ 0x258, 0x4 },
	{ 0x25c, 0x4 },
};

static const struct mt6761_smi_pair mt6761_smi_config_3[] = {
	{ 0x100, 0xb },
	{ 0x228, 0xc30c30c },
	{ 0x308, 0x30c30c },
	{ 0x310, 0x30c30c },
	{ 0x318, 0x30c30c },
	{ 0x320, 0x30c30c },
	{ 0x444, 0x1 },
};

static const struct mt6761_smi_pair mt6761_smi_scenario_3[] = {
	{ 0x220, 0x4 },
	{ 0x0, 0x0 },
	{ 0x0, 0x0 },
};

static const unsigned int mt6761_smi_port_count[] = { 8, 11, 24 };

static inline int mt6761_smi_policy_init(struct mt6761_smi_policy *policy,
					unsigned int id)
{
	static const struct mt6761_smi_pair * const initial[] = {
		mt6761_smi_scenario_0, mt6761_smi_scenario_1,
		mt6761_smi_scenario_2, mt6761_smi_scenario_3,
	};
	static const unsigned int count[] = { 8, 11, 24, 3 };
	unsigned int i;

	if (!policy || id > MT6761_SMI_COMMON_ID)
		return -EINVAL;
	policy->id = id;
	policy->scenario_count = count[id];
	for (i = 0; i < count[id]; i++)
		policy->scenario[i] = initial[id][i];
	return 0;
}

static inline int mt6761_smi_policy_apply(struct regmap *map,
				const struct mt6761_smi_policy *policy)
{
	static const struct mt6761_smi_pair * const config[] = {
		mt6761_smi_config_0, mt6761_smi_config_1,
		mt6761_smi_config_2, mt6761_smi_config_3,
	};
	static const unsigned int count[] = { 7, 2, 2, 7 };
	static const unsigned int scenario_count[] = { 8, 11, 24, 3 };
	unsigned int i;
	int ret;

	if (!map || !policy || policy->id > MT6761_SMI_COMMON_ID ||
	    policy->scenario_count != scenario_count[policy->id])
		return -EINVAL;
	for (i = 0; i < count[policy->id]; i++) {
		ret = regmap_write(map, config[policy->id][i].offset,
				   config[policy->id][i].value);
		if (ret)
			return ret;
	}
	/* Counted entries deliberately preserve the two stock offset0 writes. */
	for (i = 0; i < policy->scenario_count; i++) {
		ret = regmap_write(map, policy->scenario[i].offset,
				   policy->scenario[i].value);
		if (ret)
			return ret;
	}
	mb();
	return 0;
}

static inline int mt6761_smi_command_groups(struct regmap *map, unsigned int id)
{
	unsigned int port;
	int ret;

	if (!map || id >= MT6761_SMI_COMMON_ID)
		return -EINVAL;
	if (id != 0)
		return 0;
	for (port = 0; port < 5; port++) {
		ret = regmap_write_bits(map, 0x380 + port * 4, 2, 2);
		if (ret)
			return ret;
	}
	return 0;
}

static inline int mt6761_smi_validate_mmu(unsigned int id,
				      unsigned int mask, const unsigned char *bank)
{
	unsigned int port, count;

	if (!bank || id >= MT6761_SMI_COMMON_ID)
		return -EINVAL;
	count = mt6761_smi_port_count[id];
	if (mask & ~GENMASK(count - 1, 0))
		return -EINVAL;
	for (port = 0; port < count; port++)
		if ((mask & BIT(port)) && bank[port])
			return -EOPNOTSUPP;
	return 0;
}

static inline int mt6761_smi_config_mmu(struct regmap *map, unsigned int id,
				      unsigned int mask, const unsigned char *bank)
{
	unsigned int port, count;
	int ret;

	if (!map)
		return -EINVAL;
	ret = mt6761_smi_validate_mmu(id, mask, bank);
	if (ret)
		return ret;
	count = mt6761_smi_port_count[id];
	/* The fitted M4U controls bit0 only. Preserve QoS and all other fields. */
	for (port = 0; port < count; port++) {
		ret = regmap_write_bits(map, 0x380 + port * 4, 1, !!(mask & BIT(port)));
		if (ret)
			return ret;
	}
	mb();
	return 0;
}

static inline unsigned int mt6761_smi_ostd_value(unsigned int request)
{
	return request ? (request > 63 ? 63 : request) : 1;
}

static inline unsigned int mt6761_smi_legacy_bwl_value(unsigned int bwl, bool soft)
{
	return (soft ? 0x1000 : 0x3000) | (bwl & 0xfff);
}

#endif
