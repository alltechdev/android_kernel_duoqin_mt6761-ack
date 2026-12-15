/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 CM4 wire layout from MediaTek MT6761 LK mt_scp.c and Linux 4.19
 * drivers/misc/mediatek/scp/{include/scp.h,cm4/scp_{ipi,helper}.h}.
 * Convert the little-endian TCM words with readl() before validation.
 */
#ifndef MT6761_SCP_ABI_H
#define MT6761_SCP_ABI_H

#include <linux/types.h>

#define CM4_TCM_SIZE		0x40000
#define CM4_DESCRIPTOR		0x400
#define CM4_RTOS_OFFSET		0x800
#define CM4_SLOT_SIZE		288
#define CM4_TX_OFFSET		(CM4_RTOS_OFFSET - CM4_SLOT_SIZE)
#define CM4_RX_OFFSET		(CM4_TX_OFFSET - CM4_SLOT_SIZE)
#define CM4_PAYLOAD_MAX		(CM4_SLOT_SIZE - 16)

enum cm4_ipi {
	CM4_SENSOR = 8,
	CM4_READY = 12,
	CM4_CHRE = 24,
	CM4_CHREX = 25,
	CM4_ERROR_INFO = 31,
	CM4_SENSOR_INIT = 34,
	CM4_IPI_COUNT = 35,
};

static inline bool cm4_valid_message(u32 id, u32 length)
{
	if (!id || id >= CM4_IPI_COUNT || length > CM4_PAYLOAD_MAX)
		return false;

	return id != CM4_READY || length >= sizeof(u32);
}

/* sensorHub/inc_v1/SCP_sensorHub.h places action and event after type. */
static inline bool cm4_sensor_initialized(u32 length, u32 first_word)
{
	return length >= 3 && length <= 48 && ((first_word >> 8) & 0xffff) == 6;
}

/* LK computes this from the original loader words before updating them. */
static inline u32 cm4_cache_bytes(u32 control)
{
	return 4096U << ((control >> 8) & 3);
}

/* Only check the initial copy. Never follow the optional DRAM pointers. */
static inline bool cm4_valid_copy(u32 base, u32 loader, u32 loader_len,
				  u32 firmware, u32 copy_len, u32 icache, u32 dcache)
{
	u32 capacity = CM4_TCM_SIZE - CM4_RTOS_OFFSET -
		       cm4_cache_bytes(icache) - cm4_cache_bytes(dcache);

	return base && base <= 0xffffffffU - (CM4_TCM_SIZE - 1) &&
	       loader == base && loader_len == 0x438 &&
	       firmware == base + CM4_RTOS_OFFSET && copy_len == capacity;
}

#endif
