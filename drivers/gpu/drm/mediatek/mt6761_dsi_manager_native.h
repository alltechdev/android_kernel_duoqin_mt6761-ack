/* SPDX-License-Identifier: GPL-2.0-only */
#include "mt6761_manager.h"

/* Component unbind runs only after the master disconnects the manager. */
struct mutex *mt6761_manager_transfer_lock(struct device *host)
{
	struct mtk_dsi *dsi = dev_get_drvdata(host);

	if (!dsi || dsi->driver_data != &mt6761_dsi_driver_data)
		return NULL;
	return &dsi->transfer_lock;
}
