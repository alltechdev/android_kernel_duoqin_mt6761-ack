// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 shared connectivity power, mandatory STP and WMT patch negotiation. */
#ifdef __KERNEL__
#include <linux/err.h>
#endif
#include "mt6761-wmt-link.h"

static void wmt_packet(void *context, u8 channel, const u8 *data, unsigned int len)
{
	struct mt6761_wmt_link *w = context;

	if (!smp_load_acquire(&w->negotiated) &&
	    mt6761_wmt_session_packet(&w->session, channel, data, len))
		return;
	w->upper.packet(w->upper.context, channel, data, len);
}

static void wmt_writable(void *context)
{
	struct mt6761_wmt_link *w = context;

	if (smp_load_acquire(&w->negotiated))
		w->upper.writable(w->upper.context);
}

static void wmt_fault(void *context, int error)
{
	struct mt6761_wmt_link *w = context;

	mt6761_wmt_session_fault(&w->session, error);
	w->upper.fault(w->upper.context, error);
}

static int wmt_select(void *context, const struct mt6761_wmt_versions *versions,
		      const struct mt6761_wmt_patch **patches, unsigned int *count)
{
	struct mt6761_wmt_link *w = context;

	return mt6761_wmt_patch_select(&w->power.bundle, versions, patches, count);
}

static int wmt_raw_tx(void *context, const u8 *data, unsigned int len)
{
	struct mt6761_wmt_link *w = context;

	return mt6761_btif_write_data(w->port, data, len);
}

int mt6761_wmt_link_stop(struct mt6761_wmt_link *w)
{
	int ret;

	if (w->transport) {
		ret = mt6761_stp_transport_destroy(w->transport);
		if (ret)
			return ret;
		w->transport = NULL;
		w->negotiated = false;
	}
	if (w->power.held || w->power.ready) {
		ret = mt6761_consys_power_off(&w->power);
		if (ret)
			return ret;
	}
	w->port = NULL;
	w->unwind_error = 0;
	return 0;
}

int mt6761_wmt_link_start(struct mt6761_wmt_link *w, struct mt6761_btif_port *port,
			   const struct mt6761_stp_client *upper, bool dma)
{
	const struct mt6761_stp_client client = {
		.context = w, .packet = wmt_packet, .writable = wmt_writable, .fault = wmt_fault,
	};
	struct mt6761_wmt_boot boot = {
		.context = w, .select = wmt_select, .raw = wmt_raw_tx,
	};
	struct mt6761_stp_transport *link;
	int ret;

	if (IS_ERR_OR_NULL(port) || !upper || !upper->packet || !upper->writable || !upper->fault)
		return -EINVAL;
	if (w->port || w->transport || w->power.held || w->power.ready)
		return -EBUSY;
	w->port = port;
	w->upper = *upper;
	mt6761_wmt_session_init(&w->session);
	ret = mt6761_consys_power_on(&w->power);
	if (ret)
		goto unwind;
	link = mt6761_stp_transport_create(port, &client);
	if (IS_ERR(link)) {
		ret = PTR_ERR(link);
		goto unwind;
	}
	w->transport = link;
	ret = mt6761_stp_transport_open(link, w->power.res.dev, dma);
	if (ret)
		goto unwind;
	boot.link = link;
	ret = mt6761_wmt_session_bootstrap(&w->session, &boot);
	if (ret)
		goto unwind;
	smp_store_release(&w->negotiated, true);
	return 0;

unwind:
	w->unwind_error = mt6761_wmt_link_stop(w);
	return ret;
}
