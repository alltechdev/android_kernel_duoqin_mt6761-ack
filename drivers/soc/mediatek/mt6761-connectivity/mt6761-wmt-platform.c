// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 fixed SoC transport suppliers and shared WLAN power ownership. */
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/inetdevice.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mt6761-bt-power.h>
#include <linux/workqueue.h>

#include "mt6761-bt.h"
#include "mt6761-gps.h"
#include "mt6761-wmt-wifi.h"
#include "../mt6761-idc.h"
#include "mt6761-wifi-fwdl.h"
#include "mt6761-wifi-event.h"
#include "mt6761-wifi-cfg80211.h"
#include "mt6761-wifi-nvram.h"
#include "mt6761-ap-settings.h"
#include "mt6761-ap-peer.h"
#include "mt6761-ap-data.h"
#include "mt6761-ap-keys.h"
#include "mt6761-ap-rx.h"

struct f21_ap_tx {
	u8 *frame;
	size_t len;
	unsigned long deadline;
	u64 cookie;
	u16 sn;
	u8 pid;
	u8 wtbl;
	bool peer_reply;
};

struct f21_sap {
	struct mt6761_ap_clients clients;
	struct mt6761_ap_data data;
	struct sk_buff *early_eapol[MT6761_SAP_PEERS];
	u8 early_count;
	struct mt6761_ap_keys keys;
	u32 generation;
	unsigned long peer_deadline[MT6761_SAP_PEERS];
	u8 response[MT6761_SAP_PEERS];
	struct delayed_work peer_timeout;
	bool peer_fault;
	struct f21_ap_tx pending[8];
	struct delayed_work timeout;
	u64 cookie;
	struct mt6761_ap_settings settings;
	struct completion granted;
	struct delayed_work release;
	unsigned long deadline;
	int result;
	u8 token;
	bool requested;
	bool pm_created;
	bool running;
};

/* gen4m os/linux/include/gl_os.h, WAKE_LOCK_RX_TIMEOUT */
#define F21_AWAKE_MS	300
/* gen4m include/config.h, CFG_BEACON_TIMEOUT_FILTER_DURATION_DEFAULT_VALUE */
#define F21_BEACON_FILTER_MS	2000
/* gen4m include/wsys_cmd_handler_fw.h, BEACON_TIMEOUT_REASON_HIGH_PER */
#define F21_BEACON_HIGH_PER	14
#define F21_FILTER_TRIES	5
#define F21_REFUSALS	3
/* What the chip still holds */
#define F21_OUT_COMMANDS	BIT(0)
#define F21_OUT_FRAMES	BIT(1)
#define F21_OUT_REPORT	BIT(2)

enum f21_join_state {
	F21_IDLE,
	F21_WAIT_CHANNEL,
	F21_WAIT_AUTH,
	F21_WAIT_ASSOC,
	F21_WAIT_PEER,
	F21_CONNECTED,
};

struct f21_join {
	enum f21_join_state state;
	struct mt6761_wifi_ap ap;
	struct mt6761_wifi_link link;
	struct mt6761_wifi_port port;
	u8 *response;
	size_t response_len;
	bool no_encrypt;
	u64 connected_at;
	ktime_t heard;
	u64 rx_bytes;
	u32 rx_packets;
	u16 rx_rate;
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	unsigned long deadline;
	u8 peer_seq;
	u8 pid;
	u8 token;
	bool granted;
	bool pm_link;
	bool tim_present;
	enum mt6761_wifi_ps profile;
	u32 beacons;
};

struct f21_conn {
	struct mt6761_wmt_link link;
	struct mt6761_btif_port *port;
	struct mt6761_wmt_wifi wifi;
	struct mt6761_wifi_hif *hif;
	struct mt6761_wifi_pdma pdma;
	struct mutex gps_rx;
	struct mt6761_gps *gps;
	struct mutex power_lock;
	struct mutex lock;
	struct wiphy *wiphy;
	struct net_device *netdev;
	struct cfg80211_scan_request *scan_req;
	struct wiphy_work pno_stopped;
	u64 pno_id;
	u32 pno_reported;
	u8 pno_token;
	bool pno_active;
	bool pno_pending;
	struct sk_buff_head tx_queue;
	struct work_struct tx_work;
	struct work_struct groups_work;
	struct f21_join join;
	/* System sleep: frames wait, and the firmware has filters to take back. */
	bool asleep;
	bool filtered;
	u8 filter_tries;
	u8 frame_refusals;
	u8 command_refusals;
	u8 report_misses;
	bool settling;
	struct delayed_work filter_work;
	struct delayed_work beacon_work;
	struct delayed_work join_timeout;
	bool join_fault;
	u8 pid;
	struct mt6761_wifi_peer ap;
	bool station_up;
	bool sap_up;
	struct f21_sap sap;
	bool station_power;
	u8 board_addr[ETH_ALEN];
	u8 nvram[MT6761_WIFI_NVRAM_BYTES];
	u32 reported;
	u32 rate_sets;
	struct completion writable;
	struct work_struct service;
	struct delayed_work roc_timeout;
	struct ieee80211_channel *roc_channel;
	unsigned long roc_deadline;
	u64 roc_cookie;
	u32 roc_duration;
	bool roc_ready;
	struct delayed_work scan_timeout;
	unsigned long scan_deadline;
	atomic_t pending;
	u32 tx_done[MT6761_WIFI_RINGS];
	u32 rx_events;
	u32 rx_invalid;
	u32 rx_data;
	u32 rx_bss;
	u8 sequence;
	u8 scan_id;
	u8 scan_channels;
	bool servicing;
	bool n9_stopping;
	/* Command ring and sleep marker as found before the N9 power command. */
	struct {
		u32 cpu;
		u32 dma;
		u32 marker;
	} n9_ring;
	struct mutex bt_rx;
	struct mt6761_bt_client bt;
	bool gps_cleanup;
	enum mt6761_wifi_ps requested_ps;
	bool shutdown;
};

static int f21_wifi_probe(struct platform_device *pdev)
{
	struct mt6761_wifi_hif *h;
	int ret;

	h = devm_kzalloc(&pdev->dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	ret = mt6761_wifi_hif_get(pdev, h);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "AXI resources unavailable\n");
	/* The interrupt is armed with the function. Received data holds the phone awake. */
	ret = devm_device_init_wakeup(&pdev->dev);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, h);
	dev_info(&pdev->dev, "AXI DMA pool and IRQ %d ready\n", h->irq);
	return 0;
}

static const struct of_device_id f21_wifi_match[] = {
	{ .compatible = "mediatek,mt6761-wifi" },
	{}
};

static struct platform_driver f21_wifi_driver = {
	.probe = f21_wifi_probe,
	.driver = {
		.name = "mt6761-wifi",
		.of_match_table = f21_wifi_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(f21_wifi_driver);

static void f21_packet(void *data, u8 channel, const u8 *buf, unsigned int len)
{
	struct f21_conn *c = data;

	if (channel == MT6761_STP_GPS) {
		mutex_lock(&c->gps_rx);
		if (c->gps)
			mt6761_gps_receive(c->gps, buf, len);
		mutex_unlock(&c->gps_rx);
		return;
	}
	if (channel == MT6761_STP_BT) {
		mutex_lock(&c->bt_rx);
		if (c->bt.context) {
			c->bt.receive(c->bt.context, buf, len);
			mutex_unlock(&c->bt_rx);
			return;
		}
		mutex_unlock(&c->bt_rx);
	}
	if (channel == MT6761_STP_COEX) {
		int ret = mt6761_idc_receive(MT6761_IDC_WMT, c, buf, len);

		if (ret && ret != -ENOMSG && ret != -ENETDOWN)
			dev_warn_ratelimited(c->link.power.res.dev, "IDC event rejected: %d\n", ret);
		return;
	}
	if (!mt6761_wmt_wifi_packet(&c->wifi, channel, buf, len))
		dev_dbg_ratelimited(c->link.power.res.dev, "unclaimed STP channel %u\n", channel);
}

static void f21_writable(void *data)
{
	struct f21_conn *c = data;

	complete(&c->writable);
	mutex_lock(&c->gps_rx);
	if (c->gps)
		mt6761_gps_writable(c->gps);
	mutex_unlock(&c->gps_rx);
	mutex_lock(&c->bt_rx);
	if (c->bt.context)
		c->bt.writable(c->bt.context);
	mutex_unlock(&c->bt_rx);
}

static void f21_fault(void *data, int error)
{
	struct f21_conn *c = data;

	mt6761_wmt_wifi_fault(&c->wifi, error);
	mt6761_idc_ready(MT6761_IDC_WMT, c, false);
	mutex_lock(&c->gps_rx);
	if (c->gps)
		mt6761_gps_fault(c->gps, error);
	mutex_unlock(&c->gps_rx);
	mutex_lock(&c->bt_rx);
	if (c->bt.context)
		c->bt.fault(c->bt.context);
	mutex_unlock(&c->bt_rx);
	dev_err_ratelimited(c->link.power.res.dev, "STP transport fault %d\n", error);
}

/* Hard IRQ: the owner may be sleeping in firmware download or teardown. */
static void f21_schedule(void *data)
{
	struct f21_conn *c = data;

	atomic_set(&c->pending, 1);
	schedule_work(&c->service);
}

/* cfg80211 queues completion on the wiphy worker. Serialize with ndo_stop. */
static void f21_scan_finish(struct f21_conn *c, bool aborted)
{
	struct cfg80211_scan_info info = { .aborted = aborted };

	lockdep_assert_held(&c->lock);
	if (c->scan_req) {
		cfg80211_scan_done(c->scan_req, &info);
		c->scan_req = NULL;
	}
}

static void f21_roc_expire(struct f21_conn *c)
{
	lockdep_assert_held(&c->lock);
	if (!c->roc_channel)
		return;
	cancel_delayed_work(&c->roc_timeout);
	cfg80211_remain_on_channel_expired(c->netdev->ieee80211_ptr, c->roc_cookie,
					   c->roc_channel, GFP_KERNEL);
	c->roc_channel = NULL;
	c->roc_ready = false;
}

/* Android hostapd starts WPA on the association TX ACK. That ACK can
 * precede N9 activation (event 0x0c). Keep the real TX status, but hold
 * at most one EAPOL frame per peer until activation. The existing two
 * second peer timeout, peer removal and role teardown retire this slot.
 */
static void f21_sap_drop_eapol(struct f21_conn *c, u8 index)
{
	struct sk_buff *skb = c->sap.early_eapol[index];

	if (skb) {
		c->sap.early_eapol[index] = NULL;
		c->sap.early_count--;
		c->netdev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
	}
}

static bool f21_sap_defer_eapol(struct f21_conn *c, struct sk_buff *skb)
{
	struct f21_sap *ap = &c->sap;
	struct mt6761_ap_peer *peer;
	u8 wtbl, index;

	lockdep_assert_held(&c->lock);
	if (!c->sap_up || !ap->running || ap->peer_fault ||
	    mt6761_ap_eth_check(skb->data, skb->len) != 1 ||
	    !ether_addr_equal(skb->data + ETH_ALEN, c->netdev->dev_addr))
		return false;
	wtbl = mt6761_ap_peer_wtbl(&ap->clients, skb->data);
	if (!wtbl)
		return false;
	index = wtbl - 3;
	peer = &ap->clients.slots[index];
	if (peer->phase != MT6761_PEER_ACTIVATING || !peer->aid ||
	    time_after_eq(jiffies, ap->peer_deadline[index]) || ap->early_eapol[index])
		return false;
	ap->early_eapol[index] = skb;
	ap->early_count++;
	return true;
}

/* Keep ownership in the peer slot until the worker holds the lock again.
 * Removal cannot leave a queued frame behind for a new client at this slot.
 */
static struct sk_buff *f21_sap_ready_eapol(struct f21_conn *c)
{
	struct f21_sap *ap = &c->sap;

	lockdep_assert_held(&c->lock);
	if (!ap->early_count || !c->sap_up || !ap->running || ap->peer_fault)
		return NULL;
	for (unsigned int i = 0; i < ARRAY_SIZE(ap->early_eapol); i++) {
		struct sk_buff *skb = ap->early_eapol[i];

		if (!skb || ap->clients.slots[i].phase != MT6761_PEER_ACTIVE)
			continue;
		if (time_after_eq(jiffies, ap->peer_deadline[i])) {
			f21_sap_drop_eapol(c, i);
			continue;
		}
		ap->early_eapol[i] = NULL;
		ap->early_count--;
		return skb;
	}
	return NULL;
}

/* Protected by the same lock as PDMA service and AP teardown. */
static void f21_sap_complete(struct f21_conn *c, struct f21_ap_tx *tx, bool ack)
{
	lockdep_assert_held(&c->lock);
	cfg80211_mgmt_tx_status(c->netdev->ieee80211_ptr, tx->cookie, tx->frame, tx->len,
				 ack, GFP_KERNEL);
	kfree(tx->frame);
	tx->frame = NULL;
}

static int f21_sap_info(struct f21_conn *c, const struct mt6761_ap_settings *settings);
static int f21_own(struct f21_conn *c, bool driver);
static int f21_stop(struct f21_conn *c);

static unsigned int f21_sap_active(struct f21_sap *ap)
{
	unsigned int count = 0;

	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++)
		if (ap->clients.slots[i].phase == MT6761_PEER_ACTIVE)
			count++;
	return count;
}

/* All N9 submissions below require AXI ownership and the transport mutex.
 * gen4m mgmt/p2p_role_fsm.c updates media state on first join and last
 * leave. Activation is a firmware lifetime event, never port authorization.
 */
static int f21_sap_remove(struct f21_conn *c, struct mt6761_ap_peer *peer)
{
	struct f21_sap *ap = &c->sap;
	bool active = peer->phase == MT6761_PEER_ACTIVE;
	bool visible = peer->aid && peer->phase != MT6761_PEER_REMOVING;
	int ret;

	lockdep_assert_held(&c->lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(ap->pending); i++) {
		struct f21_ap_tx *tx = &ap->pending[i];

		if (tx->frame && tx->wtbl == peer->index + 3)
			f21_sap_complete(c, tx, false);
	}
	f21_sap_drop_eapol(c, peer->index);
	peer->authorized = false;
	if (visible)
		ap->generation++;
	if (ap->data.ports[peer->index].pairwise) {
		ret = mt6761_ap_ccmp(&c->pdma, &c->sequence, &ap->keys, &ap->data,
				      c->netdev->dev_addr, peer, 0, NULL, 0, NULL);
		if (ret) {
			/* Do not release a slot that still has a live PTK. */
			peer->phase = MT6761_PEER_REMOVING;
			ap->peer_fault = true;
			return ret;
		}
	}
	mt6761_ap_data_remove(&ap->data, peer->index);
	ret = mt6761_ap_peer_remove(peer, mt6761_wifi_peer_submit, &c->pdma, &c->sequence);
	if (!ret && active && !f21_sap_active(ap))
		ret = f21_sap_info(c, &ap->settings);
	if (ret)
		ap->peer_fault = true;
	return ret;
}

static void f21_sap_arm_peer(struct f21_sap *ap, struct mt6761_ap_peer *peer)
{
	ap->peer_deadline[peer->index] = jiffies + 2 * HZ;
	queue_delayed_work(system_wq, &ap->peer_timeout, msecs_to_jiffies(250));
}

static void f21_sap_peer_timeout(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn,
					   sap.peer_timeout);
	struct f21_sap *ap = &c->sap;
	bool pending = false, owned = false;

	mutex_lock(&c->lock);
	if (!c->servicing || c->shutdown || !ap->running)
		goto out;
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++) {
		struct mt6761_ap_peer *peer = &ap->clients.slots[i];

		if (peer->phase == MT6761_PEER_FREE || peer->phase == MT6761_PEER_ACTIVE)
			continue;
		if (time_before(jiffies, ap->peer_deadline[i])) {
			pending = true;
			continue;
		}
		if (!owned && f21_own(c, true))
			goto fail;
		owned = true;
		if (f21_sap_remove(c, peer))
			goto fail;
	}
	if (owned && f21_own(c, false))
		goto fail;
	if (pending)
		queue_delayed_work(system_wq, &ap->peer_timeout, msecs_to_jiffies(250));
	goto out;
fail:
	f21_stop(c);
out:
	mutex_unlock(&c->lock);
}

static void f21_sap_rx(struct f21_conn *c, const struct mt6761_wifi_bss *rx)
{
	struct f21_sap *ap = &c->sap;
	const u8 *local = c->netdev->dev_addr;
	struct mt6761_ap_peer *peer;
	struct mt6761_ap_rx req;
	bool leave;
	u8 wtbl;
	int ret;

	if (rx->channel != ap->settings.channel || rx->length < 24)
		return;
	/* hostapd handles discovery before a client record exists. */
	if (rx->frame[0] == 0x40 || rx->frame[0] == 0xd0) {
		static const u8 broadcast[6] = { 255, 255, 255, 255, 255, 255 };
		bool probe = rx->frame[0] == 0x40;

		if ((memcmp(rx->frame + 4, local, 6) && memcmp(rx->frame + 4, broadcast, 6)) ||
		    (memcmp(rx->frame + 16, local, 6) &&
		     (!probe || memcmp(rx->frame + 16, broadcast, 6))) ||
		    (probe ? !mt6761_wifi_ies_valid(rx->frame, 24, rx->length) :
			     rx->length < 26))
			return;
		cfg80211_rx_mgmt(c->netdev->ieee80211_ptr, 2407 + 5 * rx->channel,
				 mt6761_wifi_rcpi_mbm(rx->rcpi) / 100, rx->frame, rx->length, 0);
		return;
	}
	if (mt6761_ap_rx_validate(&req, &ap->settings, local, rx->frame, rx->length))
		return;
	wtbl = mt6761_ap_peer_wtbl(&ap->clients, req.addr);
	peer = wtbl ? &ap->clients.slots[wtbl - 3] : NULL;
	leave = req.subtype == 10 || req.subtype == 12;
	if (req.subtype == 11) {
		if (peer)
			return;
		ret = mt6761_ap_peer_auth(&ap->clients, local, req.addr, rx->rcpi,
					   &ap->settings.rates, mt6761_wifi_peer_submit,
					   &c->pdma, &c->sequence, &peer);
		if (ret)
			return;
	} else if (!peer) {
		return;
	} else if (!leave) {
		if (peer->phase != MT6761_PEER_AUTHENTICATED)
			return;
		ret = mt6761_ap_peer_assoc(peer, req.ies, req.ies_len, req.listen,
					    rx->rcpi, req.qos);
		if (ret < 0) {
			f21_sap_remove(c, peer);
			return;
		}
		peer->ht = req.ht;
	}
	if (!leave) {
		ap->response[peer->index] = req.subtype == 11 ? 11 : req.subtype + 1;
		f21_sap_arm_peer(ap, peer);
	}
	if (!cfg80211_rx_mgmt(c->netdev->ieee80211_ptr, 2407 + 5 * rx->channel,
			      mt6761_wifi_rcpi_mbm(rx->rcpi) / 100, rx->frame, rx->length, 0) ||
	    leave)
		f21_sap_remove(c, peer);
}

static void f21_sap_flush(struct f21_conn *c)
{
	cancel_delayed_work(&c->sap.timeout);
	cancel_delayed_work(&c->sap.peer_timeout);
	for (unsigned int i = 0; i < ARRAY_SIZE(c->sap.early_eapol); i++)
		f21_sap_drop_eapol(c, i);
	for (unsigned int i = 0; i < ARRAY_SIZE(c->sap.pending); i++)
		if (c->sap.pending[i].frame)
			f21_sap_complete(c, &c->sap.pending[i], false);
}

static void f21_sap_timeout(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn, sap.timeout);
	unsigned long now, delay = MAX_JIFFY_OFFSET;

	mutex_lock(&c->lock);
	now = jiffies;
	for (unsigned int i = 0; i < ARRAY_SIZE(c->sap.pending); i++) {
		struct f21_ap_tx *tx = &c->sap.pending[i];

		if (!tx->frame)
			continue;
		if (time_after_eq(now, tx->deadline)) {
			if (tx->peer_reply) {
				/* A completion can no longer advance this peer. */
				if (c->sap.clients.slots[tx->wtbl - 3].aid)
					c->sap.generation++;
				c->sap.clients.slots[tx->wtbl - 3].phase = MT6761_PEER_REMOVING;
				c->sap.peer_deadline[tx->wtbl - 3] = now;
				mod_delayed_work(system_wq, &c->sap.peer_timeout, 0);
			}
			f21_sap_complete(c, tx, false);
		} else
			delay = min(delay, tx->deadline - now);
	}
	if (delay != MAX_JIFFY_OFFSET)
		mod_delayed_work(system_wq, &c->sap.timeout, delay);
	mutex_unlock(&c->lock);
}

/* A cookie completion is separate from acceptance into the firmware BSS. */
static void f21_sap_result(struct f21_conn *c, struct f21_ap_tx *tx, bool ack)
{
	struct f21_sap *ap = &c->sap;
	struct mt6761_ap_peer *peer = NULL;
	u8 subtype = tx->frame[0] >> 4;
	bool remove = false;
	int ret;

	if (tx->wtbl >= 3 && tx->wtbl - 3 < MT6761_SAP_PEERS) {
		peer = &ap->clients.slots[tx->wtbl - 3];
		if (peer->phase == MT6761_PEER_FREE || memcmp(peer->addr, tx->frame + 4, 6))
			peer = NULL;
	}
	if (peer && tx->peer_reply) {
		if (!ack || ap->response[peer->index] != subtype ||
		    get_unaligned_le16(tx->frame + (subtype == 11 ? 28 : 26))) {
			remove = true;
		} else {
			if (subtype == 11)
				ret = mt6761_ap_peer_authenticated(peer);
			else
				ret = mt6761_ap_peer_associated(peer, mt6761_wifi_peer_submit,
								&c->pdma, &c->sequence);
			if (ret)
				remove = true;
			else
				f21_sap_arm_peer(ap, peer);
		}
	} else if (peer && (subtype == 10 || subtype == 12)) {
		remove = true;
	}
	f21_sap_complete(c, tx, ack);
	if (remove)
		f21_sap_remove(c, peer);
}

/* gen4m EVENT_TX_DONE carries the MAC sequence separately from the PID. */
static void f21_sap_tx_done(struct f21_conn *c, const struct mt6761_wifi_event *event)
{
	const u8 *done = event->payload;

	if (event->id != 0x0f || event->len < 8 || !c->sap.running)
		return;
	for (unsigned int i = 0; i < ARRAY_SIZE(c->sap.pending); i++) {
		struct f21_ap_tx *tx = &c->sap.pending[i];

		if (tx->frame && tx->pid == done[0] && tx->wtbl == done[4] &&
		    tx->sn == get_unaligned_le16(done + 2)) {
			f21_sap_result(c, tx, !done[1] && !(tx->frame[4] & 1) &&
					 time_before(jiffies, tx->deadline));
			return;
		}
	}
}

static void f21_sap_event(struct f21_conn *c, const struct mt6761_wifi_event *event)
{
	struct f21_sap *ap = &c->sap;
	int ms;

	if (!ap->requested || ap->result != -EINPROGRESS ||
	    time_after_eq(jiffies, ap->deadline))
		return;
	ms = mt6761_wifi_channel_grant(event, ap->token, ap->settings.channel,
				       MT6761_SAP_MS, MT6761_CH_GO_START_BSS);
	if (ms == -ENOENT || ms == -ENOMSG)
		return;
	if (ms > 0)
		ap->deadline = jiffies + msecs_to_jiffies(ms);
	ap->result = ms > 0 ? 0 : ms;
	complete(&ap->granted);
}

/* PDMA already owns AXI here. A late or unrelated grant must not extend a dwell. */
static void f21_roc_event(struct f21_conn *c, const struct mt6761_wifi_event *event)
{
	unsigned long delay;
	int ms;

	if (!c->roc_channel || c->roc_ready || time_after_eq(jiffies, c->roc_deadline))
		return;
	ms = mt6761_wifi_roc_grant(event, c->roc_cookie, c->roc_channel->hw_value,
				    c->roc_duration);
	if (ms == -ENOENT || ms == -ENOMSG)
		return;
	if (ms < 0) {
		dev_warn(c->hif->dev, "WLAN channel grant rejected: %d\n", ms);
		delay = 0;
	} else {
		delay = msecs_to_jiffies(ms);
		c->roc_ready = true;
		cfg80211_ready_on_channel(c->netdev->ieee80211_ptr, c->roc_cookie,
					   c->roc_channel, ms, GFP_KERNEL);
		dev_info(c->hif->dev, "WLAN channel %u granted for %d ms\n",
			 c->roc_channel->hw_value, ms);
	}
	c->roc_deadline = jiffies + delay;
	mod_delayed_work(system_wq, &c->roc_timeout, delay);
}

/* The transport mutex serializes cfg80211, the IRQ worker and timeouts.
 * Never retain pointers into a borrowed RX descriptor or a cfg80211 IE.
 */
static void f21_join_finish(struct f21_conn *c, u16 status, u16 reason, bool local)
{
	struct f21_join *j = &c->join;

	lockdep_assert_held(&c->lock);
	if (j->state == F21_IDLE)
		return;
	cancel_delayed_work(&c->join_timeout);
	cancel_delayed_work(&c->beacon_work);
	netif_tx_disable(c->netdev);
	netif_carrier_off(c->netdev);
	skb_queue_purge(&c->tx_queue);
	if (j->state == F21_CONNECTED)
		cfg80211_disconnected(c->netdev, reason, NULL, 0, local, GFP_KERNEL);
	else
		cfg80211_connect_result(c->netdev, j->ap.bssid, NULL, 0, NULL, 0,
					status ?: WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
	kfree(j->response);
	kfree(j->ap.ies);
	memset(j, 0, sizeof(*j));
}

/* AXI is already owned. Request a full transport stop on cleanup failure
 * after returning from the PDMA callback, never from inside it.
 */
static void f21_join_abort(struct f21_conn *c, u16 status, u16 reason, bool local)
{
	struct f21_join *j = &c->join;

	lockdep_assert_held(&c->lock);
	if (j->state == F21_IDLE)
		return;
	if (j->state == F21_CONNECTED) {
		netdev_info(c->netdev, "link ended: %u beacons, %u packets delivered, PM sent %u\n",
			    j->beacons, j->rx_packets, j->pm_link);
		if (j->port.group &&
		    mt6761_wifi_station_ccmp(&c->pdma, &c->sequence, j->ap.bssid,
					      false, j->port.group_index, NULL, 0))
			c->join_fault = true;
		if (j->port.pairwise &&
		    mt6761_wifi_station_ccmp(&c->pdma, &c->sequence, j->ap.bssid,
					      true, 0, NULL, 0))
			c->join_fault = true;
		if (j->profile != MT6761_WIFI_CAM &&
		    mt6761_wifi_pm_profile(&c->pdma, &c->sequence, MT6761_WIFI_CAM))
			c->join_fault = true;
		if (mt6761_wifi_pm_link(&c->pdma, &c->sequence, 0, 0, 0))
			c->join_fault = true;
	}
	if (j->state >= F21_WAIT_PEER && mt6761_wifi_station_link(&c->pdma, &c->sequence, NULL))
		c->join_fault = true;
	if (j->state >= F21_WAIT_AUTH && mt6761_wifi_station_peer(&c->pdma, &c->sequence, NULL))
		c->join_fault = true;
	if ((j->granted || j->state == F21_WAIT_CHANNEL) &&
	    mt6761_wifi_roc(&c->pdma, &c->sequence, j->token, 0, 0))
		c->join_fault = true;
	f21_join_finish(c, status, reason, local);
}

static u8 f21_next_pid(struct f21_conn *c)
{
	c->pid = c->pid % 127 + 1;
	return c->pid;
}

static void f21_join_event(struct f21_conn *c, const struct mt6761_wifi_event *msg)
{
	struct f21_join *j = &c->join;
	int ret;

	if (j->state == F21_WAIT_CHANNEL) {
		ret = mt6761_wifi_join_grant(msg, j->token, j->link.channel);
		if (ret == -ENOENT || ret == -ENOMSG)
			return;
		if (ret <= 10 || time_after_eq(jiffies, j->deadline))
			goto failed;
		j->granted = true;
		j->deadline = jiffies + msecs_to_jiffies(ret - 10);
		mod_delayed_work(system_wq, &c->join_timeout, msecs_to_jiffies(ret - 10));
		ret = mt6761_wifi_station_peer(&c->pdma, &c->sequence, &j->ap);
		if (ret)
			goto failed;
		j->state = F21_WAIT_AUTH;
		j->pid = f21_next_pid(c);
		ret = mt6761_wifi_station_auth(&c->pdma, j->pid, c->netdev->dev_addr, &j->ap);
		if (ret)
			goto failed;
		netdev_info(c->netdev, "join granted, authentication queued\n");
	} else if (j->state == F21_WAIT_AUTH || j->state == F21_WAIT_ASSOC) {
		if (mt6761_wifi_mgmt_done(msg, j->pid) == -EIO)
			goto failed;
	} else if (j->state == F21_WAIT_PEER) {
		if (mt6761_wifi_peer_active(msg, j->peer_seq, j->ap.bssid))
			return;
		if (time_after_eq(jiffies, j->deadline))
			goto failed;
		/* gen4m aisFsmRunEventJoinTimeout releases the channel in
		 * NORMAL_TR. Keep the grant through the first beacon exchange.
		 */
		j->state = F21_CONNECTED;
		j->connected_at = ktime_get_boottime_seconds();
		j->heard = ktime_get_boottime();
		c->ap = (struct mt6761_wifi_peer){ .wlan_idx = 3, .own_mac = 1 };
		cfg80211_connect_result(c->netdev, j->ap.bssid, j->link.extra,
					j->link.extra_len, j->response, j->response_len,
					WLAN_STATUS_SUCCESS, GFP_KERNEL);
		kfree(j->response);
		j->response = NULL;
		j->response_len = 0;
		netif_carrier_on(c->netdev);
		netif_wake_queue(c->netdev);
		netdev_info(c->netdev, "station activated\n");
	}
	return;
failed:
	f21_join_abort(c, 0, 0, true);
}

static void f21_join_reply(struct f21_conn *c, const struct mt6761_wifi_bss *rx)
{
	struct f21_join *j = &c->join;
	const u8 *addr = c->netdev->dev_addr;
	int ret;

	if (j->state == F21_CONNECTED && (rx->frame[0] == 0xa0 || rx->frame[0] == 0xc0) &&
	    rx->channel == j->link.channel && rx->length >= 26 &&
	    ether_addr_equal(rx->frame + 4, addr) &&
	    ether_addr_equal(rx->frame + 10, j->ap.bssid) &&
	    ether_addr_equal(rx->frame + 16, j->ap.bssid)) {
		pm_wakeup_event(c->hif->dev, F21_AWAKE_MS);
		f21_join_abort(c, 0, get_unaligned_le16(rx->frame + 24), false);
		return;
	}
	if (j->state != F21_WAIT_AUTH && j->state != F21_WAIT_ASSOC)
		return;
	ret = mt6761_wifi_join_reply(rx, addr, j->ap.bssid, j->link.channel,
				      j->state == F21_WAIT_ASSOC, &j->ap.aid);
	if (ret < 0)
		return;
	if (ret > 0 || time_after_eq(jiffies, j->deadline)) {
		f21_join_abort(c, ret, 0, false);
		return;
	}
	j->ap.rcpi = rx->rcpi;
	if (j->state == F21_WAIT_AUTH) {
		j->state = F21_WAIT_ASSOC;
		j->pid = f21_next_pid(c);
		ret = mt6761_wifi_station_assoc(&c->pdma, j->pid, addr, &j->link);
	} else {
		/* PDMA owns the association response until this callback returns. */
		if (j->link.akm && rx->length > 30) {
			j->response_len = rx->length - 30;
			j->response = kmemdup(rx->frame + 30, j->response_len, GFP_KERNEL);
			if (!j->response) {
				f21_join_abort(c, 0, 0, true);
				return;
			}
		}
		j->state = F21_WAIT_PEER;
		ret = mt6761_wifi_station_link(&c->pdma, &c->sequence, &j->link);
		if (!ret)
			ret = mt6761_wifi_station_peer(&c->pdma, &c->sequence, &j->ap);
		j->peer_seq = c->sequence;
	}
	if (ret)
		f21_join_abort(c, 0, 0, true);
}

static void f21_rx_ethernet(struct f21_conn *c, const u8 *frame, size_t bytes)
{
	struct net_device *dev = c->netdev;
	struct f21_join *j = &c->join;
	struct mt6761_ap_peer *peer = NULL;
	struct mt6761_wifi_msdu msdu;
	struct sk_buff *skb;
	bool multicast;
	int ret;

	if (!netif_carrier_ok(dev))
		return;
	if (c->sap_up && c->sap.running && !c->sap.peer_fault) {
		ret = mt6761_ap_data_rx(&c->sap.clients, &c->sap.data, dev->dev_addr,
					c->sap.settings.channel, frame, bytes, &msdu);
		if (!ret)
			peer = &c->sap.clients.slots[msdu.sap_index];
	} else if (c->station_up && j->state == F21_CONNECTED) {
		ret = mt6761_wifi_rx_msdu(frame, bytes, dev->dev_addr, j->ap.bssid,
					   j->link.channel, j->link.akm ? &j->port : NULL,
					   &msdu);
	} else {
		return;
	}
	if (ret) {
		if (ret != -ENOMSG)
			dev->stats.rx_dropped++;
		return;
	}
	skb = netdev_alloc_skb_ip_align(dev, msdu.length);
	if (!skb) {
		dev->stats.rx_dropped++;
		return;
	}
	skb_put_data(skb, msdu.ethernet, msdu.length);
	skb->protocol = eth_type_trans(skb, dev);
	multicast = skb->pkt_type == PACKET_MULTICAST;
	/* The network core accounts for backlog drops in dev_get_stats(). */
	if (netif_rx(skb) == NET_RX_DROP)
		return;
	/* Only what comes from outside may hold the phone awake, never our own commands. */
	pm_wakeup_event(c->hif->dev, F21_AWAKE_MS);
	/* The transport mutex keeps the validated peer alive through delivery. */
	if (peer) {
		peer->rx_packets++;
		peer->rx_bytes += msdu.length;
	} else {
		j->heard = ktime_get_boottime();
		j->rx_packets++;
		j->rx_bytes += msdu.length;
		j->rx_rate = msdu.legacy_rate;
	}
	if (multicast)
		dev->stats.multicast++;
	dev->stats.rx_packets++;
	dev->stats.rx_bytes += msdu.length;
}

/* Like gen4m mgmt/scan.c, defer timing until a beacon from this AP.
 * Probe responses have no TIM. The PDMA callback already owns AXI.
 */
static void f21_join_beacon(struct f21_conn *c, const struct mt6761_wifi_bss *bss)
{
	struct f21_join *j = &c->join;
	const u8 *tim;
	u16 interval;
	u8 dtim = 0;
	int ret;

	lockdep_assert_held(&c->lock);
	if (bss->frame[0] != 0x80 || !ether_addr_equal(j->ap.bssid, bss->frame + 10))
		return;
	j->beacons++;
	if (j->tim_present)
		goto profile;
	interval = get_unaligned_le16(bss->frame + 32);
	if (!interval)
		return;
	tim = cfg80211_find_ie(WLAN_EID_TIM, bss->frame + 36, bss->length - 36);
	if (tim) {
		if (tim[1] < 4 || !tim[3] || tim[2] >= tim[3])
			return;
		dtim = tim[3];
	} else if (j->pm_link) {
		/* CAM timing is already set. Retry when the AP supplies a TIM. */
		return;
	}
	ret = mt6761_wifi_pm_link(&c->pdma, &c->sequence, j->ap.aid, interval, dtim);
	if (ret) {
		dev_warn_ratelimited(c->hif->dev, "beacon timing submit: %d\n", ret);
		return;
	}
	j->pm_link = true;
	j->tim_present = !!dtim;
	netdev_info(c->netdev, "beacon timing queued: interval %u DTIM %u\n", interval, dtim);
profile:
	if (j->tim_present && j->profile != c->requested_ps) {
		ret = mt6761_wifi_pm_profile(&c->pdma, &c->sequence, c->requested_ps);
		if (!ret)
			j->profile = c->requested_ps;
		else
			dev_warn_ratelimited(c->hif->dev, "station power profile: %d\n", ret);
	}
}

/*
 * gen4m nic/nic_cmd_event.c nicEventBeaconTimeout: the firmware has lost the
 * access point. Data from it within the last two seconds outweighs that.
 */
static void f21_beacon_event(struct f21_conn *c, const struct mt6761_wifi_event *msg)
{
	struct f21_join *j = &c->join;

	if (msg->id != 0x13 || msg->len < 2 || msg->payload[0] || j->state != F21_CONNECTED)
		return;
	if (msg->payload[1] != F21_BEACON_HIGH_PER &&
	    ktime_ms_delta(ktime_get_boottime(), j->heard) < F21_BEACON_FILTER_MS) {
		/* The firmware may say it only once. Look again a little later than needed. */
		pm_wakeup_event(c->hif->dev, F21_BEACON_FILTER_MS + F21_AWAKE_MS);
		mod_delayed_work(system_freezable_wq, &c->beacon_work,
				 msecs_to_jiffies(F21_BEACON_FILTER_MS + 100));
		return;
	}
	netdev_info(c->netdev, "access point lost, reason %u\n", msg->payload[1]);
	pm_wakeup_event(c->hif->dev, F21_AWAKE_MS);
	f21_join_abort(c, 0, WLAN_REASON_DISASSOC_DUE_TO_INACTIVITY, true);
}

/*
 * gen4m EVENT_ID_SLEEPY_INFO. The firmware sends it once, about 30 ms after the
 * commands of f21_sleep_mode. Its interrupt would end a sleep that has begun.
 */
static void f21_sleepy_event(struct f21_conn *c, const struct mt6761_wifi_event *msg)
{
	if (msg->id == 0x07)
		c->settling = false;
}

static void f21_rx(void *data, bool event, const void *frame, size_t len)
{
	struct f21_conn *c = data;
	struct mt6761_wifi_event msg;
	struct mt6761_wifi_bss bss;
	int result;

	/*
	 * The final IRQ drain retires descriptors after role teardown.
	 * Do not restart a scan, deliver data or queue new commands.
	 */
	if (c->n9_stopping)
		return;

	/*
	 * Both RX rings can carry descriptors. Consume borrowed frames before
	 * PDMA reposts the buffer. Never log addresses or network names.
	 */
	if (!mt6761_wifi_bss_decode(frame, len, &bss)) {
		struct mt6761_wifi_rates rates;

		if (c->join.state == F21_CONNECTED && bss.channel == c->join.link.channel &&
		    ether_addr_equal(c->join.ap.bssid, bss.frame + 16)) {
			c->join.ap.rcpi = bss.rcpi;
			f21_join_beacon(c, &bss);
		}
		if (c->sap.running && c->netdev && c->wiphy &&
		    mt6761_wifi_obss(&bss, c->netdev->dev_addr, c->sap.settings.channel))
			cfg80211_report_obss_beacon(c->wiphy, bss.frame, bss.length,
						    2407 + 5 * bss.channel,
						    mt6761_wifi_rcpi_mbm(bss.rcpi) / 100);
		/* Keep scan visibility independent of support for the AP's basic rates. */
		if (!mt6761_wifi_rates_parse(bss.frame + 36, bss.length - 36, &rates))
			c->rate_sets++;
		if (c->wiphy && f21_phy_inform(c->wiphy, &bss))
			c->reported++;
		if (!c->rx_bss++)
			dev_info(c->hif->dev, "WLAN first BSS channel %u RCPI %u ring %s\n",
				 bss.channel, bss.rcpi, event ? "event" : "data");
		return;
	}
	if (c->sap.running && !mt6761_wifi_role_mgmt(frame, len, &bss, true)) {
		f21_sap_rx(c, &bss);
		return;
	}
	if (c->join.state != F21_IDLE && !mt6761_wifi_mgmt_decode(frame, len, &bss)) {
		f21_join_reply(c, &bss);
		return;
	}
	if (!event) {
		c->rx_data++;
		f21_rx_ethernet(c, frame, len);
		return;
	}
	if (mt6761_wifi_event_decode(frame, len, &msg)) {
		c->rx_invalid++;
		return;
	}
	c->rx_events++;
	if (c->pno_active && msg.id == 0x23) {
		result = mt6761_wifi_pno_result(&msg, c->pno_token,
					       c->reported - c->pno_reported);
		if (result)
			return;
		c->pno_reported = c->reported;
		pm_wakeup_event(c->hif->dev, F21_AWAKE_MS);
		cfg80211_sched_scan_results(c->wiphy, c->pno_id);
		return;
	}
	f21_sleepy_event(c, &msg);
	f21_beacon_event(c, &msg);
	f21_join_event(c, &msg);
	f21_roc_event(c, &msg);
	f21_sap_event(c, &msg);
	f21_sap_tx_done(c, &msg);
	if (c->sap.running && !mt6761_ap_peer_activate(&c->sap.clients, &msg)) {
		c->sap.clients.slots[msg.payload[6]].connected_at = ktime_get_boottime_seconds();
		if (f21_sap_active(&c->sap) == 1 && f21_sap_info(c, &c->sap.settings))
			c->sap.peer_fault = true;
		else if (c->sap.early_eapol[msg.payload[6]])
			schedule_work(&c->tx_work);
	}
	result = mt6761_wifi_scan_result(&msg, c->scan_id, c->scan_channels);
	if (!result || result == -EIO) {
		if (result)
			dev_warn(c->hif->dev, "WLAN scan %u incomplete, requested %u channels\n",
				 c->scan_id, c->scan_channels);
		cancel_delayed_work(&c->scan_timeout);
		c->scan_channels = 0;
		f21_scan_finish(c, result != 0);
		dev_info(c->hif->dev, "WLAN scan %u channels %u state %u beacons %u\n",
			 c->scan_id, msg.payload[4], msg.payload[5],
			 get_unaligned_le32(msg.payload + 8));
	}
	dev_dbg_ratelimited(c->hif->dev, "WLAN event %#x seq %u length %u\n",
			    msg.id, msg.seq, msg.len);
}

static void f21_done(void *data, enum mt6761_wifi_ring_id ring, u16 slot)
{
	struct f21_conn *c = data;

	c->tx_done[ring]++;
	dev_dbg_ratelimited(c->hif->dev, "WLAN TX ring %u slot %u completed (%u)\n",
			    ring, slot, c->tx_done[ring]);
}

static void f21_recovery(void *data, u32 status)
{
	struct f21_conn *c = data;

	/* Service returns an error to the owner; do not recurse into teardown. */
	dev_err_ratelimited(c->hif->dev, "WLAN recovery status %#x\n", status);
}

static const struct mt6761_wifi_pdma_ops f21_pdma_ops = {
	.schedule = f21_schedule,
	.rx = f21_rx,
	.done = f21_done,
	.recovery = f21_recovery,
};

static int f21_service_pending(struct f21_conn *c)
{
	int ret;

	lockdep_assert_held(&c->lock);
	ret = mt6761_wifi_pdma_service(&c->pdma);
	/*
	 * PDMA clears running on errors after acknowledging the interrupt.
	 * If the status read or write failed first, the level IRQ is still
	 * masked. Preserve its notification for the next shutdown drain.
	 */
	if (ret && c->pdma.running && atomic_read(&c->pdma.masked))
		atomic_set(&c->pending, 1);
	return ret;
}

static bool f21_defer_handoff(struct f21_conn *c, bool driver)
{
	if (driver || !c->servicing || c->shutdown)
		return false;
	if (atomic_read(&c->pending))
		return true;

	/*
	 * The grant itself arrives through the same IRQ as management
	 * frames. Retain ownership from the channel request until peer
	 * activation or timeout. A grant replaces the initial deadline.
	 */
	if (c->sap.requested && !c->sap.pm_created)
		return time_before(jiffies, c->sap.deadline);
	if (c->join.state == F21_WAIT_CHANNEL)
		return time_before(jiffies, c->join.deadline);
	return c->join.granted && c->join.state >= F21_WAIT_AUTH &&
	       c->join.state <= F21_WAIT_PEER &&
	       time_before(jiffies, c->join.deadline);
}

static int f21_own(struct f21_conn *c, bool driver)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	int ret;

	for (;;) {
		/*
		 * A level IRQ can arrive as soon as PDMA unmasks it. Firmware
		 * may refuse ownership until that IRQ has been acknowledged.
		 * The queued worker needs this lock to drain it and retries
		 * the handoff afterwards. Never defer teardown or startup.
		 */
		if (f21_defer_handoff(c, driver))
			return 0;
		ret = mt6761_wifi_hif_own(c->hif, driver);
		if (ret != -EAGAIN)
			return ret;
		/* A power command completion can hold off firmware ownership. */
		if (!driver && c->n9_stopping && c->hif->driver_owned &&
		    atomic_xchg(&c->pending, 0)) {
			ret = f21_service_pending(c);
			if (ret)
				return ret;
		}
		if (time_after_eq(jiffies, deadline))
			break;
		usleep_range(1000, 1500);
	}
	/* The last LPCTL access can itself trigger a new interrupt. */
	if (f21_defer_handoff(c, driver))
		return 0;
	dev_err_ratelimited(c->hif->dev, "WLAN %s ownership timed out, pending %d\n",
			    driver ? "driver" : "firmware", atomic_read(&c->pending));
	return -ETIMEDOUT;
}

/* Command ring 15 at PDMA 0x4300, gen4m os/linux/hif/common/hal_pdma.c.
 * asicCheckDummyReg reads the marker after driver own. 0x0f means that
 * CONSYS slept and reset it, 0x13 is the value written at PDMA start.
 */
#define F21_N9_CMD_CPU		0x43f8
#define F21_N9_CMD_DMA		0x43fc
#define F21_N9_MARKER		0x40a8

/* Diagnostic read. The power command repeats the ownership check and
 * reports its own error. Do not let a failed read latch the HIF fault.
 */
static u32 f21_n9_peek(struct f21_conn *c, u32 reg)
{
	struct mt6761_wifi_hif *h = c->hif;
	bool fault = h->fault;
	u32 word;

	if (mt6761_wifi_hif_read(h, reg, &word))
		word = U32_MAX;
	h->fault = fault;
	return word;
}

/* Firmware owns the bus here. Only SW_SYNC0 and the descriptors in RAM
 * may be read. Do not wake N9 for the registers: that could change the
 * shutdown under investigation.
 */
static void f21_n9_report(struct f21_conn *c)
{
	const struct mt6761_wifi_ring *r = &c->pdma.rings[MT6761_TX_CMD];
	u16 done = r->consumer;

	/* PDMA sets bit 31 after it has fetched a command. */
	while (done != r->producer && (le32_to_cpu(READ_ONCE(r->desc[done].ctrl)) & BIT(31)))
		done = (done + 1) % 256;
	dev_err(c->hif->dev,
		"WLAN stop timeout: ready=%08x cmd queued=%u fetched=%u, before cpu=%08x dma=%08x marker=%08x\n",
		readl(c->hif->power->misc_on + 0x140), r->producer, done,
		c->n9_ring.cpu, c->n9_ring.dma, c->n9_ring.marker);
}

/*
 * gen4m os/linux/hif/common/hal_pdma.c: halHifPowerOffWifi.
 * The service worker also needs c->lock. Drain an outstanding interrupt
 * here and keep the DMA pool pinned until both ready bits have cleared.
 */
static int f21_n9_stop(struct f21_conn *c)
{
	struct mt6761_wifi_pdma *p = &c->pdma;
	int i, ret;

	lockdep_assert_held(&c->lock);
	if (!c->n9_stopping) {
		ret = f21_own(c, true);
		if (ret || !p->running || !p->caps.valid)
			return ret;
		c->n9_stopping = true;
		for (i = 0; i < 5 && atomic_xchg(&c->pending, 0); i++) {
			ret = f21_service_pending(c);
			if (ret)
				goto unsent;
		}
		c->n9_ring.marker = f21_n9_peek(c, F21_N9_MARKER);
		c->n9_ring.cpu = f21_n9_peek(c, F21_N9_CMD_CPU);
		c->n9_ring.dma = f21_n9_peek(c, F21_N9_CMD_DMA);
		ret = mt6761_wifi_power_off(p, &c->sequence);
		if (ret)
			goto unsent;
	}

	ret = f21_own(c, false);
	if (!ret) {
		ret = mt6761_wifi_wait_off(c->hif);
		if (ret == -ETIMEDOUT)
			f21_n9_report(c);
	}
	if (!ret)
		ret = f21_own(c, true);
	if (!ret)
		c->n9_stopping = false;
	return ret;
unsent:
	c->n9_stopping = false;
	return ret;
}

static int f21_axi(void *data, bool on)
{
	struct f21_conn *c = data;
	int ret;

	if (on)
		return mt6761_wifi_hif_start(c->hif, &c->link.power);

	if (!c->hif->power)
		return c->pdma.armed ? -EBUSY : 0;
	if (c->pdma.armed) {
		ret = f21_n9_stop(c);
		if (ret) {
			dev_err(c->hif->dev, "WLAN firmware stop failed: %d\n", ret);
			return ret;
		}
		ret = mt6761_wifi_pdma_stop(&c->pdma);
		if (ret)
			return ret;
	}
	/* No IRQ producer remains. Queued work checks servicing under lock. */
	atomic_set(&c->pending, 0);
	ret = f21_own(c, false);
	if (ret)
		return ret;
	return mt6761_wifi_hif_stop(c->hif);
}

static int f21_idc_send(void *data, u8 *buf, unsigned int len)
{
	struct f21_conn *c = data;
	int ret;

	lockdep_assert_held(&c->lock);
	/* A failed function-off can retain a vote after client detach. */
	if (c->shutdown || (!c->servicing && !c->bt.context && !c->gps))
		return -ESHUTDOWN;
	ret = mt6761_wmt_wifi_idc(&c->wifi, buf, len);
	if (ret == -ETIMEDOUT || ret == -EPROTO || ret == -EIO)
		mt6761_idc_ready(MT6761_IDC_WMT, c, false);
	return ret;
}

static int f21_common_release(struct f21_conn *c)
{
	int ret;

	lockdep_assert_held(&c->lock);
	/* A live function retains STP until its own off transition. */
	if (c->wifi.active ||
	    ((c->wifi.bt_active || c->wifi.gps_active || c->gps_cleanup) && !c->shutdown))
		return 0;
	if (c->pdma.armed || c->hif->cookie || c->hif->power)
		return -EBUSY;
	mt6761_idc_ready(MT6761_IDC_WMT, c, false);
	ret = mt6761_wmt_link_stop(&c->link);
	if (!ret && c->wifi.link)
		mt6761_wmt_wifi_release(&c->wifi);
	return ret;
}

static int f21_stop(struct f21_conn *c)
{
	int ret;

	lockdep_assert_held(&c->lock);
	if (c->servicing)
		dev_info(c->hif->dev, "WLAN received %u events, %u undecoded, %u data and %u BSS frames\n",
			 c->rx_events, c->rx_invalid, c->rx_data, c->rx_bss);
	if (c->servicing && c->wiphy) {
		dev_info(c->hif->dev, "WLAN cfg80211 accepted %u BSS frames\n", c->reported);
		dev_info(c->hif->dev, "WLAN decoded %u legacy rate sets\n", c->rate_sets);
	}
	if (c->pno_active) {
		c->pno_active = false;
		c->pno_pending = true;
		wiphy_work_queue(c->wiphy, &c->pno_stopped);
	}
	if (c->scan_channels)
		dev_warn(c->hif->dev, "WLAN scan %u stopped before completion\n", c->scan_id);
	cancel_delayed_work(&c->scan_timeout);
	f21_sap_flush(c);
	cancel_delayed_work(&c->sap.release);
	if (c->sap.requested) {
		c->sap.result = -EHOSTDOWN;
		complete(&c->sap.granted);
	}
	c->sap.requested = false;
	c->sap.pm_created = false;
	c->sap.running = false;
	c->scan_channels = 0;
	f21_join_finish(c, 0, WLAN_REASON_UNSPECIFIED, true);
	c->join_fault = false;
	f21_roc_expire(c);
	f21_scan_finish(c, true);
	if (c->netdev) {
		netif_carrier_off(c->netdev);
		netif_stop_queue(c->netdev);
	}
	c->servicing = false;
	c->filtered = false;
	/*
	 * Never cancel work synchronously here: the worker takes this lock.
	 * A failed transition must leave the link and DMA pool pinned.
	 */
	if (c->wifi.active) {
		ret = mt6761_wmt_wifi_set(&c->wifi, false, f21_axi, c);
		if (ret)
			return ret;
	} else if (c->hif->power) {
		ret = f21_axi(c, false);
		if (ret)
			return ret;
	}
	/* Successful WLAN reset invalidates any quarantined WTBL entries. */
	memset(&c->sap.clients, 0, sizeof(c->sap.clients));
	memset(&c->sap.data, 0, sizeof(c->sap.data));
	memzero_explicit(&c->sap.keys, sizeof(c->sap.keys));
	c->sap.generation++;
	c->sap.peer_fault = false;
	return f21_common_release(c);
}

static void f21_service(struct work_struct *work)
{
	struct f21_conn *c = container_of(work, struct f21_conn, service);
	int ret, cleanup;

	mutex_lock(&c->lock);
	if (!c->servicing || c->shutdown)
		goto out;

	/*
	 * Consume the notification before service unmasks the level IRQ.
	 * A new interrupt can then set pending while this work is running.
	 * schedule_work() also covers the race with the final empty check.
	 */
	while (atomic_xchg(&c->pending, 0)) {
		ret = f21_own(c, true);
		if (ret) {
			/*
			 * The level IRQ remains masked. No PDMA status has
			 * been acknowledged. Keep the notification for the
			 * stop path if it can reclaim driver ownership.
			 */
			atomic_set(&c->pending, 1);
		} else {
			ret = f21_service_pending(c);
		}
		if (!ret && (c->join_fault || c->sap.peer_fault))
			ret = -EIO;
		if (!ret)
			ret = f21_own(c, false);
		if (ret) {
			cleanup = f21_stop(c);
			dev_err(c->hif->dev, "WLAN IRQ service failed: %d, unwind %d\n",
				ret, cleanup);
			break;
		}
		/* Allow power-off to make progress under sustained IRQ load. */
		mutex_unlock(&c->lock);
		cond_resched();
		mutex_lock(&c->lock);
		if (!c->servicing || c->shutdown)
			break;
	}
out:
	mutex_unlock(&c->lock);
}

static int f21_download(struct f21_conn *c)
{
	int ret;

	lockdep_assert_held(&c->lock);
	memset(c->tx_done, 0, sizeof(c->tx_done));
	c->rx_events = 0;
	c->rx_invalid = 0;
	c->rx_data = 0;
	c->rx_bss = 0;
	c->reported = 0;
	c->rate_sets = 0;
	c->sequence = 0;
	ret = f21_own(c, true);
	if (!ret)
		ret = mt6761_wifi_scheduler(&c->pdma);
	if (!ret)
		ret = mt6761_wifi_fwdl(&c->pdma, &c->wifi, &c->sequence, false);
	if (!ret && !is_zero_ether_addr(c->board_addr)) {
		ret = mt6761_wifi_nvram(&c->pdma, &c->sequence, c->nvram, sizeof(c->nvram));
		if (!ret)
			dev_info(c->hif->dev, "WLAN factory settings queued\n");
	}
	if (!ret)
		ret = f21_own(c, false);
	if (!ret)
		c->servicing = true;
	return ret;
}

static int f21_common_acquire(struct f21_conn *c)
{
	struct device *dev = c->link.power.res.dev;
	const struct mt6761_stp_client client = {
		.context = c, .packet = f21_packet, .fault = f21_fault, .writable = f21_writable,
	};
	int ret;

	lockdep_assert_held(&c->lock);
	/* A second function must not reset STP or repeat RF calibration. */
	if (c->wifi.active || c->wifi.bt_active || c->wifi.gps_active)
		return c->wifi.calibrated ? 0 : -EHOSTDOWN;
	/*
	 * The PM core holds the power domain during a system sleep transition.
	 * A stop at that time is left halfway. Finish it before the next start.
	 */
	if (c->link.port) {
		ret = f21_common_release(c);
		if (ret)
			return ret;
	}
	if (c->link.port || c->link.transport ||
	    c->hif->power || c->hif->cookie || c->pdma.armed)
		return -EBUSY;
	reinit_completion(&c->writable);
	mt6761_wmt_wifi_init(&c->wifi, &c->link);
	ret = mt6761_wmt_link_start(&c->link, c->port, &client, true);
	if (ret) {
		dev_err(dev, "CONSYS/WMT startup failed: %d, unwind %d\n",
			ret, c->link.unwind_error);
		return ret;
	}
	dev_info(dev, "WMT patch accepted, full STP negotiated\n");
	ret = mt6761_wmt_wifi_calibrate(&c->wifi);
	/*
	 * The 4.19 IDC bridge follows STP availability, including sessions
	 * opened only for Bluetooth or GPS. Serialize publication against
	 * f21_fault(). Queued commands wait for this owner's function vote.
	 */
	if (!ret) {
		mutex_lock(&c->wifi.rx);
		ret = c->wifi.fault;
		if (!ret)
			mt6761_idc_ready(MT6761_IDC_WMT, c, true);
		mutex_unlock(&c->wifi.rx);
	}
	if (ret)
		dev_err(dev, "RF calibration failed: %d, unwind %d\n",
			ret, f21_common_release(c));
	return ret;
}

/* The F21 co-clock configuration uses the external GPS amplifier.
 * Follow 4.19 wmt_func_gps_on/off: VCN28, host LNA, function on;
 * LNA idle, function off, VCN28 release. Only release the common
 * transport after the last confirmed function-off.
 */
static int f21_gps_release(struct f21_conn *c)
{
	struct mt6761_consys_power *p = &c->link.power;
	int ret;

	lockdep_assert_held(&c->lock);
	/* A failed stop may leave only the pin or voltage vote held.
	 * Keep that obligation distinct from firmware function state.
	 */
	c->gps_cleanup = true;
	ret = mt6761_consys_gps_lna(p, false);
	if (ret)
		return ret;
	if (c->wifi.gps_active) {
		ret = mt6761_wmt_gps_set(&c->wifi, false);
		if (ret)
			return ret;
	}
	ret = mt6761_consys_gps_supply(p, false);
	if (ret)
		return ret;
	c->gps_cleanup = false;
	return f21_common_release(c);
}

static int f21_gps_acquire(struct f21_conn *c)
{
	struct mt6761_consys_power *p = &c->link.power;
	int ret, cleanup;

	lockdep_assert_held(&c->lock);
	if (c->shutdown)
		return -ESHUTDOWN;
	if (c->gps_cleanup) {
		ret = f21_gps_release(c);
		if (ret)
			return ret;
	}
	if (c->wifi.gps_active)
		return -EBUSY;
	ret = f21_common_acquire(c);
	if (ret)
		return ret;
	ret = mt6761_consys_gps_supply(p, true);
	if (!ret)
		ret = mt6761_consys_gps_lna(p, true);
	if (!ret)
		ret = mt6761_wmt_gps_set(&c->wifi, true);
	if (!ret)
		return 0;
	cleanup = f21_gps_release(c);
	if (cleanup)
		dev_err(p->res.dev, "GPS startup unwind failed: %d\n", cleanup);
	return ret;
}

/* Never hold gps_rx while awaiting WMT replies on the same worker. */
static void f21_gps_detach(struct f21_conn *c)
{
	lockdep_assert_held(&c->lock);
	mutex_lock(&c->gps_rx);
	if (c->gps && c->shutdown)
		mt6761_gps_fault(c->gps, -ESHUTDOWN);
	c->gps = NULL;
	mutex_unlock(&c->gps_rx);
}

static int f21_gps_open(void *owner, struct mt6761_gps *gps, u16 *hw, u16 *rom)
{
	struct f21_conn *c = owner;
	int ret;

	mutex_lock(&c->lock);
	if (c->gps || c->shutdown) {
		ret = c->shutdown ? -ESHUTDOWN : -EBUSY;
		goto out;
	}
	if (c->gps_cleanup) {
		ret = f21_gps_release(c);
		if (ret)
			goto out;
	}
	mutex_lock(&c->gps_rx);
	c->gps = gps;
	mutex_unlock(&c->gps_rx);
	ret = f21_gps_acquire(c);
	if (ret) {
		f21_gps_detach(c);
		goto out;
	}
	*hw = c->link.power.bundle.hw;
	*rom = c->link.power.bundle.rom;
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_gps_close(void *owner)
{
	struct f21_conn *c = owner;
	int ret = 0;

	mutex_lock(&c->lock);
	if (c->gps) {
		f21_gps_detach(c);
		ret = f21_gps_release(c);
		if (ret)
			dev_err(c->link.power.res.dev, "GPS release failed: %d\n", ret);
	}
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_gps_send(void *owner, const u8 *data, unsigned int len)
{
	struct f21_conn *c = owner;
	int ret = -ESHUTDOWN;

	mutex_lock(&c->lock);
	if (c->gps && !c->shutdown && c->wifi.gps_active)
		ret = mt6761_stp_transport_send(c->link.transport, MT6761_STP_GPS, data, len);
	mutex_unlock(&c->lock);
	return ret;
}

/* Only an exhausted STP window returns -EAGAIN before assigning a
 * sequence number. Arm before sending so an ACK racing the return cannot
 * be lost. Allow one STP retransmission interval (180 ms) plus scheduling.
 */
/* One integrated BT function. Serialize initial state with attach/detach. */
static DEFINE_MUTEX(bt_power_lock);
static RAW_NOTIFIER_HEAD(bt_power_chain);
static bool bt_online;

int mt6761_bt_power_register(struct notifier_block *nb)
{
	int ret;

	guard(mutex)(&bt_power_lock);
	ret = raw_notifier_chain_register(&bt_power_chain, nb);
	if (!ret)
		nb->notifier_call(nb, bt_online, NULL);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_bt_power_register);

void mt6761_bt_power_unregister(struct notifier_block *nb)
{
	guard(mutex)(&bt_power_lock);
	raw_notifier_chain_unregister(&bt_power_chain, nb);
}
EXPORT_SYMBOL_GPL(mt6761_bt_power_unregister);

static void f21_bt_notify(bool online)
{
	guard(mutex)(&bt_power_lock);
	if (bt_online == online)
		return;

	bt_online = online;
	raw_notifier_call_chain(&bt_power_chain, online, NULL);
}

static int f21_bt_power(struct f21_conn *c, bool on)
{
	int ret;

	lockdep_assert_held(&c->lock);
	reinit_completion(&c->writable);
	ret = mt6761_wmt_bt_set(&c->wifi, on);
	if (ret == -EAGAIN &&
	    wait_for_completion_timeout(&c->writable, msecs_to_jiffies(220)))
		ret = mt6761_wmt_bt_set(&c->wifi, on);
	return ret;
}

/* A close always detaches the HCI client. Keep its power vote until
 * firmware confirms function-off. WMT latches ambiguous failures and
 * rejects further commands on that session, including this cleanup.
 */
static int f21_bt_release(struct f21_conn *c)
{
	int ret;

	lockdep_assert_held(&c->lock);
	ret = f21_bt_power(c, false);
	if (ret)
		return ret;
	return f21_common_release(c);
}

/* STP RX must run while the power owner waits for a WMT reply. Never
 * hold bt_rx across a power transition or acquire lock from an RX callback.
 */
static int f21_bt_open(void *owner, const struct mt6761_bt_client *client)
{
	struct f21_conn *c = owner;
	int ret;

	mutex_lock(&c->lock);
	if (c->shutdown) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (c->bt.context) {
		ret = -EBUSY;
		goto out;
	}
	if (c->wifi.bt_active) {
		ret = f21_bt_release(c);
		if (ret)
			goto out;
	}
	ret = f21_common_acquire(c);
	if (ret)
		goto out;
	ret = f21_bt_power(c, true);
	if (ret) {
		int release = f21_common_release(c);

		if (release)
			dev_err(c->link.power.res.dev, "BT startup unwind failed: %d\n", release);
		goto out;
	}
	mutex_lock(&c->bt_rx);
	c->bt = *client;
	mutex_unlock(&c->bt_rx);
	f21_bt_notify(true);
out:
	mutex_unlock(&c->lock);
	return ret;
}

static void f21_bt_detach(struct f21_conn *c)
{
	lockdep_assert_held(&c->lock);
	/* Drain SCO interrupts and outstanding SRAM access before function-off. */
	f21_bt_notify(false);
	mutex_lock(&c->bt_rx);
	c->bt = (struct mt6761_bt_client){};
	mutex_unlock(&c->bt_rx);
}

static int f21_bt_close(void *owner)
{
	struct f21_conn *c = owner;
	int ret = 0;

	mutex_lock(&c->lock);
	if (c->bt.context)
		f21_bt_detach(c);
	if (c->wifi.bt_active && !c->shutdown)
		ret = f21_bt_release(c);
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_bt_send(void *owner, const u8 *data, unsigned int len)
{
	struct f21_conn *c = owner;
	int ret = -ESHUTDOWN;

	mutex_lock(&c->lock);
	if (c->bt.context && !c->shutdown && c->wifi.bt_active)
		ret = mt6761_stp_transport_send(c->link.transport, MT6761_STP_BT, data, len);
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_start(struct f21_conn *c)
{
	struct device *dev = c->link.power.res.dev;
	const char *stage = "AXI enable";
	int ret, cleanup;

	lockdep_assert_held(&c->lock);
	if (c->wifi.active || c->hif->power || c->hif->cookie || c->pdma.armed)
		return -EBUSY;
	atomic_set(&c->pending, 0);
	ret = f21_common_acquire(c);
	if (ret)
		return ret;
	ret = mt6761_wmt_wifi_set(&c->wifi, true, f21_axi, c);
	/*
	 * Commit the WMT function vote before arming DMA. On download
	 * failure the normal off transition can then veto power removal
	 * if PDMA cannot be stopped or the IRQ cannot be released.
	 */
	if (!ret) {
		stage = "N9 download";
		ret = f21_download(c);
	}
	if (ret) {
		cleanup = f21_stop(c);
		dev_err(dev, "%s failed: %d, unwind %d\n", stage, ret, cleanup);
	} else {
		dev_info(dev, "RF calibrated, N9 ready, backup status %d\n",
			 c->wifi.backup_error);
	}
	return ret;
}

static int f21_register_phy(struct f21_conn *c, const u8 *addr);

/* The board record arrives after Android mounts nvdata. Keep the firmware payload only. */
static ssize_t wlan_nvram_write(struct file *file, struct kobject *kobj,
				const struct bin_attribute *attr, char *buf,
				loff_t off, size_t count)
{
	struct f21_conn *c = dev_get_drvdata(kobj_to_dev(kobj));
	u8 addr[ETH_ALEN];
	int ret;

	if (off)
		return -EINVAL;
	ret = mt6761_wifi_nvram_addr((const u8 *)buf, count, addr);
	if (ret)
		return ret;

	mutex_lock(&c->power_lock);
	if (c->shutdown)
		ret = -ESHUTDOWN;
	else if (c->wiphy || !is_zero_ether_addr(c->board_addr))
		ret = -EBUSY;
	else {
		memcpy(c->nvram, buf, sizeof(c->nvram));
		memcpy(c->board_addr, addr, sizeof(addr));
		/* Expose wlan0 to Android without powering the radio until ndo_open. */
		ret = f21_register_phy(c, addr);
		if (ret) {
			eth_zero_addr(c->board_addr);
			memzero_explicit(c->nvram, sizeof(c->nvram));
		}
	}
	mutex_unlock(&c->power_lock);
	return ret ? ret : count;
}
static const BIN_ATTR_WO(wlan_nvram, 0);

/* Bring-up control. Firmware is unavailable during early built-in probe. */
static int f21_scan_submit(struct f21_conn *c, const u8 *channels, u8 n_channels,
			   bool active);

/* A transport failure can stop PNO under c->lock. Report it later with
 * wiphy locked first, as in the cfg80211 callbacks. Do not let a late
 * notification stop a replacement scan with the same legacy reqid.
 */
static void f21_pno_stopped(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct f21_conn *c = container_of(work, struct f21_conn, pno_stopped);
	bool notify;
	u64 id;

	mutex_lock(&c->lock);
	notify = c->pno_pending;
	c->pno_pending = false;
	id = c->pno_id;
	mutex_unlock(&c->lock);
	if (notify)
		cfg80211_sched_scan_stopped_locked(wiphy, id);
}

static int f21_pno_start(struct wiphy *wiphy, struct net_device *dev,
			 struct cfg80211_sched_scan_request *req)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct mt6761_pno scan = {};
	int ret, release;

	if (!req->n_channels || req->n_channels > ARRAY_SIZE(scan.channels) ||
	    req->n_match_sets <= 0 || req->n_match_sets > ARRAY_SIZE(scan.match) ||
	    req->n_ssids > ARRAY_SIZE(scan.hidden) || req->n_scan_plans != 1 ||
	    req->scan_plans[0].iterations || req->ie_len || req->relative_rssi_set ||
	    (req->flags & ~(NL80211_SCAN_FLAG_FLUSH | NL80211_SCAN_FLAG_COLOCATED_6GHZ)))
		return -EOPNOTSUPP;
	scan.interval = req->scan_plans[0].interval;
	scan.delay = req->delay;
	for (unsigned int i = 0; i < req->n_channels; i++) {
		const struct ieee80211_channel *ch = req->channels[i];

		if (ch->band != NL80211_BAND_2GHZ ||
		    ch->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_RADAR |
				 IEEE80211_CHAN_NO_20MHZ | IEEE80211_CHAN_PSD))
			return -EINVAL;
		if (ch->flags & IEEE80211_CHAN_NO_IR)
			continue;
		scan.channels[scan.n_channels++] = ch->hw_value;
	}
	for (int i = 0; i < req->n_ssids; i++) {
		if (!req->ssids[i].ssid_len)
			continue;
		scan.hidden[scan.n_hidden].data = req->ssids[i].ssid;
		scan.hidden[scan.n_hidden++].len = req->ssids[i].ssid_len;
	}
	for (int i = 0; i < req->n_match_sets; i++) {
		const struct cfg80211_match_set *match = &req->match_sets[i];

		if (!is_zero_ether_addr(match->bssid) || !match->ssid.ssid_len)
			return -EOPNOTSUPP;
		scan.match[i].data = match->ssid.ssid;
		scan.match[i].len = match->ssid.ssid_len;
		scan.match[i].rssi = match->rssi_thold;
	}
	scan.n_match = req->n_match_sets;

	mutex_lock(&c->lock);
	ret = -ENETDOWN;
	if (c->shutdown || !c->station_up || !c->servicing || dev != c->netdev)
		goto out;
	ret = -EBUSY;
	if (c->pno_active || c->pno_pending || c->scan_channels ||
	    c->roc_channel || c->join.state != F21_IDLE)
		goto out;
	ret = f21_own(c, true);
	if (ret)
		goto out;
	scan.token = ++c->pno_token;
	ret = mt6761_wifi_pno_request(&c->pdma, &c->sequence, &scan);
	if (!ret)
		ret = mt6761_wifi_pno_enable(&c->pdma, &c->sequence, true);
	release = f21_own(c, false);
	if (release) {
		f21_stop(c);
		ret = release;
	} else if (!ret) {
		c->pno_id = req->reqid;
		c->pno_reported = c->reported;
		c->pno_active = true;
		netdev_dbg(dev, "scheduled scan queued on %u channels\n", scan.n_channels);
	}
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_pno_stop(struct wiphy *wiphy, struct net_device *dev, u64 id)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	int ret, release;

	mutex_lock(&c->lock);
	ret = -ENOENT;
	if (dev != c->netdev || id != c->pno_id)
		goto out;
	if (c->pno_pending) {
		c->pno_pending = false;
		ret = 0;
		goto out;
	}
	if (!c->pno_active)
		goto out;
	ret = f21_own(c, true);
	if (ret)
		goto out;
	ret = mt6761_wifi_pno_enable(&c->pdma, &c->sequence, false);
	release = f21_own(c, false);
	if (!ret)
		c->pno_active = false;
	if (release)
		f21_stop(c);
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_station_scan(struct wiphy *wiphy, struct cfg80211_scan_request *req)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	u8 channels[ARRAY_SIZE(phy->channels)];
	int ret;

	if (req->wdev != &phy->station || !req->n_channels ||
	    req->n_channels > ARRAY_SIZE(channels))
		return -EINVAL;
	if (req->n_ssids > 1 || (req->n_ssids && req->ssids[0].ssid_len) ||
	    req->ie_len || req->duration_mandatory ||
	    (req->flags & ~(NL80211_SCAN_FLAG_FLUSH | NL80211_SCAN_FLAG_COLOCATED_6GHZ)) ||
	    !is_broadcast_ether_addr(req->bssid))
		return -EOPNOTSUPP;
	for (unsigned int i = 0; i < req->n_channels; i++) {
		if (req->channels[i]->band != NL80211_BAND_2GHZ)
			return -EINVAL;
		channels[i] = req->channels[i]->hw_value;
	}
	mutex_lock(&c->lock);
	ret = -ENETDOWN;
	if (c->station_up)
		ret = f21_scan_submit(c, channels, req->n_channels, req->n_ssids != 0);
	if (!ret)
		c->scan_req = req;
	mutex_unlock(&c->lock);
	return ret;
}

static void f21_station_abort(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;

	mutex_lock(&c->lock);
	/* Keep the firmware token busy until its event or the timeout. */
	if (wdev == &phy->station)
		f21_scan_finish(c, true);
	mutex_unlock(&c->lock);
}

static int f21_roc_cmd(struct f21_conn *c, u8 token, u8 channel, u32 duration)
{
	int ret, release;

	lockdep_assert_held(&c->lock);
	ret = f21_own(c, true);
	if (ret)
		return ret;
	ret = mt6761_wifi_roc(&c->pdma, &c->sequence, token, channel, duration);
	release = f21_own(c, false);
	if (release)
		f21_stop(c);
	return release ?: ret;
}

static int f21_roc_release(struct f21_conn *c)
{
	int ret;

	if (!c->roc_channel)
		return -ENOENT;
	ret = f21_roc_cmd(c, c->roc_cookie, 0, 0);
	if (ret && c->servicing)
		f21_stop(c);
	f21_roc_expire(c);
	return ret;
}

static void f21_roc_timeout(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn, roc_timeout);

	mutex_lock(&c->lock);
	if (c->roc_channel && time_after_eq(jiffies, c->roc_deadline)) {
		if (!c->roc_ready)
			dev_warn(c->hif->dev, "WLAN channel request expired without a grant\n");
		if (f21_roc_release(c))
			dev_err(c->hif->dev, "WLAN channel release failed\n");
	}
	mutex_unlock(&c->lock);
}

static int f21_remain(struct wiphy *wiphy, struct wireless_dev *wdev,
		      struct ieee80211_channel *chan, unsigned int duration,
		      u64 *cookie, const u8 *rx_addr)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	int ret;

	if (wdev != &phy->station || rx_addr || chan->band != NL80211_BAND_2GHZ ||
	    (chan->flags & IEEE80211_CHAN_DISABLED))
		return -EINVAL;
	mutex_lock(&c->lock);
	if (c->shutdown || !c->servicing || !c->station_up) {
		ret = -ENETDOWN;
	} else if (c->pno_active || c->scan_channels || c->roc_channel ||
		   c->join.state != F21_IDLE) {
		ret = -EBUSY;
	} else {
		c->roc_cookie++;
		ret = f21_roc_cmd(c, c->roc_cookie, chan->hw_value, duration);
		if (!ret) {
			*cookie = c->roc_cookie;
			c->roc_channel = chan;
			c->roc_duration = duration;
			c->roc_deadline = jiffies + HZ;
			mod_delayed_work(system_wq, &c->roc_timeout, HZ);
		}
	}
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_cancel_remain(struct wiphy *wiphy, struct wireless_dev *wdev, u64 cookie)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	int ret = -ENOENT;

	mutex_lock(&c->lock);
	if (wdev == &phy->station && cookie == c->roc_cookie)
		ret = f21_roc_release(c);
	mutex_unlock(&c->lock);
	return ret;
}

static void f21_leave(struct f21_conn *c, u16 reason)
{
	if (c->join.state == F21_IDLE)
		return;
	if (f21_own(c, true)) {
		f21_stop(c);
		return;
	}
	f21_join_abort(c, 0, reason, true);
	if (f21_own(c, false) || c->join_fault)
		f21_stop(c);
}

static void f21_join_timeout(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn, join_timeout);

	mutex_lock(&c->lock);
	if (c->join.state == F21_IDLE || time_before(jiffies, c->join.deadline))
		goto out;
	if (c->join.state != F21_CONNECTED) {
		netdev_info(c->netdev, "join timeout at stage %u\n", c->join.state);
		f21_leave(c, WLAN_REASON_UNSPECIFIED);
	} else if (c->join.granted) {
		if (!f21_roc_cmd(c, c->join.token, 0, 0))
			c->join.granted = false;
		else if (c->servicing)
			f21_stop(c);
	}
out:
	mutex_unlock(&c->lock);
}

static int f21_disconnect(struct wiphy *wiphy, struct net_device *dev, u16 reason)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;

	mutex_lock(&c->lock);
	if (c->netdev == dev)
		f21_leave(c, reason);
	mutex_unlock(&c->lock);
	return 0;
}

/*
 * Android can submit the connection before stopping the scheduled scan
 * that found the network. Disable it on the same command queue before
 * requesting the channel. The existing stop worker and explicit stop
 * callback arbitrate the notification under the wiphy lock.
 */
static int f21_pno_yield_to_join(struct f21_conn *c)
{
	int ret;

	lockdep_assert_held(&c->lock);
	if (!c->pno_active)
		return 0;

	ret = mt6761_wifi_pno_enable(&c->pdma, &c->sequence, false);
	if (ret)
		return ret;

	c->pno_active = false;
	c->pno_pending = true;
	wiphy_work_queue(c->wiphy, &c->pno_stopped);
	return 0;
}

static int f21_connect(struct wiphy *wiphy, struct net_device *dev,
		       struct cfg80211_connect_params *sme)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct f21_join *j = &c->join;
	const struct cfg80211_bss_ies *ies;
	struct mt6761_wifi_rates rates;
	struct cfg80211_bss *bss;
	const struct cfg80211_crypto_settings *crypto = &sme->crypto;
	bool secure = sme->privacy;
	const u8 *erp;
	int ret;

	if (sme->pbss || sme->mfp != NL80211_MFP_NO || sme->prev_bssid ||
	    sme->key_len || crypto->control_port_over_nl80211 || crypto->psk ||
	    (sme->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM &&
	     sme->auth_type != NL80211_AUTHTYPE_AUTOMATIC))
		return -EOPNOTSUPP;
	if (secure) {
		/*
		 * Android's driver_nl80211 puts the selected AKM first and
		 * appends allowed alternatives. We do not offload roaming or
		 * choose among them. The association IE below must independently
		 * select exactly one PSK suite with CCMP.
		 */
		if (crypto->wpa_versions != NL80211_WPA_VERSION_2 ||
		    !crypto->n_akm_suites ||
		    (crypto->akm_suites[0] != WLAN_AKM_SUITE_PSK &&
		     crypto->akm_suites[0] != WLAN_AKM_SUITE_PSK_SHA256) ||
		    crypto->n_ciphers_pairwise != 1 ||
		    crypto->ciphers_pairwise[0] != WLAN_CIPHER_SUITE_CCMP ||
		    crypto->cipher_group != WLAN_CIPHER_SUITE_CCMP ||
		    !crypto->control_port || crypto->control_port_ethertype != htons(ETH_P_PAE))
			return -EOPNOTSUPP;
	} else if (crypto->wpa_versions || crypto->n_akm_suites ||
		   crypto->n_ciphers_pairwise || crypto->cipher_group) {
		return -EOPNOTSUPP;
	}
	ret = mt6761_wifi_assoc_extra(sme->ie, sme->ie_len,
				     secure ? crypto->akm_suites[0] : 0);
	if (ret)
		return ret;
	if (!sme->ssid || !sme->ssid_len || sme->ssid_len > sizeof(j->ssid))
		return -EINVAL;
	bss = cfg80211_get_bss(wiphy, sme->channel, sme->bssid, sme->ssid, sme->ssid_len,
			       IEEE80211_BSS_TYPE_ESS, secure ? IEEE80211_PRIVACY_ON :
						       IEEE80211_PRIVACY_OFF);
	if (!bss)
		return -ENOENT;
	mutex_lock(&c->lock);
	ret = -ENETDOWN;
	if (c->shutdown || !c->station_up || !c->servicing || c->netdev != dev)
		goto out;
	ret = -EBUSY;
	if (j->state != F21_IDLE || c->scan_channels ||
	    c->roc_channel || c->join_fault)
		goto out;
	ret = -EINVAL;
	if (bss->channel->band != NL80211_BAND_2GHZ ||
	    (bss->channel->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_IR |
				    IEEE80211_CHAN_RADAR | IEEE80211_CHAN_NO_20MHZ |
				    IEEE80211_CHAN_PSD)) ||
	    !is_valid_ether_addr(bss->bssid) || ether_addr_equal(bss->bssid, dev->dev_addr))
		goto out;
	rcu_read_lock();
	ies = rcu_dereference(bss->ies);
	if (ies && ies->len > 0 && ies->len <= IEEE80211_MAX_DATA_LEN) {
		j->ap.ies = kmemdup(ies->data, ies->len, GFP_ATOMIC);
		j->ap.ies_len = ies->len;
		ret = j->ap.ies ? 0 : -ENOMEM;
	}
	rcu_read_unlock();
	if (ret)
		goto clear;
	ret = mt6761_wifi_rates_parse(j->ap.ies, j->ap.ies_len, &rates);
	if (ret)
		goto clear;
	if (!!cfg80211_find_ie(WLAN_EID_RSN, j->ap.ies, j->ap.ies_len) != secure) {
		ret = -EOPNOTSUPP;
		goto clear;
	}
	ether_addr_copy(j->ap.bssid, bss->bssid);
	j->ap.rcpi = clamp_t(int, bss->signal / 50 + 220, 0, 220);
	j->ap.listen_interval = 10;
	memcpy(j->ssid, sme->ssid, sme->ssid_len);
	j->link.akm = secure ? crypto->akm_suites[0] : 0;
	j->no_encrypt = crypto->control_port_no_encrypt;
	j->link.ap = &j->ap;
	j->link.ssid = j->ssid;
	j->link.ssid_len = sme->ssid_len;
	if (sme->ie_len)
		memcpy(j->link.extra, sme->ie, sme->ie_len);
	j->link.extra_len = sme->ie_len;
	j->link.channel = bss->channel->hw_value;
	j->link.short_preamble = bss->capability & WLAN_CAPABILITY_SHORT_PREAMBLE;
	j->link.short_slot = bss->capability & WLAN_CAPABILITY_SHORT_SLOT_TIME;
	erp = cfg80211_find_ie(WLAN_EID_ERP_INFO, j->ap.ies, j->ap.ies_len);
	j->link.erp_protection = erp && erp[1] && (erp[2] & WLAN_ERP_USE_PROTECTION);
	ret = f21_own(c, true);
	if (ret)
		goto clear;
	ret = f21_pno_yield_to_join(c);
	if (!ret) {
		j->token = ++c->roc_cookie;
		ret = mt6761_wifi_join_channel(&c->pdma, &c->sequence, j->token,
					       j->link.channel);
	}
	if (ret) {
		if (f21_own(c, false)) {
			f21_stop(c);
			ret = -EIO;
		}
		goto clear;
	}
	j->state = F21_WAIT_CHANNEL;
	j->deadline = jiffies + HZ;
	mod_delayed_work(system_wq, &c->join_timeout, HZ);
	goto out;
clear:
	kfree(j->response);
	kfree(j->ap.ies);
	memset(j, 0, sizeof(*j));
out:
	mutex_unlock(&c->lock);
	cfg80211_put_bss(wiphy, bss);
	return ret;
}

/* Count delivered RX packets. TX counters require firmware confirmation. */
/* N9 pre-authentication records exist before hostapd's NEW_STATION.
 * Keep them private until a hostapd AID is bound to the peer.
 */
static struct mt6761_ap_peer *f21_sap_lookup(struct f21_sap *ap, const u8 *mac)
{
	u8 wtbl = mt6761_ap_peer_wtbl(&ap->clients, mac);

	return wtbl ? &ap->clients.slots[wtbl - 3] : NULL;
}

/* hostapd binds untagged stations to the AP itself via STA_VLAN.
 * This BSS has no separate VLAN netdev or tagged data path.
 */
static bool f21_sap_untagged(struct wireless_dev *wdev, struct station_parameters *params)
{
	return !params->vlan_id && (!params->vlan || params->vlan == wdev->netdev);
}

static int f21_add_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			   const u8 *mac, struct station_parameters *params)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct mt6761_ap_peer *peer;
	u32 mask = BIT(NL80211_STA_FLAG_AUTHENTICATED) | BIT(NL80211_STA_FLAG_ASSOCIATED);
	u32 set = params->sta_flags_mask & params->sta_flags_set;
	int ret = -ENOENT;

	if (wdev != &phy->station || wdev->iftype != NL80211_IFTYPE_AP ||
	    !f21_sap_untagged(wdev, params) || params->link_sta_params.mld_mac ||
	    (set & mask) != mask || set & ~(mask | BIT(NL80211_STA_FLAG_WME) |
					    BIT(NL80211_STA_FLAG_SHORT_PREAMBLE)))
		return -EOPNOTSUPP;
	mutex_lock(&c->lock);
	peer = f21_sap_lookup(&c->sap, mac);
	if (!c->servicing || !c->sap.running || !peer)
		goto out;
	ret = -EINVAL;
	if (params->listen_interval != peer->listen ||
	    !!(set & BIT(NL80211_STA_FLAG_WME)) != peer->qos)
		goto out;
	if (c->sap.settings.ht.mcs) {
		const struct ieee80211_ht_cap *ht = params->link_sta_params.ht_capa;

		if (!!ht != !!peer->ht.mcs ||
		    (ht && (ht->mcs.rx_mask[0] != peer->ht.mcs || !peer->qos)))
			goto out;
	}
	ret = mt6761_ap_admit(&c->sap.clients, peer, params->aid);
	if (!ret) {
		peer->short_preamble = !!(set & BIT(NL80211_STA_FLAG_SHORT_PREAMBLE));
		c->sap.generation++;
	}
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_del_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			   struct station_del_parameters *params)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct mt6761_ap_peer *peer = NULL;
	int ret = -ENOENT;

	if (wdev != &phy->station || wdev->iftype != NL80211_IFTYPE_AP || params->link_id > 0)
		return -EOPNOTSUPP;
	mutex_lock(&c->lock);
	if (!c->servicing || !c->sap.running)
		goto out;
	if (params->mac) {
		/* A17 add_associated_sta removes any old entry before adding
		 * a station. An outstanding RX exchange is not that entry.
		 */
		peer = f21_sap_lookup(&c->sap, params->mac);
		if (!peer || !peer->aid)
			goto out;
	}
	ret = f21_own(c, true);
	if (ret)
		goto out;
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++) {
		struct mt6761_ap_peer *p = &c->sap.clients.slots[i];

		if (p->phase == MT6761_PEER_FREE || (peer && p != peer))
			continue;
		ret = f21_sap_remove(c, p);
		if (ret)
			break;
	}
	if (f21_own(c, false) || c->sap.peer_fault) {
		f21_stop(c);
		ret = -EIO;
	}
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_sap_station_info(struct f21_sap *ap, struct mt6761_ap_peer *p,
				struct station_info *info)
{
	if (!ap->running || !p || !p->aid || p->phase == MT6761_PEER_REMOVING)
		return -ENOENT;
	info->generation = ap->generation;
	/* f21_change_station rejects MFP. Report it off for this AP until
	 * the driver negotiates protection and tracks it per association.
	 */
	info->sta_flags.mask = BIT(NL80211_STA_FLAG_AUTHENTICATED) |
			       BIT(NL80211_STA_FLAG_ASSOCIATED) |
			       BIT(NL80211_STA_FLAG_AUTHORIZED) |
			       BIT(NL80211_STA_FLAG_MFP) |
			       BIT(NL80211_STA_FLAG_SHORT_PREAMBLE) |
			       BIT(NL80211_STA_FLAG_WME);
	info->sta_flags.set = BIT(NL80211_STA_FLAG_AUTHENTICATED);
	if (p->phase == MT6761_PEER_ACTIVE)
		info->sta_flags.set |= BIT(NL80211_STA_FLAG_ASSOCIATED);
	if (p->authorized)
		info->sta_flags.set |= BIT(NL80211_STA_FLAG_AUTHORIZED);
	if (p->short_preamble)
		info->sta_flags.set |= BIT(NL80211_STA_FLAG_SHORT_PREAMBLE);
	if (p->qos)
		info->sta_flags.set |= BIT(NL80211_STA_FLAG_WME);
	info->signal = mt6761_wifi_rcpi_mbm(p->rcpi) / 100;
	info->filled = BIT_ULL(NL80211_STA_INFO_STA_FLAGS) | BIT_ULL(NL80211_STA_INFO_SIGNAL);
	if (p->phase == MT6761_PEER_ACTIVE) {
		info->connected_time = ktime_get_boottime_seconds() - p->connected_at;
		info->rx_bytes = p->rx_bytes;
		info->rx_packets = p->rx_packets;
		info->filled |= BIT_ULL(NL80211_STA_INFO_CONNECTED_TIME) |
				BIT_ULL(NL80211_STA_INFO_RX_BYTES64) |
				BIT_ULL(NL80211_STA_INFO_RX_PACKETS);
	}
	return 0;
}

static int f21_get_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			   const u8 *mac, struct station_info *info)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct f21_join *j = &c->join;
	int ret = -ENOENT;

	mutex_lock(&c->lock);
	if (wdev == &phy->station && wdev->iftype == NL80211_IFTYPE_AP) {
		ret = f21_sap_station_info(&c->sap, f21_sap_lookup(&c->sap, mac), info);
	} else if (wdev == &phy->station && j->state == F21_CONNECTED &&
		   ether_addr_equal(mac, j->ap.bssid)) {
		info->connected_time = ktime_get_boottime_seconds() - j->connected_at;
		info->signal = mt6761_wifi_rcpi_mbm(j->ap.rcpi) / 100;
		info->rx_bytes = j->rx_bytes;
		info->rx_packets = j->rx_packets;
		info->filled = BIT_ULL(NL80211_STA_INFO_CONNECTED_TIME) |
			       BIT_ULL(NL80211_STA_INFO_SIGNAL) |
			       BIT_ULL(NL80211_STA_INFO_RX_BYTES64) |
			       BIT_ULL(NL80211_STA_INFO_RX_PACKETS);

		/* Only an activated peer reaches F21_CONNECTED. Authorization
		 * is a separate controlled-port decision on a secured link.
		 * Both f21_connect() and rsn_psk_ccmp() exclude PMF, so no
		 * accepted association uses it. Report the negotiated state
		 * instead when protected associations are supported.
		 */
		info->sta_flags.mask = BIT(NL80211_STA_FLAG_AUTHENTICATED) |
				       BIT(NL80211_STA_FLAG_ASSOCIATED) |
				       BIT(NL80211_STA_FLAG_AUTHORIZED) |
				       BIT(NL80211_STA_FLAG_MFP);
		info->sta_flags.set = BIT(NL80211_STA_FLAG_AUTHENTICATED) |
				      BIT(NL80211_STA_FLAG_ASSOCIATED);
		if (!j->link.akm || j->port.authorized)
			info->sta_flags.set |= BIT(NL80211_STA_FLAG_AUTHORIZED);
		info->filled |= BIT_ULL(NL80211_STA_INFO_STA_FLAGS);
		if (j->rx_rate) {
			info->rxrate = (struct rate_info){ .legacy = j->rx_rate };
			info->filled |= BIT_ULL(NL80211_STA_INFO_RX_BITRATE);
		}
		ret = 0;
	}
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_dump_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			    int idx, u8 *mac, struct station_info *info)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	int ret = -ENOENT;

	if (wdev != &phy->station || idx < 0)
		return -EINVAL;
	mutex_lock(&c->lock);
	if (wdev->iftype == NL80211_IFTYPE_STATION) {
		if (!idx && c->join.state == F21_CONNECTED) {
			ether_addr_copy(mac, c->join.ap.bssid);
			mutex_unlock(&c->lock);
			return f21_get_station(wiphy, wdev, mac, info);
		}
		goto out;
	}
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++) {
		struct mt6761_ap_peer *p = &c->sap.clients.slots[i];

		if (!p->aid || p->phase == MT6761_PEER_REMOVING || idx--)
			continue;
		ret = f21_sap_station_info(&c->sap, p, info);
		if (!ret)
			ether_addr_copy(mac, p->addr);
		break;
	}
out:
	mutex_unlock(&c->lock);
	return ret;
}

/* gen4m os/linux/gl_cfg80211.c mtk_cfg80211_set_power_mgmt.
 * Keep CAM through association until the AP has supplied a valid TIM.
 */
static int f21_set_power_mgmt(struct wiphy *wiphy, struct net_device *dev,
			      bool enabled, int timeout)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	enum mt6761_wifi_ps mode = MT6761_WIFI_CAM;
	struct f21_join *j = &c->join;
	int ret = 0;

	if (enabled)
		mode = timeout == -1 ? MT6761_WIFI_FAST_PSP : MT6761_WIFI_MAX_PSP;
	mutex_lock(&c->lock);
	if (dev != c->netdev || c->shutdown) {
		ret = -ENODEV;
		goto out;
	}
	if (!c->station_up || !c->servicing) {
		ret = -ENETDOWN;
		goto out;
	}
	if (j->state == F21_CONNECTED && j->pm_link && mode != j->profile) {
		if (enabled && !j->tim_present) {
			ret = -EOPNOTSUPP;
			goto out;
		}
		ret = f21_own(c, true);
		if (ret)
			goto out;
		ret = mt6761_wifi_pm_profile(&c->pdma, &c->sequence, mode);
		if (f21_own(c, false)) {
			f21_stop(c);
			ret = -EIO;
		}
		if (ret)
			goto out;
		j->profile = mode;
	}
	c->requested_ps = mode;
out:
	mutex_unlock(&c->lock);
	return ret;
}

/* CCMP only, with the AP as authenticator. Never fall back to the STA
 * key slots when the AP is down or a client has already departed.
 */
static int f21_sap_key(struct f21_conn *c, u8 index, bool pairwise, const u8 *mac,
		       struct key_params *params)
{
	struct f21_sap *ap = &c->sap;
	struct mt6761_ap_peer *peer = NULL;
	int ret = -ENOENT;

	mutex_lock(&c->lock);
	if (!ap->running || c->shutdown || !c->servicing)
		goto out;
	if (pairwise) {
		peer = f21_sap_lookup(ap, mac);
		if (!peer)
			goto out;
	}
	ret = f21_own(c, true);
	if (ret)
		goto out;
	ret = mt6761_ap_ccmp(&c->pdma, &c->sequence, &ap->keys, &ap->data,
			      c->netdev->dev_addr, peer, index, params ? params->key : NULL,
			      params ? params->key_len : 0,
			      params && params->seq_len ? params->seq : NULL);
	if (f21_own(c, false) || (!params && ret && ret != -ENOENT)) {
		f21_stop(c);
		ret = -EIO;
	}
out:
	mutex_unlock(&c->lock);
	return ret;
}

/* Single infrastructure station. N9 encrypts all ordinary uplink traffic
 * for the AP, including Ethernet multicast. Group keys are receive only.
 */
static int f21_station_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
			   u8 index, bool pairwise, const u8 *mac, struct key_params *params)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct f21_join *j = &c->join;
	struct mt6761_wifi_port *port = &j->port;
	u8 *pn = port->pn[!pairwise];
	bool installed;
	int ret;

	if (link_id != -1 || wdev != &phy->station || index > 3 ||
	    (pairwise ? index || !mac : !!mac))
		return -EINVAL;
	if (params && (params->cipher != WLAN_CIPHER_SUITE_CCMP ||
		       params->mode != NL80211_KEY_RX_TX || params->key_len != 16 ||
		       !params->key || params->vlan_id ||
		       (params->seq_len && (params->seq_len != 6 || !params->seq))))
		return -EOPNOTSUPP;

	if (wdev->iftype == NL80211_IFTYPE_AP)
		return f21_sap_key(c, index, pairwise, mac, params);
	mutex_lock(&c->lock);
	ret = -ENOENT;
	if (!c->servicing || j->state != F21_CONNECTED || !j->link.akm ||
	    (pairwise && !ether_addr_equal(mac, j->ap.bssid)))
		goto out;
	installed = pairwise ? port->pairwise : port->group && port->group_index == index;
	if (!params && !installed)
		goto out;
	/* Never rewind a live key's packet number on duplicate installation. */
	if (params && installed) {
		ret = -EALREADY;
		goto out;
	}
	ret = f21_own(c, true);
	if (ret)
		goto out;
	ret = mt6761_wifi_station_ccmp(&c->pdma, &c->sequence, j->ap.bssid,
				       pairwise, index, params ? params->key : NULL,
				       params ? params->key_len : 0);
	if (f21_own(c, false)) {
		f21_stop(c);
		ret = -EIO;
		goto out;
	}
	if (ret) {
		f21_leave(c, WLAN_REASON_UNSPECIFIED);
		goto out;
	}
	if (params && params->seq_len)
		memcpy(pn, params->seq, 6);
	else
		memset(pn, 0, 6);
	if (pairwise) {
		port->pairwise = !!params;
		if (!params)
			port->authorized = false;
	} else {
		port->group = !!params;
		port->group_index = index;
	}
	netdev_dbg(c->netdev, "station %s key %s\n", pairwise ? "pairwise" : "group",
		   params ? "queued" : "removed");
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_add_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
		       u8 index, bool pairwise, const u8 *mac, struct key_params *params)
{
	if (!params)
		return -EINVAL;
	return f21_station_key(wiphy, wdev, link_id, index, pairwise, mac, params);
}

static int f21_del_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
		       u8 index, bool pairwise, const u8 *mac)
{
	return f21_station_key(wiphy, wdev, link_id, index, pairwise, mac, NULL);
}

static int f21_default_key(struct wiphy *wiphy, struct net_device *dev, int link_id,
			   u8 index, bool unicast, bool multicast)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct f21_sap *ap = &c->sap;
	int ret = -ENOENT;

	if (dev->ieee80211_ptr != &phy->station || phy->station.iftype != NL80211_IFTYPE_AP ||
	    link_id != -1 || index > 3 || !multicast)
		return -EOPNOTSUPP;
	mutex_lock(&c->lock);
	if (!ap->running || c->shutdown || !c->servicing)
		goto out;
	ret = f21_own(c, true);
	if (ret)
		goto out;
	ret = mt6761_ap_default(&c->pdma, &c->sequence, &ap->keys, &ap->data, index);
	if (f21_own(c, false)) {
		f21_stop(c);
		ret = -EIO;
	}
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_change_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			      const u8 *mac, struct station_parameters *params)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct f21_join *j = &c->join;
	u32 mask = BIT(NL80211_STA_FLAG_AUTHORIZED);
	int ret = -ENOENT;

	if (wdev == &phy->station && wdev->iftype == NL80211_IFTYPE_AP) {
		struct mt6761_ap_peer *peer;
		u32 set;

		ret = cfg80211_check_station_change(wiphy, params, CFG80211_STA_AP_CLIENT);
		if (ret)
			return ret;
		set = params->sta_flags_set & params->sta_flags_mask;
		if (!f21_sap_untagged(wdev, params) || params->airtime_weight ||
		    set & BIT(NL80211_STA_FLAG_MFP))
			return -EOPNOTSUPP;
		mutex_lock(&c->lock);
		peer = f21_sap_lookup(&c->sap, mac);
		ret = -ENOENT;
		if (!c->sap.running || !peer || !peer->aid)
			goto out;
		ret = -EOPNOTSUPP;
		if ((params->sta_flags_mask & BIT(NL80211_STA_FLAG_WME)) &&
		    !!(set & BIT(NL80211_STA_FLAG_WME)) != peer->qos)
			goto out;
		ret = -EAGAIN;
		if ((set & mask) && peer->phase != MT6761_PEER_ACTIVE)
			goto out;
		if (params->sta_flags_mask & BIT(NL80211_STA_FLAG_SHORT_PREAMBLE))
			peer->short_preamble = !!(set & BIT(NL80211_STA_FLAG_SHORT_PREAMBLE));
		if (params->sta_flags_mask & mask)
			peer->authorized = !!(set & mask);
		ret = 0;
out:
		mutex_unlock(&c->lock);
		return ret;
	}
	if (wdev != &phy->station || !mac || params->sta_flags_mask != mask)
		return -EOPNOTSUPP;
	mutex_lock(&c->lock);
	if (j->state == F21_CONNECTED && ether_addr_equal(mac, j->ap.bssid)) {
		j->port.authorized = !!(params->sta_flags_set & mask);
		ret = 0;
	}
	mutex_unlock(&c->lock);
	return ret;
}

/*
 * Use the nl80211 down/change/up sequence. Like mac80211, reject a
 * live role change so ndo_stop drains workers and drops the previous
 * firmware context before ndo_open reuses the same BSS and WTBL slots.
 */
static int f21_change_iface(struct wiphy *wiphy, struct net_device *dev,
			    enum nl80211_iftype type, struct vif_params *params)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	int ret = 0;

	if ((type != NL80211_IFTYPE_STATION && type != NL80211_IFTYPE_AP) ||
	    !(wiphy->interface_modes & BIT(type)) || (params && params->use_4addr > 0))
		return -EOPNOTSUPP;
	mutex_lock(&c->lock);
	if (c->shutdown || c->netdev != dev)
		ret = -ENODEV;
	else if (dev->ieee80211_ptr->iftype != type) {
		if (netif_running(dev) || c->station_up || c->sap_up ||
		    c->pno_active || c->pno_pending || c->scan_channels ||
		    c->scan_req || c->roc_channel || c->join.state != F21_IDLE)
			ret = -EBUSY;
		else
			dev->ieee80211_ptr->iftype = type;
	}
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_start_ap(struct wiphy *, struct net_device *, struct cfg80211_ap_settings *);
static int f21_stop_ap(struct wiphy *, struct net_device *, unsigned int);
static int f21_change_beacon(struct wiphy *, struct net_device *, struct cfg80211_ap_update *);

static u8 f21_sap_pid(struct f21_conn *c)
{
	for (unsigned int n = 0; n <= ARRAY_SIZE(c->sap.pending); n++) {
		u8 pid = f21_next_pid(c);
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(c->sap.pending); i++)
			if (c->sap.pending[i].frame && c->sap.pending[i].pid == pid)
				break;
		if (i == ARRAY_SIZE(c->sap.pending))
			return pid;
	}
	return 0;
}

/* On-channel SAP traffic only. cfg80211 owns params until this returns. */
static int f21_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
		       struct cfg80211_mgmt_tx_params *params, u64 *cookie)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	struct f21_sap *ap = &c->sap;
	struct f21_ap_tx *tx = NULL;
	struct mt6761_ap_peer *peer = NULL;
	u8 *copy = NULL, wtbl, pid = 0, subtype;
	bool reply = false;
	u16 rate;
	int ret = -ENETDOWN;

	if (wdev != &phy->station || wdev->iftype != NL80211_IFTYPE_AP ||
	    params->wait || params->n_csa_offsets || params->link_id > 0)
		return -EOPNOTSUPP;
	if (!params->buf || params->len < 26 || params->len > IEEE80211_MAX_FRAME_LEN ||
	    (!params->dont_wait_for_ack && !cookie))
		return -EINVAL;

	mutex_lock(&c->lock);
	if (!c->servicing || c->shutdown || !ap->running)
		goto out;
	ret = -EOPNOTSUPP;
	if (params->chan && params->chan != &phy->channels[ap->settings.channel - 1])
		goto out;
	rate = ap->settings.rates.fixed;
	if (params->no_cck && rate < 4) {
		if (!(ap->settings.rates.supported & BIT(6)))
			goto out;
		rate = 0x4b; /* 6 Mbps */
	}
	wtbl = mt6761_ap_peer_wtbl(&ap->clients, params->buf + 4);
	if (wtbl)
		peer = &ap->clients.slots[wtbl - 3];
	subtype = params->buf[0] >> 4;
	if (subtype == 11 || subtype == 1 || subtype == 3) {
		ret = -EINVAL;
		if (params->len < 30 || params->dont_wait_for_ack || !peer ||
		    ap->response[peer->index] != subtype ||
		    peer->phase != (subtype == 11 ? MT6761_PEER_AUTH_TX : MT6761_PEER_ASSOC_TX))
			goto out;
		if (subtype != 11 && !get_unaligned_le16(params->buf + 26) &&
		    (!peer->aid || get_unaligned_le16(params->buf + 28) != (0xc000 | peer->aid)))
			goto out;
		ret = -EBUSY;
		for (unsigned int i = 0; i < ARRAY_SIZE(ap->pending); i++)
			if (ap->pending[i].frame && ap->pending[i].wtbl == wtbl &&
			    ap->pending[i].peer_reply)
				goto out;
		reply = true;
	}
	if (!params->dont_wait_for_ack) {
		ret = -EBUSY;
		for (unsigned int i = 0; i < ARRAY_SIZE(ap->pending); i++)
			if (!ap->pending[i].frame) {
				tx = &ap->pending[i];
				break;
			}
		if (!tx)
			goto out;
		pid = f21_sap_pid(c);
		if (!pid)
			goto out;
		ret = -ENOMEM;
		copy = kmemdup(params->buf, params->len, GFP_KERNEL);
		if (!copy)
			goto out;
	}

	ret = f21_own(c, true);
	if (ret)
		goto out;
	ret = mt6761_wifi_sap_tx(&c->pdma, pid, wtbl, c->netdev->dev_addr, params->buf,
				 params->len, rate, params->dont_wait_for_ack);
	if ((ret && reply) || (!ret && !tx && peer && (subtype == 10 || subtype == 12)))
		f21_sap_remove(c, peer);
	if (f21_own(c, false) || ap->peer_fault) {
		f21_stop(c);
		ret = -EIO;
		goto out;
	}
	if (!ret && tx) {
		tx->peer_reply = reply;
		tx->pid = pid;
		tx->wtbl = wtbl ?: c->pdma.caps.default_wtbl;
		tx->sn = c->pdma.management_sn;
		tx->deadline = jiffies + msecs_to_jiffies(500);
		tx->frame = copy;
		copy = NULL;
		tx->len = params->len;
		tx->cookie = ++ap->cookie;
		*cookie = tx->cookie;
		queue_delayed_work(system_wq, &ap->timeout, msecs_to_jiffies(500));
	}
out:
	mutex_unlock(&c->lock);
	kfree(copy);
	return ret;
}

static int f21_get_channel(struct wiphy *wiphy, struct wireless_dev *wdev,
			   unsigned int link_id, struct cfg80211_chan_def *chandef)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	u8 channel = 0;

	if (link_id || wdev != &phy->station)
		return -EINVAL;

	mutex_lock(&c->lock);
	if (c->servicing && !c->shutdown) {
		if (wdev->iftype == NL80211_IFTYPE_AP && c->sap.running)
			channel = c->sap.settings.channel;
		else if (wdev->iftype == NL80211_IFTYPE_STATION &&
			 c->join.state == F21_CONNECTED)
			channel = c->join.link.channel;
	}
	mutex_unlock(&c->lock);

	if (!channel || channel > ARRAY_SIZE(phy->channels))
		return -ENODATA;

	/* Both roles currently negotiate only legacy 20 MHz operation. */
	cfg80211_chandef_create(chandef, &phy->channels[channel - 1], NL80211_CHAN_NO_HT);
	return 0;
}

static int f21_suspend(struct wiphy *wiphy, struct cfg80211_wowlan *wow);
static int f21_resume(struct wiphy *wiphy);

static const struct cfg80211_ops f21_cfg_ops = {
	.suspend = f21_suspend,
	.resume = f21_resume,
	.get_channel = f21_get_channel,
	.mgmt_tx = f21_mgmt_tx,
	.start_ap = f21_start_ap,
	.stop_ap = f21_stop_ap,
	.change_beacon = f21_change_beacon,
	.change_virtual_intf = f21_change_iface,
	.add_key = f21_add_key,
	.del_key = f21_del_key,
	.set_default_key = f21_default_key,
	.add_station = f21_add_station,
	.del_station = f21_del_station,
	.dump_station = f21_dump_station,
	.change_station = f21_change_station,
	.set_power_mgmt = f21_set_power_mgmt,
	.get_station = f21_get_station,
	.remain_on_channel = f21_remain,
	.cancel_remain_on_channel = f21_cancel_remain,
	.connect = f21_connect,
	.disconnect = f21_disconnect,
	.sched_scan_start = f21_pno_start,
	.sched_scan_stop = f21_pno_stop,
	.scan = f21_station_scan,
	.abort_scan = f21_station_abort,
};

static struct f21_conn *f21_station_conn(struct net_device *dev)
{
	struct f21_phy *phy = wiphy_priv(dev->ieee80211_ptr->wiphy);

	return phy->conn;
}

/* Called with AXI ownership. cfg80211 applies its channel rules first. */
static int f21_domain_submit(struct f21_conn *c)
{
	struct f21_phy *phy = wiphy_priv(c->wiphy);
	struct mt6761_wifi_channel entries[ARRAY_SIZE(phy->channels)];
	size_t count = 0;
	int ret;

	lockdep_assert_held(&c->lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(phy->channels); i++) {
		struct ieee80211_channel *ch = &phy->channels[i];
		u32 flags = READ_ONCE(ch->flags);

		if (flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_20MHZ |
			     IEEE80211_CHAN_RADAR | IEEE80211_CHAN_PSD))
			continue;
		entries[count].max_dbm = min(READ_ONCE(ch->max_power),
					      READ_ONCE(ch->max_reg_power));
		entries[count].channel = ch->hw_value;
		entries[count++].flags = flags;
	}
	ret = mt6761_wifi_domain(&c->pdma, &c->sequence, phy->alpha2, entries, count);
	if (!ret)
		dev_info(c->hif->dev, "WLAN limits queued for %zu channels\n", count);
	return ret;
}

static void f21_reg_notify(struct wiphy *wiphy, struct regulatory_request *req)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	int ret;

	mutex_lock(&c->lock);
	/* An intersection is not necessarily the requesting country's domain. */
	if (req && !req->intersect)
		memcpy(phy->alpha2, req->alpha2, sizeof(phy->alpha2));
	else
		memset(phy->alpha2, 0, sizeof(phy->alpha2));
	if (c->wiphy != wiphy || (!c->station_up && !c->sap_up) ||
	    !c->servicing || c->shutdown)
		goto out;
	ret = f21_own(c, true);
	if (!ret) {
		ret = f21_domain_submit(c);
		if (f21_own(c, false)) {
			f21_stop(c);
			ret = -EIO;
		}
	}
	if (ret)
		dev_warn(c->hif->dev, "WLAN domain update failed: %d\n", ret);
out:
	mutex_unlock(&c->lock);
}

static int f21_role_bss(struct f21_conn *c, bool active, bool sap)
{
	int ret, release;

	lockdep_assert_held(&c->lock);
	ret = f21_own(c, true);
	if (ret)
		return ret;
	if (active) {
		ret = f21_domain_submit(c);
		if (ret)
			goto release;
	}
	ret = mt6761_wifi_set_bss_active(&c->pdma, &c->sequence, c->netdev->dev_addr,
					 active, sap);
	if (!ret && active)
		ret = mt6761_wifi_pm_profile(&c->pdma, &c->sequence, MT6761_WIFI_CAM);
release:
	release = f21_own(c, false);
	return release ?: ret;
}

/* Channel privilege is temporary. The AP BSS outlives its startup grant. */
static void f21_sap_expire(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn,
					   sap.release);
	struct f21_sap *ap = &c->sap;

	mutex_lock(&c->lock);
	if (ap->requested && ap->running && time_after_eq(jiffies, ap->deadline)) {
		ap->requested = false;
		if (f21_roc_cmd(c, ap->token, 0, 0) && c->servicing)
			f21_stop(c);
	}
	mutex_unlock(&c->lock);
}

/* Reached only after successful BSS activation or from a running AP. */
static int f21_sap_teardown(struct f21_conn *c)
{
	struct f21_sap *ap = &c->sap;
	int ret;

	lockdep_assert_held(&c->lock);
	f21_sap_flush(c);
	cancel_delayed_work(&ap->release);
	netif_carrier_off(c->netdev);
	netif_stop_queue(c->netdev);
	ret = f21_own(c, true);
	if (ret)
		goto fail;
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++) {
		struct mt6761_ap_peer *peer = &ap->clients.slots[i];

		if (peer->phase == MT6761_PEER_FREE)
			continue;
		ret = f21_sap_remove(c, peer);
		if (ret)
			goto fail;
	}
	if (ap->keys.installed) {
		ret = mt6761_ap_ccmp(&c->pdma, &c->sequence, &ap->keys, &ap->data,
				      c->netdev->dev_addr, NULL, ap->keys.index, NULL, 0, NULL);
		if (ret)
			goto fail;
	}
	memzero_explicit(&ap->keys, sizeof(ap->keys));
	memset(&ap->data, 0, sizeof(ap->data));
	if (ap->pm_created)
		ret = mt6761_ap_beacon_stop(&c->pdma, &c->sequence, 0);
	if (!ret && ap->requested)
		ret = mt6761_wifi_roc(&c->pdma, &c->sequence, ap->token, 0, 0);
	if (!ret)
		ret = mt6761_wifi_set_bss_active(&c->pdma, &c->sequence,
						 c->netdev->dev_addr, false, true);
	ap->running = false;
	ap->pm_created = false;
	ap->requested = false;
	if (!ret)
		ret = f21_own(c, false);
	if (!ret)
		return 0;
fail:
	f21_stop(c);
	return ret;
}

static int f21_sap_info(struct f21_conn *c, const struct mt6761_ap_settings *settings)
{
	const struct mt6761_ap_beacon *b = &settings->beacon;
	const u8 *erp = cfg80211_find_ie(WLAN_EID_ERP_INFO, b->ies, b->len);
	struct mt6761_sap_bss sap = {
		.local = c->netdev->dev_addr,
		.ssid = settings->ssid,
		.ssid_len = settings->ssid_len,
		.ht = settings->ht,
		.clients = !!f21_sap_active(&c->sap),
		.ies = b->ies,
		.ies_len = b->len,
		.channel = settings->channel,
		.qbss = !!cfg80211_find_vendor_ie(0x0050f2, 2, b->ies, b->len),
		.erp_protection = erp && erp[1] == 1 && (erp[2] & WLAN_ERP_USE_PROTECTION),
		.short_preamble = !!(b->capability & WLAN_CAPABILITY_SHORT_PREAMBLE),
		.short_slot = !!(b->capability & WLAN_CAPABILITY_SHORT_SLOT_TIME),
	};

	return mt6761_wifi_sap_info(&c->pdma, &c->sequence, &sap);
}

/*
 * gen4m mgmt/p2p_role_state.c and p2p_func.c p2pFuncStartGO at
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5. Keep AXI ownership across
 * the grant. Drop only the transport mutex so the IRQ worker can run.
 * cfg80211 serializes role changes while this callback is sleeping.
 */
static int f21_start_ap(struct wiphy *wiphy, struct net_device *dev,
			struct cfg80211_ap_settings *s)
{
	struct f21_conn *c = f21_station_conn(dev);
	struct f21_sap *ap = &c->sap;
	unsigned long done, now;
	int ret;

	if ((s->chandef.width == NL80211_CHAN_WIDTH_20 &&
	     !wiphy->bands[NL80211_BAND_2GHZ]->ht_cap.ht_supported) ||
	    !(wiphy->interface_modes & BIT(NL80211_IFTYPE_AP)) ||
	    !cfg80211_reg_can_beacon(wiphy, &s->chandef, NL80211_IFTYPE_AP))
		return -EOPNOTSUPP;
	mutex_lock(&c->lock);
	ret = -ENETDOWN;
	if (c->shutdown || !c->servicing || !c->sap_up || c->netdev != dev)
		goto out;
	ret = -EBUSY;
	if (ap->running || ap->requested || c->station_up || c->scan_channels ||
	    c->pno_active || c->roc_channel || c->join.state != F21_IDLE)
		goto out;
	ret = mt6761_ap_translate(&ap->settings, s, dev->dev_addr);
	if (ret)
		goto out;
	ret = f21_role_bss(c, true, true);
	if (ret)
		goto fail;
	ret = f21_own(c, true);
	if (ret)
		goto fail;
	ap->token = ++c->roc_cookie;
	reinit_completion(&ap->granted);
	ret = mt6761_wifi_sap_channel(&c->pdma, &c->sequence, ap->token, ap->settings.channel);
	if (ret)
		goto unwind;
	ap->deadline = jiffies + HZ;
	ap->result = -EINPROGRESS;
	ap->requested = true;
	mutex_unlock(&c->lock);
	done = wait_for_completion_timeout(&ap->granted, HZ);
	mutex_lock(&c->lock);
	if (!c->servicing || !ap->requested) {
		ret = -EHOSTDOWN;
		goto out;
	}
	ret = done ? ap->result : -ETIMEDOUT;
	if (ret)
		goto unwind;
	if (time_after_eq(jiffies, ap->deadline)) {
		ret = -ETIMEDOUT;
		goto unwind;
	}
	ret = f21_sap_info(c, &ap->settings);
	if (ret)
		goto unwind;
	if (time_after_eq(jiffies, ap->deadline)) {
		ret = -ETIMEDOUT;
		goto unwind;
	}
	ret = mt6761_ap_beacon_start(&c->pdma, &c->sequence, 0, &ap->settings.beacon);
	if (ret)
		goto unwind;
	/* PM creation needs a matching abort even if the grant just expired. */
	ap->pm_created = true;
	if (time_after_eq(jiffies, ap->deadline)) {
		ret = -ETIMEDOUT;
		goto unwind;
	}
	ret = f21_own(c, false);
	if (ret)
		goto unwind;
	now = jiffies;
	if (time_after_eq(now, ap->deadline)) {
		ret = -ETIMEDOUT;
		goto unwind;
	}
	ap->running = true;
	netif_carrier_on(dev);
	netif_wake_queue(dev);
	mod_delayed_work(system_wq, &ap->release, ap->deadline - now);
	goto out;
unwind:
	if (f21_sap_teardown(c))
		netdev_err(dev, "SAP startup unwind failed\n");
	goto out;
fail:
	f21_stop(c);
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_stop_ap(struct wiphy *wiphy, struct net_device *dev, unsigned int link_id)
{
	struct f21_conn *c = f21_station_conn(dev);
	int ret;

	if (link_id)
		return -EOPNOTSUPP;
	mutex_lock(&c->lock);
	/*
	 * A failed beacon rollback can already have stopped the AP. Let
	 * cfg80211 clear its beacon interval before a new start. Never
	 * acknowledge a failed WLAN power-off while it is still active.
	 */
	if (dev != c->netdev || !c->sap_up)
		ret = -ENODEV;
	else if (c->sap.running)
		ret = f21_sap_teardown(c);
	else if (!c->servicing && c->wifi.active)
		ret = f21_stop(c);
	else
		ret = 0;
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_change_beacon(struct wiphy *wiphy, struct net_device *dev,
			     struct cfg80211_ap_update *update)
{
	struct f21_conn *c = f21_station_conn(dev);
	struct mt6761_ap_settings next;
	int ret = -ENETDOWN;

	mutex_lock(&c->lock);
	if (!c->servicing || !c->sap.running || c->shutdown)
		goto out;
	ret = mt6761_ap_change(&next, &c->sap.settings, update, dev->dev_addr);
	if (ret)
		goto out;
	ret = f21_own(c, true);
	if (ret)
		goto out;
	ret = f21_sap_info(c, &next);
	if (!ret) {
		ret = mt6761_ap_beacon_update(&c->pdma, &c->sequence, 0, &next.beacon);
		/* Restore both records in order if BSS info was already queued. */
		if (ret && (f21_sap_info(c, &c->sap.settings) ||
			    mt6761_ap_beacon_update(&c->pdma, &c->sequence, 0,
						    &c->sap.settings.beacon))) {
			if (f21_sap_teardown(c))
				netdev_err(dev, "SAP beacon rollback failed\n");
			goto out;
		}
	}
	if (f21_own(c, false)) {
		f21_stop(c);
		ret = -EIO;
	} else if (!ret) {
		c->sap.settings = next;
	}
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_station_open(struct net_device *dev)
{
	struct f21_conn *c = f21_station_conn(dev);
	bool sap = dev->ieee80211_ptr->iftype == NL80211_IFTYPE_AP;
	int ret = 0;

	mutex_lock(&c->lock);
	if (c->shutdown || c->netdev != dev)
		ret = -ENODEV;
	else if (!c->servicing) {
		/*
		 * A failed close retains the WLAN vote and DMA resources.
		 * Finish that shutdown before reusing the interface. The
		 * N9 stop path remembers a power command already sent.
		 */
		if (c->wifi.active)
			ret = f21_stop(c);
		if (!ret)
			ret = f21_start(c);
		c->station_power = !ret;
	}
	if (!ret && !sap) {
		ret = f21_role_bss(c, true, false);
		if (ret) {
			netdev_err(dev, "BSS startup failed: %d, unwind %d\n", ret, f21_stop(c));
			c->station_power = false;
		}
	}
	if (!ret) {
		c->station_up = !sap;
		c->sap_up = sap;
		netif_carrier_off(dev);
		netif_stop_queue(dev);
	}
	mutex_unlock(&c->lock);
	return ret;
}

static int f21_station_close(struct net_device *dev)
{
	struct f21_conn *c = f21_station_conn(dev);

	netif_tx_disable(dev);
	mutex_lock(&c->lock);
	if (c->sap.running && f21_sap_teardown(c))
		netdev_err(dev, "SAP shutdown failed\n");
	if (c->station_up)
		f21_leave(c, WLAN_REASON_DEAUTH_LEAVING);
	c->station_up = false;
	if (c->roc_channel)
		f21_roc_release(c);
	f21_scan_finish(c, true);
	/* A full function shutdown discards the BSS and any in-flight scan. */
	if (!c->sap_up && c->servicing && !c->station_power &&
	    !c->scan_channels && !c->pno_active && f21_role_bss(c, false, false)) {
		netdev_err(dev, "BSS teardown failed, stopping WLAN\n");
		c->station_power = true;
	}
	if (c->servicing && (c->station_power || c->scan_channels || c->pno_active) && f21_stop(c))
		netdev_err(dev, "WLAN shutdown failed\n");
	c->station_power = false;
	c->sap_up = false;
	netif_carrier_off(dev);
	mutex_unlock(&c->lock);
	cancel_work_sync(&c->tx_work);
	cancel_work_sync(&c->groups_work);
	skb_queue_purge(&c->tx_queue);
	return 0;
}

static bool f21_tx_allowed(struct f21_conn *c, struct sk_buff *skb)
{
	const struct f21_join *j = &c->join;
	bool unprotected = false;
	bool control;

	if (j->state != F21_CONNECTED || skb->len < ETH_HLEN)
		return false;
	control = get_unaligned_be16(skb->data + 12) == ETH_P_PAE;
	if (!j->link.akm)
		return !control;
	if (control) {
		const u8 *eapol = skb->data + ETH_HLEN;

		if (!ether_addr_equal(skb->data, j->ap.bssid) ||
		    skb->len < ETH_HLEN + 4 ||
		    get_unaligned_be16(eapol + 2) > skb->len - ETH_HLEN - 4)
			return false;
		/* gen4m leaves pairwise EAPOL-Key frames clear even if the
		 * deferred sender runs after the pairwise key was installed.
		 */
		if (eapol[1] == 3 && get_unaligned_be16(eapol + 2) < 3)
			return false;
		unprotected = j->no_encrypt || eapol[1] != 3 ||
			      (get_unaligned_be16(eapol + 5) & BIT(3));
	} else if (!j->port.authorized || !j->port.pairwise) {
		return false;
	}
	c->ap.protected_frame = j->port.pairwise && !unprotected;
	return true;
}

static bool f21_tx_route(struct f21_conn *c, struct sk_buff *skb, struct mt6761_wifi_peer *peer)
{
	if (c->sap_up && c->sap.running && !c->sap.peer_fault)
		return !mt6761_ap_data_tx(&c->sap.clients, &c->sap.data, c->netdev->dev_addr,
					   skb->data, skb->len, peer);
	if (!c->station_up || !f21_tx_allowed(c, skb))
		return false;
	*peer = c->ap;
	return true;
}

/* AXI ownership can sleep. Resolve the route under the transport lock. */
static void f21_station_tx(struct work_struct *work)
{
	struct f21_conn *c = container_of(work, struct f21_conn, tx_work);
	struct net_device *dev = c->netdev;
	struct sk_buff *skb;
	struct mt6761_wifi_peer peer;

	for (;;) {
		int ret = -ENETDOWN;

		mutex_lock(&c->lock);
		/* Its completion would wake the phone. The resume starts this again. */
		if (c->asleep) {
			mutex_unlock(&c->lock);
			break;
		}
		skb = f21_sap_ready_eapol(c);
		if (!skb)
			skb = skb_dequeue(&c->tx_queue);
		if (!skb) {
			mutex_unlock(&c->lock);
			break;
		}
		if (c->servicing && netif_carrier_ok(dev) && !skb_linearize(skb)) {
			unsigned int token;

			if (f21_sap_defer_eapol(c, skb)) {
				netif_wake_queue(dev);
				mutex_unlock(&c->lock);
				continue;
			}
			if (!f21_tx_route(c, skb, &peer))
				goto done;
			for (token = 0; token < ARRAY_SIZE(c->pdma.data_busy); token++)
				if (!c->pdma.data_busy[token])
					break;
			ret = token == ARRAY_SIZE(c->pdma.data_busy) ? -ENOSPC : f21_own(c, true);
			if (!ret) {
				ret = mt6761_wifi_pdma_ethernet(&c->pdma, token, &peer,
								  skb->data, skb->len);
				if (f21_own(c, false))
					f21_stop(c);
			}
		}
done:
		if (!ret) {
			dev->stats.tx_packets++;
			dev->stats.tx_bytes += skb->len;
		} else {
			dev->stats.tx_dropped++;
		}
		if ((c->station_up || (c->sap_up && c->sap.running)) && netif_carrier_ok(dev))
			netif_wake_queue(dev);
		mutex_unlock(&c->lock);
		dev_kfree_skb_any(skb);
	}
}

static netdev_tx_t f21_station_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct f21_conn *c = f21_station_conn(dev);

	netif_stop_queue(dev);
	skb_queue_tail(&c->tx_queue, skb);
	schedule_work(&c->tx_work);
	return NETDEV_TX_OK;
}

/*
 * The caller needs process context. The address list has its own lock. During
 * sleep only the IPv6 router advertisements may wake the phone and, unlike with
 * the BSP, the groups through which IPv6 asks for our own addresses.
 */
static void f21_group_list(struct net_device *dev, struct mt6761_wifi_groups *groups, bool sleep)
{
	static const u8 all_nodes[ETH_ALEN] = { 0x33, 0x33, 0, 0, 0, 1 };
	static const u8 solicited[3] = { 0x33, 0x33, 0xff };
	struct netdev_hw_addr *ha;

	memset(groups, 0, sizeof(*groups));
	netif_addr_lock_bh(dev);
	groups->broadcast = dev->flags & IFF_BROADCAST;
	groups->multicast = dev->flags & IFF_MULTICAST;
	if (groups->multicast) {
		groups->all = !sleep && ((dev->flags & IFF_ALLMULTI) ||
					 netdev_mc_count(dev) > MT6761_WIFI_GROUP_MAX);
		if (sleep)
			memcpy(groups->addr[groups->count++], all_nodes, ETH_ALEN);
		if (!groups->all) {
			netdev_for_each_mc_addr(ha, dev) {
				if (sleep && memcmp(ha->addr, solicited, sizeof(solicited)))
					continue;
				if (groups->count >= ARRAY_SIZE(groups->addr))
					break;
				memcpy(groups->addr[groups->count++], ha->addr, ETH_ALEN);
			}
		}
	}
	netif_addr_unlock_bh(dev);
}

/* ndo_set_rx_mode runs under the address lock. Snapshot the list in
 * process context and drop the spinlock before acquiring AXI ownership.
 */
static void f21_station_groups(struct work_struct *work)
{
	struct f21_conn *c = container_of(work, struct f21_conn, groups_work);
	struct mt6761_wifi_groups groups;
	int ret;

	mutex_lock(&c->lock);
	/* The current list follows when the sleep filters end. */
	if (c->shutdown || !c->station_up || !c->servicing || c->filtered)
		goto out;
	f21_group_list(c->netdev, &groups, false);
	ret = f21_own(c, true);
	if (!ret) {
		ret = mt6761_wifi_station_groups(&c->pdma, &c->sequence, &groups);
		if (f21_own(c, false))
			f21_stop(c);
	}
	if (ret)
		dev_warn_ratelimited(c->hif->dev, "station group update failed: %d\n", ret);
out:
	mutex_unlock(&c->lock);
}

static u8 f21_station_inet(struct net_device *dev, struct mt6761_wifi_inet *inet)
{
	const struct in_ifaddr *ifa;
	struct in_device *in_dev;
	u8 count = 0;

	rcu_read_lock();
	in_dev = __in_dev_get_rcu(dev);
	if (in_dev) {
		in_dev_for_each_ifa_rcu(ifa, in_dev) {
			if (count == MT6761_WIFI_INET_MAX)
				break;
			memcpy(inet[count].addr, &ifa->ifa_local, sizeof(inet->addr));
			memcpy(inet[count++].mask, &ifa->ifa_mask, sizeof(inet->mask));
		}
	}
	rcu_read_unlock();
	return count;
}

/*
 * gen4m os/linux/gl_init.c wlanSetSuspendMode: while the phone sleeps, of all
 * ARP requests only those for our own address may wake it.
 */
static int f21_sleep_mode(struct f21_conn *c, bool on)
{
	struct mt6761_wifi_inet inet[MT6761_WIFI_INET_MAX];
	struct mt6761_wifi_groups groups;
	u8 count = on ? f21_station_inet(c->netdev, inet) : 0;
	int ret;

	lockdep_assert_held(&c->lock);
	f21_group_list(c->netdev, &groups, on);
	ret = f21_own(c, true);
	if (ret)
		return ret;
	c->filtered = true;
	ret = mt6761_wifi_station_groups(&c->pdma, &c->sequence, &groups);
	if (!ret)
		ret = mt6761_wifi_arp_filter(&c->pdma, &c->sequence, inet, count);
	if (!ret)
		ret = mt6761_wifi_suspend_mode(&c->pdma, &c->sequence, on);
	if (!ret)
		c->filtered = on;
	if (!ret && on)
		c->settling = true;
	if (f21_own(c, false)) {
		f21_stop(c);
		ret = -EIO;
	}
	return ret;
}

/*
 * With stale filters the phone looks connected but misses ARP requests for a
 * new address. A command can fail, so repeat it and at last stop the function.
 */
static void f21_filters_off(struct f21_conn *c)
{
	int ret;

	lockdep_assert_held(&c->lock);
	if (c->shutdown || c->asleep || !c->filtered)
		return;
	ret = f21_sleep_mode(c, false);
	if (!ret || !c->servicing)
		return;
	if (c->filter_tries++ < F21_FILTER_TRIES) {
		mod_delayed_work(system_freezable_wq, &c->filter_work, HZ);
		return;
	}
	dev_err(c->hif->dev, "WLAN sleep filters stay on: %d, unwind %d\n", ret, f21_stop(c));
}

static void f21_filter_work(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn, filter_work);

	mutex_lock(&c->lock);
	f21_filters_off(c);
	mutex_unlock(&c->lock);
}

/* Nothing has come from the access point since the firmware reported it lost. */
static void f21_beacon_work(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn, beacon_work);

	mutex_lock(&c->lock);
	if (!c->shutdown && c->join.state == F21_CONNECTED &&
	    ktime_ms_delta(ktime_get_boottime(), c->join.heard) >= F21_BEACON_FILTER_MS) {
		netdev_info(c->netdev, "access point stays silent\n");
		pm_wakeup_event(c->hif->dev, F21_AWAKE_MS);
		f21_leave(c, WLAN_REASON_DISASSOC_DUE_TO_INACTIVITY);
	}
	mutex_unlock(&c->lock);
}

static void f21_awake(struct f21_conn *c)
{
	mutex_lock(&c->lock);
	c->asleep = false;
	c->filter_tries = 0;
	f21_filters_off(c);
	mutex_unlock(&c->lock);
	/* Send what has waited. */
	schedule_work(&c->tx_work);
}

static unsigned int f21_outstanding(struct f21_conn *c)
{
	unsigned int out = 0;

	mutex_lock(&c->lock);
	if (c->servicing) {
		if (memchr_inv(c->pdma.cmd_busy, 0, sizeof(c->pdma.cmd_busy)) ||
		    atomic_read(&c->pending) || atomic_read(&c->pdma.masked))
			out |= F21_OUT_COMMANDS;
		if (memchr_inv(c->pdma.data_busy, 0, sizeof(c->pdma.data_busy)))
			out |= F21_OUT_FRAMES;
		if (c->settling)
			out |= F21_OUT_REPORT;
	}
	mutex_unlock(&c->lock);
	return out;
}

/*
 * Android asks for a wake-up trigger, so cfg80211 keeps the association if this
 * returns 0. With 1 it disconnects first and calls again without a trigger.
 */
static int f21_suspend(struct wiphy *wiphy, struct cfg80211_wowlan *wow)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct f21_conn *c = phy->conn;
	unsigned int out, need = F21_OUT_COMMANDS | F21_OUT_FRAMES;
	bool wait = false;
	int ret = 0;

	mutex_lock(&c->lock);
	if (c->shutdown || !c->servicing)
		goto out;
	/* These end within seconds. Do not leave the firmware halfway. */
	if (c->scan_channels || c->roc_channel ||
	    (c->join.state != F21_IDLE && c->join.state != F21_CONNECTED)) {
		ret = -EBUSY;
		goto out;
	}
	if (!wow)
		goto out;
	if (c->sap_up) {
		ret = 1;
		goto out;
	}
	/*
	 * The channel grant of a new link ends by timer, which would wake the
	 * phone. Power save needs it until the first beacon.
	 */
	if (c->join.granted) {
		if (!c->join.pm_link) {
			ret = -EBUSY;
			goto out;
		}
		if (!f21_roc_cmd(c, c->join.token, 0, 0))
			c->join.granted = false;
	}
	if (c->join.state == F21_CONNECTED) {
		/* The last report has come, even if late. */
		if (!c->settling)
			c->report_misses = 0;
		c->asleep = true;
		if (f21_sleep_mode(c, true))
			ret = 1;
		else
			wait = true;
	}
out:
	mutex_unlock(&c->lock);
	if (!wait)
		return ret;
	/*
	 * The interrupt for each of them would end the sleep at once. But the
	 * report for a frame can be lost for good. Refuse a few sleeps, then
	 * accept that wake-up. A stuck command costs the link, as without trigger.
	 */
	if (c->frame_refusals >= F21_REFUSALS)
		need = F21_OUT_COMMANDS;
	/* Firmware that does not report must not delay every sleep. */
	if (c->report_misses < F21_REFUSALS)
		need |= F21_OUT_REPORT;
	if (read_poll_timeout(f21_outstanding, out, !(out & need), 500, 100000, false, c)) {
		u8 *refusals = out & F21_OUT_COMMANDS ? &c->command_refusals : &c->frame_refusals;

		/* Only the report is missing: sleep, at the risk of one wake-up. */
		if ((out & need) == F21_OUT_REPORT) {
			c->report_misses++;
			goto settled;
		}
		/* No resume follows an error. */
		f21_awake(c);
		if (*refusals >= F21_REFUSALS)
			return 1;
		(*refusals)++;
		return -EBUSY;
	}
settled:
	c->command_refusals = 0;
	if (!(out & ~F21_OUT_REPORT))
		c->frame_refusals = 0;
	return 0;
}

static int f21_resume(struct wiphy *wiphy)
{
	struct f21_phy *phy = wiphy_priv(wiphy);

	f21_awake(phy->conn);
	return 0;
}

static void f21_station_rx_mode(struct net_device *dev)
{
	struct f21_conn *c = f21_station_conn(dev);

	schedule_work(&c->groups_work);
}

static const struct net_device_ops f21_netdev_ops = {
	.ndo_set_rx_mode = f21_station_rx_mode,
	.ndo_open = f21_station_open,
	.ndo_stop = f21_station_close,
	.ndo_start_xmit = f21_station_xmit,
};

static struct net_device *f21_station_alloc(struct wiphy *wiphy)
{
	struct f21_phy *phy = wiphy_priv(wiphy);
	struct net_device *dev;

	dev = alloc_netdev(0, "wlan%d", NET_NAME_ENUM, ether_setup);
	if (!dev)
		return ERR_PTR(-ENOMEM);
	dev->netdev_ops = &f21_netdev_ops;
	dev->ieee80211_ptr = &phy->station;
	phy->station.netdev = dev;
	SET_NETDEV_DEV(dev, wiphy_dev(wiphy));
	eth_hw_addr_set(dev, wiphy->perm_addr);
	netif_carrier_off(dev);
	return dev;
}

/* Registration may call the regulatory notifier, which takes c->lock. */
static int f21_register_phy(struct f21_conn *c, const u8 *addr)
{
	struct net_device *netdev = NULL;
	struct wiphy *wiphy;

	lockdep_assert_held(&c->power_lock);
	wiphy = f21_phy_register(c->hif->dev, addr, c, &f21_cfg_ops);
	if (IS_ERR(wiphy))
		return PTR_ERR(wiphy);
	if (is_valid_ether_addr(addr)) {
		netdev = f21_station_alloc(wiphy);
		if (IS_ERR(netdev)) {
			wiphy_unregister(wiphy);
			wiphy_free(wiphy);
			return PTR_ERR(netdev);
		}
	}
	mutex_lock(&c->lock);
	c->wiphy = wiphy;
	c->netdev = netdev;
	mutex_unlock(&c->lock);
	/* ndo_open can run immediately once registration releases RTNL. */
	if (netdev) {
		int ret = register_netdev(netdev);

		if (ret) {
			mutex_lock(&c->lock);
			c->netdev = NULL;
			c->wiphy = NULL;
			mutex_unlock(&c->lock);
			netdev->ieee80211_ptr->netdev = NULL;
			free_netdev(netdev);
			wiphy_unregister(wiphy);
			wiphy_free(wiphy);
			return ret;
		}
	}
	dev_info(c->hif->dev, "WLAN PHY registered, address source %s\n",
		 !is_zero_ether_addr(c->board_addr) ? "board" :
		 is_zero_ether_addr(addr) ? "absent" : "firmware");
	return 0;
}

static ssize_t wlan_power_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct f21_conn *c = dev_get_drvdata(dev);
	u8 addr[ETH_ALEN];
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	mutex_lock(&c->power_lock);
	mutex_lock(&c->lock);
	if (c->shutdown)
		ret = -ESHUTDOWN;
	else if (c->station_up || c->sap_up)
		ret = -EBUSY;
	else
		ret = on ? f21_start(c) : f21_stop(c);
	if (!ret && on && !c->wiphy) {
		/* wiphy_register takes RTNL. Keep it outside the IRQ service lock. */
		if (!is_zero_ether_addr(c->board_addr))
			memcpy(addr, c->board_addr, sizeof(addr));
		else
			memcpy(addr, c->pdma.caps.permanent_addr, sizeof(addr));
		mutex_unlock(&c->lock);
		ret = f21_register_phy(c, addr);
		mutex_lock(&c->lock);
		if (ret)
			dev_err(dev, "WLAN PHY registration failed: %d, unwind %d\n",
				ret, f21_stop(c));
		else if (!c->servicing)
			ret = -EIO;
	}
	mutex_unlock(&c->lock);
	mutex_unlock(&c->power_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(wlan_power);

static void f21_scan_timeout(struct work_struct *work)
{
	struct f21_conn *c = container_of(to_delayed_work(work), struct f21_conn,
					  scan_timeout);

	mutex_lock(&c->lock);
	/* An old expiry may have waited for the mutex across a new request. */
	if (c->scan_channels && time_after_eq(jiffies, c->scan_deadline)) {
		int ret = f21_stop(c);

		dev_err(c->hif->dev, "WLAN scan %u timed out, unwind %d\n", c->scan_id, ret);
	}
	mutex_unlock(&c->lock);
}

static int f21_scan_submit(struct f21_conn *c, const u8 *channels, u8 n_channels,
			   bool active)
{
	int ret, release;

	lockdep_assert_held(&c->lock);
	if (c->shutdown || !c->servicing || !c->wiphy)
		return -EHOSTDOWN;
	if (c->sap_up || c->pno_active || c->scan_channels || c->roc_channel ||
	    c->join.state != F21_IDLE)
		return -EBUSY;
	for (unsigned int i = 0; i < n_channels; i++) {
		int freq = ieee80211_channel_to_frequency(channels[i], NL80211_BAND_2GHZ);
		struct ieee80211_channel *ch = ieee80211_get_channel(c->wiphy, freq);
		u32 flags;

		if (!ch)
			return -EINVAL;
		flags = READ_ONCE(ch->flags);
		if (flags & IEEE80211_CHAN_DISABLED)
			return -EINVAL;
		/* N9 selects one scan type for the entire channel list. */
		if (flags & (IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR |
			     IEEE80211_CHAN_NO_20MHZ | IEEE80211_CHAN_PSD))
			active = false;
	}
	ret = f21_own(c, true);
	if (ret)
		return ret;
	ret = mt6761_wifi_scan(&c->pdma, &c->sequence, ++c->scan_id,
			       channels, n_channels, active);
	if (!ret) {
		/* Allow two seconds beyond the firmware dwell and event budget. */
		unsigned long delay = msecs_to_jiffies(3000 + 150 * n_channels);

		c->scan_channels = n_channels;
		c->scan_deadline = jiffies + delay;
		mod_delayed_work(system_wq, &c->scan_timeout, delay);
	}
	release = f21_own(c, false);
	if (release) {
		dev_err(c->hif->dev, "WLAN scan handoff failed: %d, unwind %d\n",
			 release, f21_stop(c));
		ret = release;
	}
	return ret;
}

/* Bring-up only. Passive dwell on one channel or the US 2.4 GHz set. */
static ssize_t wlan_scan_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct f21_conn *c = dev_get_drvdata(dev);
	static const u8 us_channels[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
	const u8 *channels = us_channels;
	u8 n_channels = ARRAY_SIZE(us_channels);
	int ret;
	u8 channel;

	if (!sysfs_streq(buf, "1-11")) {
		ret = kstrtou8(buf, 10, &channel);
		if (ret || !channel || channel > ARRAY_SIZE(us_channels))
			return -EINVAL;
		channels = &channel;
		n_channels = 1;
	}
	mutex_lock(&c->lock);
	ret = f21_scan_submit(c, channels, n_channels, false);
	mutex_unlock(&c->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(wlan_scan);

static struct attribute *f21_attrs[] = {
	&dev_attr_wlan_power.attr,
	&dev_attr_wlan_scan.attr,
	NULL,
};
static const struct bin_attribute *const f21_bin_attrs[] = {
	&bin_attr_wlan_nvram,
	NULL,
};
static const struct attribute_group f21_group = {
	.attrs = f21_attrs,
	.bin_attrs = f21_bin_attrs,
};
static const struct attribute_group *f21_groups[] = { &f21_group, NULL };

/* Exactly one integrated device of each kind on MT6761. */
static int f21_supplier(struct device *dev, struct f21_conn *c, bool wifi)
{
	const char *compat = wifi ? "mediatek,mt6761-wifi" : "mediatek,mt6761-btif";
	struct device_node *node;
	struct platform_device *pdev;
	int ret = 0;

	node = of_find_compatible_node(NULL, NULL, compat);
	if (!node)
		return -ENODEV;
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return -EPROBE_DEFER;
	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		ret = -EINVAL;
	} else if (wifi) {
		device_lock(&pdev->dev);
		if (pdev->dev.driver == &f21_wifi_driver.driver && device_is_bound(&pdev->dev))
			c->hif = platform_get_drvdata(pdev);
		device_unlock(&pdev->dev);
		if (!c->hif)
			ret = -EPROBE_DEFER;
	} else {
		c->port = mt6761_btif_port_get(pdev);
		ret = PTR_ERR_OR_ZERO(c->port);
	}
	put_device(&pdev->dev);
	return ret;
}

static void f21_bt_unregister(void *child)
{
	platform_device_unregister(child);
}

static int f21_conn_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6761_bt_port port = {
		.open = f21_bt_open,
		.close = f21_bt_close,
		.send = f21_bt_send,
	};
	struct platform_device *child;
	struct f21_conn *c;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	mutex_init(&c->power_lock);
	mutex_init(&c->bt_rx);
	mutex_init(&c->gps_rx);
	mutex_init(&c->lock);
	init_completion(&c->writable);
	skb_queue_head_init(&c->tx_queue);
	INIT_WORK(&c->groups_work, f21_station_groups);
	INIT_DELAYED_WORK(&c->filter_work, f21_filter_work);
	INIT_DELAYED_WORK(&c->beacon_work, f21_beacon_work);
	INIT_WORK(&c->tx_work, f21_station_tx);
	INIT_WORK(&c->service, f21_service);
	wiphy_work_init(&c->pno_stopped, f21_pno_stopped);
	INIT_DELAYED_WORK(&c->join_timeout, f21_join_timeout);
	INIT_DELAYED_WORK(&c->roc_timeout, f21_roc_timeout);
	init_completion(&c->sap.granted);
	INIT_DELAYED_WORK(&c->sap.release, f21_sap_expire);
	INIT_DELAYED_WORK(&c->sap.timeout, f21_sap_timeout);
	INIT_DELAYED_WORK(&c->sap.peer_timeout, f21_sap_peer_timeout);
	INIT_DELAYED_WORK(&c->scan_timeout, f21_scan_timeout);
	atomic_set(&c->pending, 0);
	ret = f21_supplier(dev, c, false);
	if (!ret)
		ret = f21_supplier(dev, c, true);
	if (ret)
		return dev_err_probe(dev, ret, "BTIF or WLAN supplier unavailable\n");
	ret = mt6761_consys_power_init(pdev, &c->link.power);
	if (ret)
		return dev_err_probe(dev, ret, "CONSYS power resources unavailable\n");
	/* Allocate once, before function-on; reuse the rings across power cycles. */
	ret = mt6761_wifi_pdma_prepare(&c->pdma, c->hif, &f21_pdma_ops, c);
	if (ret)
		return dev_err_probe(dev, ret, "WLAN PDMA preparation failed\n");
	ret = mt6761_idc_register(dev, MT6761_IDC_WMT, &c->lock, c, f21_idc_send);
	if (ret)
		return dev_err_probe(dev, ret, "IDC registration failed\n");
	platform_set_drvdata(pdev, c);
	port.owner = c;
	child = platform_device_register_data(dev, "btmt6761", PLATFORM_DEVID_NONE,
					      &port, sizeof(port));
	if (IS_ERR(child))
		return dev_err_probe(dev, PTR_ERR(child), "Bluetooth port registration failed\n");
	ret = devm_add_action_or_reset(dev, f21_bt_unregister, child);
	if (ret)
		return ret;
	ret = mt6761_gps_register(dev, &(struct mt6761_gps_port) {
		.owner = c, .open = f21_gps_open, .close = f21_gps_close, .send = f21_gps_send,
	});
	if (ret)
		return dev_err_probe(dev, ret, "GPS port registration failed\n");
	dev_info(dev, "CONSYS resources ready, waiting for firmware and WLAN demand\n");
	return 0;
}

static void f21_conn_shutdown(struct platform_device *pdev)
{
	struct f21_conn *c = platform_get_drvdata(pdev);
	int ret;

	mutex_lock(&c->power_lock);
	mutex_lock(&c->lock);
	c->shutdown = true;
	mt6761_idc_ready(MT6761_IDC_WMT, c, false);
	f21_gps_detach(c);
	f21_bt_detach(c);
	if (c->wifi.gps_active) {
		ret = mt6761_consys_gps_lna(&c->link.power, false);
		if (!ret)
			ret = mt6761_wmt_gps_set(&c->wifi, false);
		if (ret)
			dev_err(&pdev->dev, "GPS shutdown failed: %d\n", ret);
	}
	if (c->wifi.bt_active) {
		ret = mt6761_wmt_bt_set(&c->wifi, false);
		if (ret)
			dev_err(&pdev->dev, "Bluetooth shutdown failed: %d\n", ret);
	}
	ret = f21_stop(c);
	if (ret)
		dev_err(&pdev->dev, "CONSYS shutdown failed: %d\n", ret);
	mutex_unlock(&c->lock);
	cancel_delayed_work_sync(&c->join_timeout);
	cancel_delayed_work_sync(&c->roc_timeout);
	cancel_delayed_work_sync(&c->sap.release);
	cancel_delayed_work_sync(&c->sap.timeout);
	cancel_delayed_work_sync(&c->sap.peer_timeout);
	cancel_delayed_work_sync(&c->scan_timeout);
	cancel_delayed_work_sync(&c->filter_work);
	cancel_delayed_work_sync(&c->beacon_work);
	/* Only successful teardown guarantees that the IRQ producer is gone. */
	if (!ret)
		cancel_work_sync(&c->service);
	if (c->netdev) {
		unregister_netdev(c->netdev);
		cancel_work_sync(&c->groups_work);
		free_netdev(c->netdev);
		c->netdev = NULL;
	}
	if (c->wiphy) {
		wiphy_unregister(c->wiphy);
		wiphy_free(c->wiphy);
		c->wiphy = NULL;
	}
	mutex_unlock(&c->power_lock);
}

static const struct of_device_id f21_conn_match[] = {
	{ .compatible = "mediatek,mt6761-consys" },
	{}
};

static struct platform_driver f21_conn_driver = {
	.probe = f21_conn_probe,
	.shutdown = f21_conn_shutdown,
	.driver = {
		.name = "mt6761-consys",
		.of_match_table = f21_conn_match,
		.dev_groups = f21_groups,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(f21_conn_driver);
