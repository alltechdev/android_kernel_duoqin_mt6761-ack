// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 MD6293 CCMNI raw-IP and direct-tethering network interfaces.
 *
 * Copyright (C) 2015 MediaTek Inc.
 * Copyright (C) 2016 MediaTek Inc.
 * Adapted from the F21 Pro 4.19 BSP at
 * 032680ae0e12609682d8338738559392d79cbb1b:
 * drivers/misc/mediatek/ccmni/ccmni.[ch] and
 * drivers/misc/mediatek/eccci/port/{port_net,port_cfg}.c.
 * Original CCMNI author Anny.Hu (mtk80401).
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/etherdevice.h>
#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/if_vlan.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/tcp.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <net/ip.h>
#include <net/ipv6.h>

#include "mt6761-md1-hif.h"
#include "mt6761-md1-net.h"
#include "mt6761-md1-rpc.h"

#define MD1_NET_COUNT		22
#define MD1_NET_RESERVED	8
#define MD1_NET_LAN		21
#define MD1_NET_MTU		1500
#define MD1_NET_TX_LIMIT	128
#define MD1_NET_TX_LOW		64
#define MD1_NET_TX_RETRIES	8
#define MD1_NET_ACK_BYTES	(128 - 16)
#define MD1_NET_VIP_MARK	0x80000000U

static const u8 md1_net_lan_peer[ETH_ALEN] = {
	0x06, 0x16, 0x26, 0x36, 0x46, 0x56
};
static const u8 md1_net_lan_dest[ETH_ALEN] = {
	0x0a, 0x1a, 0x2a, 0x3a, 0x4a, 0x5a
};

struct md1_net_arp {
	struct arphdr hdr;
	u8 sha[ETH_ALEN];
	u8 sip[4];
	u8 tha[ETH_ALEN];
	u8 tip[4];
} __packed;

struct mt6761_md1_net {
	struct mt6761_md1_hif *hif;
	struct mt6761_md1_rpc *rpc;
	struct workqueue_struct *wq;
	struct net_device *dev[MD1_NET_COUNT];

	/* Protect admission, carrier transitions and all software TX queues. */
	spinlock_t lock;
	bool ready;
};

struct md1_net_port {
	struct mt6761_md1_net *net;
	struct net_device *dev;
	u32 id;
	bool opened;

	struct sk_buff_head pending;
	struct work_struct work;
	/* Serialize administrative close against modem shutdown. */
	struct mutex drain;

	spinlock_t stats_lock;
	struct rtnl_link_stats64 stats;
};

static void md1_net_tx_result(struct md1_net_port *p, u32 len, int ret)
{
	spin_lock_bh(&p->stats_lock);
	if (!ret) {
		p->stats.tx_packets++;
		p->stats.tx_bytes += len;
	} else {
		p->stats.tx_dropped++;
		if (ret != -ESHUTDOWN && ret != -ECANCELED)
			p->stats.tx_errors++;
	}
	spin_unlock_bh(&p->stats_lock);
}

static void md1_net_rx_result(struct md1_net_port *p, u32 len, bool bad)
{
	spin_lock_bh(&p->stats_lock);
	if (len) {
		p->stats.rx_packets++;
		p->stats.rx_bytes += len;
	} else {
		p->stats.rx_dropped++;
		if (bad) {
			p->stats.rx_errors++;
			p->stats.rx_length_errors++;
		}
	}
	spin_unlock_bh(&p->stats_lock);
}

static void md1_net_stats(struct net_device *dev,
			  struct rtnl_link_stats64 *stats)
{
	struct md1_net_port *p = netdev_priv(dev);

	spin_lock_bh(&p->stats_lock);
	*stats = p->stats;
	spin_unlock_bh(&p->stats_lock);
}

/* The HIF supplies precisely one IP datagram, without an Ethernet header. */
static __be16 md1_net_protocol(const u8 *buf, u32 len)
{
	u32 ihl;

	if (!buf || !len)
		return 0;

	switch (buf[0] >> 4) {
	case 4:
		if (len < sizeof(struct iphdr))
			return 0;
		ihl = (buf[0] & 0xf) * 4;
		if (ihl < sizeof(struct iphdr) || ihl > len ||
		    get_unaligned_be16(buf + 2) != len)
			return 0;
		return htons(ETH_P_IP);
	case 6:
		if (len < sizeof(struct ipv6hdr) ||
		    get_unaligned_be16(buf + 4) != len - sizeof(struct ipv6hdr))
			return 0;
		return htons(ETH_P_IPV6);
	default:
		return 0;
	}
}

/*
 * BSP ACK routing applies to CCMNI0, CCMNI1 and CCMNI7. The modem's
 * small-packet buffer is 128 bytes including the 16-byte CCCI header.
 * Called only after linearization and IP length validation.
 */
static bool md1_net_ack(struct md1_net_port *p, struct sk_buff *skb)
{
	const u8 *data = skb->data;
	__be16 frag = 0;
	u8 next, flags;
	int off;

	if (skb->mark == MD1_NET_VIP_MARK)
		return true;
	if (p->id != 0 && p->id != 1 && p->id != 7)
		return false;
	if (skb->len > MD1_NET_ACK_BYTES)
		return false;

	if ((data[0] >> 4) == 4) {
		if (data[9] != IPPROTO_TCP ||
		    (get_unaligned_be16(data + 6) & (IP_MF | IP_OFFSET)))
			return false;
		off = (data[0] & 0xf) * 4;
	} else {
		next = data[6];
		off = ipv6_skip_exthdr(skb, sizeof(struct ipv6hdr), &next,
				       &frag);
		if (off < 0 || next != IPPROTO_TCP || frag)
			return false;
	}

	if (off + sizeof(struct tcphdr) > skb->len)
		return false;

	flags = data[off + 13];
	return (flags & 0x10) && !(flags & 0x07) &&
	       (data[off + 12] >> 4) >= 5 &&
	       off + (data[off + 12] >> 4) * 4 == skb->len;
}

static bool md1_net_active(struct md1_net_port *p)
{
	struct mt6761_md1_net *net = p->net;
	bool active;

	spin_lock_bh(&net->lock);
	active = net->ready && p->opened;
	spin_unlock_bh(&net->lock);
	return active;
}

/*
 * The LAN port presents Ethernet to Linux, but the modem only sees IP.
 * Keep the synthetic MAC header in headroom, as in the BSP RX callback.
 */
static struct sk_buff *md1_net_lan_rx_skb(struct net_device *dev, u32 len,
					   __be16 proto, const u8 *dest)
{
	struct net_device *br;
	struct sk_buff *skb;
	struct ethhdr *eth;

	skb = netdev_alloc_skb_ip_align(dev, ETH_HLEN + len);
	if (!skb)
		return NULL;

	skb_reserve(skb, ETH_HLEN);
	skb_set_mac_header(skb, -ETH_HLEN);
	skb_reset_network_header(skb);
	skb->mac_len = ETH_HLEN;
	skb->protocol = proto;
	skb->ip_summed = CHECKSUM_NONE;
	skb->pkt_type = PACKET_HOST;

	eth = eth_hdr(skb);
	memcpy(eth->h_source, md1_net_lan_peer, ETH_ALEN);
	eth->h_proto = proto;
	if (dest) {
		memcpy(eth->h_dest, dest, ETH_ALEN);
	} else {
		rcu_read_lock();
		br = dev_get_by_name_rcu(dev_net(dev), "mdbr0");
		if (br && br->addr_len == ETH_ALEN)
			memcpy(eth->h_dest, br->dev_addr, ETH_ALEN);
		else
			memcpy(eth->h_dest, md1_net_lan_dest, ETH_ALEN);
		rcu_read_unlock();
	}

	return skb;
}

/* Answer Ethernet/IPv4 ARP requests locally; never send ARP to MD1. */
static int md1_net_lan_arp(struct md1_net_port *p, struct sk_buff *skb,
			   const struct ethhdr *eth)
{
	const struct md1_net_arp *req;
	struct md1_net_arp *reply;
	struct sk_buff *rx;

	if (skb->len < ETH_HLEN + sizeof(*req))
		return -EINVAL;

	req = (const struct md1_net_arp *)(skb->data + ETH_HLEN);
	if (req->hdr.ar_hrd != htons(ARPHRD_ETHER) ||
	    req->hdr.ar_pro != htons(ETH_P_IP) ||
	    req->hdr.ar_hln != ETH_ALEN || req->hdr.ar_pln != 4 ||
	    req->hdr.ar_op != htons(ARPOP_REQUEST))
		return -EINVAL;

	if (!md1_net_active(p))
		return -ESHUTDOWN;

	rx = md1_net_lan_rx_skb(p->dev, sizeof(*reply), htons(ETH_P_ARP),
				 eth->h_source);
	if (!rx)
		return -ENOMEM;

	reply = skb_put(rx, sizeof(*reply));
	reply->hdr = req->hdr;
	reply->hdr.ar_op = htons(ARPOP_REPLY);
	memcpy(reply->sha, md1_net_lan_peer, ETH_ALEN);
	memcpy(reply->sip, req->tip, sizeof(reply->sip));
	memcpy(reply->tha, req->sha, ETH_ALEN);
	memcpy(reply->tip, req->sip, sizeof(reply->tip));

	/* netif_rx() consumes rx; the TX worker owns the original skb. */
	netif_rx(rx);
	return 0;
}

static int md1_net_send(struct md1_net_port *p, struct sk_buff *skb)
{
	struct mt6761_md1_net *net = p->net;
	__be16 proto, type = 0;
	bool ack, vip;
	int q, ret, retry;

	if (skb_linearize(skb))
		return -ENOMEM;

	if (p->id == MD1_NET_LAN) {
		const struct ethhdr *eth;

		if (skb->len <= ETH_HLEN ||
		    skb_network_offset(skb) != ETH_HLEN ||
		    skb_vlan_tag_present(skb))
			return -EINVAL;

		eth = (const struct ethhdr *)skb->data;
		type = eth->h_proto;
		if (type == htons(ETH_P_ARP))
			return md1_net_lan_arp(p, skb, eth);
		if (type != htons(ETH_P_IP) && type != htons(ETH_P_IPV6))
			return -EPROTONOSUPPORT;

		skb_pull(skb, ETH_HLEN);
		skb_reset_mac_header(skb);
		skb_reset_network_header(skb);
		skb->mac_len = 0;
	}

	proto = md1_net_protocol(skb->data, skb->len);
	if (!proto || (type && type != proto))
		return -EINVAL;
	if (skb->ip_summed == CHECKSUM_PARTIAL) {
		ret = skb_checksum_help(skb);
		if (ret)
			return ret;
	}

	ack = md1_net_ack(p, skb);
	vip = skb->mark == MD1_NET_VIP_MARK;

	for (retry = 0; ; retry++) {
		if (!md1_net_active(p))
			return -ESHUTDOWN;

		/* RPC 0x400d can change this mapping while MD1 is running. */
		q = mt6761_md1_rpc_queue(net->rpc, p->id, ack);
		if (q < 0)
			return q;

		ret = mt6761_md1_hif_tx(net->hif, q, p->id, vip,
					skb->data, skb->len);
		/* A busy DMA slot has not accepted the packet. */
		if (ret != -EBUSY || retry == MD1_NET_TX_RETRIES)
			return ret;
		usleep_range(500, 1000);
	}
}

static void md1_net_tx_work(struct work_struct *work)
{
	struct md1_net_port *p = container_of(work, struct md1_net_port,
					    work);
	struct mt6761_md1_net *net = p->net;
	struct sk_buff *skb;
	u32 len;
	int ret;

	for (;;) {
		spin_lock_bh(&net->lock);
		if (!net->ready || !p->opened) {
			spin_unlock_bh(&net->lock);
			return;
		}

		skb = __skb_dequeue(&p->pending);
		if (netif_queue_stopped(p->dev) &&
		    p->pending.qlen <= MD1_NET_TX_LOW)
			netif_wake_queue(p->dev);
		spin_unlock_bh(&net->lock);

		if (!skb)
			return;

		/* BSP TX statistics include the original LAN Ethernet header. */
		len = skb->len;
		ret = md1_net_send(p, skb);
		md1_net_tx_result(p, len, ret);
		if (ret)
			kfree_skb(skb);
		else
			consume_skb(skb);
		cond_resched();
	}
}

static netdev_tx_t md1_net_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct md1_net_port *p = netdev_priv(dev);
	struct mt6761_md1_net *net = p->net;
	u32 mac_len = p->id == MD1_NET_LAN ? ETH_HLEN : 0;
	int ret = -ESHUTDOWN;

	/* Check L3 limits without modifying an skb we may return BUSY. */
	if (unlikely(skb->len <= mac_len || skb_is_gso(skb) ||
		     skb->len - mac_len > READ_ONCE(dev->mtu) ||
		     skb->len - mac_len > MT6761_CLDMA_TX_BYTES)) {
		ret = -EMSGSIZE;
		goto drop;
	}

	spin_lock_bh(&net->lock);
	if (unlikely(!net->ready || !p->opened)) {
		spin_unlock_bh(&net->lock);
		goto drop;
	}

	if (unlikely(p->pending.qlen >= MD1_NET_TX_LIMIT)) {
		netif_stop_queue(dev);
		spin_unlock_bh(&net->lock);
		return NETDEV_TX_BUSY;
	}

	skb_dst_drop(skb);
	__skb_queue_tail(&p->pending, skb);
	if (p->pending.qlen >= MD1_NET_TX_LIMIT)
		netif_stop_queue(dev);

	/* Publish work before flush can close admission and cancel it. */
	queue_work(net->wq, &p->work);
	spin_unlock_bh(&net->lock);
	return NETDEV_TX_OK;

drop:
	md1_net_tx_result(p, skb->len, ret);
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

/* Admission must already be closed; never called with the HIF mutex held. */
static void md1_net_drain(struct md1_net_port *p)
{
	struct sk_buff_head discard;
	struct sk_buff *skb;

	__skb_queue_head_init(&discard);
	mutex_lock(&p->drain);
	cancel_work_sync(&p->work);

	spin_lock_bh(&p->net->lock);
	skb_queue_splice_init(&p->pending, &discard);
	spin_unlock_bh(&p->net->lock);

	while ((skb = __skb_dequeue(&discard))) {
		md1_net_tx_result(p, skb->len, -ECANCELED);
		kfree_skb(skb);
	}
	mutex_unlock(&p->drain);
}

static int md1_net_open(struct net_device *dev)
{
	struct md1_net_port *p = netdev_priv(dev);

	spin_lock_bh(&p->net->lock);
	p->opened = true;
	if (p->net->ready) {
		netif_carrier_on(dev);
		netif_start_queue(dev);
	} else {
		netif_carrier_off(dev);
		netif_stop_queue(dev);
	}
	spin_unlock_bh(&p->net->lock);
	return 0;
}

static int md1_net_stop(struct net_device *dev)
{
	struct md1_net_port *p = netdev_priv(dev);

	spin_lock_bh(&p->net->lock);
	p->opened = false;
	netif_stop_queue(dev);
	netif_carrier_off(dev);
	spin_unlock_bh(&p->net->lock);

	md1_net_drain(p);
	return 0;
}

static const struct net_device_ops md1_net_ops = {
	.ndo_open		= md1_net_open,
	.ndo_stop		= md1_net_stop,
	.ndo_start_xmit		= md1_net_xmit,
	.ndo_get_stats64	= md1_net_stats,
};

static void md1_net_lan_setup(struct net_device *dev)
{
	ether_setup(dev);
	eth_hw_addr_random(dev);
	dev->netdev_ops = &md1_net_ops;
	dev->features = NETIF_F_VLAN_CHALLENGED;
	dev->min_mtu = 68;
	dev->max_mtu = min_t(u32, MD1_NET_MTU, MT6761_CLDMA_TX_BYTES);
	dev->mtu = dev->max_mtu;
	dev->tx_queue_len = MD1_NET_TX_LIMIT;
	netif_carrier_off(dev);
}

static void md1_net_setup(struct net_device *dev)
{
	dev->netdev_ops = &md1_net_ops;
	dev->type = ARPHRD_RAWIP;
	dev->flags = IFF_POINTOPOINT | IFF_NOARP | IFF_MULTICAST;
	dev->features = NETIF_F_VLAN_CHALLENGED;
	dev->hard_header_len = 0;
	dev->addr_len = 0;
	dev->min_mtu = 68;
	dev->max_mtu = min_t(u32, MD1_NET_MTU, MT6761_CLDMA_TX_BYTES);
	dev->mtu = dev->max_mtu;
	dev->tx_queue_len = MD1_NET_TX_LIMIT;
	netif_carrier_off(dev);
}

void mt6761_md1_net_ready(struct mt6761_md1_net *net)
{
	struct net_device *dev;
	struct md1_net_port *p;
	unsigned int i;

	if (!net)
		return;

	spin_lock_bh(&net->lock);
	if (net->ready)
		goto out;

	net->ready = true;
	for (i = 0; i < ARRAY_SIZE(net->dev); i++) {
		dev = net->dev[i];
		if (!dev)
			continue;
		p = netdev_priv(dev);
		if (p->opened) {
			netif_carrier_on(dev);
			netif_wake_queue(dev);
		}
	}
out:
	spin_unlock_bh(&net->lock);
}

void mt6761_md1_net_packet(struct mt6761_md1_net *net, u32 id,
			    const u8 *buf, u32 len)
{
	struct net_device *dev;
	struct md1_net_port *p;
	struct sk_buff *skb;
	__be16 proto;

	if (!net || id >= ARRAY_SIZE(net->dev))
		return;
	dev = net->dev[id];
	if (!dev)
		return;
	p = netdev_priv(dev);

	if (!md1_net_active(p))
		goto drop;

	proto = md1_net_protocol(buf, len);
	if (!proto || len > READ_ONCE(dev->mtu)) {
		md1_net_rx_result(p, 0, true);
		return;
	}

	/* The DMA slot is recycled immediately upon return to the HIF. */
	if (id == MD1_NET_LAN)
		skb = md1_net_lan_rx_skb(dev, len, proto, NULL);
	else
		skb = netdev_alloc_skb(dev, len);
	if (!skb)
		goto drop;

	skb_put_data(skb, buf, len);
	if (id != MD1_NET_LAN) {
		skb_reset_mac_header(skb);
		skb_reset_network_header(skb);
		skb->protocol = proto;
		skb->ip_summed = CHECKSUM_NONE;
		skb->pkt_type = PACKET_HOST;
	}

	if (netif_rx(skb) == NET_RX_SUCCESS) {
		md1_net_rx_result(p, len, false);
		return;
	}
drop:
	md1_net_rx_result(p, 0, false);
}

/* HIF shutdown synchronizes all IRQ threads before entering here. */
void mt6761_md1_net_flush(struct mt6761_md1_net *net)
{
	unsigned int i;

	if (!net)
		return;

	spin_lock_bh(&net->lock);
	net->ready = false;
	for (i = 0; i < ARRAY_SIZE(net->dev); i++) {
		if (!net->dev[i])
			continue;
		netif_stop_queue(net->dev[i]);
		netif_carrier_off(net->dev[i]);
	}
	spin_unlock_bh(&net->lock);

	for (i = 0; i < ARRAY_SIZE(net->dev); i++)
		if (net->dev[i])
			md1_net_drain(netdev_priv(net->dev[i]));
}

/* The controller must stop HIF and join its callbacks before devres release. */
static void md1_net_unregister(void *data)
{
	struct mt6761_md1_net *net = data;
	int i;

	mt6761_md1_net_flush(net);
	for (i = MD1_NET_COUNT - 1; i >= 0; i--) {
		if (!net->dev[i])
			continue;
		unregister_netdev(net->dev[i]);
		free_netdev(net->dev[i]);
		net->dev[i] = NULL;
	}
	destroy_workqueue(net->wq);
}

struct mt6761_md1_net *
mt6761_md1_net_register(struct device *dev, struct mt6761_md1_hif *hif,
			struct mt6761_md1_rpc *rpc)
{
	struct mt6761_md1_net *net;
	struct md1_net_port *p;
	struct net_device *ndev;
	char name[IFNAMSIZ];
	unsigned int i;
	int ret;

	if (!dev || !hif || !rpc)
		return ERR_PTR(-EINVAL);

	net = devm_kzalloc(dev, sizeof(*net), GFP_KERNEL);
	if (!net)
		return ERR_PTR(-ENOMEM);

	net->hif = hif;
	net->rpc = rpc;
	spin_lock_init(&net->lock);
	net->wq = alloc_ordered_workqueue("md1-ccmni", 0);
	if (!net->wq)
		return ERR_PTR(-ENOMEM);

	/* Preserve LHIF indices, including the unused slot before CCMNI9. */
	for (i = 0; i < ARRAY_SIZE(net->dev); i++) {
		if (i == MD1_NET_RESERVED)
			continue;
		if (i == MD1_NET_LAN)
			strscpy(name, "ccmni-lan", sizeof(name));
		else
			snprintf(name, sizeof(name), "ccmni%u", i);

		ndev = alloc_netdev(sizeof(*p), name, NET_NAME_PREDICTABLE,
				    i == MD1_NET_LAN ? md1_net_lan_setup :
				    md1_net_setup);
		if (!ndev) {
			ret = -ENOMEM;
			goto fail;
		}
		SET_NETDEV_DEV(ndev, dev);
		p = netdev_priv(ndev);
		p->net = net;
		p->dev = ndev;
		p->id = i;
		spin_lock_init(&p->stats_lock);
		mutex_init(&p->drain);
		skb_queue_head_init(&p->pending);
		INIT_WORK(&p->work, md1_net_tx_work);

		ret = register_netdev(ndev);
		if (ret) {
			free_netdev(ndev);
			goto fail;
		}
		net->dev[i] = ndev;
	}

	ret = devm_add_action_or_reset(dev, md1_net_unregister, net);
	if (ret)
		return ERR_PTR(ret);
	return net;

fail:
	md1_net_unregister(net);
	return ERR_PTR(ret);
}
