// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-ecm - CDC ECM ethernet function for the ME173X composite
 * USB gadget (second function next to the ACM printk logger).
 *
 * The USB stack in mt_usbd.c/mt_usbtty.c is polled by the logger
 * thread; this file registers a plain ethernet netdev whose TX queue
 * and RX completion are serviced from me173x_ecm_poll(), called from
 * the same thread right after usbdl_poll().  Frames move through the
 * per-endpoint URBs of the ECM bulk endpoints (hardware EP2); frame
 * boundaries follow bulk-transfer short-packet semantics, with an
 * explicit ZLP after exact-multiple-of-maxpacket frames.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/netdevice.h>
#include <linux/if_link.h>
#include <linux/etherdevice.h>
#include <linux/if_ether.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/jiffies.h>
#include <linux/string.h>

#include "mt_usbtty.h"

extern int usb_configured;
extern void mt_ep_write(struct mt_ep *endpoint);
extern int mt_ep_busy(struct mt_ep *endpoint);

static const u8 me173x_ecm_mac[ETH_ALEN] = { 0x02, 0x50, 0x4d, 0x45, 0x01, 0x00 };

struct me173x_ecm_priv {
	u64 rx_packets, rx_bytes, rx_errors, rx_dropped;
	u64 tx_packets, tx_bytes, tx_errors, tx_dropped;
};

static struct net_device *me173x_ecm_ndev;
static struct sk_buff_head me173x_ecm_tx_queue;
static spinlock_t me173x_ecm_tx_lock;
static bool me173x_ecm_carrier_on;

enum me173x_ecm_tx_state {
	ECM_TX_IDLE = 0,
	ECM_TX_WAIT,
	ECM_TX_ZLP,
};

static enum me173x_ecm_tx_state me173x_ecm_tx_state;
static bool me173x_ecm_tx_zlp;
static unsigned long me173x_ecm_rx_first_seen;
static unsigned long me173x_ecm_last_activity;

static inline void me173x_ecm_touch(void)
{
	me173x_ecm_last_activity = jiffies;
}

static void me173x_ecm_poll_tx(struct net_device *dev)
{
	struct mt_ep *ep = me173x_get_ep(ME173X_EP_ECM_IN);
	struct urb *urb = ep->tx_urb;
	struct me173x_ecm_priv *priv = netdev_priv(dev);
	struct sk_buff *skb;

	switch (me173x_ecm_tx_state) {
	case ECM_TX_IDLE:
		skb = skb_dequeue(&me173x_ecm_tx_queue);
		if (!skb)
			break;
		if (skb->len <= urb->buffer_length &&
		    skb_linearize(skb) == 0) {
			me173x_ecm_touch();
			memcpy(urb->buffer, skb->data, skb->len);
			urb->actual_length = skb->len;
			ep->sent = 0;
			ep->last = 0;
			me173x_ecm_tx_zlp = ep->tx_packetSize > 0 &&
				(skb->len % ep->tx_packetSize) == 0;
			mt_ep_write(ep);
			me173x_ecm_tx_state = ECM_TX_WAIT;
			priv->tx_packets++;
			priv->tx_bytes += skb->len;
		} else {
			priv->tx_dropped++;
		}
		kfree_skb(skb);
		break;
	case ECM_TX_WAIT:
		/* TX interrupt handler resets actual_length when the
		 * last packet of the URB has been sent.
		 */
		if (urb->actual_length == 0) {
			if (me173x_ecm_tx_zlp) {
				/* Frame length is an exact multiple of
				 * the max packet size: terminate the
				 * host transfer with a ZLP.
				 */
				ep->sent = 0;
				ep->last = 0;
				mt_ep_write(ep);
				me173x_ecm_tx_zlp = false;
				me173x_ecm_tx_state = ECM_TX_ZLP;
			} else {
				me173x_ecm_tx_state = ECM_TX_IDLE;
			}
		}
		break;
	case ECM_TX_ZLP:
		if (!mt_ep_busy(ep))
			me173x_ecm_tx_state = ECM_TX_IDLE;
		break;
	}
}

static void me173x_ecm_poll_rx(struct net_device *dev)
{
	struct mt_ep *ep = me173x_get_ep(ME173X_EP_ECM_OUT);
	struct urb *urb = ep->rcv_urb;
	struct me173x_ecm_priv *priv = netdev_priv(dev);
	bool short_pkt, timeout;
	struct sk_buff *skb;
	unsigned int len;

	if (!urb->actual_length) {
		me173x_ecm_rx_first_seen = 0;
		return;
	}
	me173x_ecm_touch();
	if (!me173x_ecm_rx_first_seen)
		me173x_ecm_rx_first_seen = jiffies;

	short_pkt = ep->rcv_packetSize > 0 && ep->last < ep->rcv_packetSize;
	timeout = time_after(jiffies,
			    me173x_ecm_rx_first_seen + msecs_to_jiffies(100));
	len = urb->actual_length;
	if (!short_pkt && !timeout && len < urb->buffer_length)
		return;

	/* Frame complete (or timed out): deliver it. */
	urb->actual_length = 0;
	me173x_ecm_rx_first_seen = 0;
	ep->last = ep->rcv_packetSize;

	if (len < ETH_HLEN || len > ETH_FRAME_LEN) {
		priv->rx_dropped++;
		return;
	}
	skb = dev_alloc_skb(len);
	if (!skb) {
		priv->rx_dropped++;
		return;
	}
	skb_put(skb, len);
	memcpy(skb->data, urb->buffer, len);
	skb->protocol = eth_type_trans(skb, dev);
	priv->rx_packets++;
	priv->rx_bytes += len;
	netif_rx(skb);
}

void me173x_ecm_poll(void)
{
	struct net_device *dev = me173x_ecm_ndev;

	if (!dev)
		return;

	if (!usb_configured) {
		if (me173x_ecm_carrier_on) {
			me173x_ecm_carrier_on = false;
			netif_carrier_off(dev);
		}
		return;
	}
	if (!me173x_ecm_carrier_on) {
		me173x_ecm_carrier_on = true;
		netif_carrier_on(dev);
	}
	if (!(dev->flags & IFF_UP))
		return;

	me173x_ecm_poll_tx(dev);
	me173x_ecm_poll_rx(dev);
}

/*
 * True while a frame is in flight or queued: the poll thread must not
 * sleep then, or bulk throughput collapses to one packet per jiffy
 * (HZ=100 makes msleep(1) a full 10 ms).
 */
bool me173x_ecm_busy(void)
{
	struct mt_ep *rx_ep;

	if (!me173x_ecm_ndev)
		return false;
	if (me173x_ecm_tx_state != ECM_TX_IDLE ||
	    skb_queue_len(&me173x_ecm_tx_queue))
		return true;
	rx_ep = me173x_get_ep(ME173X_EP_ECM_OUT);
	if (rx_ep && rx_ep->rcv_urb && rx_ep->rcv_urb->actual_length)
		return true;
	/* Keep polling for a grace period after the last packet: the
	 * gaps between frames are otherwise long enough for the 1-2 ms
	 * idle sleep to throttle a bulk IN stream to a few hundred KB/s.
	 */
	return time_before(jiffies, me173x_ecm_last_activity +
			   msecs_to_jiffies(100));
}

static netdev_tx_t me173x_ecm_start_xmit(struct sk_buff *skb,
					 struct net_device *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&me173x_ecm_tx_lock, flags);
	if (skb_queue_len(&me173x_ecm_tx_queue) < 128) {
		me173x_ecm_touch();
		__skb_queue_tail(&me173x_ecm_tx_queue, skb);
	} else {
		kfree_skb(skb);
	}
	spin_unlock_irqrestore(&me173x_ecm_tx_lock, flags);
	return NETDEV_TX_OK;
}

static int me173x_ecm_open(struct net_device *dev)
{
	if (usb_configured)
		netif_carrier_on(dev);
	me173x_ecm_carrier_on = usb_configured != 0;
	return 0;
}

static int me173x_ecm_stop(struct net_device *dev)
{
	me173x_ecm_carrier_on = false;
	netif_carrier_off(dev);
	return 0;
}

static void me173x_ecm_get_stats64(struct net_device *dev,
				   struct rtnl_link_stats64 *storage)
{
	struct me173x_ecm_priv *priv = netdev_priv(dev);

	memset(storage, 0, sizeof(*storage));
	storage->rx_packets = priv->rx_packets;
	storage->rx_bytes = priv->rx_bytes;
	storage->rx_errors = priv->rx_errors;
	storage->rx_dropped = priv->rx_dropped;
	storage->tx_packets = priv->tx_packets;
	storage->tx_bytes = priv->tx_bytes;
	storage->tx_errors = priv->tx_errors;
	storage->tx_dropped = priv->tx_dropped;
}

static const struct net_device_ops me173x_ecm_netdev_ops = {
	.ndo_open = me173x_ecm_open,
	.ndo_stop = me173x_ecm_stop,
	.ndo_start_xmit = me173x_ecm_start_xmit,
	.ndo_set_mac_address = eth_mac_addr,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_get_stats64 = me173x_ecm_get_stats64,
};

int me173x_ecm_init(void)
{
	struct net_device *dev;
	int ret;

	dev = alloc_etherdev(sizeof(struct me173x_ecm_priv));
	if (!dev)
		return -ENOMEM;

	strcpy(dev->name, "usb%d");
	dev->netdev_ops = &me173x_ecm_netdev_ops;
	eth_hw_addr_set(dev, me173x_ecm_mac);

	skb_queue_head_init(&me173x_ecm_tx_queue);
	spin_lock_init(&me173x_ecm_tx_lock);

	ret = register_netdev(dev);
	if (ret) {
		free_netdev(dev);
		return ret;
	}

	me173x_ecm_ndev = dev;
	pr_info("me173x-ecm: %s registered (02:50:4d:45:01:00)\n", dev->name);
	return 0;
}

void me173x_ecm_exit(void)
{
	struct sk_buff *skb;

	if (!me173x_ecm_ndev)
		return;
	unregister_netdev(me173x_ecm_ndev);
	while ((skb = skb_dequeue(&me173x_ecm_tx_queue)) != NULL)
		kfree_skb(skb);
	free_netdev(me173x_ecm_ndev);
	me173x_ecm_ndev = NULL;
}
