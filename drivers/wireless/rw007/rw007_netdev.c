/****************************************************************************
 * drivers/wireless/rw007/rw007_netdev.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * RW007 netdev lower half (design rw007-netdev-design.md sections 1.1,
 * 1.2, 1.4, 4.4, 4.5): netdev_lowerhalf registration following the ameba
 * sequence (AM = arch/arm/src/common/ameba/ameba_wlan.c), RX producer
 * and consumer over the driver rxq, TX via the shared staging pool and
 * the HPWORK pump.
 *
 * NH = include/nuttx/net/netdev_lowerhalf.h.  The upper RX thread comes
 * from rxtype NETDEV_RX_THREAD (priority 100, AM:691-692); iw_ops stays
 * NULL until the R4-4 control plane (NU:1512 guards a NULL pointer).
 * The whole layer is gated on CONFIG_NET: the netdev_lowerhalf API only
 * exists with the network stack, and the driver keeps its R4-1
 * bus+boot-path capability in NET-less configs.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/mm/iob.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <nuttx/debug.h>
#include <nuttx/sched.h>
#include <syslog.h>

#include "rw007.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_NET
static int rw007_ifup(FAR struct netdev_lowerhalf_s *dev);
static int rw007_ifdown(FAR struct netdev_lowerhalf_s *dev);
static int rw007_transmit(FAR struct netdev_lowerhalf_s *dev,
                          FAR netpkt_t *pkt);
static FAR netpkt_t *rw007_receive(FAR struct netdev_lowerhalf_s *dev);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_NET
static const struct netdev_ops_s g_rw007_netdev_ops =
{
  .ifup     = rw007_ifup,
  .ifdown   = rw007_ifdown,
  .transmit = rw007_transmit,
  .receive  = rw007_receive,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_NET

/****************************************************************************
 * Name: rw007_ifup
 *
 * Description:
 *   netdev_ops_s::ifup: fetch the module MAC with CMD_MAC_GET over the
 *   cmd channel (design 4.6), fill dev->netdev.d_mac, print it, then
 *   issue the static CMD_JOIN (thin R4-2 slice, PM adjudication; RTT
 *   wlan_join src :976-988).  The carrier comes on with the CONNECT
 *   event (rw007_cb_dispatch, design 4.5.4), not here.
 *
 ****************************************************************************/

static int rw007_ifup(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  struct rw007_join_value_s join;
  uint8_t mac[IFHWADDRLEN];
  int ret;

  ret = rw007_cmd(priv, RW007_CMD_MAC_GET, NULL, 0, mac, sizeof(mac));
  if (ret != OK)
    {
      syslog(LOG_ERR, "rw007: ifup: MAC_GET failed: %d\n", ret);
      return ret;
    }

  memcpy(dev->netdev.d_mac.ether.ether_addr_octet, mac, IFHWADDRLEN);

  syslog(LOG_INFO, "rw007: wlan up, mac %02x:%02x:%02x:%02x:%02x:%02x\n",
         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  priv->bifup = true;

  /* Q-9 (R4-3 entry condition): the module cycles association every 10-20 s
   * (CONNECT_FAIL bursts -> DISCONNECT -> CONNECT, R4-2 hardware log).
   * Prime suspect is module power save.  Log the level, join, then disable
   * power save immediately after the JOIN is accepted and watch the events.
   */

#ifdef CONFIG_RW007_SSID
  if (CONFIG_RW007_SSID[0] != '\0')
    {
      size_t ssidlen = strlen(CONFIG_RW007_SSID);
      size_t passlen = strlen(CONFIG_RW007_PASSKEY);
      int32_t pslvl;
      int t;

      if (rw007_cmd(priv, RW007_CMD_GET_PWR_SAVE, NULL, 0,
                    (FAR uint8_t *)&pslvl, sizeof(pslvl)) == OK)
        {
          syslog(LOG_INFO, "rw007: powersave level: %d\n", (int)pslvl);
        }

      if (ssidlen > sizeof(join.ssid_val) - 1)
        {
          ssidlen = sizeof(join.ssid_val) - 1;
        }

      if (passlen > sizeof(join.passwd) - 1)
        {
          passlen = sizeof(join.passwd) - 1;
        }

      memset(&join, 0, sizeof(join));
      join.security = RW007_SECURITY_WPA2_AES_PSK;
      join.band = 1;                 /* RT_802_11_BAND_2_4GHZ (:140) */
      join.ssid_len = ssidlen;
      memcpy(join.ssid_val, CONFIG_RW007_SSID, ssidlen);
      memcpy(join.passwd, CONFIG_RW007_PASSKEY, passlen);

      ret = rw007_cmd(priv, RW007_CMD_JOIN, (FAR uint8_t *)&join,
                      sizeof(join), NULL, 0);
      syslog(LOG_INFO,
             "rw007: join \"%s\": %s\n",
             CONFIG_RW007_SSID,
             ret == OK ? "accepted" : "failed");

      if (ret == OK)
        {
          pslvl = 0;
          if (rw007_cmd(priv, RW007_CMD_SET_PWR_SAVE,
                        (FAR uint8_t *)&pslvl, sizeof(pslvl), NULL, 0) == OK)
            {
              syslog(LOG_INFO, "rw007: powersave disabled\n");
            }

          /* Bounded wait for the CONNECT event so the RSSI read lands on a
           * live association (assoc is set by the CB dispatch).  Sleep, do
           * not busy-wait: the HPWORK pump outranks nothing here and must
           * run to deliver the CONNECT event.
           */

          for (t = 0; t < 120 && !priv->assoc; t++)
            {
              nxsched_usleep(250 * 1000);
            }

          if (priv->assoc &&
              rw007_cmd(priv, RW007_CMD_GET_RSSI, NULL, 0,
                        (FAR uint8_t *)&pslvl, sizeof(pslvl)) == OK)
            {
              syslog(LOG_INFO, "rw007: rssi: %d dBm\n", (int)pslvl);
            }
        }
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: rw007_ifdown
 *
 * Description:
 *   netdev_ops_s::ifdown: flush the RX and TX queues, drop the carrier
 *   and quiesce (design 4.7 ifdown; AM:356-360 flush + carrier_off
 *   shape).
 *
 ****************************************************************************/

static int rw007_ifdown(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  irqstate_t flags;
  int i;

  priv->bifup = false;

  /* Drop staged RX frames so their IOBs are not leaked across an
   * ifdown/ifup cycle (AM:356-360).
   */

  flags = spin_lock_irqsave(&priv->rx_lock);
  netpkt_free_queue(&priv->rxq);
  spin_unlock_irqrestore(&priv->rx_lock, flags);

  /* Release queued TX staging buffers; a pump run in flight drains
   * nothing further (full ifdown hardening is the R4-5 rung).
   */

  flags = spin_lock_irqsave(&priv->tx_lock);
  for (i = 0; i < RW007_TX_POOL_SIZE; i++)
    {
      priv->tx[i].busy = false;
    }

  priv->tx_head = 0;
  priv->tx_tail = 0;
  priv->tx_count = 0;
  spin_unlock_irqrestore(&priv->tx_lock, flags);

  netdev_lower_carrier_off(dev);
  return OK;
}

/****************************************************************************
 * Name: rw007_transmit
 *
 * Description:
 *   netdev_ops_s::transmit (design 4.4): copy the frame into a pooled
 *   staging buffer wrapped as a DATA_TYPE_STA_ETH_DATA packet (RTT
 *   wlan_send src :1104-1127), queue it and schedule the pump.  OK means
 *   the packet is consumed (freed here, NH:161-164); a full pool returns
 *   -EBUSY WITHOUT freeing - the upper half keeps the packet and retries
 *   on txdone (NU:264-273, :369-378; ameba AM:192-201).
 *
 ****************************************************************************/

static int rw007_transmit(FAR struct netdev_lowerhalf_s *dev,
                          FAR netpkt_t *pkt)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  FAR struct rw007_txbuf_s *buf;
  FAR struct rw007_data_hdr_s *dhdr;
  unsigned int len = netpkt_getdatalen(dev, pkt);
  int ret;

  if (len == 0 || len > RW007_SPI_MAX_DATA_LEN)
    {
      /* Malformed: drop it and report consumed (ameba AM:186-192) */

      netpkt_free(dev, pkt, NETPKT_TX);
      return OK;
    }

  buf = rw007_tx_alloc(priv);
  if (buf == NULL)
    {
      /* Pool exhausted: genuine backpressure, do NOT free the packet */

      return -EBUSY;
    }

  dhdr = (FAR struct rw007_data_hdr_s *)buf->data;
  dhdr->data_len = len;
  dhdr->data_type = RW007_DATA_TYPE_STA_ETH;

  ret = netpkt_copyout(dev, &buf->data[RW007_DATA_HDR_LEN], pkt, len, 0);
  if (ret < 0)
    {
      rw007_tx_free(priv, buf);
      netpkt_free(dev, pkt, NETPKT_TX);
      return OK;
    }

  rw007_tx_push(priv, buf);
  rw007_schedule(priv);
  NETDEV_TXPACKETS(&dev->netdev);
  netpkt_free(dev, pkt, NETPKT_TX);
  return OK;
}

/****************************************************************************
 * Name: rw007_receive
 *
 * Description:
 *   netdev_ops_s::receive: hand one staged frame to the upper half, or
 *   NULL when the queue is empty (NH:170-175; AM:251-254 shape).
 *
 ****************************************************************************/

static FAR netpkt_t *rw007_receive(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  FAR netpkt_t *pkt;
  irqstate_t flags;

  flags = spin_lock_irqsave(&priv->rx_lock);
  pkt = netpkt_remove_queue(&priv->rxq);
  spin_unlock_irqrestore(&priv->rx_lock, flags);

  return pkt;
}

/****************************************************************************
 * Name: rw007_rx_stage
 *
 * Description:
 *   Stage one S2M ethernet frame into the RX queue and notify the upper
 *   half (design 4.5.1, the AM:269-313 producer shape: alloc + copyin +
 *   spinlock + tryadd_queue + rxready; a failed alloc/queue drops the
 *   frame - never block the producer).
 *
 ****************************************************************************/

static void rw007_rx_stage(FAR struct rw007_dev_s *priv,
                           FAR const uint8_t *payload, uint32_t len)
{
  FAR netpkt_t *pkt;
  irqstate_t flags;
  int ret;

#ifdef CONFIG_RW007_DEBUG
  priv->rx_frames++;
#endif

  if (!priv->bifup || len == 0 || len > RW007_SPI_MAX_DATA_LEN)
    {
      NETDEV_RXDROPPED(&priv->netdev.netdev);
#ifdef CONFIG_RW007_DEBUG
      priv->rx_drops++;
#endif
      return;
    }

  pkt = netpkt_alloc(&priv->netdev, NETPKT_RX);
  if (pkt == NULL)
    {
      NETDEV_RXDROPPED(&priv->netdev.netdev);
#ifdef CONFIG_RW007_DEBUG
      priv->rx_drops++;
#endif
      return;
    }

  ret = netpkt_copyin(&priv->netdev, pkt, payload, len, 0);
  if (ret < 0)
    {
      netpkt_free(&priv->netdev, pkt, NETPKT_RX);
      NETDEV_RXDROPPED(&priv->netdev.netdev);
#ifdef CONFIG_RW007_DEBUG
      priv->rx_drops++;
#endif
      return;
    }

  flags = spin_lock_irqsave(&priv->rx_lock);
  ret = netpkt_tryadd_queue(pkt, &priv->rxq);
  spin_unlock_irqrestore(&priv->rx_lock, flags);

  if (ret < 0)
    {
      netpkt_free(&priv->netdev, pkt, NETPKT_RX);
      NETDEV_RXDROPPED(&priv->netdev.netdev);
      return;
    }

  /* Driver-side RX accounting: the stack does not count for lower-half
   * devices (spirit_netdev.c:1216, enc28j60.c:1508 precedent)
   */

  NETDEV_RXPACKETS(&priv->netdev.netdev);
  netdev_lower_rxready(&priv->netdev);
}

/****************************************************************************
 * Name: rw007_cb_dispatch
 *
 * Description:
 *   Handle one DATA_TYPE_CB packet: the buffer is a rw007_resp whose cmd
 *   field carries an RT_WLAN_DEV_EVT_* code (rt-thread-dev_wlan.h:59-73;
 *   dispatch RTT src :684-733).  R4-2 wires the carrier events; scan
 *   cache handlers are R4-4.
 *
 ****************************************************************************/

static void rw007_cb_dispatch(FAR struct rw007_dev_s *priv,
                              FAR const uint8_t *payload, uint32_t len)
{
  uint8_t event;

  if (len < 4)
    {
      return;
    }

  event = payload[0];                 /* resp.cmd, first value byte */

  if (event == RW007_CB_CONNECT)
    {
      priv->assoc = true;
      syslog(LOG_INFO, "rw007: connected\n");
      if (priv->bifup)
        {
          netdev_lower_carrier_on(&priv->netdev);
        }
    }
  else if (event == RW007_CB_DISCONNECT || event == RW007_CB_CONNECT_FAIL)
    {
      /* Q-9 evidence: the CB carries the rw007_resp layout {cmd, len,
       * result, value}; log result + value head so the cycling reason is
       * visible in the event log (R4-3).
       */

      priv->assoc = false;
      if (len >= 12)
        {
          syslog(LOG_INFO, "rw007: event %u: result %d\n", event,
                 (int)((uint32_t)payload[8] |
                       ((uint32_t)payload[9] << 8) |
                       ((uint32_t)payload[10] << 16) |
                       ((uint32_t)payload[11] << 24)));
        }
      else
        {
          syslog(LOG_INFO, "rw007: event %u: no detail\n", event);
        }

      netdev_lower_carrier_off(&priv->netdev);
    }
  else if (event != RW007_CB_SCAN_REPORT && event != RW007_CB_SCAN_DONE)
    {
      syslog(LOG_INFO, "rw007: cb event %u\n", event);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/
#endif /* CONFIG_NET */

/****************************************************************************
 * Name: rw007_netdev_rx
 *
 * Description:
 *   Route one S2M packet type from the pump to the netdev layer (design
 *   4.5).  No-op without CONFIG_NET.
 *
 ****************************************************************************/

void rw007_netdev_rx(FAR struct rw007_dev_s *dev, uint32_t dtype,
                     FAR const uint8_t *payload, uint32_t len)
{
#ifdef CONFIG_NET
  switch (dtype)
    {
      case RW007_DATA_TYPE_STA_ETH:          /* design 4.5.1 */
        rw007_rx_stage(dev, payload, len);
        break;

      case RW007_DATA_TYPE_CB:               /* design 4.5.4 */
        rw007_cb_dispatch(dev, payload, len);
        break;

      case RW007_DATA_TYPE_AP_ETH:           /* AP dev frames: dropped in */
      case RW007_DATA_TYPE_PROMISC:          /* STA scope (design 4.5.2) */
      default:
        break;
    }
#else
  UNUSED(dev);
  UNUSED(dtype);
  UNUSED(payload);
  UNUSED(len);
#endif
}

/****************************************************************************
 * Name: rw007_netdev_txdone
 *
 * Description:
 *   Close one drained TX packet: tell the upper half to feed the next
 *   (design 4.4.3, NU:369-378).  No-op without CONFIG_NET.
 *
 ****************************************************************************/

void rw007_netdev_txdone(FAR struct rw007_dev_s *dev)
{
#ifdef CONFIG_NET
  NETDEV_TXDONE(&dev->netdev.netdev);
  netdev_lower_txdone(&dev->netdev);
#else
  UNUSED(dev);
#endif
}

/****************************************************************************
 * Name: rw007_netdev_init
 *
 * Description:
 *   Create + register the netdev lower half, ameba call sequence (design
 *   1.4): lowerhalf-first state, ops, rxtype NETDEV_RX_THREAD with
 *   priority 100 (AM:691-692), netdev_lower_register with
 *   NET_LL_IEEE80211 (AM:694).  Without CONFIG_NET the driver keeps its
 *   bus+boot-path capability and there is nothing to register.
 *
 * Input Parameters:
 *   priv - the driver state (netdev lower-half is the first field).
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int rw007_netdev_init(FAR struct rw007_dev_s *priv)
{
#ifdef CONFIG_NET
  FAR struct netdev_lowerhalf_s *dev = &priv->netdev;

  dev->ops      = &g_rw007_netdev_ops;
  dev->rxtype   = NETDEV_RX_THREAD;
  dev->priority = 100;

  return netdev_lower_register(dev, NET_LL_IEEE80211);
#else
  return OK;
#endif
}
