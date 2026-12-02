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
 * the HPWORK pump, plus the R4-4 control plane: iw_ops handlers per the
 * design 2.2 mapping (scan set/get, essid+connect, passwd, disconnect,
 * mode, freq, range) over the serialized cmd channel (design 4.6), and
 * the scan cache fed by DATA_TYPE_CB SCAN_REPORT events.
 *
 * NH = include/nuttx/net/netdev_lowerhalf.h.  The upper RX thread comes
 * from rxtype NETDEV_RX_THREAD (priority 100, AM:691-692).  The wireless
 * layer is gated on CONFIG_NETDEV_WIRELESS_HANDLER (the wireless_ops_s
 * type is, too); NU:1511-1515 dispatches the SIOCSIW* ioctls there.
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
#include <nuttx/wireless/wireless.h>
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

#ifdef CONFIG_NETDEV_IOCTL
#ifdef CONFIG_RW007_DEBUG
static int rw007_ioctl(FAR struct netdev_lowerhalf_s *dev, int cmd,
                       unsigned long arg);
#endif
#endif

#ifdef CONFIG_NETDEV_WIRELESS_HANDLER
static int rw007_connect(FAR struct netdev_lowerhalf_s *dev);
static int rw007_disconnect(FAR struct netdev_lowerhalf_s *dev);
static int rw007_essid(FAR struct netdev_lowerhalf_s *dev,
                       FAR struct iwreq *iwr, bool set);
static int rw007_passwd(FAR struct netdev_lowerhalf_s *dev,
                        FAR struct iwreq *iwr, bool set);
static int rw007_mode(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set);
static int rw007_auth(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set);
static int rw007_freq(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set);
static int rw007_scan(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set);
static int rw007_range(FAR struct netdev_lowerhalf_s *dev,
                       FAR struct iwreq *iwr);
#endif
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

#ifdef CONFIG_NETDEV_IOCTL
#ifdef CONFIG_RW007_DEBUG
  .ioctl    = rw007_ioctl,
#endif
#endif
};

#ifdef CONFIG_NETDEV_WIRELESS_HANDLER
/* iw_ops per the design 2.2 map: connect/disconnect/essid/passwd/mode/
 * auth/freq/scan/range; bssid stays NULL (host state only, no module
 * cmd - NU:1133-1160 then rejects SIOCSIWAP with -ENOTTY, which is what
 * wpa_driver_wext_disconnect tolerates).
 */

static const struct wireless_ops_s g_rw007_wireless_ops =
{
  .connect    = rw007_connect,
  .disconnect = rw007_disconnect,
  .essid      = rw007_essid,
  .passwd     = rw007_passwd,
  .mode       = rw007_mode,
  .auth       = rw007_auth,
  .freq       = rw007_freq,
  .scan       = rw007_scan,
  .range      = rw007_range,
};
#endif
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_NET

/****************************************************************************
 * Name: rw007_sec_name
 *
 * Description:
 *   Decode an rt_wlan_security_t bit field (Q-5) into a short tag for the
 *   scan log; the same value also picks the SIOCGIWENCODE flag (0 = open,
 *   anything else = needs a key).
 *
 ****************************************************************************/

static void rw007_sec_name(uint32_t sec, FAR char buf[16])
{
  size_t o = 0;

  if ((sec & (RW007_SEC_WEP | RW007_SEC_WAPI | RW007_SEC_WPA |
              RW007_SEC_WPA2 | RW007_SEC_WPA3)) == 0)
    {
      strlcpy(buf, "OPEN", 16);
      return;
    }

  if ((sec & RW007_SEC_WEP) != 0)
    {
      strlcpy(buf, (sec & RW007_SEC_SHARED) != 0 ? "WEP-SHARED" : "WEP",
              16);
      return;
    }

  if ((sec & RW007_SEC_WAPI) != 0)
    {
      strlcpy(buf, "WAPI", 16);
      return;
    }

  if ((sec & RW007_SEC_WPA) != 0)
    {
      o += strlcpy(buf, "WPA", 16);
    }

  if ((sec & RW007_SEC_WPA2) != 0)
    {
      o += strlcpy(buf + o, o > 0 ? "/WPA2" : "WPA2", 16 - o);
    }

  if ((sec & RW007_SEC_WPA3) != 0)
    {
      o += strlcpy(buf + o, o > 0 ? "/WPA3" : "WPA3", 16 - o);
    }

  if ((sec & RW007_SEC_ENTERPRISE) != 0)
    {
      o += strlcpy(buf + o, "-ENT", 16 - o);
    }

  if ((sec & RW007_SEC_AES) != 0)
    {
      strlcpy(buf + o, "-AES", 16 - o);
    }
  else if ((sec & RW007_SEC_TKIP) != 0)
    {
      strlcpy(buf + o, "-TKIP", 16 - o);
    }
}

/****************************************************************************
 * Name: rw007_wait_assoc
 *
 * Description:
 *   Bounded wait for the CONNECT event (priv->assoc, set by the CB
 *   dispatch).  Sleep, do not busy-wait: the HPWORK pump outranks the
 *   caller and must run to deliver the event.
 *
 ****************************************************************************/

static bool rw007_wait_assoc(FAR struct rw007_dev_s *priv, uint32_t ms)
{
  uint32_t t;

  for (t = 0; t < ms && !priv->assoc; t += RW007_ASSOC_POLL_MS)
    {
      nxsched_usleep(RW007_ASSOC_POLL_MS * 1000);
    }

  return priv->assoc;
}

/****************************************************************************
 * Name: rw007_join
 *
 * Description:
 *   Send CMD_JOIN with the rw007_ap_info_value (RTT wlan_join
 *   src:977-990): WPA2-PSK AES when a passkey is cached, open otherwise;
 *   channel 0 lets the module resolve the AP by SSID.  The RESP only
 *   acknowledges the command - association completes asynchronously via
 *   the CONNECT event.
 *
 ****************************************************************************/

static int rw007_join(FAR struct rw007_dev_s *priv,
                      FAR const char *ssid, size_t ssidlen,
                      FAR const char *passwd, size_t passlen,
                      uint32_t security, FAR const uint8_t *bssid,
                      int16_t channel)
{
  struct rw007_join_value_s join;

  if (ssidlen > sizeof(join.info.ssid_val) - 1)
    {
      ssidlen = sizeof(join.info.ssid_val) - 1;
    }

  if (passlen > sizeof(join.passwd) - 1)
    {
      passlen = sizeof(join.passwd) - 1;
    }

  memset(&join, 0, sizeof(join));

  /* Q-5: never pass SECURITY_UNKNOWN (0xffffffff, rt-thread-dev_wlan.h
   * :133-134 "Do not pass this to the join function"); derive the
   * official default from the key length instead.
   */

  if (security == RW007_SECURITY_UNKNOWN)
    {
      security = passlen > 0 ? RW007_SECURITY_WPA2_AES_PSK :
                              RW007_SECURITY_OPEN;
    }

  join.info.security = security;
  join.info.band = 1;              /* RT_802_11_BAND_2_4GHZ (:140) */
  join.info.channel = channel;
  join.info.ssid_len = ssidlen;
  memcpy(join.info.ssid_val, ssid, ssidlen);
  if (bssid != NULL)
    {
      memcpy(join.info.bssid, bssid, sizeof(join.info.bssid));
    }

  memcpy(join.passwd, passwd, passlen);

  syslog(LOG_INFO,
         "rw007: join \"%s\" ch %d sec 0x%08x bssid "
         "%02x:%02x:%02x:%02x:%02x:%02x\n",
         ssid, channel, (unsigned int)security, bssid != NULL ? bssid[0] : 0,
         bssid != NULL ? bssid[1] : 0, bssid != NULL ? bssid[2] : 0,
         bssid != NULL ? bssid[3] : 0, bssid != NULL ? bssid[4] : 0,
         bssid != NULL ? bssid[5] : 0);

  return rw007_cmd(priv, RW007_CMD_JOIN, (FAR uint8_t *)&join,
                   sizeof(join), NULL, 0);
}

/****************************************************************************
 * Name: rw007_scan_wait
 *
 * Description:
 *   Reset the scan cache, send CMD_SCAN and wait bounded for SCAN_DONE
 *   (RTT wlan_scan src:972-975; the module scans ~2 s, R4-4 evidence).
 *
 * Returned Value:
 *   OK (SCAN_DONE seen) or -ETIMEDOUT.
 *
 ****************************************************************************/

static int rw007_scan_wait(FAR struct rw007_dev_s *priv)
{
  irqstate_t flags;
  uint32_t t;
  int ret;

  flags = spin_lock_irqsave(&priv->scan_lock);
  priv->scan_count = 0;
  priv->scan_done = false;
  priv->scanning = true;
  spin_unlock_irqrestore(&priv->scan_lock, flags);

  ret = rw007_cmd(priv, RW007_CMD_SCAN, NULL, 0, NULL, 0);
  if (ret != OK)
    {
      flags = spin_lock_irqsave(&priv->scan_lock);
      priv->scanning = false;
      spin_unlock_irqrestore(&priv->scan_lock, flags);
      return ret;
    }

  for (t = 0; t < RW007_SCAN_WAIT_MS && !priv->scan_done;
       t += RW007_ASSOC_POLL_MS)
    {
      nxsched_usleep(RW007_ASSOC_POLL_MS * 1000);
    }

  return priv->scan_done ? OK : -ETIMEDOUT;
}

/****************************************************************************
 * Name: rw007_scan_join
 *
 * Description:
 *   Official-aligned association path (PM directive, Q-9): scan first,
 *   then JOIN with the scanned parameters - real bssid, real channel and
 *   the scanned security enum - instead of zero/broadcast values left to
 *   module-internal SSID resolution (official rt_wlan flows always join
 *   from scan results).  One rescan attempt maximum; a missing AP fails
 *   the join cleanly and the carrier stays off.
 *
 * Returned Value:
 *   OK (JOIN accepted) or a negated errno (-ENOENT: SSID not in scan,
 *   -ETIMEDOUT: scan never completed, or the CMD error).
 *
 ****************************************************************************/

static int rw007_scan_join(FAR struct rw007_dev_s *priv,
                           FAR const char *ssid, size_t ssidlen,
                           FAR const char *passwd, size_t passlen)
{
  FAR struct rw007_wlan_info_s *ap = NULL;
  irqstate_t flags;
  int attempt;
  int i;
  int ret;

  for (attempt = 0; attempt < 2 && ap == NULL; attempt++)
    {
      ret = rw007_scan_wait(priv);
      if (ret != OK)
        {
          syslog(LOG_INFO, "rw007: scan attempt %d failed: %d\n",
                 attempt, ret);
          continue;
        }

      flags = spin_lock_irqsave(&priv->scan_lock);
      for (i = 0; i < priv->scan_count; i++)
        {
          FAR struct rw007_wlan_info_s *cand = &priv->scan[i];

          if (cand->ssid_len == ssidlen &&
              memcmp(cand->ssid_val, ssid, ssidlen) == 0)
            {
              ap = cand;
              break;
            }
        }

      spin_unlock_irqrestore(&priv->scan_lock, flags);

      if (ap == NULL)
        {
          syslog(LOG_INFO, "rw007: scan: ssid \"%s\" not found\n", ssid);
        }
    }

  if (ap == NULL)
    {
      syslog(LOG_ERR, "rw007: join \"%s\": no AP in scan, carrier off\n",
             ssid);
      return -ENOENT;
    }

  syslog(LOG_INFO, "rw007: scan: target rssi %d\n", ap->rssi);

  return rw007_join(priv, ssid, ssidlen, passwd, passlen, ap->security,
                    ap->bssid, ap->channel);
}

/****************************************************************************
 * Name: rw007_scan_report
 *
 * Description:
 *   Cache one SCAN_REPORT value (an rt_wlan_info, RTT parses it straight
 *   out of resp->value, src:687-697) and log it with the decoded
 *   security tag (Q-5).
 *
 ****************************************************************************/

static void rw007_scan_report(FAR struct rw007_dev_s *priv,
                              FAR const uint8_t *value, uint32_t len)
{
  FAR struct rw007_wlan_info_s *ap;
  char sectag[16];
  char ssid[34];
  size_t ssidlen;
  irqstate_t flags;

  if (len < sizeof(struct rw007_wlan_info_s))
    {
      return;
    }

  flags = spin_lock_irqsave(&priv->scan_lock);
  if (priv->scan_count >= RW007_SCAN_MAX_APS)
    {
      spin_unlock_irqrestore(&priv->scan_lock, flags);
      return;
    }

  ap = &priv->scan[priv->scan_count];
  memcpy(ap, value, sizeof(*ap));
  priv->scan_count++;
  spin_unlock_irqrestore(&priv->scan_lock, flags);

  ssidlen = ap->ssid_len < sizeof(ap->ssid_val) ? ap->ssid_len :
            sizeof(ap->ssid_val) - 1;
  memcpy(ssid, ap->ssid_val, ssidlen);
  ssid[ssidlen] = '\0';

  rw007_sec_name(ap->security, sectag);
  syslog(LOG_INFO, "rw007: scan: ch %d rssi %d sec %s ssid \"%s\"\n",
         ap->channel, ap->rssi, sectag, ssid);
}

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
 *   The static join is best effort (R4-4): the wapi control plane can
 *   join on demand, so a failed or timed-out boot join (a Q-9 churn
 *   window can swallow the RESP) must not fail the interface.
 *
 ****************************************************************************/

static int rw007_ifup(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  uint8_t mac[IFHWADDRLEN];
  int ret;

  /* Leave the ifdown quiesce state first: the pump and the INT irq
   * serve the commands below (design 4.7 ifdown hardening).
   */

  priv->quiesce = false;
  priv->bus->ops->int_enable(priv->bus);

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

  /* Static join fallback (RW007_SSID slice): also fires when the
   * carrier is down with the module still associated (e.g. after a TX
   * watchdog drop): DISCONNECT first so the re-JOIN emits a fresh
   * CONNECT event and the carrier returns (R4-4 finding: a same-SSID
   * JOIN over a live link is accepted but never re-emits CONNECT).
   * Best effort, see above.
   */

#ifdef CONFIG_RW007_SSID
  if (!priv->assoc || !IFF_IS_RUNNING(dev->netdev.d_flags))
    {
      size_t ssidlen = strlen(CONFIG_RW007_SSID);
      size_t passlen = strlen(CONFIG_RW007_PASSKEY);
      int32_t pslvl;

      if (priv->assoc)
        {
          ret = rw007_cmd(priv, RW007_CMD_DISCONNECT, NULL, 0, NULL, 0);
          syslog(LOG_INFO, "rw007: disconnect before re-join: %d\n", ret);
          priv->assoc = false;
        }

      if (CONFIG_RW007_SSID[0] != '\0')
        {
          if (rw007_cmd(priv, RW007_CMD_GET_PWR_SAVE, NULL, 0,
                        (FAR uint8_t *)&pslvl, sizeof(pslvl)) == OK)
            {
              syslog(LOG_INFO, "rw007: powersave level: %d\n", (int)pslvl);
            }

          if (rw007_scan_join(priv, CONFIG_RW007_SSID, ssidlen,
                              CONFIG_RW007_PASSKEY, passlen) == OK)
            {
              syslog(LOG_INFO, "rw007: join \"%s\": accepted\n",
                     CONFIG_RW007_SSID);

              /* Q-9 evidence line: disable power save after the join
               * (R4-3 finding: the knob is not the churn cause but the
               * level is logged for the record).
               */

              pslvl = 0;
              if (rw007_cmd(priv, RW007_CMD_SET_PWR_SAVE,
                            (FAR uint8_t *)&pslvl, sizeof(pslvl),
                            NULL, 0) == OK)
                {
                  syslog(LOG_INFO, "rw007: powersave disabled\n");
                }

              if (rw007_wait_assoc(priv, RW007_ASSOC_WAIT_MS) &&
                  rw007_cmd(priv, RW007_CMD_GET_RSSI, NULL, 0,
                            (FAR uint8_t *)&pslvl, sizeof(pslvl)) == OK)
                {
                  syslog(LOG_INFO, "rw007: rssi: %d dBm\n", (int)pslvl);
                }
            }
          else
            {
              syslog(LOG_INFO,
                     "rw007: join \"%s\": failed (wapi can join)\n",
                     CONFIG_RW007_SSID);
            }
        }
    }
#endif

  return OK;
}

/****************************************************************************
 * Name: rw007_ifdown
 *
 * Description:
 *   netdev_ops_s::ifdown, design 4.7 ifdown hardening: quiesce the pump
 *   and gate the INT irq off FIRST so no new work arrives, then flush
 *   the RX and TX queues (a pump run already in flight keeps its staging
 *   buffer - rw007_tx_flush skips it; the pump releases it and stays
 *   quiesced), drop the carrier (AM:356-360 shape).
 *
 ****************************************************************************/

static int rw007_ifdown(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  irqstate_t flags;

  priv->bifup = false;
  priv->quiesce = true;
  priv->bus->ops->int_disable(priv->bus);

  /* Drop staged RX frames so their IOBs are not leaked across an
   * ifdown/ifup cycle (AM:356-360).
   */

  flags = spin_lock_irqsave(&priv->rx_lock);
  netpkt_free_queue(&priv->rxq);
  spin_unlock_irqrestore(&priv->rx_lock, flags);

  rw007_tx_flush(priv);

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
 *   dispatch RTT src :684-733).  Carrier events drive the netdev carrier;
 *   SCAN_REPORT appends to the scan cache and SCAN_DONE closes the scan
 *   (design 2.2 scan rows).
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
  else if (event == RW007_CB_SCAN_REPORT)
    {
      /* Scan report value = rt_wlan_info at resp.value (payload + 12,
       * rw007_resp {cmd, len, result, value}; RTT src:687-697)
       */

      if (len >= 12)
        {
          rw007_scan_report(priv, &payload[12], len - 12);
        }
    }
  else if (event == RW007_CB_SCAN_DONE)
    {
      irqstate_t flags = spin_lock_irqsave(&priv->scan_lock);

      priv->scanning = false;
      priv->scan_done = true;
      spin_unlock_irqrestore(&priv->scan_lock, flags);

      syslog(LOG_INFO, "rw007: scan done (%u APs)\n", priv->scan_count);
    }
  else
    {
      syslog(LOG_INFO, "rw007: cb event %u\n", event);
    }
}

#ifdef CONFIG_NETDEV_WIRELESS_HANDLER

/****************************************************************************
 * Name: rw007_connect
 *
 * Description:
 *   wireless_ops_s::connect: send CMD_JOIN from the cached ssid/passkey
 *   (the upper half calls it right after essid(set), NU:1076-1092), then
 *   wait bounded for the CONNECT event so the following dhcpc/renew step
 *   runs on a live link.
 *
 *   When already associated, a DISCONNECT is sent first: the RT-Thread
 *   wlan layer joins only when disconnected (hardware finding: a
 *   same-SSID re-JOIN keeps the link but never re-emits CONNECT).  A
 *   timeout still succeeds when the carrier is up - the association is
 *   real even if its CONNECT event was missed.
 *
 ****************************************************************************/

static int rw007_connect(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  int ret;

  if (priv->ssid_len == 0)
    {
      return -EINVAL;
    }

  if (priv->assoc)
    {
      ret = rw007_cmd(priv, RW007_CMD_DISCONNECT, NULL, 0, NULL, 0);
      syslog(LOG_INFO, "rw007: disconnect before re-join: %d\n", ret);
    }

  priv->assoc = false;

  /* Official-aligned join: scan first, then JOIN from the scan result
   * (PM directive, Q-9).  The SIOCSIWFREQ channel override stays as a
   * manual escape hatch when the user pinned one.
   */

  ret = rw007_scan_join(priv, (FAR const char *)priv->ssid, priv->ssid_len,
                        (FAR const char *)priv->passwd, priv->passwd_len);
  if (ret != OK)
    {
      syslog(LOG_ERR, "rw007: join \"%s\": failed: %d\n",
             (FAR const char *)priv->ssid, ret);
      return ret;
    }

  syslog(LOG_INFO, "rw007: join \"%s\": accepted\n",
         (FAR const char *)priv->ssid);

  if (!rw007_wait_assoc(priv, RW007_ASSOC_WAIT_MS) &&
      !IFF_IS_RUNNING(dev->netdev.d_flags))
    {
      syslog(LOG_ERR, "rw007: connect: no CONNECT event in %u ms\n",
             RW007_ASSOC_WAIT_MS);
      return -ETIMEDOUT;
    }

  return OK;
}

/****************************************************************************
 * Name: rw007_disconnect
 *
 * Description:
 *   wireless_ops_s::disconnect: CMD_DISCONNECT (RTT wlan_disconnect
 *   src:1008-1011); the DISCONNECT event drops the carrier.
 *
 ****************************************************************************/

static int rw007_disconnect(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;

  priv->assoc = false;
  return rw007_cmd(priv, RW007_CMD_DISCONNECT, NULL, 0, NULL, 0);
}

/****************************************************************************
 * Name: rw007_essid
 *
 * Description:
 *   wireless_ops_s::essid.  set: cache the SSID for the JOIN.  get: copy
 *   the cached SSID back with the associated flag (ameba AM:634-647
 *   shape).
 *
 ****************************************************************************/

static int rw007_essid(FAR struct netdev_lowerhalf_s *dev,
                       FAR struct iwreq *iwr, bool set)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  FAR const uint8_t *pdata = iwr->u.essid.pointer;
  size_t len = iwr->u.essid.length;

  if (set)
    {
      if (pdata == NULL)
        {
          return -EINVAL;
        }

      if (len > sizeof(priv->ssid) - 1)
        {
          len = sizeof(priv->ssid) - 1;
        }

      memcpy(priv->ssid, pdata, len);
      priv->ssid[len] = '\0';
      priv->ssid_len = len;

      syslog(LOG_INFO, "rw007: essid \"%s\"\n", priv->ssid);
      return OK;
    }

  if (iwr->u.essid.pointer == NULL)
    {
      return -EINVAL;
    }

  if (iwr->u.essid.length < priv->ssid_len)
    {
      return -EINVAL;
    }

  memcpy(iwr->u.essid.pointer, priv->ssid, priv->ssid_len);
  iwr->u.essid.length = priv->ssid_len;
  iwr->u.essid.flags  = priv->assoc ? 1 : 0;
  return OK;
}

/****************************************************************************
 * Name: rw007_passwd
 *
 * Description:
 *   wireless_ops_s::passwd.  set: cache the passphrase out of the
 *   iw_encode_ext (ameba AM:529-546 shape) for the JOIN; the module does
 *   the 4-way handshake.  get: echo the cache (esp shape).
 *
 ****************************************************************************/

static int rw007_passwd(FAR struct netdev_lowerhalf_s *dev,
                        FAR struct iwreq *iwr, bool set)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  FAR struct iw_encode_ext *ext = iwr->u.encoding.pointer;
  uint8_t klen;

  if (ext == NULL)
    {
      return -EINVAL;
    }

  if (set)
    {
      klen = ext->key_len;
      if (klen > sizeof(priv->passwd) - 1)
        {
          syslog(LOG_WARNING, "rw007: passkey truncated to %u\n",
                 (unsigned int)sizeof(priv->passwd) - 1);
          klen = sizeof(priv->passwd) - 1;
        }

      memcpy(priv->passwd, ext->key, klen);
      priv->passwd[klen] = '\0';
      priv->passwd_len = klen;

      /* Never log the key itself */

      syslog(LOG_INFO, "rw007: passkey set (%u chars)\n",
             (unsigned int)klen);
      return OK;
    }

  klen = iwr->u.encoding.length - sizeof(*ext);
  if (klen < priv->passwd_len)
    {
      return -EINVAL;
    }

  memcpy(ext->key, priv->passwd, priv->passwd_len);
  ext->key_len = priv->passwd_len;
  ext->alg = priv->passwd_len > 0 ? IW_ENCODE_ALG_CCMP :
                                    IW_ENCODE_ALG_NONE;
  return OK;
}

/****************************************************************************
 * Name: rw007_mode
 *
 * Description:
 *   wireless_ops_s::mode.  set: STA only in R4 (SoftAP is out of the
 *   design 2.2 scope); re-send CMD_SET_MODE STATION (RTT wlan_mode
 *   src:967-970).  get: IW_MODE_INFRA.
 *
 ****************************************************************************/

static int rw007_mode(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;

  if (set)
    {
      uint32_t mode = RW007_MODE_STATION;

      if (iwr->u.mode != IW_MODE_INFRA)
        {
          syslog(LOG_ERR, "rw007: mode %lu not supported (STA only)\n",
                 (unsigned long)iwr->u.mode);
          return -ENOSYS;
        }

      return rw007_cmd(priv, RW007_CMD_SET_MODE,
                       (FAR uint8_t *)&mode, sizeof(mode), NULL, 0);
    }

  iwr->u.mode = IW_MODE_INFRA;
  return OK;
}

/****************************************************************************
 * Name: rw007_auth
 *
 * Description:
 *   wireless_ops_s::auth.  `wapi psk` sets the WPA version and cipher
 *   via SIOCSIWAUTH before the key (design 2.1 wpa path); both sets must
 *   succeed or the psk command aborts.  The module derives its security
 *   from the JOIN security field, so the values are accepted and
 *   ignored.
 *
 ****************************************************************************/

static int rw007_auth(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set)
{
  UNUSED(dev);
  UNUSED(iwr);
  return set ? OK : -ENOSYS;
}

/****************************************************************************
 * Name: rw007_freq
 *
 * Description:
 *   wireless_ops_s::freq.  set: map the iw_freq to a channel (ameba
 *   freq2channel shape) cached for the JOIN payload.  get: 2407+5*ch
 *   MHz (esp shape).
 *
 ****************************************************************************/

static uint8_t rw007_freq2channel(FAR const struct iw_freq *f)
{
  uint64_t hz = (uint64_t)f->m;
  uint32_t mhz;
  int e = f->e;

  if (e == 0 && f->m >= 1 && f->m <= 165)
    {
      return (uint8_t)f->m;            /* already a channel number */
    }

  while (e-- > 0)
    {
      hz *= 10;
    }

  mhz = (hz >= 1000000) ? (uint32_t)(hz / 1000000) : (uint32_t)hz;

  if (mhz >= 2412 && mhz <= 2484)
    {
      return (mhz == 2484) ? 14 : (uint8_t)((mhz - 2412) / 5 + 1);
    }

  return 0;
}

static int rw007_freq(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;

  if (set)
    {
      uint8_t ch = rw007_freq2channel(&iwr->u.freq);

      if (ch != 0)
        {
          priv->channel = ch;
        }

      return OK;
    }

  if (priv->channel <= 0)
    {
      return -EIO;
    }

  iwr->u.freq.m     = (priv->channel == 14) ? 2484 :
                      2407 + 5 * priv->channel;
  iwr->u.freq.e     = 0;
  iwr->u.freq.i     = priv->channel;
  iwr->u.freq.flags = IW_FREQ_FIXED;
  return OK;
}

/****************************************************************************
 * Name: rw007_scan_results
 *
 * Description:
 *   scan(get): -EAGAIN until the SCAN_DONE event (bcmf_netdev.c:956-963
 *   precedent; wapi retries on EAGAIN), then encode the cached APs into
 *   the iw_event stream exactly like ameba_wlan_format_scan (AM:385-457:
 *   SIOCGIWAP + SIOCGIWFREQ + IWEVQUAL + SIOCGIWESSID + SIOCGIWENCODE
 *   per AP); E2BIG + needed length when the buffer is short (AM:406-407;
 *   wapi_scan_coll doubles its buffer and retries).
 *
 ****************************************************************************/

static int rw007_scan_results(FAR struct rw007_dev_s *priv,
                              FAR struct iwreq *iwr)
{
  unsigned int need;
  FAR uint8_t *pos;
  uint8_t count;
  int i;

  if (!priv->scan_done)
    {
      return -EAGAIN;
    }

  count = priv->scan_count;
  if (count == 0)
    {
      iwr->u.data.length = 0;
      return OK;
    }

  need = count * (offsetof(struct iw_event, u) * 5 +
                  sizeof(struct sockaddr) + sizeof(struct iw_freq) +
                  sizeof(struct iw_quality) + sizeof(struct iw_point) +
                  IW_ESSID_MAX_SIZE + sizeof(struct iw_point));

  if (iwr->u.data.pointer == NULL || iwr->u.data.length < need)
    {
      iwr->u.data.length = need;
      return -E2BIG;
    }

  pos = iwr->u.data.pointer;

  for (i = 0; i < count; i++)
    {
      FAR struct rw007_wlan_info_s *ap = &priv->scan[i];
      FAR struct iw_event *iwe;

      iwe = (FAR struct iw_event *)pos;
      iwe->len = offsetof(struct iw_event, u) + sizeof(struct sockaddr);
      iwe->cmd = SIOCGIWAP;
      memcpy(iwe->u.ap_addr.sa_data, ap->bssid, IFHWADDRLEN);

      iwe = (FAR struct iw_event *)((uintptr_t)iwe + iwe->len);
      iwe->len      = offsetof(struct iw_event, u) +
                      sizeof(struct iw_freq);
      iwe->cmd      = SIOCGIWFREQ;
      iwe->u.freq.e = 0;
      iwe->u.freq.m = ap->channel;

      iwe = (FAR struct iw_event *)((uintptr_t)iwe + iwe->len);
      iwe->len = offsetof(struct iw_event, u) +
                 sizeof(struct iw_quality);
      iwe->cmd = IWEVQUAL;
      iwe->u.qual.level   = (uint8_t)ap->rssi;
      iwe->u.qual.updated = IW_QUAL_DBM;

      iwe = (FAR struct iw_event *)((uintptr_t)iwe + iwe->len);
      iwe->len = offsetof(struct iw_event, u) +
                 sizeof(struct iw_point) + IW_ESSID_MAX_SIZE;
      iwe->cmd             = SIOCGIWESSID;
      iwe->u.essid.length  = ap->ssid_len;
      iwe->u.essid.flags   = 1;
      iwe->u.essid.pointer = (FAR void *)(uintptr_t)sizeof(struct iw_point);
      memcpy((FAR uint8_t *)iwe + offsetof(struct iw_event, u) +
             sizeof(struct iw_point), ap->ssid_val, IW_ESSID_MAX_SIZE);

      iwe = (FAR struct iw_event *)((uintptr_t)iwe + iwe->len);
      iwe->len = offsetof(struct iw_event, u) + sizeof(struct iw_point);
      iwe->cmd = SIOCGIWENCODE;
      iwe->u.data.length  = 0;
      iwe->u.data.pointer = NULL;
      iwe->u.data.flags   = ap->security != 0 ?
                            (IW_ENCODE_ENABLED | IW_ENCODE_NOKEY) :
                            IW_ENCODE_DISABLED;

      pos = (FAR uint8_t *)((uintptr_t)iwe + iwe->len);
    }

  iwr->u.data.length = need;
  return OK;
}

/****************************************************************************
 * Name: rw007_scan
 *
 * Description:
 *   wireless_ops_s::scan.  set: reset the cache and enqueue CMD_SCAN
 *   (len 0, RTT wlan_scan src:972-975); the results stream in as CB
 *   events.  get: rw007_scan_results.  The RESP only acknowledges the
 *   command - the scan itself runs inside the module.
 *
 ****************************************************************************/

static int rw007_scan(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  irqstate_t flags;
  int ret;

  if (!set)
    {
      return rw007_scan_results(priv, iwr);
    }

  flags = spin_lock_irqsave(&priv->scan_lock);
  priv->scan_count = 0;
  priv->scan_done = false;
  priv->scanning = true;
  spin_unlock_irqrestore(&priv->scan_lock, flags);

  ret = rw007_cmd(priv, RW007_CMD_SCAN, NULL, 0, NULL, 0);
  if (ret != OK)
    {
      flags = spin_lock_irqsave(&priv->scan_lock);
      priv->scanning = false;
      spin_unlock_irqrestore(&priv->scan_lock, flags);
    }

  return ret;
}

/****************************************************************************
 * Name: rw007_range
 *
 * Description:
 *   wireless_ops_s::range: the 2.4 GHz channel list (bcmf_wl_get_iwrange
 *   shape, bcmf_driver.c:1836; this tree's iw_range carries only the
 *   frequency table).
 *
 ****************************************************************************/

static int rw007_range(FAR struct netdev_lowerhalf_s *dev,
                       FAR struct iwreq *iwr)
{
  FAR struct iw_range *range;
  int i;

  if (iwr->u.data.pointer == NULL ||
      iwr->u.data.length < sizeof(struct iw_range))
    {
      iwr->u.data.length = sizeof(struct iw_range);
      return -E2BIG;
    }

  range = iwr->u.data.pointer;
  memset(range, 0, sizeof(*range));

  range->num_frequency = 13;
  for (i = 1; i <= 13; i++)
    {
      range->freq[i - 1].i     = i;
      range->freq[i - 1].m     = 2407 + 5 * i;
      range->freq[i - 1].e     = 0;
      range->freq[i - 1].flags = IW_FREQ_FIXED;
    }

  return OK;
}

#endif /* CONFIG_NETDEV_WIRELESS_HANDLER */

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
 * Name: rw007_netdev_tx_watchdog
 *
 * Description:
 *   TX watchdog action (design 4.7; PM scope ruling: detect + go down,
 *   never reset the module): log the counters and drop the carrier so
 *   the dead link is visible; the operator restores it (ifup / wapi).
 *   Called from the pump after it flushed the tx queue.
 *
 ****************************************************************************/

void rw007_netdev_tx_watchdog(FAR struct rw007_dev_s *priv)
{
#ifdef CONFIG_NET
#ifdef CONFIG_RW007_DEBUG
  rw007_stats_dump(priv);
#endif

  if (priv->bifup)
    {
      netdev_lower_carrier_off(&priv->netdev);
    }
#else
  UNUSED(priv);
#endif
}

#ifdef CONFIG_NET
#ifdef CONFIG_NETDEV_IOCTL
#ifdef CONFIG_RW007_DEBUG
/****************************************************************************
 * Name: rw007_ioctl
 *
 * Description:
 *   Bench fault-injection ioctls (RW007_IOC_INJECT / RW007_IOC_STATS in
 *   rw007_bus.h).  INJECT arms/clears the corrupt-stage-1-header fault so
 *   the exchange failure paths can be exercised on real hardware; STATS
 *   dumps the counters.  The driver never arms the fault on its own.
 *
 ****************************************************************************/

static int rw007_ioctl(FAR struct netdev_lowerhalf_s *dev, int cmd,
                       unsigned long arg)
{
  FAR struct rw007_dev_s *priv = (FAR struct rw007_dev_s *)dev;
  FAR struct iwreq *iwr = (FAR struct iwreq *)(uintptr_t)arg;

  if (cmd == RW007_IOC_INJECT)
    {
      priv->fault_inject = iwr != NULL && iwr->u.mode != 0;
      syslog(LOG_INFO, "rw007: fault injection %s\n",
             priv->fault_inject ? "ARMED" : "cleared");
      return OK;
    }

  if (cmd == RW007_IOC_STATS)
    {
      rw007_stats_dump(priv);
      return OK;
    }

  return -ENOTTY;
}
#endif
#endif
#endif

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

#ifdef CONFIG_NETDEV_WIRELESS_HANDLER
  dev->iw_ops = &g_rw007_wireless_ops;
#endif

  return netdev_lower_register(dev, NET_LL_IEEE80211);
#else
  return OK;
#endif
}
