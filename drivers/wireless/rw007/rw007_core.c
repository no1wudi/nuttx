/****************************************************************************
 * drivers/wireless/rw007/rw007_core.c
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
 * RW007 driver core: device state, boot path (design 4.2), the SPI
 * exchange transaction with whole-transaction retry (design 4.7), the INT
 * irq -> HPWORK pump skeleton (design 4.1) and rw007_register().
 *
 * The frame protocol facts are cited to the RT-Thread original (RTT =
 * reference/rw007/, inc/spi_wifi_rw007.h + src/spi_wifi_rw007.c) and the
 * zephyr port (ZP = play/drivers/wifi/rw007/, spi_wifi_rw007.h/c).  The
 * exchange shape is the R3 hardware-verified sequence
 * (ra6m3-notes.md R3-5n; the bring-up probe file was deleted when its
 * knowledge migrated here), replicated behind the bus ops interface.
 *
 * Wire-protocol summary (all hardware-verified in R3, see ra6m3-notes.md):
 * one transaction = stage-1 cmd-phase header exchange, a CS toggle, a
 * stage-2 data-phase header exchange, then the data phase.  This module
 * firmware serves the response prepared from a request frame at the NEXT
 * CS edge, so the stage boundary is a CS toggle (deviates from the RTT/ZP
 * single-envelope reference; R3-5n run 3).  The RESP packet for a command
 * is fetched by later rx-only exchanges.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/kmalloc.h>
#include <nuttx/debug.h>
#include <syslog.h>

#include <nuttx/wireless/rw007_bus.h>

#include "rw007.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_SPI_EXCHANGE
#  error "CONFIG_SPI_EXCHANGE is required by the RW007 driver"
#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void rw007_pump_sched(FAR void *arg);
static void rw007_pump(FAR void *arg);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rw007_int_event
 *
 * Description:
 *   Coalesce one INT irq into the pending flag and schedule the pump on
 *   HPWORK (gs2200m.c:927-936, :3348-3367 shape; design 4.1: no SPI in
 *   irq context).
 *
 ****************************************************************************/

static void rw007_int_event(FAR struct rw007_dev_s *dev)
{
  irqstate_t flags = enter_critical_section();

  if (dev->pending)
    {
      /* Already pended; the pump will run once (edge events during an
       * exchange coalesce here, design 4.3).
       */

      leave_critical_section(flags);
      return;
    }

  dev->pending = true;
  leave_critical_section(flags);

  dev->bus->ops->int_disable(dev->bus);
  work_queue(HPWORK, &dev->work, rw007_pump, dev, 0);
}

/****************************************************************************
 * Name: rw007_pump_sched
 *
 * Description:
 *   INT handler forwarded by the bus backend ISR: pend the event and
 *   schedule the pump.
 *
 ****************************************************************************/

static void rw007_pump_sched(FAR void *arg)
{
  FAR struct rw007_dev_s *dev = (FAR struct rw007_dev_s *)arg;

  /* The boot path owns the INT pin until it completes: pre-ready events
   * (module boot pulses) are dropped here so the pump never reconfigures
   * INT (pull-up) ahead of the probe-verified boot sequence.
   */

  if (!dev->ready)
    {
      return;
    }

  rw007_int_event(dev);
}

/****************************************************************************
 * Name: rw007_pump
 *
 * Description:
 *   HPWORK pump.  R4-1 stub: log the INT event and re-arm the irq; the
 *   full frame-moving pump state machine arrives with the netdev (R4-2+,
 *   design 4.2).
 *
 ****************************************************************************/

static void rw007_pump(FAR void *arg)
{
  FAR struct rw007_dev_s *dev = (FAR struct rw007_dev_s *)arg;

#ifdef CONFIG_RW007_DEBUG
  dev->events++;
#endif

  syslog(LOG_INFO, "rw007: pump: INT event (falling)\n");

  dev->pending = false;
  dev->bus->ops->int_enable(dev->bus);
}

/****************************************************************************
 * Name: rw007_xfer
 *
 * Description:
 *   One reference-shaped transaction (RTT wifi_data_transfer :336-510,
 *   the R3-verified probe shape behind the bus ops): stage-1 cmd-phase
 *   header as a full CS envelope, CS toggle, stage-2 data-phase header
 *   opening a held envelope with the data phase inside it, retried as a
 *   whole on any header failure (RTT :524-543; design 4.7).
 *   When @p push is true the command packet {cmd, len, value} is built
 *   into the data phase (M2S); a push=false run is the rx-only read the
 *   reference data thread performs after each success (RTT :754-784).
 *   The data phase clocks max(SRDY-guarded M2S, S2M) rounded up to a
 *   word, capped at the boot-path window.
 *
 * Returned Value:
 *   The data-phase length (>= 0, headers valid) or -EIO (slave header
 *   invalid or exchange error after the retries).
 *
 ****************************************************************************/

static int rw007_xfer(FAR struct rw007_dev_s *dev, bool push, uint8_t cmd,
                      FAR const uint8_t *val, uint8_t vlen)
{
  FAR struct rw007_bus_s *bus = dev->bus;
  FAR struct rw007_master_req_s *req =
    (FAR struct rw007_master_req_s *)dev->hdr_tx;
  FAR struct rw007_slave_resp_s *resp =
    (FAR struct rw007_slave_resp_s *)dev->hdr_rx;
  FAR struct rw007_data_hdr_s *dhdr =
    (FAR struct rw007_data_hdr_s *)dev->data_tx;
  uint16_t m2s = push ? (uint16_t)(RW007_DATA_HDR_LEN + 8 + vlen) : 0;
  uint16_t seq = dev->seq;
  bool m2s_go;
  uint16_t srdy;
  uint16_t xfer;
  int attempt;
  int ret;

  dev->seq++;

  if (push)
    {
      memset(dev->data_tx, 0, RW007_DATA_HDR_LEN + RW007_CMD_HDR_LEN + vlen);
      dhdr->data_len = RW007_CMD_HDR_LEN + vlen;
      dhdr->data_type = RW007_DATA_TYPE_CMD;
      dev->data_tx[8] = cmd;
      /* cmd frame len (u32 at [12..15]) stays 0 from the memset when
       * vlen == 0; the value bytes follow from [16]
       */

      dev->data_tx[12] = vlen;
      if (vlen > 0)
        {
          memcpy(&dev->data_tx[16], val, vlen);
        }
    }

  for (attempt = 0; attempt < RW007_XFER_RETRIES; attempt++)
    {
      if (attempt > 0)
        {
#ifdef CONFIG_RW007_DEBUG
          dev->retries++;
#endif
          up_mdelay(RW007_XFER_RETRY_DELAY_MS);
        }

      /* Stage 1: command-phase header (RTT :336-379; M2S_len counts the
       * 8-byte packet header; ZP c :216-231)
       */

      memset(dev->hdr_tx, 0, 16);
      memset(dev->hdr_rx, 0, 16);
      req->typeflag = (RW007_TYPE_MASTER_CMD << 4) | RW007_FLAG_MRDY;
      req->seq = seq;
      req->m2s_len = m2s;
      req->magic1 = RW007_MASTER_MAGIC1;
      req->magic2 = RW007_MASTER_MAGIC2;

      ret = bus->ops->exchange(bus, dev->hdr_tx, dev->hdr_rx, 16,
                               RW007_BUS_CS_AUTO);
      if (ret < 0)
        {
          syslog(LOG_ERR, "rw007: stage 1 exchange failed: %d\n", ret);
          return -EIO;
        }

      /* Stage-1 slave status: magics + slave-cmd type (RTT :397).  Under
       * the CS-edge serve rule the entry buffer is the default SLAVE_CMD
       * header (or a valid leftover with SLAVE_CMD type).
       */

      if (resp->magic1 != RW007_SLAVE_MAGIC1 ||
          resp->magic2 != RW007_SLAVE_MAGIC2 ||
          (resp->typeflag >> 4) != RW007_TYPE_SLAVE_CMD)
        {
          syslog(LOG_INFO,
                 "rw007: attempt %d: bad stage-1 slave header"
                 " (type %u)\n",
                 attempt, resp->typeflag >> 4);
          continue;
        }

      /* CS toggle: the response prepared by the stage-1 request is
       * served from the next CS edge on (measured firmware serve rule,
       * R3-5n run 3; the single-envelope stage-2 read returns the stale
       * entry buffer)
       */

      /* Stage 2: data-phase header (RTT :422-423; flag/M2S/seq
       * retained, only type changes; ZP c :244-260)
       */

      memset(dev->hdr_tx, 0, 16);
      memset(dev->hdr_rx, 0, 16);
      req->typeflag = (RW007_TYPE_MASTER_DATA << 4) | RW007_FLAG_MRDY;
      req->seq = seq;
      req->m2s_len = m2s;
      req->magic1 = RW007_MASTER_MAGIC1;
      req->magic2 = RW007_MASTER_MAGIC2;

      ret = bus->ops->exchange(bus, dev->hdr_tx, dev->hdr_rx, 16,
                               RW007_BUS_CS_HOLD);
      if (ret < 0)
        {
          syslog(LOG_ERR, "rw007: stage 2 exchange failed: %d\n", ret);
          bus->ops->exchange(bus, NULL, NULL, 0, RW007_BUS_CS_RELEASE);
          return -EIO;
        }

      if (resp->magic1 != RW007_SLAVE_MAGIC1 ||
          resp->magic2 != RW007_SLAVE_MAGIC2 ||
          resp->seq != seq ||
          (resp->typeflag >> 4) != RW007_TYPE_SLAVE_DATA)
        {
          syslog(LOG_INFO,
                 "rw007: attempt %d: bad stage-2 slave header"
                 " (seq %u type %u)\n",
                 attempt, resp->seq, resp->typeflag >> 4);
          bus->ops->exchange(bus, NULL, NULL, 0, RW007_BUS_CS_RELEASE);
          continue;
        }

      /* Data phase: master data only when the slave advertises SRDY;
       * length = max(SRDY-guarded M2S, S2M) rounded up to a word (RTT
       * :461-492; ZP c :267-295).  The tx tail beyond the packet is
       * zeroed so the word-roundup never reads past the packet.
       */

      srdy = (resp->typeflag & RW007_SLAVE_FLAG_SRDY) != 0;
      m2s_go = srdy && push;
      xfer = m2s_go ? m2s : 0;
      if (resp->s2m_len > xfer)
        {
          xfer = resp->s2m_len;
        }

      xfer = (uint16_t)((xfer + 3) & ~3);
      if (xfer > RW007_BOOT_BUF_LEN)
        {
          xfer = RW007_BOOT_BUF_LEN;
        }

      if (m2s_go && xfer > m2s)
        {
          memset(dev->data_tx + m2s, 0, xfer - m2s);
        }

      if (xfer > 0)
        {
          memset(dev->data_rx, 0, RW007_BOOT_BUF_LEN);
          ret = bus->ops->exchange(bus, m2s_go ? dev->data_tx : NULL,
                                   dev->data_rx, xfer, RW007_BUS_CS_AUTO);
          if (ret < 0)
            {
              syslog(LOG_ERR, "rw007: data exchange failed: %d\n", ret);
              return -EIO;
            }
        }
      else
        {
          /* Nothing to clock; close the held stage-2 envelope */

          bus->ops->exchange(bus, NULL, NULL, 0, RW007_BUS_CS_RELEASE);
        }

      return (int)xfer;
    }

  syslog(LOG_ERR, "rw007: transfer failed after %d attempts\n",
         RW007_XFER_RETRIES);
  return -EIO;
}

/****************************************************************************
 * Name: rw007_resp_scan
 *
 * Description:
 *   Scan a data-phase buffer for the DATA_TYPE_RESP packet answering
 *   @p cmd (R3-verified GET_VSR scan shape; RESP layout rw007_resp, RTT
 *   inc :219-224: nonzero result = command failed on the module).
 *
 * Returned Value:
 *   true when the RESP packet for @p cmd was found.
 *
 ****************************************************************************/

static bool rw007_resp_scan(FAR const uint8_t *rxbuf, int len, uint8_t cmd,
                            FAR uint32_t *result, FAR const uint8_t **value,
                            FAR uint32_t *vlen)
{
  uint32_t dtype;
  uint32_t rcmd;

  if (len < 20)
    {
      return false;
    }

  dtype = (uint32_t)rxbuf[4] | ((uint32_t)rxbuf[5] << 8) |
          ((uint32_t)rxbuf[6] << 16) | ((uint32_t)rxbuf[7] << 24);
  rcmd = (uint32_t)rxbuf[8] | ((uint32_t)rxbuf[9] << 8) |
         ((uint32_t)rxbuf[10] << 16) | ((uint32_t)rxbuf[11] << 24);

  if (dtype != RW007_DATA_TYPE_RESP || rcmd != cmd)
    {
      return false;
    }

  *vlen = (uint32_t)rxbuf[12] | ((uint32_t)rxbuf[13] << 8) |
          ((uint32_t)rxbuf[14] << 16) | ((uint32_t)rxbuf[15] << 24);
  *result = (uint32_t)rxbuf[16] | ((uint32_t)rxbuf[17] << 8) |
            ((uint32_t)rxbuf[18] << 16) | ((uint32_t)rxbuf[19] << 24);
  *value = &rxbuf[20];
  return true;
}

/****************************************************************************
 * Name: rw007_cmd
 *
 * Description:
 *   Submit one command packet and fetch its RESP by follow-up rx-only
 *   exchanges (R3-verified GET_VSR flow; RTT spi_set_data :866-886 waits the
 *   RESP event the same way).  The R4-1 boot path is the only caller;
 *   the pump-serialized cmd channel of design 4.6 arrives in R4-4.
 *
 * Input Parameters:
 *   dev    - device state.
 *   cmd    - RW007 command number.
 *   val    - command value bytes (may be NULL when vlen is 0).
 *   vlen   - command value length.
 *   out    - buffer receiving the RESP value (may be NULL).
 *   outcap - capacity of @p out.
 *
 * Returned Value:
 *   OK (result 0 on the module) or -EIO.
 *
 ****************************************************************************/

static int rw007_cmd(FAR struct rw007_dev_s *dev, uint8_t cmd,
                     FAR const uint8_t *val, uint8_t vlen,
                     FAR uint8_t *out, size_t outcap)
{
  uint32_t result;
  const uint8_t *value;
  uint32_t vlen_r;
  int len;
  int t;

#ifdef CONFIG_RW007_DEBUG
  dev->xfers++;
#endif

  len = rw007_xfer(dev, true, cmd, val, vlen);
  if (len < 0)
    {
      return -EIO;
    }

  for (t = 0; t < RW007_RESP_READS; t++)
    {
      len = rw007_xfer(dev, false, 0, NULL, 0);
      if (len >= 0 &&
          rw007_resp_scan(dev->data_rx, len, cmd, &result, &value,
                          &vlen_r))
        {
          if (result != 0)
            {
              syslog(LOG_INFO, "rw007: cmd %u result: %u\n",
                     cmd, (unsigned int)result);
              return -EIO;
            }

          if (out != NULL && outcap > 0)
            {
              /* Bound the copy and NUL-terminate (version value cap is
               * RW007_VERSION_MAX - 1, RTT src :925-929)
               */

              if (vlen_r > outcap - 1)
                {
                  vlen_r = outcap - 1;
                }

              memcpy(out, value, vlen_r);
              out[vlen_r] = 0;
            }

          return OK;
        }

      up_mdelay(RW007_XFER_RETRY_DELAY_MS);
    }

  syslog(LOG_ERR, "rw007: cmd %u: no response\n", cmd);
  return -EIO;
}

/****************************************************************************
 * Name: rw007_boot
 *
 * Description:
 *   Device attach, design 4.2 boot path (R3-verified sequence): strap
 *   CLK high / CS low, RST pulse (bus attach; the INT irq is attached
 *   here too and the boot edges are logged), bounded INT level wait,
 *   settle, INT to pull-up + falling-edge irq (bus int_enable), GET_VSR
 *   version line, CMD_INIT and SET_MODE STATION.
 *
 * Returned Value:
 *   OK or -EIO.
 *
 ****************************************************************************/

static int rw007_boot(FAR struct rw007_dev_s *dev)
{
  FAR struct rw007_bus_s *bus = dev->bus;
  uint8_t ver[RW007_VERSION_MAX];
  uint32_t mode = RW007_MODE_STATION;
  int t;

  bus->ops->attach(bus);

  /* Boot wait: poll INT/BUSY high after the release, bounded (ZP c :54,
   * RW007_RESET_INT_TIMEOUT_MS; design 4.2); a cap expiry falls
   * through to the exchange (RTT src :407-413).
   */

  for (t = 0; t < RW007_BOOT_WAIT_MS && bus->ops->int_level(bus) == 0;
       t += 10)
    {
      up_mdelay(10);
    }

  syslog(LOG_INFO, "rw007: boot wait %d ms: INT=%u\n", t,
         (unsigned int)bus->ops->int_level(bus));
  up_mdelay(RW007_RESET_SETTLE_MS);

  /* INT to pull-up input + falling-edge irq (BSP rw007_stm32_port.c
   * :119); then the exchanges.
   */

  bus->ops->int_enable(bus);
  up_mdelay(20);

  if (rw007_cmd(dev, RW007_CMD_GET_VSR, NULL, 0, ver, sizeof(ver)) != OK)
    {
      syslog(LOG_ERR, "rw007: probe failed: no version response\n");
      return -EIO;
    }

  syslog(LOG_INFO, "rw007: fw version: %s\n", ver);

  /* Once per module: CMD_INIT (RTT wlan_init src :957-964) then
   * SET_MODE STATION (RTT wlan_mode src :967-969).
   */

  if (rw007_cmd(dev, RW007_CMD_INIT, NULL, 0, NULL, 0) != OK ||
      rw007_cmd(dev, RW007_CMD_SET_MODE, (FAR uint8_t *)&mode, sizeof(mode),
                NULL, 0) != OK)
    {
      return -EIO;
    }

  dev->ready = true;

  /* INT irq liveness (R4-1 gate): one harmless GET_VSR re-read; the
   * module announces the RESP with an INT falling edge, which now
   * schedules the pump.
   */

  rw007_cmd(dev, RW007_CMD_GET_VSR, NULL, 0, ver, sizeof(ver));

#ifdef CONFIG_RW007_DEBUG
  syslog(LOG_INFO, "rw007: xfers %u retries %u INT events %u\n",
         (unsigned int)dev->xfers, (unsigned int)dev->retries,
         (unsigned int)dev->events);
#endif

  syslog(LOG_INFO, "rw007: boot complete\n");
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rw007_register
 *
 * Description:
 *   Run the device boot path on the bus and set the driver up (the netdev
 *   lower-half registration is the R4-2 rung).  The bus backend must have
 *   been initialized first (e.g. ra_rw007_bus_init()).
 *
 * Input Parameters:
 *   bus - a bus instance filled by a bus backend init function.
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int rw007_register(FAR struct rw007_bus_s *bus)
{
  FAR struct rw007_dev_s *dev;
  int ret;

  DEBUGASSERT(bus != NULL && bus->ops != NULL);

  dev = kmm_zalloc(sizeof(struct rw007_dev_s));
  if (dev == NULL)
    {
      return -ENOMEM;
    }

  dev->bus = bus;
  dev->seq = 1;

  bus->handler = rw007_pump_sched;
  bus->arg = dev;

  ret = rw007_boot(dev);
  if (ret != OK)
    {
      /* The device state stays allocated on a failed boot: the HPWORK
       * pump may already hold the pointer for a queued INT event, and
       * the driver is single-instance.  The module is dead, so no
       * netdev exists (R4-2).
       */

      return ret;
    }

  return OK;
}
