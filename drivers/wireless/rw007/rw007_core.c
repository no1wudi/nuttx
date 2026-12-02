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
 * exchange transaction with whole-transaction retry (design 4.7), the
 * INT-irq -> HPWORK pump (design 4.1/4.2: TX drain per 4.4, RESP stash
 * per 4.5.5, RX/CB routing via the rw007_netdev.c boundary), the
 * serialized cmd channel (design 4.6) and rw007_register().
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
 * stage-2 data-phase header exchange with the data phase inside the held
 * stage-2 CS envelope.  This module firmware serves the response prepared
 * from a request frame at the NEXT CS edge, so the stage boundary is a CS
 * toggle (deviates from the RTT/ZP single-envelope reference; R3-5n run
 * 3), and it only serves a pushed packet whose data phase shares the
 * stage-2 envelope (R4-1 finding, ra6m3-notes.md).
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
#include <time.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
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
static int rw007_xfer(FAR struct rw007_dev_s *dev, FAR uint8_t *txbuf,
                      unsigned int txlen);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rw007_schedule
 *
 * Description:
 *   Queue the pump on HPWORK if it is not already queued (design 4.2:
 *   IDLE -> SCHEDULED on INT irq | tx enqueue | cmd submit).
 *
 ****************************************************************************/

void rw007_schedule(FAR struct rw007_dev_s *dev)
{
  if (work_available(&dev->work))
    {
      work_queue(HPWORK, &dev->work, rw007_pump, dev, 0);
    }
}

/****************************************************************************
 * Name: rw007_int_event
 *
 * Description:
 *   Coalesce one INT irq into the pending flag and schedule the pump on
 *   HPWORK (gs2200m.c:927-936, :3348-3367 shape; design 4.1: no SPI in
 *   irq context; edge events during an exchange coalesce into the flag,
 *   design 4.3).
 *
 ****************************************************************************/

static void rw007_int_event(FAR struct rw007_dev_s *dev)
{
  irqstate_t flags = enter_critical_section();

  if (dev->pending)
    {
      leave_critical_section(flags);
      return;
    }

  dev->pending = true;
  leave_critical_section(flags);

  dev->bus->ops->int_disable(dev->bus);

  /* Delayed queueing: HPWORK outranks the apps (224 vs 100), and the
   * module pulses INT continuously through long busy phases (auto
   * connect scanning) - an immediate queue per edge would starve nsh.
   * 20 ms trades a little RX latency for the system staying alive
   * (Q-2/R4-5 may revisit).
   */

  work_queue(HPWORK, &dev->work, rw007_pump, dev, MSEC2TICK(20));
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
   * INT (pull-up) ahead of the probe-verified boot sequence (R4-1
   * finding, ra6m3-notes.md).  Boot commands reach the pump through the
   * explicitly scheduled cmd channel instead.
   */

  if (!dev->ready)
    {
      return;
    }

  rw007_int_event(dev);
}

/****************************************************************************
 * Name: rw007_tx_alloc / rw007_tx_free / rw007_tx_push /
 *       rw007_tx_pending
 *
 * Description:
 *   TX pool helpers under the tx spinlock (design 4.3: pool+queue
 *   guard).  alloc hands out a free staging buffer, push appends a
 *   filled buffer's index to the FIFO, pop fetches the oldest queued
 *   buffer for the pump.  Producers: transmit() and rw007_cmd; consumer:
 *   pump.
 *
 ****************************************************************************/

FAR struct rw007_txbuf_s *
rw007_tx_alloc(FAR struct rw007_dev_s *dev)
{
  irqstate_t flags = spin_lock_irqsave(&dev->tx_lock);
  FAR struct rw007_txbuf_s *buf = NULL;
  int i;

  for (i = 0; i < RW007_TX_POOL_SIZE; i++)
    {
      if (!dev->tx[i].busy)
        {
          dev->tx[i].busy = true;
          buf = &dev->tx[i];
          break;
        }
    }

  spin_unlock_irqrestore(&dev->tx_lock, flags);
  return buf;
}

void rw007_tx_free(FAR struct rw007_dev_s *dev,
                   FAR struct rw007_txbuf_s *buf)
{
  irqstate_t flags = spin_lock_irqsave(&dev->tx_lock);

  buf->busy = false;
  dev->tx_inflight = NULL;
  spin_unlock_irqrestore(&dev->tx_lock, flags);
}

void rw007_tx_push(FAR struct rw007_dev_s *dev,
                   FAR struct rw007_txbuf_s *buf)
{
  irqstate_t flags = spin_lock_irqsave(&dev->tx_lock);

  buf->stamp = (uint32_t)clock_systime_ticks();
  dev->tx_ring[dev->tx_head] = buf - &dev->tx[0];
  dev->tx_head = (dev->tx_head + 1) % RW007_TX_POOL_SIZE;
  dev->tx_count++;
  spin_unlock_irqrestore(&dev->tx_lock, flags);
}

static FAR struct rw007_txbuf_s *rw007_tx_pop(FAR struct rw007_dev_s *dev)
{
  irqstate_t flags = spin_lock_irqsave(&dev->tx_lock);
  FAR struct rw007_txbuf_s *buf = NULL;

  if (dev->tx_count > 0)
    {
      buf = &dev->tx[dev->tx_ring[dev->tx_tail]];
      dev->tx_inflight = buf;
      dev->tx_tail = (dev->tx_tail + 1) % RW007_TX_POOL_SIZE;
      dev->tx_count--;
    }

  spin_unlock_irqrestore(&dev->tx_lock, flags);
  return buf;
}

/* Return a popped buffer to the queue head unchanged: a failed exchange
 * keeps its packet queued so the TX watchdog can age it out (RTT keeps
 * send_packet on TRANSFER_DATA_ERROR too, src :767-777; PM scope: no
 * packet retry loop of our own, the watchdog decides).
 */

static void rw007_tx_unpop(FAR struct rw007_dev_s *dev,
                           FAR struct rw007_txbuf_s *buf)
{
  irqstate_t flags = spin_lock_irqsave(&dev->tx_lock);

  dev->tx_inflight = NULL;
  dev->tx_tail = (dev->tx_tail + RW007_TX_POOL_SIZE - 1) %
                 RW007_TX_POOL_SIZE;
  dev->tx_ring[dev->tx_tail] = buf - &dev->tx[0];
  dev->tx_count++;
  spin_unlock_irqrestore(&dev->tx_lock, flags);
}

/* Free every queued staging buffer (watchdog / ifdown); the buffer held
 * by a live xfer stays allocated - the pump releases it when done.
 */

void rw007_tx_flush(FAR struct rw007_dev_s *dev)
{
  irqstate_t flags = spin_lock_irqsave(&dev->tx_lock);
  int i;

  for (i = 0; i < RW007_TX_POOL_SIZE; i++)
    {
      if (dev->tx[i].busy && &dev->tx[i] != dev->tx_inflight)
        {
          dev->tx[i].busy = false;
        }
    }

  dev->tx_head = 0;
  dev->tx_tail = 0;
  dev->tx_count = 0;
  spin_unlock_irqrestore(&dev->tx_lock, flags);
}

static bool rw007_tx_pending(FAR struct rw007_dev_s *dev)
{
  irqstate_t flags = spin_lock_irqsave(&dev->tx_lock);
  bool pending = dev->tx_count > 0;

  spin_unlock_irqrestore(&dev->tx_lock, flags);
  return pending;
}

/****************************************************************************
 * Name: rw007_resp_dispatch
 *
 * Description:
 *   Stash one DATA_TYPE_RESP packet into the waiting cmd slot and post
 *   the semaphore (design 4.5.5; RTT stash + event shape src :714-733).
 *   The waiter holds the cmd mutex, so the pump never locks here - the
 *   waiting/expect handshake keeps a stale RESP from a previous command
 *   out of the stash.  RESP layout rw007_resp {cmd, len, result, value}
 *   (RTT inc :219-224; nonzero result = command failed on the module).
 *
 ****************************************************************************/

static void rw007_resp_dispatch(FAR struct rw007_dev_s *dev,
                                FAR const uint8_t *payload, uint32_t len)
{
  uint32_t rcmd;
  uint32_t vlen;
  int32_t result;

  if (len < 12 || !dev->cmd_waiting)
    {
      return;
    }

  rcmd = (uint32_t)payload[0] | ((uint32_t)payload[1] << 8) |
         ((uint32_t)payload[2] << 16) | ((uint32_t)payload[3] << 24);
  vlen = (uint32_t)payload[4] | ((uint32_t)payload[5] << 8) |
         ((uint32_t)payload[6] << 16) | ((uint32_t)payload[7] << 24);
  result = (int32_t)((uint32_t)payload[8] | ((uint32_t)payload[9] << 8) |
                     ((uint32_t)payload[10] << 16) |
                     ((uint32_t)payload[11] << 24));

  if (rcmd != dev->cmd_expect)
    {
      return;
    }

  /* resp.len is the value length (RTT inc :219-224); bound it by the
   * bytes actually received
   */

  if (vlen > len - 12)
    {
      vlen = len - 12;
    }

  if (vlen > sizeof(dev->cmd_value))
    {
      vlen = sizeof(dev->cmd_value);
    }

  memcpy(dev->cmd_value, &payload[12], vlen);
  dev->cmd_vlen = vlen;
  dev->cmd_result = result;
  dev->cmd_waiting = false;
  nxsem_post(&dev->respsem);
}

/****************************************************************************
 * Name: rw007_rx_dispatch
 *
 * Description:
 *   Route one S2M data phase by its packet type (design 4.5): ethernet
 *   frames and CB carrier events go to the netdev layer, RESP packets
 *   feed the cmd channel.
 *
 ****************************************************************************/

static void rw007_rx_dispatch(FAR struct rw007_dev_s *dev, int len)
{
  FAR struct rw007_data_hdr_s *dhdr =
    (FAR struct rw007_data_hdr_s *)dev->data_rx;
  uint32_t dlen = dhdr->data_len;
  uint32_t dtype = dhdr->data_type;

  if (len < RW007_DATA_HDR_LEN ||
      dlen > (uint32_t)(len - RW007_DATA_HDR_LEN))
    {
      return;
    }

  if (dtype == RW007_DATA_TYPE_RESP)                 /* design 4.5.5 */
    {
      rw007_resp_dispatch(dev, &dev->data_rx[RW007_DATA_HDR_LEN], dlen);
    }
  else
    {
      rw007_netdev_rx(dev, dtype, &dev->data_rx[RW007_DATA_HDR_LEN],
                      dlen);
    }
}

/****************************************************************************
 * Name: rw007_pump
 *
 * Description:
 *   HPWORK pump, design 4.2 state machine: drain queued TX packets one
 *   per exchange, route every S2M data phase, and keep exchanging while
 *   the slave still holds data (rxtxbuf slave_tx_buf, RTT :493-499) or
 *   INT is low (Q-2 fallback: level-keep), bounded per run - remaining
 *   work re-queues the pump instead of hogging HPWORK.  INT stays
 *   disabled for the whole run (edge events during an exchange are
 *   covered by the level/CONTINUE checks, design 4.3).
 *
 ****************************************************************************/

static void rw007_pump(FAR void *arg)
{
  FAR struct rw007_dev_s *dev = (FAR struct rw007_dev_s *)arg;
  FAR struct rw007_txbuf_s *buf;
  irqstate_t wflags;
  bool progress = false;
  bool more = false;
  bool fail = false;
  int idle = 0;
  int len;
  int i;

  if (dev->quiesce)
    {
      /* ifdown owns the INT pin now: stay off, do not re-enable or
       * re-queue (design 4.7 ifdown hardening).
       */

      return;
    }

  dev->bus->ops->int_disable(dev->bus);
  dev->pending = false;

  /* TX watchdog (design 4.7; PM scope ruling: no module reset - log,
   * flush the tx queue and drop the carrier; the operator restores the
   * link).  The oldest queued buffer's age proves the pump cannot drain.
   */

  buf = NULL;
  wflags = spin_lock_irqsave(&dev->tx_lock);
  if (dev->tx_count > 0)
    {
      buf = &dev->tx[dev->tx_ring[dev->tx_tail]];
    }

  spin_unlock_irqrestore(&dev->tx_lock, wflags);

  if (buf != NULL &&
      TICK2MSEC((uint32_t)clock_systime_ticks() - buf->stamp) >
      RW007_TX_WATCHDOG_MS)
    {
#ifdef CONFIG_RW007_DEBUG
      dev->tx_watchdogs++;
#endif
      syslog(LOG_ERR,
             "rw007: tx watchdog: staging buffer %lu ms old,"
             " flushing tx queue, carrier off\n",
             (unsigned long)TICK2MSEC((uint32_t)clock_systime_ticks() -
                                      buf->stamp));
      rw007_tx_flush(dev);
      rw007_netdev_tx_watchdog(dev);
    }

  for (i = 0; i < RW007_PUMP_MAX_XFER; i++)
    {
      bool pushed;

      buf = rw007_tx_pop(dev);
      pushed = buf != NULL;
      len = rw007_xfer(dev, pushed ? buf->data : NULL,
                       pushed ? buf->data[0] | (buf->data[1] << 8) : 0);
      if (len < 0)
        {
          /* Exchange failed after the in-transaction retries: keep the
           * packet queued and re-check after a watchdog poll interval
           * (the buffer ages; the watchdog drops the link at 5 s).
           */

          if (pushed)
            {
              rw007_tx_unpop(dev, buf);
            }

#ifdef CONFIG_RW007_DEBUG
          if (pushed)
            {
              syslog(LOG_DEBUG,
                     "rw007: xfer failed: tx_count %u age %lu ms\n",
                     dev->tx_count,
                     (unsigned long)
                     TICK2MSEC((uint32_t)clock_systime_ticks() -
                               buf->stamp));
            }
#endif

          fail = true;
          break;
        }

      /* Route the S2M data of this exchange BEFORE deciding on the
       * pushed packet: a held frame must not swallow the CB events and
       * RX frames served in the same phase (design 4.5).
       */

      rw007_rx_dispatch(dev, len);

      if (pushed)
        {
          if (!dev->tx_clocked)
            {
              /* Frame not clocked (no SRDY): back to the queue head;
               * it ages and the TX watchdog decides (design 4.7).
               */

              rw007_tx_unpop(dev, buf);
              fail = true;
              break;
            }

          /* Drained one packet: release the staging buffer and tell the
           * upper half to feed the next (design 4.4.3, NU:369-378).
           */

          rw007_tx_free(dev, buf);
          rw007_netdev_txdone(dev);
          idle = 0;
          progress = true;
        }

      if (len > 0)
        {
          idle = 0;
          progress = true;
        }

      if (pushed)
        {
          /* The module prepares the response to a pushed packet and
           * serves it on a later exchange (RTT empty-read after
           * success, src :759-781; the R4-1 cmd flow).  A few bounded
           * rx-only reads fetch it without waiting for the next INT
           * event (which is dropped pre-ready, and pulse-shaped per
           * the R4-1 finding).
           */

          int t;

          for (t = 0; t < RW007_RESP_READS; t++)
            {
              up_mdelay(RW007_XFER_RETRY_DELAY_MS);
              len = rw007_xfer(dev, NULL, 0);
              if (len < 0)
                {
                  break;
                }

              if (len > 0)
                {
                  idle = 0;
                  progress = true;
                }

              rw007_rx_dispatch(dev, len);
            }
        }

      /* The module holds INT low while it is busy (R4-1 finding), so a
       * level-low read alone cannot drive the CONTINUE loop: without a
       * progress cap a long busy phase (e.g. module auto-connect
       * activity) livelocks the pump on HPWORK.  Keep exchanging while
       * tx work or slave data remains (design 4.2 CONTINUE, RTT :493-
       * 499), but stop after a run of empty exchanges and let the INT
       * edges re-schedule (Q-2 open question; R4-5 hardening target).
       */

      idle++;
      more = rw007_tx_pending(dev) || (dev->rxtxbuf >> 4) != 0;
      if (!more && idle < RW007_PUMP_IDLE_LIMIT)
        {
          more = dev->bus->ops->int_level(dev->bus) == 0;
        }

      if (!more)
        {
          break;
        }
    }

  if (!dev->quiesce)
    {
      dev->bus->ops->int_enable(dev->bus);
    }

  if (fail)
    {
      /* Re-check only while packets stay queued: the poll interval is
       * what lets the TX watchdog age them out (held or failing
       * exchanges).  With nothing queued the pump goes dormant until
       * the next INT event or command.
       */

      if (!dev->quiesce && rw007_tx_pending(dev))
        {
          work_queue(HPWORK, &dev->work, rw007_pump, dev,
                     MSEC2TICK(RW007_WATCHDOG_POLL_MS));
        }

      return;
    }

  if (i >= RW007_PUMP_MAX_XFER && progress)
    {
      /* Budget exhausted with real progress: re-queue the remainder
       * after a short gap (design 4.2: the pump re-queues itself while
       * state != IDLE).  The gap matters: HPWORK outranks the apps, so
       * an immediate re-queue during a long module-busy phase (auto
       * connect scanning pulses INT constantly) would starve every
       * lower-priority thread, nsh included.
       */

      work_queue(HPWORK, &dev->work, rw007_pump, dev, MSEC2TICK(20));
    }
  else if (i >= RW007_PUMP_MAX_XFER && rw007_tx_pending(dev) &&
           !dev->quiesce)
    {
      /* Budget exhausted on held/failed frames with no progress: keep
       * the pump alive at the watchdog poll cadence so the frames age
       * and the TX watchdog can fire (design 4.7 frame timeout).
       */

      work_queue(HPWORK, &dev->work, rw007_pump, dev,
                 MSEC2TICK(RW007_WATCHDOG_POLL_MS));
    }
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
 *   When @p txbuf is non-NULL its [8-byte data header][payload] image is
 *   the data phase (M2S, SRDY-gated); a NULL run is the rx-only read the
 *   reference data thread performs after each success (RTT :754-784).
 *   The data phase clocks max(SRDY-guarded M2S, S2M) rounded up to a
 *   word.  The S2M image lands in dev->data_rx, the stage-2 slave
 *   rxtxbuf byte in dev->rxtxbuf.
 *
 * Returned Value:
 *   The data-phase length (>= 0, headers valid) or -EIO (slave header
 *   invalid or exchange error after the retries).
 *
 ****************************************************************************/

static int rw007_xfer(FAR struct rw007_dev_s *dev, FAR uint8_t *txbuf,
                      unsigned int txlen)
{
  FAR struct rw007_bus_s *bus = dev->bus;
  FAR struct rw007_master_req_s *req =
    (FAR struct rw007_master_req_s *)dev->hdr_tx;
  FAR struct rw007_slave_resp_s *resp =
    (FAR struct rw007_slave_resp_s *)dev->hdr_rx;
  uint16_t m2s = txbuf != NULL ?
                 (uint16_t)(RW007_DATA_HDR_LEN + txlen) : 0;
  uint16_t seq = dev->seq;
  uint16_t rxwin = RW007_DATA_HDR_LEN + RW007_SPI_MAX_DATA_LEN;
  bool m2s_go;
  uint16_t srdy;
  uint16_t xfer;
  int attempt;
  int ret;

  dev->seq++;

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

#ifdef CONFIG_RW007_DEBUG
      /* Bench fault injection: forge the dead-module signature (corrupt
       * stage-1 slave header) so the failure paths run for real.  The
       * driver never arms this flag on its own.
       */

      if (dev->fault_inject)
        {
          resp->magic1 = 0;
        }
#endif

      /* Stage-1 slave status: magics + slave-cmd type (RTT :397).  Under
       * the CS-edge serve rule the entry buffer is the default SLAVE_CMD
       * header (or a valid leftover with SLAVE_CMD type).
       */

      if (resp->magic1 != RW007_SLAVE_MAGIC1 ||
          resp->magic2 != RW007_SLAVE_MAGIC2 ||
          (resp->typeflag >> 4) != RW007_TYPE_SLAVE_CMD)
        {
#ifdef CONFIG_RW007_DEBUG
          dev->stage1_err++;
#endif
          syslog(LOG_DEBUG,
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
#ifdef CONFIG_RW007_DEBUG
          dev->stage2_err++;
#endif
          syslog(LOG_DEBUG,
                 "rw007: attempt %d: bad stage-2 slave header"
                 " (seq %u type %u)\n",
                 attempt, resp->seq, resp->typeflag >> 4);
          bus->ops->exchange(bus, NULL, NULL, 0, RW007_BUS_CS_RELEASE);
          continue;
        }

      dev->rxtxbuf = resp->rxtxbuf;

      /* Data phase: master data only when the slave advertises SRDY;
       * length = max(SRDY-guarded M2S, S2M) rounded up to a word (RTT
       * :461-492; ZP c :267-295).  The tx tail beyond the packet is
       * zeroed so the word-roundup never reads past the packet.
       */

      srdy = (resp->typeflag & RW007_SLAVE_FLAG_SRDY) != 0;
      m2s_go = srdy && txbuf != NULL;
      if (txbuf != NULL && !m2s_go)
        {
          /* Design 4.7 frame timeout: the slave did not advertise SRDY,
           * the frame cannot be clocked now.  Keep it queued (RTT retries
           * the packet too, src :767-777) so it ages under the TX
           * watchdog instead of being silently dropped.
           */

          syslog(LOG_DEBUG, "rw007: slave not ready, M2S held\n");
        }

      xfer = m2s_go ? m2s : 0;
      if (resp->s2m_len > xfer)
        {
          xfer = resp->s2m_len;
        }

      xfer = (uint16_t)((xfer + 3) & ~3);
      if (xfer > rxwin)
        {
          xfer = (uint16_t)rxwin;
        }

      if (m2s_go && xfer > m2s)
        {
          memset(txbuf + m2s, 0, xfer - m2s);
        }

      if (xfer > 0)
        {
          memset(dev->data_rx, 0, rxwin);
          ret = bus->ops->exchange(bus, m2s_go ? txbuf : NULL,
                                   dev->data_rx, xfer, RW007_BUS_CS_AUTO);
          if (ret < 0)
            {
              syslog(LOG_ERR, "rw007: data exchange failed: %d\n", ret);

              /* The data phase is inside the whole-transaction retry
               * too (RTT retries the full transaction on any error,
               * src :524-543): close the held envelope and restart.
               */

              bus->ops->exchange(bus, NULL, NULL, 0,
                                 RW007_BUS_CS_RELEASE);
              continue;
            }
        }
      else
        {
          /* Nothing to clock; close the held stage-2 envelope */

          bus->ops->exchange(bus, NULL, NULL, 0, RW007_BUS_CS_RELEASE);
        }

      dev->tx_clocked = m2s_go;
      return (int)xfer;
    }

  syslog(LOG_ERR, "rw007: transfer failed after %d attempts\n",
         RW007_XFER_RETRIES);
  return -EIO;
}

/****************************************************************************
 * Name: rw007_cmd
 *
 * Description:
 *   Serialized command channel (design 4.6): build the command packet
 *   into a TX staging buffer, submit it as pump work, wait on the
 *   response semaphore with the RTT 10 s timeout (src :874, :894-898)
 *   and copy the RESP value out.  The caller never touches the SPI bus;
 *   only the pump exchanges (design 4.3).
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
 *   OK (module result 0); -ETIMEDOUT (no RESP in time); -EIO (exchange
 *   failure or nonzero module result); -EBUSY (no staging buffer).
 *
 ****************************************************************************/

int rw007_cmd(FAR struct rw007_dev_s *dev, uint8_t cmd,
              FAR const uint8_t *val, uint8_t vlen,
              FAR uint8_t *out, size_t outcap)
{
  struct timespec ts;
  FAR struct rw007_txbuf_s *buf;
  FAR struct rw007_data_hdr_s *dhdr;
  FAR struct rw007_cmd_pkt_s *cmdpkt;
  int wait;
  int ret;

  nxmutex_lock(&dev->cmdlock);

  /* A staging buffer from the shared pool (RTT single spi_tx mailbox,
   * inc :277-281); transmit may hold all four, so wait bounded.
   */

  for (wait = 0; wait < RW007_CMD_TIMEOUT_MS / RW007_XFER_RETRY_DELAY_MS;
       wait++)
    {
      buf = rw007_tx_alloc(dev);
      if (buf != NULL)
        {
          break;
        }

      nxsched_usleep(RW007_XFER_RETRY_DELAY_MS * 1000);
    }

  if (buf == NULL)
    {
      nxmutex_unlock(&dev->cmdlock);
      return -EBUSY;
    }

  dhdr = (FAR struct rw007_data_hdr_s *)buf->data;
  cmdpkt = (FAR struct rw007_cmd_pkt_s *)&buf->data[RW007_DATA_HDR_LEN];

  memset(cmdpkt, 0, RW007_CMD_HDR_LEN + vlen);
  dhdr->data_len = RW007_CMD_HDR_LEN + vlen;
  dhdr->data_type = RW007_DATA_TYPE_CMD;
  cmdpkt->cmd = cmd;
  cmdpkt->len = vlen;
  if (vlen > 0)
    {
      memcpy(cmdpkt->value, val, vlen);
    }

  /* Arm the stash slot before submitting so the pump cannot miss the
   * RESP (design 4.5.5); the reset drops any stale post from a
   * previous command.
   */

  dev->cmd_expect = cmd;
  dev->cmd_result = -EIO;
  dev->cmd_vlen = 0;
  dev->cmd_waiting = true;
  nxsem_reset(&dev->respsem, 0);

#ifdef CONFIG_RW007_DEBUG
  dev->xfers++;
#endif

  rw007_tx_push(dev, buf);
  rw007_schedule(dev);

  /* 10 s response timeout (RTT spi_set_data :874, :894-898) */

  clock_gettime(CLOCK_REALTIME, &ts);
  ts.tv_sec += RW007_CMD_TIMEOUT_MS / 1000;
  ts.tv_nsec += (RW007_CMD_TIMEOUT_MS % 1000) * 1000000;
  if (ts.tv_nsec >= 1000000000)
    {
      ts.tv_sec += 1;
      ts.tv_nsec -= 1000000000;
    }

  ret = nxsem_timedwait(&dev->respsem, &ts);
  dev->cmd_waiting = false;

#ifdef CONFIG_RW007_DEBUG
  /* Consecutive cmd timeout counter: reset on any answered command
   * (design 4.7 cmd-level hardening; visibility only, no automatic
   * action per the PM scope ruling).
   */

  if (ret >= 0)
    {
      dev->cmd_timeouts = 0;
    }
  else
    {
      dev->cmd_timeouts++;
    }
#endif

  if (ret >= 0)
    {
      if (dev->cmd_result != 0)
        {
          syslog(LOG_INFO, "rw007: cmd %u result: %d\n",
                 cmd, (int)dev->cmd_result);
          ret = -EIO;
        }
      else if (out != NULL && outcap > 0 && dev->cmd_vlen > 0)
        {
          size_t n = dev->cmd_vlen;

          if (n > outcap)
            {
              n = outcap;
            }

          memcpy(out, dev->cmd_value, n);

          /* NUL-terminate when the caller left room (strings, e.g. the
           * GET_VSR version); fixed-size values (MAC) fill the buffer
           */

          if (n < outcap)
            {
              out[n] = 0;
            }
        }
    }
  else
    {
      ret = -ETIMEDOUT;
      syslog(LOG_ERR, "rw007: cmd %u: response timeout\n", cmd);
    }

  nxmutex_unlock(&dev->cmdlock);
  return ret;
}

/****************************************************************************
 * Name: rw007_boot
 *
 * Description:
 *   Device attach, design 4.2 boot path (R3-verified sequence): strap
 *   CLK high / CS low, RST pulse (bus attach; the INT irq is attached
 *   here too and the boot edges are logged), bounded INT level wait,
 *   settle, INT to pull-up + falling-edge irq (bus int_enable), then
 *   GET_VSR version line, CMD_INIT and SET_MODE STATION over the cmd
 *   channel.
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
      rw007_cmd(dev, RW007_CMD_SET_MODE, (FAR uint8_t *)&mode,
                sizeof(mode), NULL, 0) != OK)
    {
      return -EIO;
    }

#ifdef CONFIG_RW007_DEBUG
  rw007_stats_dump(dev);
#endif

  syslog(LOG_INFO, "rw007: boot complete\n");
  return OK;
}

#ifdef CONFIG_RW007_DEBUG
/****************************************************************************
 * Name: rw007_stats_dump
 *
 * Description:
 *   Log the WLAN_DEV_MONITOR-style counters (RTT packet struct src :41-49
 *   + rw007_dump src :1310-1346 shape): exchange totals, header-failure
 *   retries/splits, consecutive cmd timeouts, TX watchdog firings.
 *
 ****************************************************************************/

void rw007_stats_dump(FAR struct rw007_dev_s *dev)
{
  syslog(LOG_INFO,
         "rw007: stats: xfers %u retries %u stage1_err %u stage2_err %u"
         " cmd_timeouts %u tx_watchdogs %u INT events %u"
         " rx_frames %u rx_drops %u\n",
         (unsigned int)dev->xfers, (unsigned int)dev->retries,
         (unsigned int)dev->stage1_err, (unsigned int)dev->stage2_err,
         (unsigned int)dev->cmd_timeouts,
         (unsigned int)dev->tx_watchdogs, (unsigned int)dev->events,
         (unsigned int)dev->rx_frames, (unsigned int)dev->rx_drops);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rw007_register
 *
 * Description:
 *   Run the device boot path on the bus, then create + register the
 *   netdev lower half (ameba sequence, design 1.4).  The bus backend
 *   must have been initialized first (e.g. ra_rw007_bus_init()).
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
  spin_lock_init(&dev->tx_lock);
  spin_lock_init(&dev->rx_lock);
  spin_lock_init(&dev->scan_lock);
  nxmutex_init(&dev->cmdlock);
  nxsem_init(&dev->respsem, 0, 0);

  bus->handler = rw007_pump_sched;
  bus->arg = dev;

  ret = rw007_boot(dev);
  if (ret != OK)
    {
      /* The device state stays allocated on a failed boot: the HPWORK
       * pump may already hold the pointer for a queued event, and the
       * driver is single-instance.  The module is dead, so no netdev is
       * registered.
       */

      return ret;
    }

  dev->ready = true;

  ret = rw007_netdev_init(dev);
  if (ret != OK)
    {
      syslog(LOG_ERR, "rw007: netdev registration failed: %d\n", ret);
      return ret;
    }

  return OK;
}
