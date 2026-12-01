/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/src/rw007_probe.c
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
 * RW007 module probe: boot-mode strap -> reset pulse -> bounded wait for
 * the module to drive INT/BUSY high -> GET_VSR (firmware version)
 * exchange -> one version line on the console.
 *
 * Init replicated from the official port (drv_rw007.c:14-30): INT is a
 * plain input through reset+wait (the BSP uses INPUT_PULLDOWN; RA6M3 PFS
 * has no pull-down, so plain input is the closest equivalent), then INT
 * moves to pull-up for the exchange, as the BSP does (rw007_stm32_port.c
 * :56/:119).  BOOT0=SPI CLK (P311) high + BOOT1=SPI CS (P308) low at
 * reset exit selects the module's SPI mode (RT-Thread packages rw007
 * README: BOOT0/BOOT1 pins multiplexed with SPI CLK/CS, package config
 * table).
 *
 * SPI access goes only through the spi_devif API (SPI_LOCK/SELECT/
 * EXCHANGE); GPIOs use the board defs from ra6m3_pinmap.h.
 *
 * Wire protocol facts cited to the zephyr port (ZP =
 * play/drivers/wifi/rw007/, spi_wifi_rw007.h/c) and the RT-Thread original
 * (RTT = reference/rw007/, inc/spi_wifi_rw007.h, src/spi_wifi_rw007.c).
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/spi/spi.h>
#include <nuttx/debug.h>
#include <syslog.h>

#include <arch/board/board.h>

#include "ra_gpio.h"
#include "ra_sci_spi.h"
#include "arm_internal.h"

/* The probe issues full-duplex frame exchanges through the SPI driver's
 * exchange method; the block-transfer fallback cannot carry the two-phase
 * protocol.
 */

#ifndef CONFIG_SPI_EXCHANGE
#  error "CONFIG_SPI_EXCHANGE is required by the RW007 probe"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Reset / boot timings (ZP c :53-61, rw007_reset :108-152) */

#define RW007_RESET_HOLD_MS        100
#define RW007_RESET_SETTLE_MS      200

/* Boot wait ceiling: INT/BUSY high after reset release (ZP c :54,
 * RW007_RESET_INT_TIMEOUT_MS).  Author note: observed ready at ~330 ms
 * in every bench run (INT 0->1 transition, R3-5m session).
 */

#define RW007_BOOT_WAIT_MS         1000

/* Transfer retries with inter-attempt delay, per the reference (RTT
 * :524-543: retry=3, rt_thread_delay(1) between attempts).  The first
 * exchange after a module reset can come back one clock edge off.
 */

#define RW007_XFER_RETRIES         3
#define RW007_XFER_RETRY_DELAY_MS  10

/* Boot-mode straps: BOOT0 = SPI CLK (P311, HIGH), BOOT1 = SPI CS (P308,
 * LOW) at reset exit selects SPI mode (BOOT0=1/BOOT1=0).
 */

#define RW007_SCK_STRAP_CFG        (gpio_pinset_t){ 3, 11, (R_PFS_PDR | R_PFS_PODR) }
#define RW007_CS_STRAP_CFG         (gpio_pinset_t){ 3, 8, (R_PFS_PDR) }

/* INT through reset + boot wait: plain input.  The reference uses
 * INPUT_PULLDOWN through reset (rw007_stm32_port.c :56, INPUT_PULLUP
 * at :119 after the wait); RA6M3 PFS has no pull-down (PCR is pull-up
 * only), so plain input replicates it - only an actively driven high
 * is meaningful there.
 */

#define RW007_INT_BOOT_CFG         (gpio_pinset_t){ 0, 15, 0 }

/* Header phase nibbles (type in the high nibble, flag in the low nibble;
 * ZP h :50-53/:67-71, RTT inc :69-74)
 */

#define RW007_FLAG_MRDY            0x01  /* ZP h :81; RTT inc :106 */
#define RW007_TYPE_MASTER_CMD      0x01  /* ZP h :50; RTT inc :70 */
#define RW007_TYPE_MASTER_DATA     0x02  /* ZP h :51; RTT inc :71 */
#define RW007_TYPE_SLAVE_CMD       0x03  /* ZP h :52; RTT inc :72 */
#define RW007_TYPE_SLAVE_DATA      0x04  /* ZP h :53; RTT inc :73 */

/* Magics (RTT inc :103-104 master 0x67452301/0xEFCDAB89, :123-124 slave
 * 0x98BADCFE/0x10325476; ZP h :79-84/:103-105). Stored little-endian on
 * the wire; the target is LE.
 */

#define RW007_MASTER_MAGIC1        0x67452301UL
#define RW007_MASTER_MAGIC2        0xefcdab89UL
#define RW007_SLAVE_MAGIC1         0x98badcfeUL
#define RW007_SLAVE_MAGIC2         0x10325476UL

/* Slave-ready flag: bit0 of the slave response flag nibble
 * (ZP h :105 SLAVE_FLAG_SRDY; RTT inc :125)
 */

#define RW007_SLAVE_FLAG_SRDY      0x01

/* Data packet: 8-byte header (data_len, data_type) + payload
 * (ZP h :134-139, offset assert :221; RTT inc :155-161)
 */

#define RW007_DATA_HDR_LEN         8
#define RW007_DATA_TYPE_CMD        4  /* ZP h :124-130; RTT inc :143-152 */
#define RW007_DATA_TYPE_RESP       5
#define RW007_CMD_GET_VSR          5  /* RW00x_CMD_GET_VSR, ZP h :179-184;
                                       * RTT inc :244-249 (6th from 0x00)
                                       */

/* Version value cap matches rw007_version_get(char version[16])
 * (RTT src :925-929; ZP c :491-493)
 */

#define RW007_VERSION_MAX          16

/* Packed 16-byte headers; LE target, layouts per RTT inc :91-122 with the
 * same offsets asserted in ZP h :211-220
 */

struct rw007_master_req_s
{
  uint8_t  res1;
  uint8_t  typeflag;              /* (type << 4) | flag */
  uint16_t res2;
  uint16_t seq;
  uint16_t m2s_len;
  uint32_t magic1;
  uint32_t magic2;
};

struct rw007_slave_resp_s
{
  uint8_t  res1;
  uint8_t  typeflag;
  uint8_t  rxtxbuf;               /* (slave_tx_buf << 4) | slave_rx_buf */
  uint8_t  res2;
  uint16_t seq;
  uint16_t s2m_len;
  uint32_t magic1;
  uint32_t magic2;
};

struct rw007_data_hdr_s
{
  uint32_t data_len;
  uint32_t data_type;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rw007_int_level
 *
 * Description:
 *   P015 (INT/BUSY) level via PmnPFS.PIDR bit1.
 *
 ****************************************************************************/

static int rw007_int_level(void)
{
  return (getreg32(R_PFS(0, 15)) >> 1) & 1;
}

/****************************************************************************
 * Name: rw007_reset_pulse
 *
 * Description:
 *   Reset pulse per the reference port (ZP c :109-152, hold
 *   RW007_RESET_HOLD_MS then release; hold time ZP c :60).  The
 *   BOOT0/BOOT1 pair (CLK/CS nets) is strapped through the hold and the
 *   reset-exit sampling window, then dropped to SPI idle (CS high, CLK
 *   peripheral).
 *
 ****************************************************************************/

static void rw007_reset_pulse(void)
{
  ra_configgpio(RW007_SCK_STRAP_CFG);
  ra_configgpio(RW007_CS_STRAP_CFG);

  ra_configgpio(GPIO_RW007_RST);
  ra_gpiowrite(GPIO_RW007_RST, false);
  up_mdelay(RW007_RESET_HOLD_MS);
  ra_gpiowrite(GPIO_RW007_RST, true);

  up_mdelay(10);
  ra_configgpio(GPIO_RW007_CS);
  ra_gpiowrite(GPIO_RW007_CS, true);
  ra_configgpio(GPIO_SCI3_SCK);
}

/****************************************************************************
 * Name: rw007_try_cmd
 *
 * Description:
 *   One reference-shaped transfer (RTT wifi_data_transfer :336-510):
 *   stage-1 cmd-phase header, stage-2 data-phase header and the data
 *   phase, retried as a whole on failure (RTT :524-543).  The references
 *   hold one CS envelope across the frames; this firmware instead
 *   serves the response prepared from a request frame at the NEXT CS
 *   edge (verified: single-envelope stage 2 returns the stale entry
 *   buffer or a flushed engine), so the stage-1/stage-2 boundary is a
 *   CS toggle.  @p push carries a DATA_TYPE_CMD packet (M2S = 8-byte
 *   header + cmd); a push=false run is the rx-only read the reference
 *   data thread performs after each success (RTT :754-784) - the RESP
 *   packet for a processed cmd is served by a later exchange.
 *   Returns the data-phase length (>= 0, headers valid) or -1 (slave
 *   header invalid or exchange error).
 *
 ****************************************************************************/

static int rw007_try_cmd(FAR struct spi_dev_s *spi,
                         FAR struct rw007_master_req_s *req,
                         FAR struct rw007_slave_resp_s *resp,
                         FAR uint8_t *hdr_tx, FAR uint8_t *hdr_rx,
                         FAR uint8_t *data_tx, FAR uint8_t *data_rx,
                         FAR uint16_t *seq, uint8_t cmd, bool push)
{
  FAR struct rw007_data_hdr_s *dhdr =
    (FAR struct rw007_data_hdr_s *)data_tx;
  uint16_t m2s = push ? (uint16_t)(RW007_DATA_HDR_LEN + 8) : 0;
  bool m2s_go;
  uint16_t srdy;
  uint16_t xfer;
  int ret;
  int attempt;

  if (push)
    {
      memset(data_tx, 0, sizeof(struct rw007_data_hdr_s) + 8);
      dhdr->data_len = 8;
      dhdr->data_type = RW007_DATA_TYPE_CMD;
      data_tx[8] = cmd;
      /* cmd frame len (u32 at [12..15]) stays 0 from the memset
       */
    }

  for (attempt = 0; attempt < RW007_XFER_RETRIES; attempt++)
    {
      if (attempt > 0)
        {
          up_mdelay(RW007_XFER_RETRY_DELAY_MS);
        }

      SPI_SELECT(spi, 0, true);

      /* Stage 1: command-phase header (RTT :336-379; M2S_len counts the
       * 8-byte packet header; ZP c :216-231)
       */

      memset(hdr_tx, 0, 16);
      memset(hdr_rx, 0, 16);
      req->typeflag = (RW007_TYPE_MASTER_CMD << 4) | RW007_FLAG_MRDY;
      req->seq = *seq;
      req->m2s_len = m2s;
      req->magic1 = RW007_MASTER_MAGIC1;
      req->magic2 = RW007_MASTER_MAGIC2;

      ret = SPI_EXCHANGE(spi, hdr_tx, hdr_rx, 16);
      if (ret < 0)
        {
          syslog(LOG_ERR, "rw007: stage 1 exchange failed: %d\n", ret);
          SPI_SELECT(spi, 0, false);
          return -1;
        }

      /* Stage-1 slave status: magics + slave-cmd type (RTT :397).  Under
       * the CS-edge serve rule the entry buffer is the default
       * SLAVE_CMD header (or a valid leftover with SLAVE_CMD type).
       */

      if (resp->magic1 != RW007_SLAVE_MAGIC1 ||
          resp->magic2 != RW007_SLAVE_MAGIC2 ||
          (resp->typeflag >> 4) != RW007_TYPE_SLAVE_CMD)
        {
          syslog(LOG_INFO,
                 "rw007: attempt %d: bad stage-1 slave header"
                 " (type %u)\n",
                 attempt, resp->typeflag >> 4);
          SPI_SELECT(spi, 0, false);
          continue;
        }

      /* CS toggle: the response prepared by the stage-1 request is
       * served from the next CS edge on (measured firmware serve rule;
       * the single-envelope stage-2 read was tested and returns the
       * stale entry buffer)
       */

      SPI_SELECT(spi, 0, false);
      SPI_SELECT(spi, 0, true);

      /* Stage 2: data-phase header (RTT :422-423; flag/M2S/seq
       * retained, only type changes; ZP c :244-260)
       */

      memset(hdr_tx, 0, 16);
      memset(hdr_rx, 0, 16);
      req->typeflag = (RW007_TYPE_MASTER_DATA << 4) | RW007_FLAG_MRDY;
      req->seq = *seq;
      req->m2s_len = m2s;
      req->magic1 = RW007_MASTER_MAGIC1;
      req->magic2 = RW007_MASTER_MAGIC2;

      ret = SPI_EXCHANGE(spi, hdr_tx, hdr_rx, 16);
      if (ret < 0)
        {
          syslog(LOG_ERR, "rw007: stage 2 exchange failed: %d\n", ret);
          SPI_SELECT(spi, 0, false);
          return -1;
        }

      if (resp->magic1 != RW007_SLAVE_MAGIC1 ||
          resp->magic2 != RW007_SLAVE_MAGIC2 ||
          resp->seq != *seq ||
          (resp->typeflag >> 4) != RW007_TYPE_SLAVE_DATA)
        {
          syslog(LOG_INFO,
                 "rw007: attempt %d: bad stage-2 slave header"
                 " (seq %u type %u)\n",
                 attempt, resp->seq, resp->typeflag >> 4);
          SPI_SELECT(spi, 0, false);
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
      if (xfer > 64)
        {
          xfer = 64;
        }

      if (m2s_go && xfer > m2s)
        {
          memset(data_tx + m2s, 0, xfer - m2s);
        }

      if (xfer > 0)
        {
          memset(data_rx, 0, 64);
          ret = SPI_EXCHANGE(spi, m2s_go ? data_tx : NULL, data_rx, xfer);
          if (ret < 0)
            {
              syslog(LOG_ERR, "rw007: data exchange failed: %d\n", ret);
              SPI_SELECT(spi, 0, false);
              return -1;
            }
        }

      SPI_SELECT(spi, 0, false);
      return (int)xfer;
    }

  syslog(LOG_ERR, "rw007: transfer failed after %d attempts\n",
         RW007_XFER_RETRIES);
  return -1;
}

/****************************************************************************
 * Name: rw007_parse_version
 *
 * Description:
 *   Scan a data-phase buffer for a DATA_TYPE_RESP packet answering
 *   GET_VSR and copy the version string (bounded, NUL-terminated).
 *
 * Returned Value:
 *   true when a version string was found.
 *
 ****************************************************************************/

static bool rw007_parse_version(FAR const uint8_t *rxbuf, int len,
                                FAR char *ver)
{
  uint32_t dtype;
  uint32_t rcmd;
  uint32_t vlen;
  uint32_t result;

  if (len < 20)
    {
      return false;
    }

  dtype = (uint32_t)rxbuf[4] | ((uint32_t)rxbuf[5] << 8) |
          ((uint32_t)rxbuf[6] << 16) | ((uint32_t)rxbuf[7] << 24);
  rcmd = (uint32_t)rxbuf[8] | ((uint32_t)rxbuf[9] << 8) |
         ((uint32_t)rxbuf[10] << 16) | ((uint32_t)rxbuf[11] << 24);

  if (dtype != RW007_DATA_TYPE_RESP || rcmd != RW007_CMD_GET_VSR)
    {
      return false;
    }

  vlen = (uint32_t)rxbuf[12] | ((uint32_t)rxbuf[13] << 8) |
         ((uint32_t)rxbuf[14] << 16) | ((uint32_t)rxbuf[15] << 24);
  if (vlen > RW007_VERSION_MAX - 1)
    {
      vlen = RW007_VERSION_MAX - 1;
    }

  /* rw007_resp.result: nonzero = command failed on the module
   * (RTT inc :219-224)
   */

  result = (uint32_t)rxbuf[16] | ((uint32_t)rxbuf[17] << 8) |
           ((uint32_t)rxbuf[18] << 16) | ((uint32_t)rxbuf[19] << 24);
  if (result != 0)
    {
      syslog(LOG_INFO, "rw007: cmd result: %u\n", (unsigned int)result);
    }

  memcpy(ver, &rxbuf[20], vlen);
  ver[vlen] = 0;
  return true;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_rw007_probe
 *
 * Description:
 *   One-shot module probe, called from board bringup with the console
 *   already up.  Strap the module to SPI mode, reset it, wait for boot,
 *   run the GET_VSR exchange and syslog one version line.
 *
 * Returned Value:
 *   OK when a version string came back; negative errno otherwise.
 *
 ****************************************************************************/

int ra_rw007_probe(FAR struct spi_dev_s *spi)
{
  struct rw007_master_req_s *req;
  struct rw007_slave_resp_s *resp;
  uint8_t hdr_tx[16];
  uint8_t hdr_rx[16];
  uint8_t data_tx[16];
  uint8_t data_rx[64];
  char ver[RW007_VERSION_MAX];
  uint16_t seq = 1;
  bool found;
  int len;
  int t;

  DEBUGASSERT(sizeof(struct rw007_master_req_s) == 16);
  DEBUGASSERT(sizeof(struct rw007_slave_resp_s) == 16);

  /* CS and the SCI3 pads were configured by ra_sci_spi_register(); INT
   * is plain input through reset + boot wait (pull-down equivalent,
   * rw007_stm32_port.c :56), pull-up for the exchange (:119).
   */

  req = (FAR struct rw007_master_req_s *)hdr_tx;
  resp = (FAR struct rw007_slave_resp_s *)hdr_rx;

  ra_configgpio(RW007_INT_BOOT_CFG);
  rw007_reset_pulse();

  /* Boot wait: poll INT/BUSY (PFS.PIDR) high after the release, bounded
   * (ZP c :54, RW007_RESET_INT_TIMEOUT_MS); a cap expiry falls through
   * to the exchange (RTT src :407-413).
   */

  for (t = 0; t < RW007_BOOT_WAIT_MS && !rw007_int_level(); t += 10)
    {
      up_mdelay(10);
    }

  syslog(LOG_INFO, "rw007: boot wait %d ms: INT=%u\n", t,
         (unsigned int)rw007_int_level());
  up_mdelay(RW007_RESET_SETTLE_MS);
  ra_configgpio(GPIO_RW007_INT);
  up_mdelay(20);

  /* Push the GET_VSR command packet, then run follow-up reads until the
   * RESP packet for it comes back - the reference data thread loops
   * exchanges this way (RTT :754-784).
   */

  SPI_LOCK(spi, true);

  len = rw007_try_cmd(spi, req, resp, hdr_tx, hdr_rx, data_tx,
                      data_rx, &seq, RW007_CMD_GET_VSR, true);

  found = len >= 0 && rw007_parse_version(data_rx, len, ver);
  for (t = 0; t < 3 && !found; t++)
    {
      seq++;
      len = rw007_try_cmd(spi, req, resp, hdr_tx, hdr_rx, data_tx,
                          data_rx, &seq, 0, false);
      found = len >= 0 && rw007_parse_version(data_rx, len, ver);
    }

  SPI_LOCK(spi, false);

  if (!found)
    {
      syslog(LOG_ERR, "rw007: probe failed: no version response\n");
      return -EIO;
    }

  syslog(LOG_INFO, "rw007: fw version: %s\n", ver);
  syslog(LOG_INFO, "rw007: probe complete\n");
  return OK;
}
