/****************************************************************************
 * drivers/wireless/rw007/rw007.h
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

#ifndef __DRIVERS_WIRELESS_RW007_RW007_H
#define __DRIVERS_WIRELESS_RW007_RW007_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>

#include <nuttx/wireless/rw007_bus.h>
#include <nuttx/wqueue.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Reset / boot timings (ZP = play/drivers/wifi/rw007/spi_wifi_rw007.c,
 * RTT = reference/rw007/src/spi_wifi_rw007.c; all hardware-verified in
 * the R3 sessions, ra6m3-notes.md).
 */

#define RW007_RESET_HOLD_MS        100   /* ZP c :53-61, rw007_reset :108-152 */
#define RW007_RESET_SETTLE_MS      200   /* design 4.2, R3-verified */

/* Boot wait ceiling: INT/BUSY high after reset release (ZP c :54).  The
 * module is observed ready at ~330 ms (R3-5/R3-6 sessions, ra6m3-notes.md).
 */

#define RW007_BOOT_WAIT_MS         1000

/* Transfer retries with inter-attempt delay, whole-transaction retry on
 * any header failure (RTT :524-543: retry=3, rt_thread_delay(1) between
 * attempts; design 4.7).  The first exchange after a module reset can
 * come back one clock edge off (R3-5n run 5).
 */

#define RW007_XFER_RETRIES         3
#define RW007_XFER_RETRY_DELAY_MS  10

/* Follow-up rx-only reads while waiting for a command RESP packet; the
 * reference data thread loops exchanges this way (RTT :754-784).
 */

#define RW007_RESP_READS           5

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

/* Slave-ready flag: bit0 of the slave response flag nibble (ZP h :105
 * SLAVE_FLAG_SRDY; RTT inc :125)
 */

#define RW007_SLAVE_FLAG_SRDY      0x01

/* Data packet: 8-byte header (data_len, data_type) + payload (ZP h
 * :134-139; RTT inc :155-161).  The cmd packet payload is the rw007_cmd
 * header {cmd, len} + value (RTT inc :183-195).
 */

#define RW007_DATA_HDR_LEN         8
#define RW007_CMD_HDR_LEN          8

/* app_data_type_t (RTT inc :143-152, ZP h :124-130) */

#define RW007_DATA_TYPE_CMD        4
#define RW007_DATA_TYPE_RESP       5

/* Commands (RTT inc :244-249, RW00x_CMD from 0x00) */

#define RW007_CMD_INIT             0x00  /* RTT src :957-964 */
#define RW007_CMD_SET_MODE         0x01  /* RTT src :967-969 */
#define RW007_CMD_GET_VSR          0x05  /* hardware-verified firmware version */

/* Mode value for SET_MODE: RT_WLAN_STATION = 1
 * (reference/rw007/rt-thread-dev_wlan.h:23-30)
 */

#define RW007_MODE_STATION         1

/* Version value cap matches rw007_version_get(char version[16]) (RTT
 * src :925-929; ZP c :491-493)
 */

#define RW007_VERSION_MAX          16

/* Boot-path data-phase window.  The GET_VSR/CMD_INIT/SET_MODE responses
 * observed on hardware are <= 44 bytes (R3-5n run 5); the full 1520-byte
 * window (RTT inc :130, SPI_MAX_DATA_LEN) arrives with the R4-2 pools.
 */

#define RW007_BOOT_BUF_LEN         64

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
 * Public Types
 ****************************************************************************/

/* Device state, one module (single instance in R4). */

struct rw007_dev_s
{
  FAR struct rw007_bus_s *bus;    /* Bus backend instance */
  struct work_s work;             /* HPWORK pump work */
  volatile bool pending;          /* INT event pending (ISR/pump handoff) */
  volatile bool ready;            /* Boot path complete, pump allowed */
  uint16_t seq;                   /* Wire sequence number */

  /* Boot-path staging: 16-byte header phases + data phase (the full
   * 1520-byte window arrives with the R4-2 pools)
   */

  uint8_t hdr_tx[16];
  uint8_t hdr_rx[16];
  uint8_t data_tx[RW007_BOOT_BUF_LEN];
  uint8_t data_rx[RW007_BOOT_BUF_LEN];
#ifdef CONFIG_RW007_DEBUG
  uint32_t xfers;                 /* Exchange transactions started */
  uint32_t retries;               /* Header-failure retries */
  uint32_t events;                /* INT irq events */
#endif
};

#endif /* __DRIVERS_WIRELESS_RW007_RW007_H */
