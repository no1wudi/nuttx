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

#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/mm/iob.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <nuttx/wireless/rw007_bus.h>
#include <nuttx/wqueue.h>

#include <stddef.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Reset / boot timings (ZP = play/drivers/wifi/rw007/spi_wifi_rw007.c,
 * RTT = reference/rw007/src/spi_wifi_rw007.c; all hardware-verified in
 * the R3 sessions, ra6m3-notes.md).
 */

#define RW007_RESET_SETTLE_MS      200   /* design 4.2, R3-verified */

/* Boot wait ceiling: INT/BUSY high after reset release (ZP c :54).
 * The module is observed ready at ~330 ms (R3-5/R3-6 sessions).
 */

#define RW007_BOOT_WAIT_MS         1000

/* Transfer retries with inter-attempt delay, whole-transaction retry on
 * any header failure (RTT :524-543: retry=3, rt_thread_delay(1) between
 * attempts; design 4.7).  The first exchange after a module reset can
 * come back one clock edge off (R3-5n run 5).
 */

#define RW007_XFER_RETRIES         3
#define RW007_XFER_RETRY_DELAY_MS  10

/* Command response timeout (RTT spi_set_data :874: 10 s) */

#define RW007_CMD_TIMEOUT_MS       10000

/* Follow-up rx-only exchanges after a push, fetching the RESP packet
 * the module serves on a later exchange (RTT empty-read after success,
 * src :759-781; the R4-1-verified cmd flow)
 */

#define RW007_RESP_READS           5

/* Pump exchange budget per HPWORK run; more pending work re-queues the
 * pump instead of hogging the worker (design 4.2 state machine).
 */

#define RW007_PUMP_MAX_XFER        8

/* Self-continuation recheck gap when a pump run exits with INT still
 * low (an edge latching mid-run is lost at re-enable, Q-2).  The first
 * recheck keeps the response floor; while nothing progresses the gap
 * doubles up to the cap, so a module-busy phase cannot hold hpwork(224)
 * near-continuously and starve every lower-priority task.  Fresh INT
 * edges reset the gap (rw007_int_event).
 */

#define RW007_CONT_MIN_MS          20
#define RW007_CONT_MAX_MS          500

/* TX watchdog (design 4.7, PM scope ruling: detect + go down only, no
 * module reset): a staging buffer queued longer than this means the pump
 * cannot drain (module SPI-side hang) - flush the tx queue and drop the
 * carrier; restoring the link is the operator's action.
 */

#define RW007_TX_WATCHDOG_MS       5000

/* Pump re-check interval while a failed exchange leaves packets queued
 * (the watchdog needs pump runs to age out)
 */

#define RW007_WATCHDOG_POLL_MS     1000

/* SPI buffer sizing (RTT inc :130-131) */

#define RW007_SPI_MAX_DATA_LEN     1520
#define RW007_TX_POOL_SIZE         4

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

struct rw007_cmd_pkt_s
{
  uint32_t cmd;
  uint32_t len;
  uint8_t value[1];                /* value[vlen] follows the header */
};

/* rt_wlan_info (rt-thread-dev_wlan.h:416-433; enums are 4-byte ints on
 * the RT-Thread ARM target): security@0 band@4 datarate@8 channel@12
 * rssi@14 ssid{len,val[33]}@16 bssid[6]@50 hidden@56, tail pads to 4.
 * It is both the SCAN_REPORT value and the head of the JOIN value.
 */

struct rw007_wlan_info_s
{
  uint32_t security;
  uint32_t band;
  uint32_t datarate;
  int16_t channel;
  int16_t rssi;
  uint8_t ssid_len;
  uint8_t ssid_val[33];
  uint8_t bssid[6];
  uint8_t hidden;
  uint8_t info_pad[3];             /* rt_wlan_info tail pad (align 4) */
};

/* JOIN value = rw007_ap_info_value (RTT inc :164-168): rt_wlan_info +
 * passwd[RT_WLAN_PASSWORD_MAX_LENGTH=32] (inc :101) at offset 60; total
 * 92 bytes.  RT_WLAN_SSID_MAX_LENGTH = 32 (:93),
 * RT_802_11_BAND_2_4GHZ = 1 (:140).
 */

struct rw007_join_value_s
{
  struct rw007_wlan_info_s info;
  uint8_t passwd[32];
};

/* Packed 16-byte headers; LE target, layouts per RTT inc :91-122 with the
 * same offsets asserted in ZP h :211-220
 */

struct rw007_master_req_s
{
  uint8_t  res1;
  uint8_t  typeflag;               /* (type << 4) | flag */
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
  uint8_t  rxtxbuf;                /* (slave_tx_buf << 4) | slave_rx_buf */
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

/* app_data_type_t (RTT inc :143-152, ZP h :124-130) */

#define RW007_DATA_TYPE_STA_ETH    1
#define RW007_DATA_TYPE_AP_ETH     2
#define RW007_DATA_TYPE_PROMISC    3
#define RW007_DATA_TYPE_CMD        4
#define RW007_DATA_TYPE_RESP       5
#define RW007_DATA_TYPE_CB         6

/* Commands (RTT inc :244-249, RW00x_CMD from 0x00) */

#define RW007_CMD_INIT             0x00  /* RTT src :957-964 */
#define RW007_CMD_SET_MODE         0x01  /* RTT src :967-969 */
#define RW007_CMD_MAC_GET          0x02
#define RW007_CMD_GET_VSR          0x05  /* hardware-verified fw version */
#define RW007_CMD_SCAN             0x06  /* RTT wlan_scan src :972-975 */
#define RW007_CMD_JOIN             0x07  /* RTT inc :244-253; RTT wlan_join
                                          * src :976-988 */
#define RW007_CMD_DISCONNECT       0x09  /* RTT wlan_disconnect
                                          * src :1008-1011 */
#define RW007_CMD_GET_RSSI         0x0d  /* RTT wlan_get_rssi src :1037-1043 */
#define RW007_CMD_SET_PWR_SAVE     0x0e  /* RTT wlan_set_powersave
                                          * src :1036-1039 */
#define RW007_CMD_GET_PWR_SAVE     0x0f  /* RTT wlan_get_powersave
                                          * src :1041-1045 */

/* Security bits of the rt_wlan_security_t value (rt-thread-dev_wlan.h:
 * 36-52): WEP=0x0001 TKIP=0x0002 AES=0x0004 SHARED=0x8000 WAPI=0x20000
 * ENTERPRISE=0x80000 WPA=0x200000 WPA2=0x400000 WPA3=0x800000, OPEN=0.
 */

#define RW007_SEC_WEP              0x00000001
#define RW007_SEC_TKIP             0x00000002
#define RW007_SEC_AES              0x00000004
#define RW007_SEC_SHARED           0x00008000
#define RW007_SEC_WAPI             0x00020000
#define RW007_SEC_ENTERPRISE       0x00080000
#define RW007_SEC_WPA              0x00200000
#define RW007_SEC_WPA2             0x00400000
#define RW007_SEC_WPA3             0x00800000
#define RW007_SECURITY_OPEN        0x00000000
/* RW007_SECURITY_UNKNOWN = 0xffffffff (rt-thread-dev_wlan.h:133-134,
 * "Do not pass this to the join function")
 */

#define RW007_SECURITY_UNKNOWN     0xffffffff
#define RW007_SECURITY_WPA2_AES_PSK (RW007_SEC_WPA2 | RW007_SEC_AES)

/* Mode value for SET_MODE: RT_WLAN_STATION = 1, RT_WLAN_AP = 2
 * (reference/rw007/rt-thread-dev_wlan.h:23-30)
 */

#define RW007_MODE_STATION         1
#define RW007_MODE_AP              2

/* Scan cache: one rt_wlan_info per reported AP (design 2.2 scan(get)
 * row: host cache fed by DATA_TYPE_CB SCAN_REPORT events; RTT parses
 * them straight out of resp->value, src :687-697).
 */

#define RW007_SCAN_MAX_APS         20

/* Bounded association wait after a JOIN is accepted (CONNECT event;
 * RTT JOIN RESP only acks the command).  30 s: the R4-2/R4-3 runs saw
 * the first CONNECT land up to ~30 s after a boot-time join.
 */

#define RW007_ASSOC_WAIT_MS        30000
#define RW007_ASSOC_POLL_MS        250

/* Bounded wait for a CMD_SCAN to complete (SCAN_DONE; R4-4 evidence:
 * a full scan lands well inside ~2 s, wait 2x for churn windows)
 */

#define RW007_SCAN_WAIT_MS         6000

/* JOIN value wire layout pin (rt-thread-dev_wlan.h offsets above); a
 * mismatch breaks the build instead of the association.
 */

typedef char rw007_join_layout_check[(sizeof(struct rw007_join_value_s)
                                     == 92 &&
                                     offsetof(struct rw007_join_value_s,
                                              passwd) == 60 &&
                                     offsetof(struct rw007_wlan_info_s,
                                              rssi) == 14 &&
                                     offsetof(struct rw007_wlan_info_s,
                                              bssid) == 50) ? 1 : -1];

/* CB event codes riding in resp.cmd (rt-thread-dev_wlan.h:59-73,
 * rt_wlan_dev_event_t; dispatch RTT src :684-733)
 */

#define RW007_CB_CONNECT           1
#define RW007_CB_CONNECT_FAIL      2
#define RW007_CB_DISCONNECT        3
#define RW007_CB_SCAN_REPORT       9
#define RW007_CB_SCAN_DONE         10

/* Version value cap.  RTT's rw007_version_get uses char[16] (src :925-
 * 929), but this firmware's GET_VSR RESP reports len=24
 * ("RW007_2.1.0-c7747420", R4-2 hardware observation) - size for that.
 */

#define RW007_VERSION_MAX          32

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* TX staging buffer: one data-phase image, [8-byte data header][payload].
 * The pump clocks the whole buffer SRDY-gated; transmit() (ethernet) and
 * the cmd channel (command packets) share the pool like RTT's single
 * spi_tx mailbox (inc :277-281).
 */

struct rw007_txbuf_s
{
  uint8_t data[RW007_DATA_HDR_LEN + RW007_SPI_MAX_DATA_LEN];
  uint32_t stamp;                  /* Systime at push (TX watchdog age) */
  volatile bool busy;              /* Owned by the queue / pump */
};

/* Device state, one module (single instance in R4).  The netdev
 * lower-half is the FIRST field so casts from
 * FAR struct netdev_lowerhalf_s * work (design 1.4, AM:90-116).
 */

struct rw007_dev_s
{
  struct netdev_lowerhalf_s netdev;  /* Lower-half interface, first */
  FAR struct rw007_bus_s *bus;       /* Bus backend instance */
  struct work_s work;                /* HPWORK pump work */
  volatile bool pending;             /* INT event pending (ISR/pump) */
  volatile bool ready;               /* Boot done: INT events may schedule */
  volatile bool quiesce;             /* ifdown: pump stays off, INT irq off */
  uint32_t cont_ms;                  /* Next self-continuation recheck gap
                                      * (irq/worker; aligned 32-bit store) */
  bool bifup;                        /* Interface is up */
  volatile bool assoc;               /* Module CONNECT event seen */
  uint16_t seq;                      /* Wire sequence number */

  /* STA config store fed by the wapi handlers and consumed by the JOIN
   * (design 2.2 passwd/essid rows: cached host-side, sent at JOIN time)
   */

  uint8_t ssid_len;
  uint8_t ssid[33];                  /* rt_wlan_ssid_t val capacity */
  uint8_t passwd_len;
  uint8_t passwd[33];                /* 32 + NUL */
  int16_t channel;                   /* SIOCSIWFREQ, 0 = module default */

  /* Scan cache (producer rw007_cb_dispatch, consumer scan(get)); the
   * flags ride behind the spinlock, the array is stable between
   * SCAN_DONE and the next scan(set)
   */

  spinlock_t scan_lock;
  struct rw007_wlan_info_s scan[RW007_SCAN_MAX_APS];
  uint8_t scan_count;
  volatile bool scanning;            /* scan(set) sent, results pending */
  volatile bool scan_done;           /* SCAN_DONE CB seen */

  /* TX staging pool + FIFO of queued pool indices (design 4.4; guard:
   * spinlock, producers transmit()/rw007_cmd, consumer pump, design 4.3)
   */

  spinlock_t tx_lock;
  struct rw007_txbuf_s tx[RW007_TX_POOL_SIZE];
  uint8_t tx_ring[RW007_TX_POOL_SIZE];
  volatile uint8_t tx_head;          /* Next queued index */
  volatile uint8_t tx_tail;          /* Next free index */
  volatile uint8_t tx_count;
  FAR struct rw007_txbuf_s *tx_inflight; /* Buffer owned by a live xfer */

  /* RX staging queue (design 4.5; producer pump, consumer upper thread
   * via receive, AM:251-254 shape)
   */

  spinlock_t rx_lock;
  struct iob_queue_s rxq;

  /* Cmd channel: one outstanding command, mutex + sem (design 4.3/4.6;
   * RTT per-cmd slots inc :303-305 + event src :714-733 simplified to a
   * single serialized slot - wapi ops are sequential)
   */

  mutex_t cmdlock;
  sem_t respsem;
  volatile bool cmd_waiting;         /* Pump stashes only while set */
  uint8_t cmd_expect;                /* Command the RESP must answer */
  volatile int32_t cmd_result;       /* Module-side result */
  volatile uint32_t cmd_vlen;        /* RESP value length */
  uint8_t cmd_value[RW007_SPI_MAX_DATA_LEN];

  /* Exchange staging: header phases + RX data-phase window (TX data
   * phases are clocked straight out of the tx pool buffers)
   */

  uint8_t hdr_tx[16];
  uint8_t hdr_rx[16];
  uint8_t data_rx[RW007_DATA_HDR_LEN + RW007_SPI_MAX_DATA_LEN];
  volatile uint8_t rxtxbuf;          /* Stage-2 (slave_tx<<4)|slave_rx */
  volatile bool tx_clocked;          /* Last xfer clocked the pushed M2S */

#ifdef CONFIG_RW007_DEBUG
  uint32_t xfers;                    /* Exchange transactions started */
  uint32_t retries;                  /* Header-failure retries */
  uint32_t stage1_err;               /* Whole xfers failed at stage 1 */
  uint32_t stage2_err;               /* Whole xfers failed at stage 2 */
  uint32_t cmd_timeouts;             /* Consecutive cmd RESP timeouts */
  uint32_t tx_watchdogs;             /* TX watchdog firings */
  uint32_t events;                   /* INT irq events */
  uint32_t rx_frames;                /* STA_ETH frames staged */
  uint32_t rx_drops;                 /* Frames dropped (alloc/queue/ifdown) */
  bool fault_inject;                 /* Bench fault injection armed */
#endif
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* rw007_core.c: schedule the pump (tx enqueue / cmd submit paths), the
 * serialized command channel (design 4.6), the TX staging pool helpers
 * (design 4.4, shared with transmit) and the DEBUG counter dump.
 */

void rw007_schedule(FAR struct rw007_dev_s *dev);
int rw007_cmd(FAR struct rw007_dev_s *dev, uint8_t cmd,
              FAR const uint8_t *val, uint8_t vlen,
              FAR uint8_t *out, size_t outcap);
FAR struct rw007_txbuf_s *rw007_tx_alloc(FAR struct rw007_dev_s *dev);
void rw007_tx_free(FAR struct rw007_dev_s *dev,
                   FAR struct rw007_txbuf_s *buf);
void rw007_tx_push(FAR struct rw007_dev_s *dev,
                   FAR struct rw007_txbuf_s *buf);
void rw007_tx_flush(FAR struct rw007_dev_s *dev);
#ifdef CONFIG_RW007_DEBUG
void rw007_stats_dump(FAR struct rw007_dev_s *dev);
#endif

/* rw007_netdev.c: the netdev boundary (compiled under RW007; no-op
 * bodies without CONFIG_NET so the bus+boot-path capability of R4-1
 * survives in NET-less configs).  rx routes a pump data phase (ethernet
 * frames into the rxq, CB carrier events); txdone closes a drained TX
 * packet; init creates + registers the lower half (design 1.4).
 */

void rw007_netdev_rx(FAR struct rw007_dev_s *dev, uint32_t dtype,
                     FAR const uint8_t *payload, uint32_t len);
void rw007_netdev_txdone(FAR struct rw007_dev_s *dev);
void rw007_netdev_tx_watchdog(FAR struct rw007_dev_s *priv);
int rw007_netdev_init(FAR struct rw007_dev_s *priv);

#endif /* __DRIVERS_WIRELESS_RW007_RW007_H */
