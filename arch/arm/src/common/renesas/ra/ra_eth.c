/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_eth.c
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

/* ETHERC + EDMAC Ethernet MAC driver, shared by the RA families.  The
 * EDMAC fetches descriptor rings itself (TDLAR/RDLAR); no external DMAC or
 * DTC is involved and the single EDMACn_EINT event coalesces every status
 * factor into one pinned IELSR slot.  Everything that differs per family
 * (channel count, ETHERC/EDMAC bases, module-stop bits, ICU event codes,
 * FIFO depth, MDC pacing) is data in one g_ra_eth_family table, assembled
 * below from the family hardware headers.
 *
 * Register sequences follow the Renesas FSP r_ether.c / r_ether_phy.c
 * drivers (the de-facto HAL; file:line citations point at the hmi-board
 * SDK copy).  Netdev integration follows the stm32_eth_v2.c shape:
 * netdev_lowerhalf + phylib, with the MDIO bus registered through
 * mdio_register() so the phylib drivers (RTL8201F in-tree) drive it.
 *
 * Link handling is cable-free friendly: ifup never waits for a link.  A
 * link-watch poll consumes the phylib state and applies ECMR (duplex,
 * bitrate, TE/RE) and the carrier flag; with no partner the interface
 * stays up with carrier off.

 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <syslog.h>

#include <nuttx/debug.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>
#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/sched.h>
#include <nuttx/wdog.h>
#include <nuttx/wqueue.h>
#include <net/if.h>
#include <nuttx/net/mii.h>
#include <nuttx/net/mdio.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <arch/board/board.h>

#ifdef CONFIG_NET_PHYLIB
#  include <nuttx/net/phy.h>
#endif

#ifdef CONFIG_NET_PHY_REALTEK_RTL8201F
#  include <nuttx/net/realtek_phy.h>
#endif

#include "arm_internal.h"
#include "chip.h"
#include "ra_gpio.h"
#include "ra_icu.h"
#include "ra_eth.h"
#include "hardware/ra_icu.h"
#include "hardware/ra_mstp.h"
#include "hardware/ra_pinmap.h"

#ifdef CONFIG_RA6M3_FAMILY
#  include "hardware/ra6m3_ether.h"
#endif

#ifdef CONFIG_RA_ETHER0

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Work queue for the interrupt bottom half and the link poll */

#define ETHWORK LPWORK

/* Ring geometry.  One descriptor per frame; the buffers fit the max frame
 * RFLR (1518) plus margin.  The reference SDK ships 1+1 descriptors as the
 * floor; 8+8 keeps the Rx path alive under bursts.  Storage is one
 * dedicated NOBITS section (no D-cache on this part, so placement is a
 * matter of map clarity, not coherency).
 */

#define RA_ETH_NRXDESC           8
#define RA_ETH_NTXDESC           8
#define RA_ETH_NDESC             (RA_ETH_NRXDESC + RA_ETH_NTXDESC)
#define RA_ETH_BUFSIZE           1536

/* MAC frame bounds (FSP r_ether.c:48-49).  Frames below the minimum are
 * zero-padded (RPADIR stays disabled; the padding is a MAC duty).
 */

#define RA_ETH_MINFRAME          60
#define RA_ETH_MAXFRAME          1514

/* TX watchdog (generous; the loopback probes never reach it) */

#define RA_ETH_TXTIMEOUT         (10 * CLK_TCK)

/* Reset GPIO timings (generous desk values; comfortably above the
 * RTL8201F RESET_N minimums).  The first MDIO access follows the settle.
 */

#ifdef CONFIG_RA_ETHER_PHY_RESET
#  ifndef GPIO_ETH_PHY_RESET
#    error "CONFIG_RA_ETHER_PHY_RESET requires GPIO_ETH_PHY_RESET"
#  endif
#  define RA_ETH_RESET_ASSERT_MS   10
#  define RA_ETH_RESET_SETTLE_MS   100
#endif

#ifdef CONFIG_RA6M3_FAMILY
#  define RA_ETH_MDC_WAIT        RA6M3_ETHER_MDC_WAIT
#  define RA_ETH_RFLR            RA6M3_ETHER_RFLR
#  define RA_ETH_IPGR            RA6M3_ETHER_IPGR
#  define RA_ETH_FDR             RA6M3_ETHER_FDR
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* EDMAC descriptor, 16-byte stride (EDMR.DL reset value 00b).  Layout per
 * RA6M3 UMH 31.3.1 and FSP r_ether_api.h:110-127: status = RD0/TD0,
 * size/buffer_size = RD1/TD1 halfwords (Rx frame-length write-back lives
 * in `size`, the Rx buffer length and Tx valid data length in
 * `buffer_size`), buffer = RD2/TD2, next = software ring pointer (word 3,
 * unused by the DMA at a 16-byte stride).
 */

struct ra_eth_desc_s
{
  volatile uint32_t   status;        /* RD0/TD0 */
  volatile uint16_t   size;          /* Rx frame length write-back */
  volatile uint16_t   buffer_size;   /* Rx buffer len / Tx data len */
  uint32_t            buffer;        /* RD2/TD2 buffer address */
  uint32_t            next;          /* Next descriptor (software ring) */
};

/* MDIO lower half (container_of base) */

struct ra_eth_mdio_s
{
  struct mdio_lowerhalf_s base;      /* Must be first */
};

/* This structure encapsulates all state for one ETHERC/EDMAC channel */

struct ra_eth_dev_s
{
  /* This holds the information visible to the NuttX network */

  struct netdev_lowerhalf_s dev;     /* Netdev lower half, must be first */

  struct mdio_lowerhalf_s   mdio;    /* MDIO lower half */
  struct mdio_bus_s        *bus;     /* Registered MDIO bus handle */
  uint32_t                  etherc;  /* ETHERCn base address */
  uint32_t                  edmac;   /* EDMACn base address */
  uint32_t                  mstp;    /* Module stop bit */
  uint32_t                  event;   /* ICU event code (EDMACn_EINT) */
  uint8_t                   channel; /* ETHER channel number */
  uint8_t                   irq;     /* Pinned IELSR slot (EDMACn_EINT) */
  volatile bool             ifup;    /* true: interface is up */

  mutex_t                   lock;      /* Protects the descriptor rings */
  struct work_s             irqwork;   /* Interrupt bottom half */
  struct work_s             txwork;    /* TX timeout recovery */
  struct work_s             linkwork;  /* Link watch poll */
  struct wdog_s             txtimeout; /* TX watchdog */

  /* Ring cursors.  rxhead is the next descriptor to service, txhead the
   * next free TX slot and txtail the oldest descriptor still owned by
   * the DMA.
 */

  struct ra_eth_desc_s     *rxhead;
  struct ra_eth_desc_s     *txhead;
  struct ra_eth_desc_s     *txtail;
  unsigned int              txinflight;

#ifdef CONFIG_NET_PHYLIB
  struct phy_device_s      *phydev;  /* PHYLIB device (link + autoneg) */
#endif

  bool                      linkon;  /* Carrier/ECMR state applied */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  ra_eth_mdio_read(struct mdio_lowerhalf_s *dev, uint8_t phyaddr,
                             uint8_t regaddr, uint16_t *value);
static int  ra_eth_mdio_write(struct mdio_lowerhalf_s *dev, uint8_t phyaddr,
                              uint8_t regaddr, uint16_t value);
#ifdef CONFIG_RA_ETHER_PHY_RESET
static int  ra_eth_mdio_reset(struct mdio_lowerhalf_s *dev, uint8_t phyaddr,
                              int value);
#endif

static int  ra_eth_ifup(struct netdev_lowerhalf_s *dev);
static int  ra_eth_ifdown(struct netdev_lowerhalf_s *dev);
static int  ra_eth_transmit(struct netdev_lowerhalf_s *dev, netpkt_t *pkt);
static netpkt_t *ra_eth_receive(struct netdev_lowerhalf_s *dev);
#ifdef CONFIG_NET_MCASTGROUP
static int  ra_eth_addmac(struct netdev_lowerhalf_s *dev,
                          const uint8_t *mac);
static int  ra_eth_rmmac(struct netdev_lowerhalf_s *dev,
                         const uint8_t *mac);
#endif
#ifdef CONFIG_NETDEV_PHY_IOCTL
static int  ra_eth_ioctl(struct netdev_lowerhalf_s *dev, int cmd,
                         unsigned long arg);
#endif
#ifdef CONFIG_NET_NETPOLL
static void ra_eth_txpoll(struct netdev_lowerhalf_s *dev);
#endif

static void ra_eth_interrupt_work(void *arg);
static int  ra_eth_interrupt(int irq, void *context, void *arg);
static void ra_eth_linkwatch_work(void *arg);
static void ra_eth_txtimeout_expiry(wdparm_t arg);
static void ra_eth_txtimeout_work(void *arg);

static int  ra_eth_macenable(struct ra_eth_dev_s *priv);
static void ra_eth_macdisable(struct ra_eth_dev_s *priv);
static void ra_eth_macaddress(struct ra_eth_dev_s *priv);
static int  ra_eth_txreap(struct ra_eth_dev_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct netdev_ops_s g_ra_eth_ops =
{
  .ifup     = ra_eth_ifup,
  .ifdown   = ra_eth_ifdown,
  .transmit = ra_eth_transmit,
  .receive  = ra_eth_receive,
#ifdef CONFIG_NET_MCASTGROUP
  .addmac   = ra_eth_addmac,
  .rmmac    = ra_eth_rmmac,
#endif
#ifdef CONFIG_NETDEV_PHY_IOCTL
  .ioctl    = ra_eth_ioctl,
#endif
#ifdef CONFIG_NET_NETPOLL
  .txpoll   = ra_eth_txpoll,
#endif
};

static const struct mdio_ops_s g_ra_eth_mdio_ops =
{
  .read  = ra_eth_mdio_read,
  .write = ra_eth_mdio_write,
#ifdef CONFIG_RA_ETHER_PHY_RESET
  .reset = ra_eth_mdio_reset,
#else
  /* GT911 lesson: no reset-line control unless the board config claims
   * it; a bare bus leaves the PHY reset state to the schematic.
 */

  .reset = NULL,
#endif
};

#ifdef CONFIG_RA6M3_FAMILY

/* RA6M3 family table: one ETHER channel, ETHERC0 @ 0x40064100 + EDMAC0 @
 * 0x40064000 behind MSTPCRB bit 15, one status event (0x163) on the
 * pinned slot.  Register definitions in hardware/ra6m3_ether.h.
 */

static const uint32_t g_ra6m3_etherc_bases[RA6M3_ETHER_NCHANNELS] =
{
  R_ETHERC0_BASE
};

static const uint32_t g_ra6m3_edmac_bases[RA6M3_ETHER_NCHANNELS] =
{
  R_ETHERC_EDMAC_BASE
};

static const uint32_t g_ra6m3_mstp_masks[RA6M3_ETHER_NCHANNELS] =
{
  R_MSTP_MSTPCRB_MSTPB15
};

static const uint32_t g_ra6m3_events[RA6M3_ETHER_NCHANNELS] =
{
  EVENT_EDMAC0_EINT
};

static const struct ra_eth_family_s
{
  uint8_t         nchannels;         /* ETHER channels on the part */
  const uint32_t *etherc_bases;      /* ETHERCn base addresses */
  const uint32_t *edmac_bases;       /* EDMACn base addresses */
  const uint32_t *mstp_masks;        /* Module stop bits (MSTPCRB) */
  const uint32_t *events;            /* ICU event codes (EDMACn_EINT) */
  uint8_t         mdc_wait;          /* PIR bit-bang pacing loops */
  uint16_t        rflr;              /* Max frame incl CRC (RFLR) */
  uint16_t        ipgr;              /* Interpacket gap (IPGR) */
  uint32_t        fdr;               /* FIFO depths (FDR) */
} g_ra_eth_family =
{
  .nchannels    = RA6M3_ETHER_NCHANNELS,
  .etherc_bases = g_ra6m3_etherc_bases,
  .edmac_bases  = g_ra6m3_edmac_bases,
  .mstp_masks   = g_ra6m3_mstp_masks,
  .events       = g_ra6m3_events,
  .mdc_wait     = RA_ETH_MDC_WAIT,
  .rflr         = RA_ETH_RFLR,
  .ipgr         = RA_ETH_IPGR,
  .fdr          = RA_ETH_FDR
};

#endif /* CONFIG_RA6M3_FAMILY */

/* Descriptors (16-byte aligned) and frame buffers (32-byte aligned), in a
 * dedicated NOBITS section.  The section name must start with .bss: that
 * is the GCC rule for emitting a named zero-initialized section as
 * SHT_NOBITS instead of loading it into the image.
 */

static struct ra_eth_desc_s g_ra_eth_desc[RA_ETH_NDESC]
  __attribute__((section(".bss.ra_eth"), aligned(16)));

static uint8_t g_ra_eth_buf[RA_ETH_NDESC][RA_ETH_BUFSIZE]
  __attribute__((section(".bss.ra_eth"), aligned(32)));

/* One state struct per channel; only channel 0 exists on RA6M3 */

static struct ra_eth_dev_s g_ra_eth0_dev;

/* Board MAC address (board.h) */

static const uint8_t g_ra_eth_mac[6] = BOARD_ETHER_MAC_ADDR;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_eth_mdio_bit
 *
 * Description:
 *   Output one MDC period driving MDIO at the given pattern level; each
 *   quarter-period is mdc_wait writes of a PIR pattern (the FSP
 *   ether_phy_* pacing, r_ether_phy.c:660-800).
 *
 ****************************************************************************/

static void ra_eth_mdio_bit(uint32_t etherc, uint8_t wait, uint32_t pir)
{
  int i;

  for (i = wait; i > 0; i--)
    {
      putreg32(pir, etherc + RA_ETHERC_PIR_OFFSET);
    }
}

/****************************************************************************
 * Name: ra_eth_mdio_write1 / ra_eth_mdio_write0 / ra_eth_mdio_zto0
 *
 * Description:
 *   PIR primitives ported from FSP ether_phy_mii_write1/_write0 and
 *   ether_phy_trans_zto0 (r_ether_phy.c:718-800; PIR masks :106-112).
 *   MDC idles low.
 *
 ****************************************************************************/

static void ra_eth_mdio_write1(uint32_t etherc, uint8_t wait)
{
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MDO | RA_ETHERC_PIR_MMD);
  ra_eth_mdio_bit(etherc, wait,
                  RA_ETHERC_PIR_MDO | RA_ETHERC_PIR_MMD |
                  RA_ETHERC_PIR_MDC);
  ra_eth_mdio_bit(etherc, wait,
                  RA_ETHERC_PIR_MDO | RA_ETHERC_PIR_MMD |
                  RA_ETHERC_PIR_MDC);
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MDO | RA_ETHERC_PIR_MMD);
}

static void ra_eth_mdio_write0(uint32_t etherc, uint8_t wait)
{
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MMD);
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MMD | RA_ETHERC_PIR_MDC);
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MMD | RA_ETHERC_PIR_MDC);
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MMD);
}

static void ra_eth_mdio_zto0(uint32_t etherc, uint8_t wait)
{
  ra_eth_mdio_bit(etherc, wait, 0);
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MDC);
  ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MDC);
  ra_eth_mdio_bit(etherc, wait, 0);
}

/****************************************************************************
 * Name: ra_eth_mdio_preamble / ra_eth_mdio_regset
 *
 * Description:
 *   Clause-22 frame framing (IEEE 802.3-2008 table 22-12, ported from FSP
 *   ether_phy_preamble / ether_phy_reg_set, r_ether_phy.c:492-566): 32
 *   preamble 1-bits, then ST=01, OP, PHYAD[4:0] and REGAD[4:0] MSB first.
 *
 ****************************************************************************/

static void ra_eth_mdio_preamble(uint32_t etherc, uint8_t wait)
{
  int i;

  for (i = 32; i > 0; i--)
    {
      ra_eth_mdio_write1(etherc, wait);
    }
}

static void ra_eth_mdio_regset(uint32_t etherc, uint8_t wait,
                               uint8_t phyaddr, uint8_t regaddr,
                               int read_op)
{
  uint32_t data = (1 << 14);             /* ST code 01 */
  int i;

  data |= (read_op ? 2u : 1u) << 12;     /* OP: 10 read / 01 write */
  data |= (uint32_t)phyaddr << 7;        /* PHYAD[4:0] */
  data |= (uint32_t)regaddr << 2;        /* REGAD[4:0] */

  for (i = 14; i > 0; i--)
    {
      if ((data & 0x8000) == 0)
        {
          ra_eth_mdio_write0(etherc, wait);
        }
      else
        {
          ra_eth_mdio_write1(etherc, wait);
        }

      data <<= 1;
    }
}

/****************************************************************************
 * Name: ra_eth_mdio_read / ra_eth_mdio_write
 *
 * Description:
 *   MDIO lower-half clause-22 ops, the full FSP dance: preamble, frame,
 *   turnaround, 16 data bits (read samples MDI while MDC is high).  The
 *   bit-bang has no completion flag, so reads return the sampled MDI
 *   (all-ones when no PHY drives the line; phy_device_create() rejects
 *   such IDs).
 *
 ****************************************************************************/

static int ra_eth_mdio_read(struct mdio_lowerhalf_s *dev, uint8_t phyaddr,
                            uint8_t regaddr, uint16_t *value)
{
  struct ra_eth_dev_s *priv = container_of(dev, struct ra_eth_dev_s, mdio);
  uint32_t etherc = priv->etherc;
  uint8_t wait = g_ra_eth_family.mdc_wait;
  uint32_t data = 0;
  int i;

  ra_eth_mdio_preamble(etherc, wait);
  ra_eth_mdio_regset(etherc, wait, phyaddr, regaddr, true);

  /* Turnaround: MDIO released (Z) then driven low by the PHY */

  ra_eth_mdio_zto0(etherc, wait);

  /* Data bits: one MDC clock per bit, MDIO released (PIR without MMD),
   * the bit sampled while MDC is high (FSP ether_phy_reg_read,
   * r_ether_phy.c:584-615: low, rising, sample, hold-high, falling).
   */

  for (i = 16; i > 0; i--)
    {
      ra_eth_mdio_bit(etherc, wait, 0);
      ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MDC);

      data <<= 1;
      if ((getreg32(etherc + RA_ETHERC_PIR_OFFSET) & RA_ETHERC_PIR_MDI) != 0)
        {
          data |= 1;
        }

      ra_eth_mdio_bit(etherc, wait, RA_ETHERC_PIR_MDC);
      ra_eth_mdio_bit(etherc, wait, 0);
    }

  ra_eth_mdio_zto0(etherc, wait);

  *value = (uint16_t)data;
  return OK;
}

static int ra_eth_mdio_write(struct mdio_lowerhalf_s *dev, uint8_t phyaddr,
                             uint8_t regaddr, uint16_t value)
{
  struct ra_eth_dev_s *priv = container_of(dev, struct ra_eth_dev_s, mdio);
  uint32_t etherc = priv->etherc;
  uint8_t wait = g_ra_eth_family.mdc_wait;
  uint32_t data = value;
  int i;

  ra_eth_mdio_preamble(etherc, wait);
  ra_eth_mdio_regset(etherc, wait, phyaddr, regaddr, false);

  /* Turnaround: 1 then 0 */

  ra_eth_mdio_write1(etherc, wait);
  ra_eth_mdio_write0(etherc, wait);

  for (i = 16; i > 0; i--)
    {
      if ((data & 0x8000) == 0)
        {
          ra_eth_mdio_write0(etherc, wait);
        }
      else
        {
          ra_eth_mdio_write1(etherc, wait);
        }

      data <<= 1;
    }

  ra_eth_mdio_zto0(etherc, wait);
  return OK;
}

/****************************************************************************
 * Name: ra_eth_mdio_reset
 *
 * Description:
 *   MDIO lower-half reset op (CONFIG_RA_ETHER_PHY_RESET): control the
 *   board PHY reset GPIO.  value != 0 asserts (drive the reset level);
 *   value == 0 performs the full assert + release + settle dance.  Called
 *   by the phylib lifecycle (phy_connect deasserts, phy_disconnect
 *   asserts) and once directly at initialize, before the first MDIO
 *   access.
 *
 ****************************************************************************/

#ifdef CONFIG_RA_ETHER_PHY_RESET
static int ra_eth_mdio_reset(struct mdio_lowerhalf_s *dev, uint8_t phyaddr,
                             int value)
{
  DEBUGASSERT(phyaddr == CONFIG_RA_ETHER_PHYADDR);
  DEBUGASSERT(dev != NULL);

  /* Assert: configure the pad as output driving the reset level */

  ra_configgpio(GPIO_ETH_PHY_RESET);

  if (value == 0)
    {
      /* Release: drive the inactive level, wait out the PHY boot */

      nxsched_msleep(RA_ETH_RESET_ASSERT_MS);
      ra_gpiowrite(GPIO_ETH_PHY_RESET, true);
      nxsched_msleep(RA_ETH_RESET_SETTLE_MS);
    }

  ninfo("PHY reset %s\n", value == 0 ? "released" : "asserted");
  return OK;
}
#endif

/****************************************************************************
 * Name: ra_eth_macenable
 *
 * Description:
 *   Apply the PHY-negotiated link state to ECMR and enable the receiver
 *   and transmitter (FSP ether_do_link order: ECMR, then EDRRR.RR re-arm).
 *   Runs from the link watch only (under priv->lock).
 *
 ****************************************************************************/

static int ra_eth_macenable(struct ra_eth_dev_s *priv)
{
#ifdef CONFIG_NET_PHYLIB
  struct phy_device_s *phydev = priv->phydev;
  uint32_t ecmr;
  bool fduplex = false;
  bool mbps100 = false;

  nxmutex_lock(&phydev->lock);
  if (phydev->link)
    {
      fduplex = phydev->duplex == DUPLEX_FULL;
      mbps100 = phydev->speed == 100;
    }

  nxmutex_unlock(&phydev->lock);

  if (!phydev->link)
    {
      ra_eth_macdisable(priv);
      return -ENOTCONN;
    }

  ecmr  = getreg32(priv->etherc + RA_ETHERC_ECMR_OFFSET);
  ecmr &= ~(RA_ETHERC_ECMR_DM | RA_ETHERC_ECMR_RTM |
            RA_ETHERC_ECMR_ILB | RA_ETHERC_ECMR_PRM |
            RA_ETHERC_ECMR_TE | RA_ETHERC_ECMR_RE);
  ecmr |= RA_ETHERC_ECMR_TE | RA_ETHERC_ECMR_RE;
  if (fduplex)
    {
      ecmr |= RA_ETHERC_ECMR_DM;
    }

  if (mbps100)
    {
      ecmr |= RA_ETHERC_ECMR_RTM;
    }

  putreg32(ecmr, priv->etherc + RA_ETHERC_ECMR_OFFSET);

  /* Re-arm the RX fetch at every link-up (FSP ether_do_link writes
   * EDRRR.RR right after ECMR.RE, r_ether.c:1719-1723; harmless when
   * RMCR.RNR already latched it).
   */

  putreg32(RA_EDMAC_EDRRR_RR, priv->edmac + RA_EDMAC_EDRRR_OFFSET);
  return OK;
#else
  return -ENODEV;
#endif
}

/****************************************************************************
 * Name: ra_eth_macdisable
 *
 * Description:
 *   Stop the receiver and transmitter (ECMR.TE/RE).  Safe from any state.
 *
 ****************************************************************************/

static void ra_eth_macdisable(struct ra_eth_dev_s *priv)
{
  uint32_t ecmr;

  ecmr  = getreg32(priv->etherc + RA_ETHERC_ECMR_OFFSET);
  ecmr &= ~(RA_ETHERC_ECMR_TE | RA_ETHERC_ECMR_RE);
  putreg32(ecmr, priv->etherc + RA_ETHERC_ECMR_OFFSET);
}

/****************************************************************************
 * Name: ra_eth_macaddress
 *
 * Description:
 *   Program the board MAC address into MAHR/MALR (FSP ether_set_mac_
 *   address, r_ether.c).
 *
 ****************************************************************************/

static void ra_eth_macaddress(struct ra_eth_dev_s *priv)
{
  putreg32(((uint32_t)g_ra_eth_mac[0] << 24) |
           ((uint32_t)g_ra_eth_mac[1] << 16) |
           ((uint32_t)g_ra_eth_mac[2] <<  8) |
            (uint32_t)g_ra_eth_mac[3],
           priv->etherc + RA_ETHERC_MAHR_OFFSET);

  putreg32(((uint32_t)g_ra_eth_mac[4] << 8) |
            (uint32_t)g_ra_eth_mac[5],
           priv->etherc + RA_ETHERC_MALR_OFFSET);
}

/****************************************************************************
 * Name: ra_eth_txreap
 *
 * Description:
 *   Release TX descriptors the EDMAC has finished (TACT cleared), oldest
 *   first.  Returns the number released.  Call with priv->lock held.
 *
 ****************************************************************************/

static int ra_eth_txreap(struct ra_eth_dev_s *priv)
{
  struct ra_eth_desc_s *desc = priv->txtail;
  int released = 0;

  while (priv->txinflight > 0 && (desc->status & RA_EDMAC_TD0_TACT) == 0)
    {
      if ((desc->status & RA_EDMAC_TD0_TFE) != 0)
        {
          nwarn("WARNING: TX descriptor error, TD0=%08" PRIx32 "\n",
                desc->status);
          NETDEV_TXERRORS(&priv->dev.netdev);
        }

      desc = (struct ra_eth_desc_s *)(uintptr_t)desc->next;
      priv->txinflight--;
      released++;
    }

  priv->txtail = desc;
  return released;
}

/****************************************************************************
 * Name: ra_eth_rxrelease
 *
 * Description:
 *   Hand one consumed RX descriptor back to the EDMAC (clear the RFP/RFE/
 *   RFS factors, re-set RACT) and restart the fetch if the EDMAC had run
 *   out (FSP R_ETHER_BufferRelease, r_ether.c:440-486).  Call with
 *   priv->lock held.
 *
 ****************************************************************************/

static void ra_eth_rxrelease(struct ra_eth_dev_s *priv,
                             struct ra_eth_desc_s *desc)
{
  desc->status &= ~RA_EDMAC_RD0_CONSUMED;
  desc->status |= RA_EDMAC_RD0_RACT;
  desc->size    = 0;

  priv->rxhead = (struct ra_eth_desc_s *)(uintptr_t)desc->next;

  if ((getreg32(priv->edmac + RA_EDMAC_EDRRR_OFFSET) &
       RA_EDMAC_EDRRR_RR) == 0)
    {
      /* Restart if stopped */

      putreg32(RA_EDMAC_EDRRR_RR, priv->edmac + RA_EDMAC_EDRRR_OFFSET);
    }
}

/****************************************************************************
 * Name: ra_eth_ifup
 *
 * Description:
 *   NuttX Callback: bring the interface up.  Resets the MAC, rebuilds the
 *   descriptor rings, enables the status interrupt and the EDMAC fetch.
 *   Never waits for a link: the carrier and the ECMR TE/RE bits are set
 *   by the link watch when the PHY reports a partner.
 *
 ****************************************************************************/

static int ra_eth_ifup(struct netdev_lowerhalf_s *dev)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)dev;
  uint32_t regval;
  int i;
  int to;

  nxmutex_lock(&priv->lock);
  if (priv->ifup)
    {
      nxmutex_unlock(&priv->lock);
      return OK;
    }

  /* Software reset of ETHERC+EDMAC; SWR self-clears when done (FSP
   * ether_reset_mac, r_ether.c:1212-1228)
 */

  regval = getreg32(priv->edmac + RA_EDMAC_EDMR_OFFSET);
  putreg32(regval | RA_EDMAC_EDMR_SWR, priv->edmac + RA_EDMAC_EDMR_OFFSET);

  for (to = 10000; to > 0; to--)
    {
      if ((getreg32(priv->edmac + RA_EDMAC_EDMR_OFFSET) &
           RA_EDMAC_EDMR_SWR) == 0)
        {
          break;
        }
    }

  if (to == 0)
    {
      nxmutex_unlock(&priv->lock);
      nerr("ERROR: EDMAC software reset timeout\n");
      return -ETIMEDOUT;
    }

  /* Build the descriptor rings (FSP ether_init_descriptors,
   * r_ether.c:1231-1300): RX pre-buffered with RACT, ring closed with
   * RDLE; TX idle with buffer_size >= 1 (UMH TD1.TBL).
 */

  for (i = 0; i < RA_ETH_NRXDESC; i++)
    {
      struct ra_eth_desc_s *desc = &g_ra_eth_desc[i];

      desc->status      = RA_EDMAC_RD0_RACT;
      desc->size        = 0;
      desc->buffer_size = RA_ETH_BUFSIZE;
      desc->buffer      = (uint32_t)(uintptr_t)g_ra_eth_buf[i];
      desc->next        = (uint32_t)(uintptr_t)&g_ra_eth_desc[(i + 1) %
                                                          RA_ETH_NRXDESC];
      if (i == RA_ETH_NRXDESC - 1)
        {
          desc->status |= RA_EDMAC_RD0_RDLE;
          desc->next    = (uint32_t)(uintptr_t)&g_ra_eth_desc[0];
        }
    }

  for (i = 0; i < RA_ETH_NTXDESC; i++)
    {
      struct ra_eth_desc_s *desc = &g_ra_eth_desc[RA_ETH_NRXDESC + i];

      desc->status      = 0;
      desc->size        = 0;
      desc->buffer_size = 1;
      desc->buffer      = (uint32_t)(uintptr_t)
        g_ra_eth_buf[RA_ETH_NRXDESC + i];
      desc->next        = (uint32_t)(uintptr_t)
        &g_ra_eth_desc[RA_ETH_NRXDESC + ((i + 1) % RA_ETH_NTXDESC)];
      if (i == RA_ETH_NTXDESC - 1)
        {
          desc->status |= RA_EDMAC_TD0_TDLE;
          desc->next    = (uint32_t)(uintptr_t)
            &g_ra_eth_desc[RA_ETH_NRXDESC];
        }
    }

  priv->rxhead     = &g_ra_eth_desc[0];
  priv->txhead     = &g_ra_eth_desc[RA_ETH_NRXDESC];
  priv->txtail     = &g_ra_eth_desc[RA_ETH_NRXDESC];
  priv->txinflight = 0;

  /* ETHERC status clear (write 1 to the read factors), then the EDMAC
   * status (FSP R_ETHER_Open, r_ether.c:1400-1418)
 */

  putreg32(RA_ETHERC_ECSR_ALL, priv->etherc + RA_ETHERC_ECSR_OFFSET);
  putreg32(RA_EDMAC_EESR_ALL, priv->edmac + RA_EDMAC_EESR_OFFSET);

  /* ether_config_ethernet (r_ether.c:1387-1470): frame limits, descriptor
   * list bases, little-endian descriptors/data, multicast flag copy,
   * store-and-forward Tx FIFO, part FIFO depths, continuous reception.
 */

  putreg32(g_ra_eth_family.rflr, priv->etherc + RA_ETHERC_RFLR_OFFSET);
  putreg32(g_ra_eth_family.ipgr, priv->etherc + RA_ETHERC_IPGR_OFFSET);
  putreg32(0, priv->etherc + RA_ETHERC_BCFRR_OFFSET);
  regval  = getreg32(priv->edmac + RA_EDMAC_EDMR_OFFSET);
  putreg32(regval | RA_EDMAC_EDMR_DE, priv->edmac + RA_EDMAC_EDMR_OFFSET);
  putreg32((uint32_t)(uintptr_t)priv->txhead,
           priv->edmac + RA_EDMAC_TDLAR_OFFSET);
  putreg32((uint32_t)(uintptr_t)priv->rxhead,
           priv->edmac + RA_EDMAC_RDLAR_OFFSET);
  putreg32(RA_EDMAC_TRSCER_RMAFCE, priv->edmac + RA_EDMAC_TRSCER_OFFSET);
  putreg32(0, priv->edmac + RA_EDMAC_TFTR_OFFSET);
  putreg32(g_ra_eth_family.fdr, priv->edmac + RA_EDMAC_FDR_OFFSET);
  putreg32(RA_EDMAC_RMCR_RNR, priv->edmac + RA_EDMAC_RMCR_OFFSET);

  ra_eth_macaddress(priv);

  /* The MAC stays disabled until the link watch sees a partner */

  ra_eth_macdisable(priv);

  /* Arm exactly the sources the driver consumes (FSP arms ECIIP|FRIP|
   * TCIP): frame received, frame transfer complete, ETHERC status.
 */

  putreg32(RA_EDMAC_EESIPR_FRIP | RA_EDMAC_EESIPR_TCIP |
           RA_EDMAC_EESIPR_ECIIP,
           priv->edmac + RA_EDMAC_EESIPR_OFFSET);

  priv->ifup = true;
  nxmutex_unlock(&priv->lock);

  /* Start the RX fetch and the status interrupt */

  putreg32(RA_EDMAC_EDRRR_RR, priv->edmac + RA_EDMAC_EDRRR_OFFSET);
  up_enable_irq(priv->irq);

  /* Kick the link watch poll (it reschedules itself while ifup); the
   * PHY state machine runs from phy_start and keeps running across
   * ifdown.
 */

  ra_eth_linkwatch_work(priv);

  return OK;
}

/****************************************************************************
 * Name: ra_eth_ifdown
 *
 * Description:
 *   NuttX Callback: stop the interface.  The module stays out of
 *   module-stop so the MDIO bus (PIR bit-bang) keeps working with the
 *   interface down; the PHY state machine keeps polling.
 *
 ****************************************************************************/

static int ra_eth_ifdown(struct netdev_lowerhalf_s *dev)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)dev;

  nxmutex_lock(&priv->lock);
  if (!priv->ifup)
    {
      nxmutex_unlock(&priv->lock);
      return OK;
    }

  priv->ifup = false;

  /* Quiet the status interrupt, stop both DMA fetches and the MAC */

  putreg32(0, priv->edmac + RA_EDMAC_EESIPR_OFFSET);
  putreg32(0, priv->edmac + RA_EDMAC_EDTRR_OFFSET);
  putreg32(0, priv->edmac + RA_EDMAC_EDRRR_OFFSET);
  ra_eth_macdisable(priv);
  up_disable_irq(priv->irq);
  nxmutex_unlock(&priv->lock);

  wd_cancel(&priv->txtimeout);
  work_cancel_sync(ETHWORK, &priv->irqwork);
  work_cancel_sync(ETHWORK, &priv->txwork);
  work_cancel_sync(ETHWORK, &priv->linkwork);

  netdev_lower_carrier_off(&priv->dev);
  priv->linkon = false;
  return OK;
}

/****************************************************************************
 * Name: ra_eth_transmit
 *
 * Description:
 *   NuttX Callback: copy one packet into the next free TX descriptor
 *   buffer and start the DMA (FSP R_ETHER_Write copy model,
 *   r_ether.c:1040-1100).  The packet is freed here; the ring owns the
 *   frame until txreap releases the descriptor.
 *
 ****************************************************************************/

static int ra_eth_transmit(struct netdev_lowerhalf_s *dev, netpkt_t *pkt)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)dev;
  struct ra_eth_desc_s *desc;
  uint8_t *buf;
  unsigned int len;
  int ret;

  len = netpkt_getdatalen(dev, pkt);

  nxmutex_lock(&priv->lock);

  if (!priv->ifup)
    {
      ret = -ENETDOWN;
      goto errout;
    }

  if (len > RA_ETH_MAXFRAME)
    {
      ret = -E2BIG;
      goto errout;
    }

  desc = priv->txhead;
  if ((desc->status & RA_EDMAC_TD0_TACT) != 0)
    {
      /* Ring full: the upper half retries after netdev_lower_txdone() */

      ret = -EBUSY;
      goto errout;
    }

  buf = (uint8_t *)(uintptr_t)desc->buffer;
  ret = netpkt_copyout(dev, buf, pkt, len, 0);
  if (ret < 0)
    {
      goto errout;
    }

  if (len < RA_ETH_MINFRAME)
    {
      /* Pad short frames with zeros (the ETHERC does not pad with
       * RPADIR disabled)
 */

      memset(buf + len, 0, RA_ETH_MINFRAME - len);
      len = RA_ETH_MINFRAME;
    }

  /* The frame is in the ring buffer: the packet can be freed now */

  netpkt_free(dev, pkt, NETPKT_TX);

  /* Arm the descriptor: valid length, frame complete, DMA-owned */

  desc->buffer_size = len;
  desc->status |= (RA_EDMAC_TD0_TFP1 | RA_EDMAC_TD0_TFP0 |
                   RA_EDMAC_TD0_TACT);

  priv->txhead = (struct ra_eth_desc_s *)(uintptr_t)desc->next;
  priv->txinflight++;

  /* Start the DMA if stopped */

  if ((getreg32(priv->edmac + RA_EDMAC_EDTRR_OFFSET) &
       RA_EDMAC_EDTRR_TR) == 0)
    {
      putreg32(RA_EDMAC_EDTRR_TR, priv->edmac + RA_EDMAC_EDTRR_OFFSET);
    }

  nxmutex_unlock(&priv->lock);

  wd_start(&priv->txtimeout, RA_ETH_TXTIMEOUT,
           ra_eth_txtimeout_expiry, (wdparm_t)priv);
  return OK;

errout:
  nxmutex_unlock(&priv->lock);
  if (ret != -EBUSY)
    {
      netpkt_free(dev, pkt, NETPKT_TX);
    }

  return ret;
}

/****************************************************************************
 * Name: ra_eth_receive
 *
 * Description:
 *   NuttX Callback: return the next received packet, or NULL.  The EDMAC
 *   marks a consumed descriptor with RFP1|RFP0 and the frame length; the
 *   frame is copied out and the descriptor handed back to the DMA.
 *
 ****************************************************************************/

static netpkt_t *ra_eth_receive(struct netdev_lowerhalf_s *dev)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)dev;
  struct ra_eth_desc_s *desc;
  netpkt_t *pkt;
  uint32_t status;
  uint16_t len;

  nxmutex_lock(&priv->lock);

  desc   = priv->rxhead;
  status = desc->status;
  if ((status & RA_EDMAC_RD0_RACT) != 0 || !priv->ifup)
    {
      /* The DMA still owns the descriptor: nothing to deliver */

      nxmutex_unlock(&priv->lock);
      return NULL;
    }

  if ((status & RA_EDMAC_RD0_RFE) != 0)
    {
      nwarn("WARNING: RX descriptor error, RD0=%08" PRIx32 "\n", status);
      NETDEV_RXERRORS(&priv->dev.netdev);
      ra_eth_rxrelease(priv, desc);
      nxmutex_unlock(&priv->lock);
      return NULL;
    }

  len = desc->size;
  if (len == 0 || len > RA_ETH_BUFSIZE)
    {
      NETDEV_RXERRORS(&priv->dev.netdev);
      ra_eth_rxrelease(priv, desc);
      nxmutex_unlock(&priv->lock);
      return NULL;
    }

  pkt = netpkt_alloc(dev, NETPKT_RX);
  if (pkt == NULL)
    {
      /* Out of IOBs: the descriptor is released anyway, the frame is
       * lost
 */

      NETDEV_RXDROPPED(&priv->dev.netdev);
      ra_eth_rxrelease(priv, desc);
      nxmutex_unlock(&priv->lock);
      return NULL;
    }

  if (netpkt_copyin(dev, pkt, (uint8_t *)(uintptr_t)desc->buffer,
                    len, 0) < 0)
    {
      NETDEV_RXDROPPED(&priv->dev.netdev);
      netpkt_free(dev, pkt, NETPKT_RX);
      ra_eth_rxrelease(priv, desc);
      nxmutex_unlock(&priv->lock);
      return NULL;
    }

  NETDEV_RXPACKETS(&priv->dev.netdev);
  ra_eth_rxrelease(priv, desc);
  nxmutex_unlock(&priv->lock);
  return pkt;
}

/****************************************************************************
 * Name: ra_eth_addmac / ra_eth_rmmac
 *
 * Description:
 *   NuttX Callbacks: multicast address management.  The ETHERC receives
 *   broadcast and multicast frames unfiltered (they only raise the RMAF
 *   flag), so there is no filter to program.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_MCASTGROUP
static int ra_eth_addmac(struct netdev_lowerhalf_s *dev,
                         const uint8_t *mac)
{
  return OK;
}

static int ra_eth_rmmac(struct netdev_lowerhalf_s *dev,
                        const uint8_t *mac)
{
  return OK;
}
#endif

/****************************************************************************
 * Name: ra_eth_ioctl
 *
 * Description:
 *   NuttX Callback (CONFIG_NETDEV_PHY_IOCTL): MII register access for the
 *   bench probes (SIOCGMIIPHY / SIOCGMIIREG / SIOCSMIIREG), same shape as
 *   the stm32_eth_v2 ioctl.
 *
 ****************************************************************************/

#ifdef CONFIG_NETDEV_PHY_IOCTL
static int ra_eth_ioctl(struct netdev_lowerhalf_s *dev, int cmd,
                        unsigned long arg)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)dev;
  struct ifreq *ifr = (struct ifreq *)((uintptr_t)arg);
  struct mii_ioctl_data_s *req =
    (struct mii_ioctl_data_s *)((uintptr_t)ifr->ifr_data);
  int ret;

  switch (cmd)
    {
      case SIOCGMIIPHY: /* Get MII PHY address */
        {
          req->phy_id = CONFIG_RA_ETHER_PHYADDR;
          ret = OK;
        }
        break;

      case SIOCGMIIREG: /* Get register from MII PHY */
        {
          ret = mdio_read(priv->bus, req->phy_id, req->reg_num,
                          &req->val_out);
        }
        break;

      case SIOCSMIIREG: /* Set register in MII PHY */
        {
          ret = mdio_write(priv->bus, req->phy_id, req->reg_num,
                           req->val_in);
        }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: ra_eth_txpoll
 *
 * Description:
 *   NuttX Callback (CONFIG_NET_NETPOLL): reap completed TX descriptors
 *   without depending on interrupts (netpoll runs on the panic path).
 *
 ****************************************************************************/

#ifdef CONFIG_NET_NETPOLL
static void ra_eth_txpoll(struct netdev_lowerhalf_s *dev)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)dev;
  int released;

  if (nxmutex_trylock(&priv->lock) == OK)
    {
      released = ra_eth_txreap(priv);
      nxmutex_unlock(&priv->lock);

      if (released > 0)
        {
          netdev_lower_txdone(&priv->dev);
        }
    }
}
#endif

/****************************************************************************
 * Name: ra_eth_interrupt
 *
 * Description:
 *   Hardware interrupt handler (the pinned EDMACn_EINT slot).  Minimal on
 *   purpose: the IELSRn.IR latch is cleared on every exit (software must
 *   clear IR or the NVIC re-enters; ra_iic.c precedent), the NVIC line is
 *   masked and the bottom half scheduled.  The status registers are
 *   consumed by the work handler, so no flag is lost while the line stays
 *   masked.
 *
 ****************************************************************************/

static int ra_eth_interrupt(int irq, void *context, void *arg)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)arg;
  uint32_t eesr;

  ra_clear_ir(irq);

  eesr = getreg32(priv->edmac + RA_EDMAC_EESR_OFFSET);
  if (eesr != 0)
    {
      up_disable_irq(priv->irq);
      DEBUGASSERT(work_available(&priv->irqwork));
      work_queue(ETHWORK, &priv->irqwork, ra_eth_interrupt_work, priv, 0);
    }

  return OK;
}

/****************************************************************************
 * Name: ra_eth_interrupt_work
 *
 * Description:
 *   Consume the ETHERC/EDMAC status factors (FSP ether_eint_isr,
 *   r_ether.c:1810-1884): snapshot both status registers, write them back
 *   to clear (write-1-to-clear on both; ECI clears via ECSR), then feed
 *   the network stack.  The NVIC line is re-enabled at the end.
 *
 ****************************************************************************/

static void ra_eth_interrupt_work(void *arg)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)arg;
  uint32_t ecsr;
  uint32_t eesr;
  int released;

  ecsr = getreg32(priv->etherc + RA_ETHERC_ECSR_OFFSET);
  eesr = getreg32(priv->edmac + RA_EDMAC_EESR_OFFSET);

  /* Clear the ETHERC factors first: ECI in EESR follows the ECSR clear */

  if ((eesr & RA_EDMAC_EESR_ECI) != 0)
    {
      putreg32(ecsr, priv->etherc + RA_ETHERC_ECSR_OFFSET);
    }

  /* Clear every pending EDMAC factor (write back the read value) */

  putreg32(eesr, priv->edmac + RA_EDMAC_EESR_OFFSET);

  if ((eesr & (RA_EDMAC_EESR_RXERR | RA_EDMAC_EESR_TXERR)) != 0)
    {
      nwarn("WARNING: ETHER status: EESR=%08" PRIx32 "\n", eesr);
      if ((eesr & RA_EDMAC_EESR_RXERR) != 0)
        {
          NETDEV_RXERRORS(&priv->dev.netdev);
        }

      if ((eesr & RA_EDMAC_EESR_TXERR) != 0)
        {
          NETDEV_TXERRORS(&priv->dev.netdev);
        }
    }

  /* Frame received: let the network worker drain the ring */

  if ((eesr & RA_EDMAC_EESR_FR) != 0)
    {
      netdev_lower_rxready(&priv->dev);
    }

  /* Frame transfer complete (TC; TWB covers the TRIMD.TIS mode): reap
   * the ring and let the upper half send again.
 */

  if ((eesr & (RA_EDMAC_EESR_TC | RA_EDMAC_EESR_TWB)) != 0)
    {
      wd_cancel(&priv->txtimeout);

      nxmutex_lock(&priv->lock);
      released = ra_eth_txreap(priv);
      nxmutex_unlock(&priv->lock);

      if (released > 0)
        {
          netdev_lower_txdone(&priv->dev);
        }
    }

  /* RX fetch stalled on an empty ring (all descriptors were owned by the
   * stack): re-arm.  Harmless if the ring is already running.
 */

  nxmutex_lock(&priv->lock);
  if (priv->ifup &&
      (getreg32(priv->edmac + RA_EDMAC_EDRRR_OFFSET) &
       RA_EDMAC_EDRRR_RR) == 0)
    {
      putreg32(RA_EDMAC_EDRRR_RR, priv->edmac + RA_EDMAC_EDRRR_OFFSET);
    }

  nxmutex_unlock(&priv->lock);

  up_enable_irq(priv->irq);
}

/****************************************************************************
 * Name: ra_eth_linkwatch_work
 *
 * Description:
 *   Link watch poll: consume the phylib link state and apply it to the
 *   MAC (ECMR duplex/bitrate/TE/RE + carrier flag).  Reschedules itself
 *   every CONFIG_NET_PHYLIB_POLL_INTERVAL ms while the interface is up;
 *   with no partner the interface stays up with carrier off (the expected
 *   cable-free state).
 *
 ****************************************************************************/

static void ra_eth_linkwatch_work(void *arg)
{
#ifdef CONFIG_NET_PHYLIB
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)arg;
  struct phy_device_s *phydev = priv->phydev;
  bool link = false;

  if (phydev != NULL)
    {
      nxmutex_lock(&phydev->lock);
      link = phydev->link;
      nxmutex_unlock(&phydev->lock);
    }

  if (link && !priv->linkon)
    {
      nxmutex_lock(&priv->lock);
      if (ra_eth_macenable(priv) == OK)
        {
          priv->linkon = true;
          netdev_lower_carrier_on(&priv->dev);
          ninfo("Link up\n");
        }

      nxmutex_unlock(&priv->lock);
    }
  else if (!link && priv->linkon)
    {
      nxmutex_lock(&priv->lock);
      ra_eth_macdisable(priv);
      priv->linkon = false;
      nxmutex_unlock(&priv->lock);
      netdev_lower_carrier_off(&priv->dev);
      ninfo("Link down\n");
    }

  if (priv->ifup)
    {
      work_queue(ETHWORK, &priv->linkwork, ra_eth_linkwatch_work, priv,
                 MSEC2TICK(CONFIG_NET_PHYLIB_POLL_INTERVAL));
    }
#endif
}

/****************************************************************************
 * Name: ra_eth_txtimeout_expiry
 *
 * Description:
 *   TX watchdog expired: schedule recovery on the work queue.
 *
 ****************************************************************************/

static void ra_eth_txtimeout_expiry(wdparm_t arg)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)arg;

  work_queue(ETHWORK, &priv->txwork, ra_eth_txtimeout_work, priv, 0);
}

/****************************************************************************
 * Name: ra_eth_txtimeout_work
 *
 * Description:
 *   TX watchdog worker: reap whatever completed and tell the upper half;
 *   if a frame is genuinely stuck in the ring, log it.
 *
 ****************************************************************************/

static void ra_eth_txtimeout_work(void *arg)
{
  struct ra_eth_dev_s *priv = (struct ra_eth_dev_s *)arg;
  int released;

  NETDEV_TXTIMEOUTS(&priv->dev.netdev);

  nxmutex_lock(&priv->lock);
  released = ra_eth_txreap(priv);
  nxmutex_unlock(&priv->lock);

  if (released > 0)
    {
      netdev_lower_txdone(&priv->dev);
    }
  else
    {
      nerr("ERROR: TX timeout with %u frames stuck\n", priv->txinflight);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_eth_loopback
 *
 * Description:
 *   Bench helper (P0.8 STEP-C/STEP-D): set or clear the PHY BMCR and/or
 *   ECMR.ILB loopback.  Requires the interface to be up; every loopback
 *   mode is forced full duplex at the bit rate named in the mode (the
 *   RTL8201F flips its own speed bit when loopback is entered over the
 *   boot state, the P3 attempt-1 lesson, so the speed is always forced
 *   with aneg off).  RA_ETH_LPBK_NONE restores the boot BMCR.
 *
 ****************************************************************************/

#ifdef CONFIG_RA_ETHER_LOOPBACK
int ra_eth_loopback(int intf, enum ra_eth_loopback_mode_e mode)
{
  FAR struct ra_eth_dev_s *priv = &g_ra_eth0_dev;
  uint16_t bmcr = 0;
  uint16_t bmsr = 0;
  uint32_t ecmr;
  bool ten;
  bool mac;
  bool phy;
  int ret = OK;

  if (intf != 0)
    {
      return -ENODEV;
    }

  ten = (mode == RA_ETH_LPBK_PHY_10M || mode == RA_ETH_LPBK_MAC_10M);
  mac = (mode == RA_ETH_LPBK_MAC || mode == RA_ETH_LPBK_MAC_10M);
  phy = (mode == RA_ETH_LPBK_PHY || mode == RA_ETH_LPBK_PHY_10M);

  nxmutex_lock(&priv->lock);
  if (!priv->ifup)
    {
      nxmutex_unlock(&priv->lock);
      return -ENETDOWN;
    }

  if (mode != RA_ETH_LPBK_NONE)
    {
      /* MAC side, HM way: TE/RE off, ECMR written, TE/RE on, then
       * EDRRR.RR re-issued after the receiver enable (FSP does it at
       * every link-up; harmless when already armed).
       */

      ecmr = RA_ETHERC_ECMR_DM;
      if (!ten)
        {
          ecmr |= RA_ETHERC_ECMR_RTM;
        }

      if (mac)
        {
          ecmr |= RA_ETHERC_ECMR_ILB;
        }

      putreg32(ecmr, priv->etherc + RA_ETHERC_ECMR_OFFSET);
      putreg32(ecmr | RA_ETHERC_ECMR_TE | RA_ETHERC_ECMR_RE,
               priv->etherc + RA_ETHERC_ECMR_OFFSET);
      putreg32(RA_EDMAC_EDRRR_RR, priv->edmac + RA_EDMAC_EDRRR_OFFSET);
    }

  nxmutex_unlock(&priv->lock);

#ifdef CONFIG_NET_PHYLIB
  /* PHY side: BMCR forced writes under the phydev lock (the state machine
   * poll drives the same PIR bit-bang, the P2 attempt-1 lesson).
   */

  nxmutex_lock(&priv->phydev->lock);

  if (phy)
    {
      bmcr = MII_MCR_LOOPBACK | MII_MCR_FULLDPLX;
      if (!ten)
        {
          bmcr |= MII_MCR_SPEED100;
        }

      ret = mdio_write(priv->bus, CONFIG_RA_ETHER_PHYADDR, MII_MCR, bmcr);
    }
  else if (mode == RA_ETH_LPBK_NONE)
    {
      /* Boot value: aneg on, everything else clear.  The loopback bit
       * MUST be gone before autonegotiation is used again (P4).
       */

      bmcr = MII_MCR_ANENABLE;
      ret = mdio_write(priv->bus, CONFIG_RA_ETHER_PHYADDR, MII_MCR, bmcr);
    }

  /* Read back for the bench log: a read-back that diverges from the
   * write dates a PHY-side change (the A1 0x5000 -> 0x7000 flip class).
   */

  if (ret == OK)
    {
      mdio_read(priv->bus, CONFIG_RA_ETHER_PHYADDR, MII_MCR, &bmcr);
      mdio_read(priv->bus, CONFIG_RA_ETHER_PHYADDR, MII_MSR, &bmsr);
    }

  nxmutex_unlock(&priv->phydev->lock);
#else
  ret = phy ? -ENODEV : OK;
#endif

  if (mode != RA_ETH_LPBK_NONE)
    {
      /* Settle after the loopback entry / speed change before the first
       * TX: analog loopback stabilization at 10M, descrambler/link sync
       * time at 100M (the A2 lesson: one frame sent ~10 ms after the
       * BMCR write was lost).
       */

      nxsched_usleep(300 * 1000);
    }

  syslog(LOG_INFO, "ra_eth: loopback: mode %d: BMCR=0x%04x BMSR=0x%04x\n",
         (int)mode, (unsigned int)bmcr, (unsigned int)bmsr);
  return ret;
}
#endif

/****************************************************************************
 * Name: ra_eth_initialize
 *
 * Description:
 *   Initialize one ETHERC/EDMAC channel: release the module stop, reset
 *   the MAC, set up the RMII pin block, register the MDIO bus and probe
 *   the PHY (the PHY-ID read is the STEP-A MDIO gate), route the single
 *   EDMAC status event through its pinned IELSR slot and register the
 *   netdev.  The interface starts down; ifconfig brings it up.
 *
 ****************************************************************************/

int ra_eth_initialize(int intf)
{
  struct ra_eth_dev_s *priv = &g_ra_eth0_dev;
  int channel = intf;
  int to;
  int ret;

  ninfo("intf: %d\n", intf);

  if (intf < 0 || intf >= g_ra_eth_family.nchannels)
    {
      return -ENODEV;
    }

  memset(priv, 0, sizeof(struct ra_eth_dev_s));
  priv->dev.ops      = &g_ra_eth_ops;
  priv->dev.rxtype   = NETDEV_RX_DIRECT;
  priv->dev.priority = ETHWORK;
  priv->channel      = channel;
  priv->etherc       = g_ra_eth_family.etherc_bases[channel];
  priv->edmac        = g_ra_eth_family.edmac_bases[channel];
  priv->mstp         = g_ra_eth_family.mstp_masks[channel];
  priv->event        = g_ra_eth_family.events[channel];
  priv->irq          = EDMAC0_EINT;
  priv->mdio.ops     = &g_ra_eth_mdio_ops;
  nxmutex_init(&priv->lock);

  memcpy(priv->dev.netdev.d_mac.ether.ether_addr_octet, g_ra_eth_mac, 6);

  /* RMII pin block (10 pads, PSEL 0x17, drive-high) and the PHY mode
   * switch (PFENET.PHYMODE0 = 0, RMII)
 */

  ra_configgpio(GPIO_ETHER_MDC);
  ra_configgpio(GPIO_ETHER_MDIO);
  ra_configgpio(GPIO_ETHER_CRS_DV);
  ra_configgpio(GPIO_ETHER_RX_ER);
  ra_configgpio(GPIO_ETHER_RXD1);
  ra_configgpio(GPIO_ETHER_RXD0);
  ra_configgpio(GPIO_ETHER_REF50CK);
  ra_configgpio(GPIO_ETHER_TXD0);
  ra_configgpio(GPIO_ETHER_TXD1);
  ra_configgpio(GPIO_ETHER_TXD_EN);

  putreg8(getreg8(R_PMISC_PFENET) & ~R_PMISC_PFENET_PHYMODE0,
          R_PMISC_PFENET);

  /* Release the module stop (MSTPCRB bit 15 gates ETHERC+EDMAC).  The
   * bare write is correct: RA6M3 HM 13.2.1 Table 13.1 has PRCR protect
   * only SBYCR/LPM/VBT, so the MSTPCR* registers need no PRCR key (FSP
   * R_BSP_MODULE_START also writes bare).
   */

  modifyreg32(R_MSTP_MSTPCRB, priv->mstp, 0);

  /* Reset the MAC so the PIR bit-bang starts from a known state (FSP
   * ether_reset_mac; SWR self-clears)
 */

  putreg32(RA_EDMAC_EDMR_SWR, priv->edmac + RA_EDMAC_EDMR_OFFSET);
  up_udelay(2);

  for (to = 10000; to > 0; to--)
    {
      if ((getreg32(priv->edmac + RA_EDMAC_EDMR_OFFSET) &
           RA_EDMAC_EDMR_SWR) == 0)
        {
          break;
        }
    }

  if (to == 0)
    {
      nerr("ERROR: EDMAC software reset timeout\n");
      return -ETIMEDOUT;
    }

#ifdef CONFIG_RA_ETHER_PHY_RESET
  /* Pulse the board PHY reset line before the first MDIO access (the
   * schematic ENET_RESET net, P400 -> RTL8201F RESET_N)
 */

  ra_eth_mdio_reset(&priv->mdio, CONFIG_RA_ETHER_PHYADDR, 0);
#endif

  /* Register the MDIO bus and probe the PHY */

  priv->bus = mdio_register(&priv->mdio);
  if (priv->bus == NULL)
    {
      nerr("ERROR: Failed to register MDIO bus\n");
      return -ENOMEM;
    }

#ifdef CONFIG_NET_PHYLIB
  /* Register the in-tree RTL8201F driver so phy_device_create() matches
   * the board PHY (its config_init sets the RMII page-7 mode) instead of
   * falling back to genphy.
 */

#ifdef CONFIG_NET_PHY_REALTEK_RTL8201F
  ret = rtl8201f_register();
  if (ret < 0)
    {
      nerr("ERROR: Failed to register the RTL8201F driver: %d\n", ret);
      return ret;
    }
#endif

  priv->phydev = phy_device_create(priv->bus, CONFIG_RA_ETHER_PHYADDR);
  if (priv->phydev == NULL)
    {
      nerr("ERROR: No PHY at address %d\n", CONFIG_RA_ETHER_PHYADDR);
      return -ENODEV;
    }

  priv->phydev->interface = PHY_INTERFACE_RMII_PHY_CLK_OUT;

  /* Connect with lower = NULL: the MAC owns the carrier flag (the link
   * watch applies it together with ECMR), phylib only runs the state
   * machine.
   */

  ret = phy_connect(priv->phydev, NULL);
  if (ret < 0)
    {
      nerr("ERROR: Failed to connect the PHY: %d\n", ret);
      phy_device_free(priv->phydev);
      priv->phydev = NULL;
      return ret;
    }

  /* Start the phylib state machine: it drives autonegotiation and the
   * link state the link watch consumes, and keeps running across ifdown.
   */

  ret = phy_start(priv->phydev);
  if (ret < 0)
    {
      nerr("ERROR: Failed to start the PHY: %d\n", ret);
      phy_disconnect(priv->phydev);
      phy_device_free(priv->phydev);
      priv->phydev = NULL;
      return ret;
    }
#endif

  /* Route the status event into the pinned IELSR slot, attach the ISR
   * and leave the line masked until ifup
 */

  putreg32(priv->event, R_ICU_IELSR(priv->irq - RA_IRQ_FIRST));
  ret = irq_attach(priv->irq, ra_eth_interrupt, priv);
  if (ret != OK)
    {
      return ret;
    }

  up_disable_irq(priv->irq);

  /* Register the network device (eth0) */

  ret = netdev_lower_register(&priv->dev, NET_LL_ETHERNET);
  if (ret < 0)
    {
      nerr("ERROR: netdev_lower_register failed: %d\n", ret);
      return ret;
    }

  return OK;
}

#endif /* CONFIG_RA_ETHER0 */
