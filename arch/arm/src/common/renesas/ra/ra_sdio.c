/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_sdio.c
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

/* SDHI host controller driver, shared by the RA families.  PIO-first: all
 * data moves word-by-word through the single 32-bit SD_BUF0 FIFO port
 * under control of the SD_INFO2.BRE/BWE buffer-request flags.  With
 * CONFIG_RA_SDHI1_DMA the eligible block-multiple transfers instead run
 * on DMAC channel 0 (SD_DMAEN hands the buffer events to the DMAC; the
 * buffer requests never reach the ACCS line); the PIO path stays intact
 * and serves everything else (multi-block, unaligned, non-512 sizes).
 * Everything that differs per family (channel count, register
 * bases, module-stop bits, SD pin rows, functional clock) is data in one
 * family table, assembled below from the family hardware headers.
 *
 * Register sequences follow the Renesas FSP r_sdhi driver (the de-facto
 * HAL layer; file:line citations point at it).  Interrupt model (kinetis
 * precedent): command responses complete through register polling in
 * waitresponse, and the access interrupt carries only the data phase --
 * SD_INFO2.BRE/BWE pump the FIFO and SD_INFO1.ACEND ends the transfer.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <inttypes.h>
#include <string.h>
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/wdog.h>
#include <nuttx/wqueue.h>
#include <nuttx/sdio.h>
#include <nuttx/mmcsd.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "ra_gpio.h"
#include "ra_sdio.h"
#include "ra_icu.h"
#include "hardware/ra_sdhi.h"
#include "hardware/ra_icu.h"
#include "hardware/ra_mstp.h"
#include "hardware/ra_system.h"

#ifdef CONFIG_RA6M3_FAMILY
#  include "hardware/ra6m3_sdhi.h"
#endif

#ifdef CONFIG_RA_SDHI1_DMA
#  include "ra_dmac.h"
#endif

#ifdef CONFIG_RA_SDHI

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_RA6M3_FAMILY
#  define RA_SDHI_CHANNELS   RA6M3_SDHI_CHANNELS
#endif

/* SD clock targets.  Identification: 400 kHz cap.  Transfer: the SD
 * default-speed cap of 25 MHz; with PCLKA = 120 MHz the first legal
 * divisor /4 (30 MHz) exceeds it, so the driver settles on /8 = 15 MHz.
 * With CONFIG_RA_SDHI1_HS the core switches the card by CMD6 first and
 * only then asks for HS clocking: the 50 MHz HS cap picks the first
 * divisor at or below it, /4 = 30 MHz (the /2 = 60 MHz divisor is out
 * of the HS spec).
 */

#define RA_SDHI_DEFAULT_SPEED_MAX_HZ  (25000000U)

#ifdef CONFIG_RA_SDHI1_HS
#  define RA_SDHI_HIGH_SPEED_MAX_HZ   (50000000U)
#endif

/* Response poll window: long enough for a 136-bit response plus internal
 * delays at the identification clock.
 */

#define RA_SDHI_CMDTIMEOUT MSEC2TICK(100)

#ifdef CONFIG_RA_SDHI1_DMA

/* SDHI1 runs its block-multiple transfers on DMAC channel 0 (the Kconfig
 * pairing); the activation event rides ICU.DELSRn and the DMAC0_INT
 * transfer-end event takes the pinned IELSR slot.
 */

#  define RA_SDHI_DMA_CHANNEL    0

#endif

/* Transfer block size: the multi-block geometry unit (SD_SIZE value per
 * block; mmcsd sector size).
 */

#define RA_SDHI_DMA_BLOCKSIZE  512

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
/* MBW write completion gate (ra_sdio_mbw_complete): DAT0 must stay high
 * longer than 2 queued DS blocks can hold it (2 x 1024 SDCLK = 137us at
 * 15 MHz, 4x margin), and the poll budget sits well inside the mmcsd
 * watchdog (CONFIG_MMCSD_BLOCK_WDATADELAY per block).
 */

#  define RA_SDHI_MBW_IDLE_US        (300)
#  define RA_SDHI_MBW_GATE_BUDGET_US (500000)
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure represents the state of one SDHI channel.  The embedded
 * struct sdio_dev_s is the first member so the ops callbacks can recover
 * the channel state from the interface pointer.
 */

struct ra_sdio_dev_s
{
  struct sdio_dev_s dev;              /* Standard, base SDIO interface */

  /* Event support */

  sem_t              waitsem;         /* Implements event waiting */
  sdio_eventset_t    waitevents;      /* Set of events to be waited for */
  volatile sdio_eventset_t wkupevent; /* The event that caused the wakeup */
  struct wdog_s      waitwdog;        /* Watchdog that handles event timeouts */

  /* Card state (the slot has no card-detect pin: always present) */

  sdio_statset_t     cdstatus;        /* Card status */

  /* Callback support (no card-detect source: stored, never fired) */

  sdio_eventset_t    cbevents;        /* Set of events that cause callbacks */
  worker_t           callback;        /* Registered callback function */
  void              *cbarg;           /* Registered callback argument */

  /* PIO data transfer support */

  uint8_t           *buffer;          /* Current R/W buffer (byte pointer) */
  size_t             remaining;       /* Bytes remaining in the transfer */
  bool               reading;         /* True: card-to-host transfer */
  bool               appcmd;          /* True: next command is an ACMD */

#ifdef CONFIG_RA_SDHI1_DMA
  bool               dma;             /* True: DMAC owns the current transfer */
#endif

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
  bool               mbw;             /* True: CPU-paced multi-block write */
  uint32_t           mbw_blocks;      /* HM 43.3.9.1e blocks pumped since attach */
#endif

  /* Channel description, filled from the family table */

  uint8_t            channel;         /* SDHI channel number */
  uint32_t           base;            /* Base address of SDHI registers */
  uint32_t           mstp_mask;       /* Module stop bit */
  uint32_t           pclk;            /* Functional clock (PCLKA), Hz */
  uint8_t            min_div_shift;   /* Smallest SD_CLK_CTRL divisor shift */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void ra_sdio_eventtimeout(wdparm_t arg);
static void ra_sdio_endwait(struct ra_sdio_dev_s *priv,
                            sdio_eventset_t wkupevent);
static void ra_sdio_configwaitints(struct ra_sdio_dev_s *priv,
                                   uint32_t waitmasks,
                                   sdio_eventset_t waitevents,
                                   sdio_eventset_t wkupevent);
static void ra_sdio_transfer_end(struct ra_sdio_dev_s *priv);
static int  ra_sdio_interrupt(int irq, void *context, void *arg);

static void ra_sdio_reset(struct sdio_dev_s *dev);
static sdio_capset_t ra_sdio_capabilities(struct sdio_dev_s *dev);
static sdio_statset_t ra_sdio_status(struct sdio_dev_s *dev);
static void ra_sdio_widebus(struct sdio_dev_s *dev, bool enable);
static void ra_sdio_clock(struct sdio_dev_s *dev, enum sdio_clock_e rate);
static int  ra_sdio_attach(struct sdio_dev_s *dev);
static int  ra_sdio_sendcmd(struct sdio_dev_s *dev, uint32_t cmd,
                            uint32_t arg);
static int  ra_sdio_recvsetup(struct sdio_dev_s *dev, uint8_t *buffer,
                              size_t nbytes);
static int  ra_sdio_sendsetup(struct sdio_dev_s *dev,
                              const uint8_t *buffer, size_t nbytes);
#ifdef CONFIG_SDIO_DMA
static int  ra_sdio_dmarecvsetup(struct sdio_dev_s *dev, uint8_t *buffer,
                                 size_t nbytes);
static int  ra_sdio_dmasendsetup(struct sdio_dev_s *dev,
                                 const uint8_t *buffer, size_t nbytes);
#endif
#ifdef CONFIG_RA_SDHI1_DMA
static void ra_sdio_dma_complete(void *arg);
#endif
static int  ra_sdio_cancel(struct sdio_dev_s *dev);
static int  ra_sdio_waitresponse(struct sdio_dev_s *dev, uint32_t cmd);
static int  ra_sdio_recvshortcrc(struct sdio_dev_s *dev, uint32_t cmd,
                                 uint32_t *rshort);
static int  ra_sdio_recvlong(struct sdio_dev_s *dev, uint32_t cmd,
                             uint32_t rlong[4]);
static int  ra_sdio_recvshort(struct sdio_dev_s *dev, uint32_t cmd,
                              uint32_t *rshort);
static int  ra_sdio_recvnotimpl(struct sdio_dev_s *dev, uint32_t cmd,
                                uint32_t *rnotimpl);
static void ra_sdio_waitenable(struct sdio_dev_s *dev,
                               sdio_eventset_t eventset, uint32_t timeout);
static sdio_eventset_t ra_sdio_eventwait(struct sdio_dev_s *dev);
#ifdef CONFIG_SCHED_WORKQUEUE
static void ra_sdio_callbackenable(struct sdio_dev_s *dev,
                                   sdio_eventset_t eventset);
#endif
#ifdef CONFIG_SCHED_HPWORK
static int  ra_sdio_registercallback(struct sdio_dev_s *dev,
                                     worker_t callback, void *arg);
#endif
static size_t ra_sdio_maxrequest(struct sdio_dev_s *dev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* SDIO device interface (the struct is itself the vtable; it is copied
 * into the channel state at initialization, the rzv2h_sdio.c idiom).
 */

static const struct sdio_dev_s g_sdioops =
{
  .reset            = ra_sdio_reset,
  .capabilities     = ra_sdio_capabilities,
  .status           = ra_sdio_status,
  .widebus          = ra_sdio_widebus,
  .clock            = ra_sdio_clock,
  .attach           = ra_sdio_attach,
  .sendcmd          = ra_sdio_sendcmd,
  .recvsetup        = ra_sdio_recvsetup,
  .sendsetup        = ra_sdio_sendsetup,
#ifdef CONFIG_SDIO_DMA
  .dmarecvsetup     = ra_sdio_dmarecvsetup,
  .dmasendsetup     = ra_sdio_dmasendsetup,
#endif
  .cancel           = ra_sdio_cancel,
  .waitresponse     = ra_sdio_waitresponse,
  .recv_r1          = ra_sdio_recvshortcrc,
  .recv_r2          = ra_sdio_recvlong,
  .recv_r3          = ra_sdio_recvshort,
  .recv_r4          = ra_sdio_recvnotimpl,
  .recv_r5          = ra_sdio_recvnotimpl,
  .recv_r6          = ra_sdio_recvshortcrc,
  .recv_r7          = ra_sdio_recvshort,
  .waitenable       = ra_sdio_waitenable,
  .eventwait        = ra_sdio_eventwait,
#if defined(CONFIG_SCHED_WORKQUEUE) && defined(CONFIG_SCHED_HPWORK)
  .callbackenable   = ra_sdio_callbackenable,
  .registercallback = ra_sdio_registercallback,
#endif
  .maxrequest       = ra_sdio_maxrequest
};

#ifdef CONFIG_RA6M3_FAMILY

/* RA6M3 family table.  Functional clock: PCLKA (BSP_FEATURE_SDHI_CLOCK,
 * bsp_feature.h:521); the SD clock divisor lives in SD_CLK_CTRL.CLKSEL.
 * Channel facts: 2 channels (BSP_FEATURE_SDHI_VALID_CHANNEL_MASK = 0x03),
 * MSTPCRC bit = 1<<(12-channel).  Only SDHI1 has routed pads on the
 * reference wiring (P500-505); channel 0 stays at the none-sentinel.
 */

static const uint32_t g_ra6m3_sdhi_bases[RA6M3_SDHI_CHANNELS] =
{
  R_SDHI0_BASE, R_SDHI1_BASE
};

static const uint32_t g_ra6m3_sdhi_mstp[RA6M3_SDHI_CHANNELS] =
{
  R_MSTP_MSTPCRC_SDHI0, R_MSTP_MSTPCRC_SDHI1
};

static const struct ra_sdhi_pins_s g_ra6m3_sdhi_pins[RA6M3_SDHI_CHANNELS] =
{
  {
    RA_SDHI_PIN_NONE, RA_SDHI_PIN_NONE, RA_SDHI_PIN_NONE,
    RA_SDHI_PIN_NONE, RA_SDHI_PIN_NONE, RA_SDHI_PIN_NONE
  },
  {
    GPIO_SDHI1_CLK, GPIO_SDHI1_CMD,
    GPIO_SDHI1_DAT0, GPIO_SDHI1_DAT1, GPIO_SDHI1_DAT2, GPIO_SDHI1_DAT3
  }
};

static const struct ra_sdhi_family_s g_ra_sdhi_family =
{
  .nchannels     = RA6M3_SDHI_CHANNELS,
  .valid_mask    = RA6M3_SDHI_VALID_MASK,
  .pclk          = RA_PCKA_FREQUENCY,
  .min_div_shift = 1,               /* BSP_FEATURE_SDHI_MIN_CLOCK_DIVISION_SHIFT */
  .bases         = g_ra6m3_sdhi_bases,
  .mstp_masks    = g_ra6m3_sdhi_mstp,
  .pins          = g_ra6m3_sdhi_pins
};

#endif /* CONFIG_RA6M3_FAMILY */

/* One state struct per SDHI channel */

static struct ra_sdio_dev_s g_sdiodev[RA_SDHI_CHANNELS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_sdio_putreg / ra_sdio_getreg / ra_sdio_modifyreg
 *
 * Description:
 *   SDHI register accessors (32-bit; the CMSIS R_SDHI0_Type members are
 *   32-bit words, R7FA6M3AH.h:14968+).
 *
 ****************************************************************************/

static void ra_sdio_putreg(struct ra_sdio_dev_s *priv, uint32_t offset,
                           uint32_t value)
{
  putreg32(value, priv->base + offset);
}

static uint32_t ra_sdio_getreg(struct ra_sdio_dev_s *priv, uint32_t offset)
{
  return getreg32(priv->base + offset);
}

static void ra_sdio_modifyreg(struct ra_sdio_dev_s *priv, uint32_t offset,
                              uint32_t clearbits, uint32_t setbits)
{
  modifyreg32(priv->base + offset, clearbits, setbits);
}

/****************************************************************************
 * Name: ra_sdio_module_start / ra_sdio_module_stop
 *
 * Description:
 *   Release/re-enter module stop for the SDHI channel, guarded by the PRCR
 *   write key (the ra_pwm.c idiom).
 *
 ****************************************************************************/

static void ra_sdio_module_start(struct ra_sdio_dev_s *priv)
{
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE | R_SYSTEM_PRCR_PRC1, R_SYSTEM_PRCR);
  modifyreg32(R_MSTP_MSTPCRC, priv->mstp_mask, 0);
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE, R_SYSTEM_PRCR);
}

/****************************************************************************
 * Name: ra_sdio_clkrate_set
 *
 * Description:
 *   Set the SD clock to the largest divisor whose rate is at or below the
 *   requested maximum (FSP r_sdhi_max_clock_rate_set, r_sdhi.c:1185-1233).
 *   The CLKSEL encoding for the divisor 2^shift is (1 << shift) >> 2.  The
 *   register write must wait for SD_INFO2.SD_CLK_CTRLEN: the divisor is
 *   writable only 8 SD clock cycles after a command sequence completes.
 *
 * Returned Value:
 *   Zero on success; -EINVAL if no legal divisor is slow enough.
 *
 ****************************************************************************/

static int ra_sdio_clkrate_set(struct ra_sdio_dev_s *priv, uint32_t max_hz)
{
  uint32_t shift;

  for (shift = priv->min_div_shift;
       shift <= R_SDHI_MAX_CLOCK_DIV_SHIFT;
       shift++)
    {
      if ((priv->pclk >> shift) > max_hz)
        {
          continue;
        }

      /* Wait for the divisor write window (up to 8 x 512 accesses) */

      uint32_t tries = R_SDHI_CLKCTRLEN_TRIES;

      while (tries-- > 0)
        {
          uint32_t clkctrl;

          if ((ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET) &
               R_SDHI_SD_INFO2_CLKCTRLEN) == 0)
            {
              continue;
            }

          /* Keep the automatic-clock-control setting, enable the output,
           * and install the divisor.
           */

          clkctrl = ra_sdio_getreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET);
          ra_sdio_putreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET,
                         ((1u << shift) >> 2) |
                         (clkctrl & R_SDHI_SD_CLK_CTRL_CLKCTRLEN) |
                         R_SDHI_SD_CLK_CTRL_CLKEN);
          return OK;
        }

      break;
    }

  mcerr("ERROR: no divisor for %lu Hz at PCLKA %lu Hz\n",
        (unsigned long)max_hz, (unsigned long)priv->pclk);
  return -EINVAL;
}

/****************************************************************************
 * Name: ra_sdio_wait_for_device
 *
 * Description:
 *   Wait until the card releases DAT0 (SD_INFO2.SDD0MON high and CBSY
 *   low) before starting a command (FSP r_sdhi_wait_for_device,
 *   r_sdhi.c:1557-1571).
 *
 * Returned Value:
 *   Zero on success; -EBUSY after the busy timeout.
 *
 ****************************************************************************/

static int ra_sdio_wait_for_device(struct ra_sdio_dev_s *priv)
{
  uint32_t timeout = R_SDHI_BUSY_TIMEOUT_US;

  while ((ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET) &
          (R_SDHI_SD_INFO2_SDD0MON | R_SDHI_SD_INFO2_CBSY)) !=
         R_SDHI_SD_INFO2_SDD0MON)
    {
      if (timeout-- == 0)
        {
          return -EBUSY;
        }

      up_udelay(1);
    }

  return OK;
}

/****************************************************************************
 * Name: ra_sdio_receive
 *
 * Description:
 *   Drain the buffer FIFO into the PIO receive buffer.  SD_INFO2.BRE is
 *   level-held while unread data sits in the buffer and clears itself when
 *   the last word is read; each iteration therefore moves exactly one word
 *   of real data (the rzv2h_receive idiom).
 *
 ****************************************************************************/

static void ra_sdio_receive(struct ra_sdio_dev_s *priv)
{
  uint8_t *buffer    = priv->buffer;
  size_t   remaining = priv->remaining;

  while (remaining > 0 &&
         (ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET) &
          R_SDHI_SD_INFO2_BRE) != 0)
    {
      uint32_t word  = ra_sdio_getreg(priv, R_SDHI_SD_BUF0_OFFSET);
      size_t   chunk = remaining < sizeof(uint32_t) ?
                       remaining : sizeof(uint32_t);

      if (((uintptr_t)buffer & 3) == 0 &&
          remaining >= sizeof(uint32_t))
        {
          /* Keep the full-word copy size constant for aligned buffers */

          memcpy(buffer, &word, sizeof(uint32_t));
          buffer    += sizeof(uint32_t);
          remaining -= sizeof(uint32_t);
        }
      else
        {
          memcpy(buffer, &word, chunk);
          buffer    += chunk;
          remaining -= chunk;
        }
    }

  priv->buffer    = buffer;
  priv->remaining = remaining;
}

/****************************************************************************
 * Name: ra_sdio_transmit
 *
 * Description:
 *   Fill the buffer FIFO from the PIO transmit buffer.  SD_INFO2.BWE is
 *   level-held while the buffer can accept data and clears itself when it
 *   is full; the loop refills as the card consumes.
 *
 ****************************************************************************/

static void ra_sdio_transmit(struct ra_sdio_dev_s *priv)
{
  uint8_t *buffer    = priv->buffer;
  size_t   remaining = priv->remaining;

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
  /* Multi-block write (HM 43.3.9.1e): on each BWE event clear the BWE
   * flag (write 0 to the bit; the hardware auto-clear at block end is a
   * DMA-only feature, HM 43.2.11) and move exactly SD_SIZE bytes into
   * SD_BUF0 -- ONE block per entry, never loop on the level.  The ISR
   * re-enters on the next BWE until the transfer runs dry; the drain
   * then wakes the eventwait gate (ra_sdio_mbw_complete), which ends
   * the sequence with the CMD12-free software reset.
   */

  if (priv->mbw && remaining >= RA_SDHI_DMA_BLOCKSIZE)
    {
      uint32_t word;

      ra_sdio_putreg(priv, R_SDHI_SD_INFO2_OFFSET,
                     ~(uint32_t)R_SDHI_SD_INFO2_BWE);

      for (word = 0; word < RA_SDHI_DMA_BLOCKSIZE;
           word += sizeof(uint32_t))
        {
          uint32_t v;

          memcpy(&v, buffer + word, sizeof(uint32_t));
          ra_sdio_putreg(priv, R_SDHI_SD_BUF0_OFFSET, v);
        }

      buffer    += RA_SDHI_DMA_BLOCKSIZE;
      remaining -= RA_SDHI_DMA_BLOCKSIZE;

      priv->buffer    = buffer;
      priv->remaining = remaining;
      priv->mbw_blocks++;

      if (priv->mbw_blocks <= 8 || (priv->mbw_blocks & 0x3ff) == 0)
        {
          mcinfo("MBW block %" PRIu32 " left %zu INFO2 %04" PRIx32 "\n",
                 priv->mbw_blocks, remaining,
                 ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET));
        }

      return;
    }
#endif

  while (remaining > 0 &&
         (ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET) &
          R_SDHI_SD_INFO2_BWE) != 0)
    {
      uint32_t word  = 0;
      size_t   chunk = remaining < sizeof(uint32_t) ?
                       remaining : sizeof(uint32_t);

      memcpy(&word, buffer, chunk);
      ra_sdio_putreg(priv, R_SDHI_SD_BUF0_OFFSET, word);

      buffer    += chunk;
      remaining -= chunk;
    }

  priv->buffer    = buffer;
  priv->remaining = remaining;
}

/****************************************************************************
 * Name: ra_sdio_transfer_end
 *
 * Description:
 *   Retire the PIO transfer: drop the buffer state and re-mask the buffer
 *   request flags.  Called from the ISR when the transfer completes or
 *   errors out.
 *
 ****************************************************************************/

static void ra_sdio_transfer_end(struct ra_sdio_dev_s *priv)
{
#ifdef CONFIG_RA_SDHI1_DMA
  if (priv->dma)
    {
      /* DMA leg teardown (FSP r_sdhi_transfer_end, r_sdhi.c:2652-2665):
       * cancel the channel and leave DMA mode so the buffer requests
       * return to the ACCS interrupt line.
       */

      ra_dmac_stop(RA_SDHI_DMA_CHANNEL);

      ra_sdio_putreg(priv, R_SDHI_SD_DMAEN_OFFSET, 0);
      priv->dma = false;
    }
#endif

  priv->buffer    = NULL;
  priv->remaining = 0;
  priv->reading   = false;

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
  priv->mbw       = false;
#endif

  ra_sdio_modifyreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                    0, R_SDHI_SD_INFO2_MASK_BUFREQ);
}

/****************************************************************************
 * Name: ra_sdio_configwaitints
 *
 * Description:
 *   Atomically store the wait state and program the SD_INFO1_MASK
 *   response/access-end interrupt masks (the kinetis_configwaitints
 *   idiom; the SDHI mask register has no separate enable register, a mask
 *   bit written 0 is the enable).
 *
 ****************************************************************************/

static void ra_sdio_configwaitints(struct ra_sdio_dev_s *priv,
                                   uint32_t waitmasks,
                                   sdio_eventset_t waitevents,
                                   sdio_eventset_t wkupevent)
{
  irqstate_t flags;

  flags = enter_critical_section();
  priv->waitevents = waitevents;
  priv->wkupevent  = wkupevent;
  ra_sdio_modifyreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET,
                    R_SDHI_SD_INFO1_MASK_RSPENDM |
                    R_SDHI_SD_INFO1_MASK_ACENDM,
                    waitmasks);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: ra_sdio_endwait
 *
 * Description:
 *   Terminate an event wait: cancel the watchdog, disarm the wait
 *   interrupts, and wake the waiting task.
 *
 ****************************************************************************/

static void ra_sdio_endwait(struct ra_sdio_dev_s *priv,
                            sdio_eventset_t wkupevent)
{
  /* Cancel the watchdog timeout */

  wd_cancel(&priv->waitwdog);

  /* Disable event-related interrupts and store the wakeup event */

  ra_sdio_configwaitints(priv, 0, 0, wkupevent);

  /* Wake up the waiting thread */

  nxsem_post(&priv->waitsem);
}

/****************************************************************************
 * Name: ra_sdio_eventtimeout
 *
 * Description:
 *   The watchdog timeout set when the event wait started expired without
 *   any waited-for event occurring.
 *
 * Assumptions:
 *   Called from the timer interrupt level.
 *
 ****************************************************************************/

static void ra_sdio_eventtimeout(wdparm_t arg)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)arg;

  DEBUGASSERT((priv->waitevents & SDIOWAIT_TIMEOUT) != 0);

  if ((priv->waitevents & SDIOWAIT_TIMEOUT) != 0)
    {
      mcerr("ERROR: Timeout: waitevents=%02x\n", priv->waitevents);

      ra_sdio_endwait(priv, SDIOWAIT_TIMEOUT);
    }
}

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
/****************************************************************************
 * Name: ra_sdio_mbw_abort
 *
 * Description:
 *   End an open-ended MBW write sequence WITHOUT any bus command.  Both
 *   hardware CMD12 flavors (SEC=1 auto-CMD12 and the STP bit) time out
 *   on RA6M3 silicon; the only documented CMD12-free end of
 *   a sequence is the software reset (SDRST initializes the sequence
 *   state, HM Table 43.4; 43.2.4 issues no CMD12 on an error halt).
 *   SDRST clears CLKEN, CTOP/TOP and the bus width, so SD_CLK_CTRL and
 *   SD_OPTION are restored around the toggle.  Callable from ISR and
 *   task context; no sleeping.
 *
 ****************************************************************************/

static void ra_sdio_mbw_abort(struct ra_sdio_dev_s *priv)
{
  uint32_t clk = ra_sdio_getreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET);
  uint32_t opt = ra_sdio_getreg(priv, R_SDHI_SD_OPTION_OFFSET);

  ra_sdio_putreg(priv, R_SDHI_SOFT_RST_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SOFT_RST_OFFSET, R_SDHI_SOFT_RST_SDRST);

  ra_sdio_putreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET, clk);
  ra_sdio_putreg(priv, R_SDHI_SD_OPTION_OFFSET, opt);

  /* Fresh flag state; every source closed (the next sendcmd re-masks
   * for its own phase).
   */

  ra_sdio_putreg(priv, R_SDHI_SD_INFO1_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET,
                 R_SDHI_SD_INFO1_MASK_ALL);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                 R_SDHI_SD_INFO2_MASK_ALL);
}

/****************************************************************************
 * Name: ra_sdio_mbw_complete
 *
 * Description:
 *   Complete an MBW write from task context after the pump drained the
 *   FIFO (the ISR posts the wait semaphore bare at the drain; this runs
 *   from the eventwait loop).  Under SEC=0 no ACEND exists for the data
 *   phase (HM 43.2.10 raises ACEND for a multi-block write only through
 *   the auto/STP CMD12 or the counted last block, and SEC=0 disables the
 *   count -- confirmed live: CBSY stayed 1 through 290us of idle DAT0).
 *   Completion is therefore: wait for the card to release DAT0 after the
 *   last block's CRC status (sustained SDD0MON high; the card may buffer
 *   the whole request without ever asserting busy), then end the
 *   sequence with the CMD12-free software reset, then wake the waiter.
 *   The mmcsd watchdog bounds the whole window.
 *
 ****************************************************************************/

static void ra_sdio_mbw_complete(struct ra_sdio_dev_s *priv)
{
  uint32_t total = 0;
  uint32_t idle  = 0;

  while (priv->wkupevent == 0 && total < RA_SDHI_MBW_GATE_BUDGET_US)
    {
      if ((ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET) &
           R_SDHI_SD_INFO2_SDD0MON) == 0)
        {
          idle = 0;
        }
      else
        {
          idle += 10;
          if (idle >= RA_SDHI_MBW_IDLE_US)
            {
              break;
            }
        }

      up_udelay(10);
      total += 10;
    }

  /* An ISR error abort ended the wait while we polled: it owns the wake
   * (and ran its own teardown).
   */

  if (priv->wkupevent != 0)
    {
      return;
    }

  mcinfo("MBW done: idle %s after %" PRIu32 "us INFO2 %04" PRIx32
         " ERR_STS1 %08" PRIx32 " ERR_STS2 %08" PRIx32 "\n",
         idle >= RA_SDHI_MBW_IDLE_US ? "yes" : "TIMEOUT", total,
         ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET),
         ra_sdio_getreg(priv, R_SDHI_SD_ERR_STS1_OFFSET),
         ra_sdio_getreg(priv, R_SDHI_SD_ERR_STS2_OFFSET));

  ra_sdio_transfer_end(priv);

  if (idle < RA_SDHI_MBW_IDLE_US)
    {
      /* Card never released DAT0 within the budget: loud abort. */

      mcerr("ERROR: MBW busy-release gate timed out\n");
      ra_sdio_mbw_abort(priv);
      ra_sdio_endwait(priv, SDIOWAIT_ERROR | SDIOWAIT_TIMEOUT);
      return;
    }

  ra_sdio_mbw_abort(priv);
  ra_sdio_endwait(priv, SDIOWAIT_TRANSFERDONE);
}
#endif

/****************************************************************************
 * Name: ra_sdio_interrupt
 *
 * Description:
 *   SDHI access interrupt handler (the FSP sdhimmc_accs_isr role).  The
 *   single ACCS event line carries SD_INFO1 response/access-end events,
 *   SD_INFO2 buffer requests (PIO pump) and error flags.
 *
 ****************************************************************************/

static int ra_sdio_interrupt(int irq, void *context, void *arg)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)arg;
  uint32_t info1;
  uint32_t info2;
  uint32_t processed1;
  uint32_t processed2;
  uint32_t wkupevent = 0;
  bool     dma_owned = false;

#ifdef CONFIG_RA_SDHI1_DMA
  /* DMA transfers must not see the PIO pump: the SDHI flags still mirror
   * the buffer state, and one word moved through SD_BUF0 would corrupt
   * the DMAC stream.
   */

  dma_owned = priv->dma;
#endif

  /* Service the PIO pump first: the buffer request flags are level-held,
   * the pump loops until they self-clear or the transfer runs dry.
   */

  info2 = ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET);

  /* Pump only when the IP is not in an illegal/broken state: touching
   * SD_BUF0 while ILR/ILW/ILA is latched compounds the abort (FSP
   * access_irq_process lets its error path retire the transfer).
   */

  if (priv->buffer != NULL && priv->remaining > 0 && !dma_owned &&
      (info2 & (R_SDHI_SD_INFO2_ILR | R_SDHI_SD_INFO2_ILW |
                R_SDHI_SD_INFO2_ILA)) == 0)
    {
      if (priv->reading)
        {
          if ((info2 & R_SDHI_SD_INFO2_BRE) != 0)
            {
              ra_sdio_receive(priv);
            }
        }
      else if ((info2 & R_SDHI_SD_INFO2_BWE) != 0)
        {
          ra_sdio_transmit(priv);
        }

      /* Every byte moved: retire the buffer request.  The flag is level-
       * held while the buffer has room/data, so leaving it armed would
       * re-fire the access event until ACEND (e.g. for the whole write-
       * busy window after the FIFO has been filled).
       */

      if (priv->remaining == 0)
        {
          ra_sdio_modifyreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                            0, R_SDHI_SD_INFO2_MASK_BUFREQ);

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
          /* MBW write drained: no ACEND exists under SEC=0, so wake the
           * eventwait task bare (no event yet) to run the busy-release
           * gate and the CMD12-free sequence teardown.
           */

          if (priv->mbw && !priv->reading && priv->wkupevent == 0 &&
              priv->waitevents != 0)
            {
              nxsem_post(&priv->waitsem);
            }
#endif
        }
    }
  else
    {
      /* No pump ran: the transfer is retired (buffer==NULL, e.g. after
       * ACEND or after the error abort) or the IP is in an illegal
       * state (the error path below retires it).  Retire the buffer
       * request here too: the SD_STOP abort resets the mask registers
       * to their defaults (BRE/BWE armed) asynchronously, so the
       * entries AFTER the abort must re-mask or the level flag loops
       * the event line forever with nothing to pump.  DMA transfers
       * need this as well: the first BRE edge latches the DMAC request,
       * and closing the masks here keeps the level-held flag from
       * re-firing the access event for the rest of the drain (the
       * in-flight block activation is unaffected -- the request line
       * does not depend on the masks, HM 43.3.3.2).
       */

      ra_sdio_modifyreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                        0, R_SDHI_SD_INFO2_MASK_BUFREQ);
    }

  /* Re-read and clear every processed flag (a flag clears on writing 0 to
   * its bit position, the FSP access_irq_process convention).  Flags whose
   * mask is closed belong to the poll side (waitresponse / RECVRx) and
   * must survive: only clear the flags this entry was allowed to see.
   * The buffer request flags are NOT clearable at all: they are level-
   * held status, retired by the pump + the masks, not by a write.
   */

  info1 = ra_sdio_getreg(priv, R_SDHI_SD_INFO1_OFFSET);
  info2 = ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET);

  processed1 = info1 & (R_SDHI_SD_INFO1_RSPEND | R_SDHI_SD_INFO1_ACEND) &
               ~ra_sdio_getreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET);
  processed2 = info2 & R_SDHI_SD_INFO2_ERROR_MASK &
               ~ra_sdio_getreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET);
  if (processed1 != 0)
    {
      ra_sdio_putreg(priv, R_SDHI_SD_INFO1_OFFSET, ~processed1);
    }

  if (processed2 != 0)
    {
      ra_sdio_putreg(priv, R_SDHI_SD_INFO2_OFFSET, ~processed2);
    }

  /* PIO transfer complete: every byte has been pumped and the card
   * finished the block.  For reads ACEND can precede the final FIFO
   * drain, hence the remaining==0 condition.
   */

  if (priv->buffer != NULL && priv->remaining == 0 &&
      (processed1 & R_SDHI_SD_INFO1_ACEND) != 0)
    {
      ra_sdio_transfer_end(priv);
      wkupevent |= SDIOWAIT_TRANSFERDONE;
    }

  /* Hardware error flags abort any transfer in progress (FSP
   * access_irq_process, r_sdhi.c:1091-1099).
   */

  if ((processed2 & R_SDHI_SD_INFO2_ERROR_MASK) != 0)
    {
      mcerr("ERROR: SDHI%u INFO2 flags: %08" PRIx32 "\n",
            priv->channel, processed2 & R_SDHI_SD_INFO2_ERROR_MASK);

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
      if (priv->mbw)
        {
          /* Latch the write-sequence state before the abort
           * (ERR_STS1/2 clear on the next SD_CMD write,
           * HM 43.2.17/43.2.18).
           */

          mcerr("ERROR: SDPIO_MBW blocks %" PRIu32 " SECCNT %08" PRIx32
                " INFO1 %08" PRIx32 " INFO2 %08" PRIx32
                " ERR_STS1 %08" PRIx32 " ERR_STS2 %08" PRIx32 "\n",
                priv->mbw_blocks,
                ra_sdio_getreg(priv, R_SDHI_SD_SECCNT_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_INFO1_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_ERR_STS1_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_ERR_STS2_OFFSET));
        }
#endif

      if (priv->buffer != NULL)
        {
#ifdef CONFIG_RA_SDHI_SDPIO_MBW
          if (priv->mbw)
            {
              /* No hardware CMD12 on the MBW path (both hardware
               * CMD12 flavors time out on RA6M3 silicon): end the
               * sequence with the software reset instead.
               */

              ra_sdio_mbw_abort(priv);
            }
          else
#endif
            {
              ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET,
                             R_SDHI_SD_STOP_STP);
            }

          ra_sdio_transfer_end(priv);
          wkupevent |= SDIOWAIT_TRANSFERDONE;
        }

      wkupevent |= SDIOWAIT_ERROR;
      if ((processed2 & (R_SDHI_SD_INFO2_RSPTO | R_SDHI_SD_INFO2_DTO)) != 0)
        {
          wkupevent |= SDIOWAIT_TIMEOUT;
        }
    }

  /* Command completion: wake a thread that asked to wait for the response
   * phase through waitenable (mmcsd normally polls instead).
   */

  if ((processed1 & R_SDHI_SD_INFO1_RSPEND) != 0 &&
      (priv->waitevents &
       (SDIOWAIT_CMDDONE | SDIOWAIT_RESPONSEDONE)) != 0)
    {
      ra_sdio_endwait(priv, SDIOWAIT_RESPONSEDONE | wkupevent);
      ra_clear_ir(irq);
      return OK;
    }

  /* Wake the data-phase waiter */

  if (wkupevent != 0 && (priv->waitevents & wkupevent) != 0)
    {
      ra_sdio_endwait(priv, wkupevent);
    }

  ra_clear_ir(irq);
  return OK;
}

/****************************************************************************
 * Name: ra_sdio_reset
 *
 * Description:
 *   Reset the SDHI channel: module clock on, software reset, FSP hw_cfg
 *   defaults, 1-bit bus at the identification clock, pads muxed (FSP
 *   r_sdhi_hw_cfg, r_sdhi.c:1244-1273).
 *
 ****************************************************************************/

static void ra_sdio_reset(struct sdio_dev_s *dev)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  const struct ra_sdhi_pins_s *pins;

  /* Enable clock to the SDHI module */

  ra_sdio_module_start(priv);

  /* Software reset of the SD interface unit */

  ra_sdio_putreg(priv, R_SDHI_SOFT_RST_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SOFT_RST_OFFSET, R_SDHI_SOFT_RST_SDRST);

  /* FSP hw_cfg defaults: automatic clock control off, no SDIO mode, PIO
   * (no DMA), CRC checks on, no byte swapping.
   */

  ra_sdio_putreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET,
                 R_SDHI_SD_CLK_CTRL_DEFAULT);
  ra_sdio_putreg(priv, R_SDHI_SD_DMAEN_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SDIF_MODE_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_EXT_SWAP_OFFSET, 0);

  /* Identification clock (400 kHz cap) and 1-bit bus */

  ra_sdio_clkrate_set(priv, R_SDHI_INIT_MAX_CLOCK_HZ);
  ra_sdio_putreg(priv, R_SDHI_SD_OPTION_OFFSET,
                 R_SDHI_SD_OPTION_DEFAULT |
                 R_SDHI_SD_OPTION_WIDTH_1BIT);

  /* Mask every SD_INFO1 source (FSP open does the same with
   * SDHI_PRV_SD_INFO1_MASK_MASK_ALL, r_sdhi.c:355).  Seeding
   * INFO2_MASK_CMD_SEND here mirrors FSP's per-command write in
   * command_send_no_wait (r_sdhi.c:1140) -- NOT hw_cfg/open; its bits
   * 8/9 arm BRE/BWE, so one benign spurious ISR entry can follow
   * attach until the first sendcmd re-masks with INFO2_MASK_ALL.
   */

  ra_sdio_putreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET,
                 R_SDHI_SD_INFO1_MASK_ALL);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                 R_SDHI_SD_INFO2_MASK_CMD_SEND);

  /* Clear any latched flags */

  ra_sdio_putreg(priv, R_SDHI_SD_INFO1_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_OFFSET, 0);

  /* Mux the routed pads to their SDHI function; the 1 ms delay below
   * supplies the 74 SD clocks with CMD high the card needs after power
   * up (SD spec 6.4.1.1, FSP r_sdhi.c:1265-1267).
   */

  pins = &g_ra_sdhi_family.pins[priv->channel];
  if (pins->clk.port != PORT_INVALID)
    {
      ra_configgpio(pins->clk);
      ra_configgpio(pins->cmd);
      ra_configgpio(pins->dat0);
      ra_configgpio(pins->dat1);
      ra_configgpio(pins->dat2);
      ra_configgpio(pins->dat3);
    }

  up_udelay(1000);

  /* Reset state data */

  priv->waitevents = 0;
  priv->wkupevent  = 0;
  priv->buffer     = NULL;
  priv->remaining  = 0;
  priv->reading    = false;
  priv->appcmd     = false;

#ifdef CONFIG_RA_SDHI1_DMA
  priv->dma = false;
#endif

#ifdef CONFIG_RA_SDHI_SDPIO_MBW
  priv->mbw = false;
#endif

  wd_cancel(&priv->waitwdog);
}

/****************************************************************************
 * Name: ra_sdio_capabilities
 *
 * Description:
 *   Get capabilities of the SDIO driver.  4-bit bus; with
 *   CONFIG_RA_SDHI1_DMA block-multiple transfers are advertised as DMA
 *   capable, with the DMA setup before the write command (DMABEFOREWRITE:
 *   SD_DMAEN may only be written while the IP is idle, HM 43.2.23 note 1,
 *   i.e. the mmcsd sendsetup window).  With CONFIG_RA_SDHI1_HS the SD
 *   high-speed mode is advertised: the core switches the card by CMD6 and
 *   verifies the card's switch status before asking for HS clocking.
 *
 ****************************************************************************/

static sdio_capset_t ra_sdio_capabilities(struct sdio_dev_s *dev)
{
  sdio_capset_t caps = SDIO_CAPS_4BIT;

#ifdef CONFIG_RA_SDHI1_DMA
  caps |= SDIO_CAPS_DMASUPPORTED | SDIO_CAPS_DMABEFOREWRITE;
#endif

#ifdef CONFIG_RA_SDHI1_HS
  caps |= SDIO_CAPS_SD_HS_MODE;
#endif

  return caps;
}

/****************************************************************************
 * Name: ra_sdio_status
 *
 * Description:
 *   Get SDIO status.  The socket has no card-detect switch, so the card
 *   is always reported present and never write protected.
 *
 ****************************************************************************/

static sdio_statset_t ra_sdio_status(struct sdio_dev_s *dev)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  return priv->cdstatus;
}

/****************************************************************************
 * Name: ra_sdio_widebus
 *
 * Description:
 *   Called after ACMD6 changes the card bus width; program the host side
 *   in SD_OPTION (FSP r_sdhi_bus_width_set, r_sdhi.c:1976-1987: the
 *   width field encodes 4 for the 1-bit bus and 0 for 4-bit).
 *
 ****************************************************************************/

static void ra_sdio_widebus(struct sdio_dev_s *dev, bool enable)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  uint32_t width;

  width = enable ? R_SDHI_SD_OPTION_WIDTH_4BIT :
                   R_SDHI_SD_OPTION_WIDTH_1BIT;
  ra_sdio_modifyreg(priv, R_SDHI_SD_OPTION_OFFSET,
                    R_SDHI_SD_OPTION_WIDTH_MASK,
                    width);
}

/****************************************************************************
 * Name: ra_sdio_clock
 *
 * Description:
 *   Enable/disable SD clocking per the upper-half phase (identification,
 *   transfer, disabled).  The HS enum arrives only after the core has
 *   switched the card by CMD6 (mmcsd_sd_highspeed verifies the card took
 *   high speed); CONFIG_RA_SDHI1_HS then serves it at the HS rate.
 *
 ****************************************************************************/

static void ra_sdio_clock(struct sdio_dev_s *dev, enum sdio_clock_e rate)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  switch (rate)
    {
      default:
      case CLOCK_SDIO_DISABLED:       /* Clock is disabled */
        {
          ra_sdio_modifyreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET,
                            R_SDHI_SD_CLK_CTRL_CLKEN |
                            R_SDHI_SD_CLK_CTRL_CLKCTRLEN, 0);
          return;
        }

      case CLOCK_IDMODE:              /* Initial ID mode clocking (<400kHz) */
        {
          ra_sdio_clkrate_set(priv, R_SDHI_INIT_MAX_CLOCK_HZ);
          return;
        }

      case CLOCK_MMC_TRANSFER:        /* MMC normal operation clocking */
      case CLOCK_SD_TRANSFER_1BIT:    /* SD narrow transfer clocking */
      case CLOCK_SD_TRANSFER_4BIT:    /* SD wide transfer clocking */
#ifndef CONFIG_RA_SDHI1_HS
      case CLOCK_SD_TRANSFER_4BIT_HS: /* Not advertised: default speed */
#endif
        {
          ra_sdio_clkrate_set(priv, RA_SDHI_DEFAULT_SPEED_MAX_HZ);
          return;
        }

#ifdef CONFIG_RA_SDHI1_HS
      case CLOCK_SD_TRANSFER_4BIT_HS: /* HS, card switched by CMD6 */
        {
          uint32_t clksel;

          ra_sdio_clkrate_set(priv, RA_SDHI_HIGH_SPEED_MAX_HZ);

          /* Bench evidence: the divisor actually in force
           * (0x01 = /4 = 30 MHz).
           */

          clksel = ra_sdio_getreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET) &
                   R_SDHI_SD_CLK_CTRL_CLKSEL_MASK;
          mcinfo("HS clock: CLKSEL=0x%lx\n", (unsigned long)clksel);
          return;
        }
#endif
    }
}

/****************************************************************************
 * Name: ra_sdio_attach
 *
 * Description:
 *   Attach the SDHI access interrupt (IELSR slot soft-allocated in the
 *   family irq header) and enable it at the NVIC.
 *
 ****************************************************************************/

static int ra_sdio_attach(struct sdio_dev_s *dev)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  int ret;

#ifdef CONFIG_RA_SDHI1_DMA
  /* Claim DMAC channel 0 for SDHI1 before the access line: the data
   * activation rides ICU.DELSRn (no IELSR slot), the DMAC0_INT transfer-
   * end event takes the pinned slot (ra6m3_irq.h).
   */

  ret = ra_dmac_channel_request(RA_SDHI_DMA_CHANNEL, EVENT_SDHIMMC1_DMA_REQ,
                                DMAC0_INT - RA_IRQ_FIRST, 0);
  if (ret != OK)
    {
      return ret;
    }
#endif

  ret = irq_attach(SDHI1_ACCS, ra_sdio_interrupt, priv);
  if (ret == OK)
    {
      /* Route the access event into the soft-allocated IELSR slot and
       * enable it (the ra_glcdc_initialize idiom).
       */

      putreg32(EVENT_SDHIMMC1_ACCS, R_ICU_IELSR(SDHI1_ACCS - RA_IRQ_FIRST));

      /* Keep every source masked here; the send/recv setup paths and
       * waitenable arm exactly what the pending phase needs.
       */

      ra_sdio_putreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET,
                     R_SDHI_SD_INFO1_MASK_ALL);
      ra_sdio_putreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                     R_SDHI_SD_INFO2_MASK_CMD_SEND);
      up_enable_irq(SDHI1_ACCS);
    }

  return ret;
}

/****************************************************************************
 * Name: ra_sdio_sendcmd
 *
 * Description:
 *   Send the SD command (FSP r_sdhi_command_send_no_wait, r_sdhi.c:1127-
 *   1150).  RSPTP=0 normal mode: the response type auto-decodes from
 *   ACMD+CMDIDX, so only the index and the ACMD branch go into SD_CMD.
 *   The mmcsd stack always issues CMD55 immediately before an application
 *   command; track that to select the ACMD branch of the decode table.
 *
 *   Response completion stays on the poll path (waitresponse), so the
 *   RSPEND interrupt stays masked here and the pending transfer-phase
 *   masks (ACEND from waitenable, BRE/BWE from recv/sendsetup) are left
 *   untouched.
 *
 ****************************************************************************/

static int ra_sdio_sendcmd(struct sdio_dev_s *dev, uint32_t cmd,
                           uint32_t arg)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  uint32_t cmdidx;
  uint32_t word;
  int ret;

  cmdidx = (cmd & MMCSD_CMDIDX_MASK) >> MMCSD_CMDIDX_SHIFT;
  word   = (cmdidx & R_SDHI_SD_CMD_CMDIDX_MASK) |
           R_SDHI_SD_CMD_RSPTP_NORMAL;
  if (priv->appcmd)
    {
      word |= R_SDHI_SD_CMD_ACMD;
    }

  /* Normal mode (RSPTP=0) auto-decodes the data phase from the command
   * index; CMDTP/CMDRW would be invalid here (HM 43.2.1 SD_CMD note 2).
   */

  priv->appcmd = (cmdidx == 55);

  /* Verify the card has released DAT0 and no command sequence is running
   * (covers R1b busy from select/switch commands).
   */

  ret = ra_sdio_wait_for_device(priv);
  if (ret != OK)
    {
      return ret;
    }

  /* Clear the flag registers.  The response phase is fully poll-driven:
   * every INFO2 source (errors, ILA, BRE/BWE) is masked (HM 43.3.7.1a-b
   * order; arming anything here lets the ISR consume flags the poll side
   * waits for).  The data-phase masks are armed where each phase starts:
   * BRE in the waitresponse swap (reads), BWE in sendsetup (writes -- the
   * mmcsd core calls sendsetup only AFTER the write command's response).
   */

  ra_sdio_putreg(priv, R_SDHI_SD_INFO1_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET,
                 R_SDHI_SD_INFO1_MASK_ALL);

#ifdef CONFIG_RA_SDHI1_DMA
  /* DMA: FSP command_send_no_wait programs INFO2_MASK_CMD_SEND (0x7c80)
   * here -- this safe pre-command window is where the buffer request
   * masks open and arm the DMA request path (HM 43.2.13 note 1); the
   * mask then stays untouched for the whole data phase.
   */

  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                 priv->dma ? R_SDHI_SD_INFO2_MASK_CMD_SEND :
                             R_SDHI_SD_INFO2_MASK_ALL);
#else
  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                 R_SDHI_SD_INFO2_MASK_ALL);
#endif

  /* Enable the clock output (automatic control) for this command */

  ra_sdio_modifyreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET, 0,
                    R_SDHI_SD_CLK_CTRL_AUTO);

  /* Argument halves first (SD_ARG = arg[15:0], SD_ARG1 = arg[31:16],
   * r_sdhi.c:1146-1147), then the command word starts the transfer.
   */

  ra_sdio_putreg(priv, R_SDHI_SD_ARG_OFFSET, arg & 0xffff);
  ra_sdio_putreg(priv, R_SDHI_SD_ARG1_OFFSET, arg >> 16);
  ra_sdio_putreg(priv, R_SDHI_SD_CMD_OFFSET, word);
  return OK;
}

/****************************************************************************
 * Name: ra_sdio_recvsetup
 *
 * Description:
 *   Prepare the receive path for a card-to-host transfer (called before
 *   the data command).  The CONFIG_RA_SDHI1_DMA block-multiple gate arms
 *   the DMAC; anything else stores the buffer state for the PIO pump.
 *
 ****************************************************************************/

static int ra_sdio_recvsetup(struct sdio_dev_s *dev, uint8_t *buffer,
                             size_t nbytes)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  DEBUGASSERT(priv != NULL && buffer != NULL && nbytes > 0);

#ifdef CONFIG_RA_SDHI1_DMA
  /* Block-multiple READ of an aligned buffer: arm the DMAC for the whole
   * sequence (FSP r_sdhi_transfer_read mirror, r_sdhi.c:2526-2579).  FSP
   * order step-for-step: mask both buffer requests, set SD_DMAEN, then
   * arm the channel (SD_BUF0 fixed source, buffer destination, 4-byte
   * words).  TRANSFER_MODE_BLOCK: one request activation drains one
   * block (DMCRA words), DMCRB counts the blocks, DTIE fires once after
   * the last one; BRE re-asserts per filled buffer, so the activations
   * pace with the card.  (Multi-block WRITES do not take this path:
   * under SEC=1 their DMA request line does not re-assert post-R1 on
   * this silicon -- see ra_sdio_sendsetup.)
   */

  if ((nbytes & (RA_SDHI_DMA_BLOCKSIZE - 1)) == 0 &&
      ((uintptr_t)buffer & 3) == 0)
    {
      int ret;

      priv->buffer    = buffer;
      priv->remaining = nbytes;
      priv->reading   = true;
      priv->dma       = true;

      ra_sdio_modifyreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                        0, R_SDHI_SD_INFO2_MASK_BUFREQ);
      ra_sdio_putreg(priv, R_SDHI_SD_DMAEN_OFFSET, R_SDHI_SD_DMAEN_DMAEN);

      ret = ra_dmac_setup(RA_SDHI_DMA_CHANNEL,
                          priv->base + R_SDHI_SD_BUF0_OFFSET,
                          (uint32_t)buffer, 2, RA_DMAC_MODE_BLOCK,
                          (uint16_t)(RA_SDHI_DMA_BLOCKSIZE >> 2),
                          (uint16_t)(nbytes / RA_SDHI_DMA_BLOCKSIZE),
                          RA_DMAC_FIXED_SOURCE, ra_sdio_dma_complete, priv);
      if (ret == OK)
        {
          /* Transfer geometry (FSP r_sdhi_read_write_common,
           * r_sdhi.c:1720-1739; the setup runs pre-command where HM
           * 43.2.4/43.2.5 permit it).  Multi-block sets SD_STOP.SEC +
           * SD_SECCNT: the IP then issues the terminating CMD12 itself
           * after the count (HM 43.3.8).  Per-block DMA requests need no
           * masks: they fire on BRE/BWE while SD_DMAEN is 1 (HM
           * 43.3.3.2), so the post-edge retire stays per HM 43.2.13
           * note 1.
           */

          if (nbytes > RA_SDHI_DMA_BLOCKSIZE)
            {
              ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET,
                             R_SDHI_SD_STOP_SEC);
              ra_sdio_putreg(priv, R_SDHI_SD_SECCNT_OFFSET,
                             nbytes / RA_SDHI_DMA_BLOCKSIZE);
            }
          else
            {
              ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, 0);
            }

          ra_sdio_putreg(priv, R_SDHI_SD_SIZE_OFFSET,
                         RA_SDHI_DMA_BLOCKSIZE);
          return OK;
        }

      /* Roll the SDHI side back to PIO (mmcsd does not fall back to
       * recvsetup when dmarecvsetup fails).
       */

      priv->dma = false;
      ra_sdio_putreg(priv, R_SDHI_SD_DMAEN_OFFSET, 0);
      ra_sdio_modifyreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                        R_SDHI_SD_INFO2_MASK_BUFREQ, 0);
    }
#endif

  /* PIO transfer geometry.  Multi-block: SEC=1 + SD_SECCNT terminate the
   * sequence with the IP's automatic CMD12, which is what raises ACEND
   * for the PIO pump; single-block keeps SD_STOP clear (no auto CMD12).
   * SD_SIZE is the per-block size.
   */

  if (nbytes > RA_SDHI_DMA_BLOCKSIZE)
    {
      ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, R_SDHI_SD_STOP_SEC);
      ra_sdio_putreg(priv, R_SDHI_SD_SECCNT_OFFSET,
                     nbytes / RA_SDHI_DMA_BLOCKSIZE);
      ra_sdio_putreg(priv, R_SDHI_SD_SIZE_OFFSET,
                     RA_SDHI_DMA_BLOCKSIZE);
    }
  else
    {
      ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, 0);
      ra_sdio_putreg(priv, R_SDHI_SD_SIZE_OFFSET, nbytes);
    }

  /* Save the receive buffer state for the ISR.  The BRE interrupt is
   * NOT armed here: the buffer request stays masked through the command
   * response phase (sendcmd masks everything for reads; waitresponse
   * arms BRE after RSPEND is consumed).  Arming earlier lets the ISR
   * pump fire on the transfer-open BRE level while the command sequence
   * is still busy (CBSY) and the buffer is empty -- ILR.
   *
   * The WRITE direction mirrors this in sendsetup's BWE comment.
   */

  priv->buffer    = buffer;
  priv->remaining = nbytes;
  priv->reading   = true;
  return OK;
}

/****************************************************************************
 * Name: ra_sdio_sendsetup
 *
 * Description:
 *   Prepare the transmit path for a host-to-card transfer (called after
 *   the write command in the PIO flow, before it under DMABEFOREWRITE).
 *   Arms the BWE buffer request interrupt in the PIO case; the
 *   CONFIG_RA_SDHI1_DMA block-multiple gate arms the DMAC instead.
 *
 ****************************************************************************/

static int ra_sdio_sendsetup(struct sdio_dev_s *dev,
                             const uint8_t *buffer, size_t nbytes)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  DEBUGASSERT(priv != NULL && buffer != NULL && nbytes > 0);

#ifdef CONFIG_RA_SDHI1_DMA
  /* SINGLE aligned 512-byte write: the silicon-proven DMA preload -- the
   * channel fires when sendcmd opens the buffer masks (CMD_SEND window).
   * Multi-block writes do NOT take this path: under SD_STOP.SEC=1 the
   * write DMA request line does not (re-)assert reliably (measured on
   * RA6M3 silicon: pre-command activations stall mid-fill, post-R1
   * armed channels see no request), and no reference stack has
   * ever exercised the FSP DMA multi-block write flow on real hardware.
   * Multi-block writes run on the PIO pump with SEC=1 instead (see the
   * PIO tail below).
   */

  if (nbytes == RA_SDHI_DMA_BLOCKSIZE && ((uintptr_t)buffer & 3) == 0)
    {
      priv->buffer    = (uint8_t *)buffer;
      priv->remaining = nbytes;
      priv->reading   = false;
      priv->dma       = true;

      ra_sdio_modifyreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                        0, R_SDHI_SD_INFO2_MASK_BUFREQ);
      ra_sdio_putreg(priv, R_SDHI_SD_DMAEN_OFFSET, R_SDHI_SD_DMAEN_DMAEN);

      ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, 0);
      ra_sdio_putreg(priv, R_SDHI_SD_SIZE_OFFSET,
                     RA_SDHI_DMA_BLOCKSIZE);

      if (ra_dmac_setup(RA_SDHI_DMA_CHANNEL, (uint32_t)buffer,
                        priv->base + R_SDHI_SD_BUF0_OFFSET,
                        2, RA_DMAC_MODE_BLOCK,
                        (uint16_t)(RA_SDHI_DMA_BLOCKSIZE >> 2), 1,
                        RA_DMAC_FIXED_DEST,
                        ra_sdio_dma_complete, priv) == OK)
        {
          return OK;
        }

      /* Roll the SDHI side back to PIO (mmcsd does not fall back to
       * sendsetup when dmasendsetup fails).
       */

      priv->dma = false;
      ra_sdio_putreg(priv, R_SDHI_SD_DMAEN_OFFSET, 0);
      ra_sdio_modifyreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                        R_SDHI_SD_INFO2_MASK_BUFREQ, 0);
    }
#endif

  /* PIO transfer geometry.  Multi-block: SEC=1 + SD_SECCNT terminate the
   * sequence with the IP's automatic CMD12, which is what raises ACEND
   * for the PIO pump; single-block keeps SD_STOP clear (no auto CMD12).
   * SD_SIZE is the per-block size; the pump paces itself on BWE per free
   * 512-byte buffer (HM 43.2.19: SD_BUF0 is two 512-byte buffers).
   */

  if (nbytes > RA_SDHI_DMA_BLOCKSIZE)
    {
#ifdef CONFIG_RA_SDHI_SDPIO_MBW
      /* MBW: open-ended write.  SEC=0 keeps the IP from issuing its
       * terminating CMD12 -- both hardware CMD12 flavors time out on
       * RA6M3 silicon, and SEC=1 IS the counted auto-CMD12 mode
       * (HM 43.2.4).  SD_SECCNT is loaded but inert under SEC=0 (kept
       * for the error latch); the data phase ends via the card's CMD23
       * count, or the core's manual sendcmd CMD12 for non-CMD23 cards.
       * The sequence end itself is the CMD12-free software reset in
       * ra_sdio_mbw_complete.  The pump runs the HM 43.3.9.1e per-block
       * protocol (see ra_sdio_transmit).
       */

      ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, 0);
      ra_sdio_putreg(priv, R_SDHI_SD_SECCNT_OFFSET,
                     nbytes / RA_SDHI_DMA_BLOCKSIZE);
      ra_sdio_putreg(priv, R_SDHI_SD_SIZE_OFFSET,
                     RA_SDHI_DMA_BLOCKSIZE);
      priv->mbw = true;
#else
      ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, R_SDHI_SD_STOP_SEC);
      ra_sdio_putreg(priv, R_SDHI_SD_SECCNT_OFFSET,
                     nbytes / RA_SDHI_DMA_BLOCKSIZE);
      ra_sdio_putreg(priv, R_SDHI_SD_SIZE_OFFSET,
                     RA_SDHI_DMA_BLOCKSIZE);
#endif
    }
  else
    {
      ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, 0);
      ra_sdio_putreg(priv, R_SDHI_SD_SIZE_OFFSET, nbytes);
    }

  priv->buffer    = (uint8_t *)buffer;
  priv->remaining = nbytes;
  priv->reading   = false;

#ifdef CONFIG_RA_SDHI1_DMA
  /* DMA build, multi-block write: the PIO pump stays DISARMED -- this
   * path is silicon-blocked, not a working fallback.  DMABEFOREWRITE
   * puts this call pre-CMD25, and a pump under SEC=1 trips ILW at BOTH
   * arm points measured on RA6M3 silicon: filling pre-command (here)
   * and filling post-R1 when the waitresponse swap opens MASK_WRITE --
   * the IP enforces a single-buffer write window whose BWE negation
   * lags the block boundary (HM 43.2.19), so the post-response arming
   * point holds for SEC=0 single writes only.  Single-block writes
   * never reach this tail (the DMA preload returns earlier); a
   * multi-block write request cannot pump its data and fails.
   */

  if (nbytes <= RA_SDHI_DMA_BLOCKSIZE)
#endif
    {
      /* Arm the BWE pump.  The mmcsd core runs sendsetup AFTER the write
       * command's response (sendcmd/waitresponse see buffer==NULL for
       * writes), so this is the first point where the FIFO source exists.
       * BWE is level-held at idle, so the pump fires as soon as the mask is
       * open and fills the FIFO while the card waits for the data (HM
       * single-block-write step e: INFO2_MASK=0x7d80, write SD_SIZE bytes on
       * BWE; the ISR retires the request once remaining==0, so the card's
       * programming-busy window stays interrupt-silent).  ACEND is already
       * armed by the waitenable call that precedes this one.
       */

      ra_sdio_putreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                     R_SDHI_SD_INFO2_MASK_WRITE);
    }

  return OK;
}

/****************************************************************************
 * Name: ra_sdio_dma_complete
 *
 * Description:
 *   DMACn_INT transfer-end callback (DTIE).  Reads: the FSP read flow
 *   completes on the transfer end, not on ACEND (access_irq_process
 *   retires only writes there), so retire and wake the waiter here.
 *   Writes: the FIFO is filled; clear the pump bookkeeping so the
 *   PIO-identical ACEND leg retires the transfer.
 *
 * Assumptions:
 *   Runs in interrupt context.
 *
 ****************************************************************************/

#ifdef CONFIG_RA_SDHI1_DMA
static void ra_sdio_dma_complete(void *arg)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)arg;

  if (priv->reading)
    {
      ra_sdio_transfer_end(priv);

      if ((priv->waitevents & SDIOWAIT_TRANSFERDONE) != 0)
        {
          ra_sdio_endwait(priv, SDIOWAIT_TRANSFERDONE);
        }
    }
  else
    {
      /* One block of the buffer is now in a free SD_BUF0 buffer; the
       * next one is loaded by the ISR re-arm on the next BWE edge (see
       * ra_sdio_interrupt).  remaining counts the unfilled bytes; the
       * ACEND leg completes the transfer when it reaches 0.
       */

      if (priv->remaining >= RA_SDHI_DMA_BLOCKSIZE)
        {
          priv->remaining -= RA_SDHI_DMA_BLOCKSIZE;

          if (priv->remaining > 0)
            {
              /* Multi-block write: load the next 512-byte buffer.  The
               * SDHI request line re-asserts per free buffer (HM
               * 43.3.3.2), so the one-block activation paces itself with
               * the card draining the other buffer (HM 43.2.19: SD_BUF0
               * is two 512-byte buffers).
               */

              priv->buffer += RA_SDHI_DMA_BLOCKSIZE;
              ra_dmac_setup(RA_SDHI_DMA_CHANNEL, (uint32_t)priv->buffer,
                            priv->base + R_SDHI_SD_BUF0_OFFSET,
                            2, RA_DMAC_MODE_BLOCK,
                            (uint16_t)(RA_SDHI_DMA_BLOCKSIZE >> 2), 1,
                            RA_DMAC_FIXED_DEST,
                            ra_sdio_dma_complete, priv);
            }
        }
    }
}
#endif

/****************************************************************************
 * Name: ra_sdio_dmarecvsetup / ra_sdio_dmasendsetup
 *
 * Description:
 *   The DMA setup ops of the sdio_dev_s interface.  The DMA eligibility
 *   gate (and the PIO fallback for everything that does not fit it)
 *   lives inside recvsetup/sendsetup, because mmcsd does not fall back
 *   to the PIO ops when these fail (mmcsd_readsingle cancels on error).
 *
 ****************************************************************************/

#ifdef CONFIG_SDIO_DMA
static int ra_sdio_dmarecvsetup(struct sdio_dev_s *dev, uint8_t *buffer,
                                size_t nbytes)
{
  return ra_sdio_recvsetup(dev, buffer, nbytes);
}

static int ra_sdio_dmasendsetup(struct sdio_dev_s *dev,
                                const uint8_t *buffer, size_t nbytes)
{
  return ra_sdio_sendsetup(dev, buffer, nbytes);
}
#endif

/****************************************************************************
 * Name: ra_sdio_cancel
 *
 * Description:
 *   Cancel the data transfer setup of recvsetup/sendsetup.
 *
 ****************************************************************************/

static int ra_sdio_cancel(struct sdio_dev_s *dev)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  /* Abort the transfer sequence, retire the buffer state and clear the
   * latched flags.
   */

  ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, R_SDHI_SD_STOP_STP);
  ra_sdio_transfer_end(priv);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO1_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SD_INFO2_OFFSET, 0);
  ra_sdio_putreg(priv, R_SDHI_SD_STOP_OFFSET, 0);

  wd_cancel(&priv->waitwdog);
  return OK;
}

/****************************************************************************
 * Name: ra_sdio_waitresponse
 *
 * Description:
 *   Poll-wait for the response end flag of the last command (the
 *   kinetis_waitresponse role; FSP r_sdhi_wait_for_event polls the same
 *   flag with a 10 ms budget).  SD_INFO2 error flags surface as
 *   -ETIMEDOUT (response/data timeout) or -EIO.  On success the phase
 *   swaps to the data phase: ACEND unmasked (the FSP access_irq_process
 *   mask dance, r_sdhi.c:1078-1090).
 *
 ****************************************************************************/

static int ra_sdio_waitresponse(struct sdio_dev_s *dev, uint32_t cmd)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  clock_t start;
  clock_t elapsed;
  uint32_t info1;
  uint32_t info2;
  uint32_t errors;
  int ret = OK;

  if ((cmd & MMCSD_RESPONSE_MASK) == MMCSD_NO_RESPONSE)
    {
      /* Nothing to wait for (e.g. CMD0); the next command's DAT0 poll
       * covers the line state.
       */

      return OK;
    }

  start = clock_systime_ticks();

  for (; ; )
    {
      info1 = ra_sdio_getreg(priv, R_SDHI_SD_INFO1_OFFSET);
      info2 = ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET);

      /* Errors win over RSPEND: the IP sets INFO1.RSPEND together with
       * INFO2.RSPTO when the response wait terminates with no card
       * response, so RSPEND alone is not success (FSP access_irq_process
       * checks the error flags first).
       */

      errors = info2 & R_SDHI_SD_INFO2_ERROR_MASK;
      if (errors != 0)
        {
          mcerr("ERROR: cmd %08" PRIx32 " flags: %08" PRIx32 "\n",
                cmd, errors);
          ret = (errors & R_SDHI_SD_INFO2_RSPTO) != 0 ?
                -ETIMEDOUT : -EIO;
          break;
        }

      if ((info1 & R_SDHI_SD_INFO1_RSPEND) != 0)
        {
          break;
        }

      elapsed = clock_systime_ticks() - start;
      if (elapsed >= RA_SDHI_CMDTIMEOUT)
        {
          mcerr("ERROR: Timeout cmd: %08" PRIx32
                " INFO1: %08" PRIx32 " INFO2: %08" PRIx32
                " CMD: %08" PRIx32 " CLK: %08" PRIx32
                " STOP: %08" PRIx32 " SIZE: %08" PRIx32
                " OPT: %08" PRIx32 " IM1: %08" PRIx32
                " IM2: %08" PRIx32 "\n",
                cmd, info1, info2,
                ra_sdio_getreg(priv, R_SDHI_SD_CMD_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_CLK_CTRL_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_STOP_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_SIZE_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_OPTION_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET),
                ra_sdio_getreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET));
          ret = -ETIMEDOUT;
          break;
        }
    }

  /* Clear only the consumed RSPEND.  Error flags stay set for the
   * RECVRx latch (kinetis_recvshortcrc reads them there); the next
   * sendcmd clears the registers anyway.
   */

  info1 &= R_SDHI_SD_INFO1_RSPEND;
  if (info1 != 0)
    {
      ra_sdio_putreg(priv, R_SDHI_SD_INFO1_OFFSET, ~info1);
    }

  /* Data phase only when a transfer is armed: swap the response poll to
   * the data-phase event set (mask RSPEND, unmask ACEND) and re-arm the
   * ISR error path.  Response-only commands stay silent and poll-driven.
   */

  if (ret == OK && priv->buffer != NULL)
    {
      /* Swap to the data phase: mask RSPEND, arm ACEND (FSP
       * access_irq_process, r_sdhi.c:1078-1090) and arm exactly the
       * transfer direction's buffer request.  RSPEND is consumed, so a
       * BRE/BWE already set fires the ISR immediately and the pump runs
       * with the response flags retired; arming any earlier (recvsetup)
       * fires the pump during the busy response phase -> ILR.
       */

      ra_sdio_modifyreg(priv, R_SDHI_SD_INFO1_MASK_OFFSET,
                        R_SDHI_SD_INFO1_MASK_RSPENDM |
                        R_SDHI_SD_INFO1_MASK_ACENDM,
                        R_SDHI_SD_INFO1_MASK_RSPENDM);

#ifdef CONFIG_RA_SDHI1_DMA
      if (priv->dma)
        {
          /* DMA: INFO2_MASK was already programmed to the data-phase
           * value (CMD_SEND) by sendcmd in the safe pre-command window
           * (FSP command_send_no_wait order); do not rewrite it here --
           * writes in the RSPEND transition window proved unreliable
           * (measured on RA6M3 silicon).  The buffer request masks do
           * not gate the DMA request line (HM 43.3.3.2); HM 43.2.23
           * note 2 asks for them closed while DMAEN=1, which is what
           * the ISR retire keeps.
           */

          return ret;
        }
#endif

      ra_sdio_putreg(priv, R_SDHI_SD_INFO2_MASK_OFFSET,
                     priv->reading ? R_SDHI_SD_INFO2_MASK_READ :
                                     R_SDHI_SD_INFO2_MASK_WRITE);
    }

  return ret;
}

/* Name: ra_sdio_rsp_error
 *
 * Description:
 *   Consume-time check shared by the response latches: the waitresponse
 *   timeout/CRCE flags stay set until here (kinetis_recvshortcrc reads
 *   CTOE/CCE at the same point).  RSPTO means the card never responded
 *   (e.g. CMD1 on an SD card); anything else in the error mask is EIO.
 *
 * Returned Value:
 *   OK, or -ETIMEDOUT / -EIO.
 *
 ****************************************************************************/

static int ra_sdio_rsp_error(struct ra_sdio_dev_s *priv)
{
  uint32_t errors = ra_sdio_getreg(priv, R_SDHI_SD_INFO2_OFFSET) &
                    R_SDHI_SD_INFO2_ERROR_MASK;

  if (errors == 0)
    {
      return OK;
    }

  mcerr("ERROR: response flags: %08" PRIx32 "\n", errors);
  return (errors & R_SDHI_SD_INFO2_RSPTO) != 0 ? -ETIMEDOUT : -EIO;
}

/****************************************************************************
 * Name: ra_sdio_recvshortcrc / ra_sdio_recvlong / ra_sdio_recvshort
 *
 * Description:
 *   Return the response payload latched in the SD_RSP10..76 registers.
 *
 *   R1/R1b/R6 (48-bit): SD_RSP10 holds the 32-bit card status/argument
 *   field.
 *
 *   R2 (136-bit CID/CSD): SD_RSP76..SD_RSP10 hold the payload words of
 *   CSD[127:96]..CSD[31:0]; each response word starts 8 positions low
 *   (start/transmission bits precede the payload), so shifting left by 8
 *   rebuilds the CSD word the mmcsd stack decodes (FSP r_sdhi_csd_save,
 *   r_sdhi.c:1760-1764; zephyr sdhc_renesas_ra.c:506-513 is the worked
 *   shift example).
 *
 ****************************************************************************/

static int ra_sdio_recvshortcrc(struct sdio_dev_s *dev, uint32_t cmd,
                                uint32_t *rshort)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  int ret;

  DEBUGASSERT(rshort != NULL);

  *rshort = ra_sdio_getreg(priv, R_SDHI_SD_RSP10_OFFSET);
  ret = ra_sdio_rsp_error(priv);
  return ret;
}

static int ra_sdio_recvlong(struct sdio_dev_s *dev, uint32_t cmd,
                            uint32_t rlong[4])
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  uint32_t rsp10;
  uint32_t rsp32;
  uint32_t rsp54;
  uint32_t rsp76;
  int ret;

  DEBUGASSERT(rlong != NULL);

  rsp10 = ra_sdio_getreg(priv, R_SDHI_SD_RSP10_OFFSET);
  rsp32 = ra_sdio_getreg(priv, R_SDHI_SD_RSP32_OFFSET);
  rsp54 = ra_sdio_getreg(priv, R_SDHI_SD_RSP54_OFFSET);
  rsp76 = ra_sdio_getreg(priv, R_SDHI_SD_RSP76_OFFSET);

  ret = ra_sdio_rsp_error(priv);

  rlong[0] = (rsp76 << 8) | (rsp54 >> 24);
  rlong[1] = (rsp54 << 8) | (rsp32 >> 24);
  rlong[2] = (rsp32 << 8) | (rsp10 >> 24);
  rlong[3] = rsp10 << 8;
  return ret;
}

static int ra_sdio_recvshort(struct sdio_dev_s *dev, uint32_t cmd,
                             uint32_t *rshort)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  DEBUGASSERT(rshort != NULL);

  /* R3/R7 payload (OCR, IF_COND); the CRC field of R3 is not checked */

  *rshort = ra_sdio_getreg(priv, R_SDHI_SD_RSP10_OFFSET);
  return ra_sdio_rsp_error(priv);
}

/* MMC/SDIO responses not supported */

static int ra_sdio_recvnotimpl(struct sdio_dev_s *dev, uint32_t cmd,
                               uint32_t *rnotimpl)
{
  return -ENOSYS;
}

/****************************************************************************
 * Name: ra_sdio_waitenable
 *
 * Description:
 *   Enable a set of SDIO wait events (called before eventwait).  Transfer
 *   waits arm ACEND here; the buffer requests arm through
 *   recvsetup/sendsetup.  Response waits would arm RSPEND, but mmcsd
 *   polls responses through waitresponse instead.
 *
 ****************************************************************************/

static void ra_sdio_waitenable(struct sdio_dev_s *dev,
                               sdio_eventset_t eventset, uint32_t timeout)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  uint32_t waitmasks = 0;

  /* Disarm everything first */

  ra_sdio_configwaitints(priv, 0, 0, 0);

  /* A mask bit written 1 disables the source.  A TRANSFERDONE wait arms
   * ACEND (mask bit clear) and keeps RSPEND masked; a response wait is
   * the mirror image.  Data commands re-arm the same set in the
   * waitresponse swap, so the state below also matches the post-command
   * window before the data phase starts.
   */

  if ((eventset & SDIOWAIT_TRANSFERDONE) != 0)
    {
      waitmasks |= R_SDHI_SD_INFO1_MASK_RSPENDM;
    }

  if ((eventset & (SDIOWAIT_CMDDONE | SDIOWAIT_RESPONSEDONE)) != 0)
    {
      waitmasks |= R_SDHI_SD_INFO1_MASK_ACENDM;
    }

  ra_sdio_configwaitints(priv, waitmasks, eventset, 0);

  /* Start the watchdog if the wait includes a timeout */

  if ((priv->waitevents & SDIOWAIT_TIMEOUT) != 0)
    {
      int delay;
      int ret;

      if (timeout == 0)
        {
          /* Corner case: immediate timeout */

          priv->wkupevent = SDIOWAIT_TIMEOUT;
          return;
        }

      delay = MSEC2TICK(timeout);
      ret   = wd_start(&priv->waitwdog, delay,
                       ra_sdio_eventtimeout, (wdparm_t)priv);
      if (ret < 0)
        {
          mcerr("ERROR: wd_start failed: %d\n", ret);
        }
    }
}

/****************************************************************************
 * Name: ra_sdio_eventwait
 *
 * Description:
 *   Wait for one of the enabled events (or the timeout).
 *
 ****************************************************************************/

static sdio_eventset_t ra_sdio_eventwait(struct sdio_dev_s *dev)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;
  sdio_eventset_t wkupevent = 0;
  int ret;

  DEBUGASSERT((priv->waitevents != 0 && priv->wkupevent == 0) ||
              (priv->waitevents == 0 && priv->wkupevent != 0));

  /* The event may have completed before we got here; the semaphore count
   * and the stored wkupevent cover that race (waitenable armed the events
   * before the triggering action).
   */

  for (; ; )
    {
#ifdef CONFIG_RA_SDHI_SDPIO_MBW
      /* MBW write drained by the pump: the data phase has no ACEND under
       * SEC=0, so the task side gates on the card's busy release and
       * ends the sequence (ra_sdio_mbw_complete ends the wait itself).
       */

      if (priv->mbw && !priv->reading && priv->remaining == 0 &&
          priv->buffer != NULL && priv->wkupevent == 0)
        {
          ra_sdio_mbw_complete(priv);
        }
#endif

      ret = nxsem_wait_uninterruptible(&priv->waitsem);
      if (ret < 0)
        {
          wd_cancel(&priv->waitwdog);
          return SDIOWAIT_ERROR;
        }

      wkupevent = priv->wkupevent;
      if (wkupevent != 0)
        {
          break;
        }
    }

  /* Disable event-related interrupts */

  ra_sdio_configwaitints(priv, 0, 0, 0);

  return wkupevent;
}

/****************************************************************************
 * Name: ra_sdio_callbackenable / ra_sdio_registercallback
 *
 * Description:
 *   Media-change callbacks.  There is no card-detect source on this slot
 *   (the card is always present), so the registration is stored but
 *   nothing fires it.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_WORKQUEUE
static void ra_sdio_callbackenable(struct sdio_dev_s *dev,
                                   sdio_eventset_t eventset)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  priv->cbevents = eventset;
}
#endif

#ifdef CONFIG_SCHED_HPWORK
static int ra_sdio_registercallback(struct sdio_dev_s *dev,
                                    worker_t callback, void *arg)
{
  struct ra_sdio_dev_s *priv = (struct ra_sdio_dev_s *)dev;

  priv->callback = callback;
  priv->cbarg    = arg;
  priv->cbevents = 0;
  return OK;
}
#endif

/****************************************************************************
 * Name: ra_sdio_maxrequest
 *
 * Description:
 *   Advertise the FSP transfer bound: SD_SECCNT accepts at most 0x10000
 *   blocks per request (FSP asserts sector_count <= 0x10000,
 *   r_sdhi.c:461).  The DMA arm carries the block count in 16 bits
 *   (1..0xFFFF): a 0x10000-block request fails ra_dmac_setup() and runs
 *   on the PIO path instead, which serves the full bound.
 *
 ****************************************************************************/

static size_t ra_sdio_maxrequest(struct sdio_dev_s *dev)
{
  return (size_t)0x10000 * 512;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_sdio_initialize
 *
 * Description:
 *   Initialize one SDHI channel for use with the upper-level MMC/SD
 *   driver: fill the state from the family table, reset the hardware and
 *   hand back the sdio_dev_s interface.
 *
 * Input Parameters:
 *   channel - A number identifying the SDHI channel to use.
 *
 * Returned Value:
 *   On success, a pointer to the RA SDIO device interface is returned.
 *   NULL is returned on any failure.
 *
 ****************************************************************************/

FAR struct sdio_dev_s *ra_sdio_initialize(int channel)
{
  struct ra_sdio_dev_s *priv;

  if (channel < 0 ||
      channel >= g_ra_sdhi_family.nchannels ||
      (g_ra_sdhi_family.valid_mask & (1u << channel)) == 0)
    {
      mcerr("ERROR: No such SDHI channel: %d\n", channel);
      return NULL;
    }

  priv = &g_sdiodev[channel];
  priv->dev       = g_sdioops;
  priv->channel   = channel;
  priv->base      = g_ra_sdhi_family.bases[channel];
  priv->mstp_mask = g_ra_sdhi_family.mstp_masks[channel];
  priv->pclk      = g_ra_sdhi_family.pclk;
  priv->min_div_shift = g_ra_sdhi_family.min_div_shift;

  /* The socket has no card-detect pin: the card is always present */

  priv->cdstatus  = SDIO_STATUS_PRESENT;

  /* One-time event wait primitives */

  nxsem_init(&priv->waitsem, 0, 0);
  nxmutex_init(&priv->dev.mutex);

  ra_sdio_reset(&priv->dev);
  return &priv->dev;
}

#endif /* CONFIG_RA_SDHI */
