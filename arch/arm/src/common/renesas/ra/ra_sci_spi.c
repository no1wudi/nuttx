/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_sci_spi.c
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
 * SCI clock-synchronous mode used as an SPI master, polled only.
 *
 * The SCI has no SMR.SMIF bit on RA6M3; SPI transfers run in clock
 * synchronous mode (SMR.CM=1, SCR.CKE=00 on-chip baud generator) with
 * SPMR.CKPH/CKPOL shaping the edges, exactly as the FSP SCI-SPI driver
 * does (zephyr hal r_sci_spi.c:508,516,541-558).
 *
 * Register facts cited against zephyr modules/hal/renesas
 * drivers/ra/fsp/src/r_sci_spi/r_sci_spi.c and zephyr/ra/portable
 * src/rp_sci_spi/rp_sci_spi.c (FSP/RP below).
 *
 * Baud: SCLK = PCLKA / (4^(cks+1) * (BRR+1)); 2MHz @ PCLKA 120MHz gives
 * CKS=0, BRR=14 (FSP R_SCI_SPI_CalculateBitrate :421-484). FSP caps the
 * driver at 2.5MHz (zephyr spi_renesas_ra_sci.c:266-267); we clamp the
 * same way.
 *
 * Chip select is a GPIO (P308 on rtt_hmi), driven in select() with a 1ms
 * settle after each edge (andelf port precedent, zephyr rw007 driver
 * :71,:786-789).  No IELSR/NVIC/DTC: all exchanges poll SSR.TDRE/RDRF
 * per byte and SSR.TEND at frame end (RP StartTransferPolling :129-143,
 * write_one_byte :186-196, read_one_byte :208-218, EndTransferPolling
 * :156-172).
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/mutex.h>
#include <nuttx/spi/spi.h>
#include <nuttx/debug.h>

#include <arch/board/board.h>

#include "chip.h"
#include "arm_internal.h"

#include "hardware/ra_sci.h"
#include "hardware/ra_mstp.h"
#include "hardware/ra_system.h"
#include "ra_gpio.h"
#include "ra_sci_spi.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* FSP caps the SCI-SPI driver at 2.5MHz (zephyr spi_renesas_ra_sci.c:193) */

#define RA_SCI_SPI_MAX_FREQ        2500000

/* Default bus clock until setfrequency(): the rtt_hmi RW007 design point */

#define RA_SCI_SPI_DEFAULT_FREQ    2000000

/* Per-flag poll bound in exchange: a wedged bus fails instead of
 * hanging.  Sized to cover a full 8-bit frame at the slowest probe
 * rate (2MHz: 8 bits = 4us) with a large margin for polling overhead.
 */

#define RA_SCI_SPI_POLL_LIMIT      200000

/* SCMR value: FSP base (2 << CHR1) | BCP2 | reserved 0x62 (FSP
 * r_sci_spi.c:18,:510) plus SDIR for MSB-first (:565):
 * 0x80|0x20|0x08|0x62 = 0xEA
 */

#define RA_SCI_SPI_SCMR_VALUE      (R_SCI_SCMR_BCP2 | (2U << 4) | \
                                    R_SCI_SCMR_SDIR | 0x62)

/* FCR: FIFO disabled (FM=0), RSTRG/RTRG per the FSP init flow
 * (FSP :582-584).  R_SCI_FCR_RSTRG_MASK is an unshifted field mask
 * (0x0f at R_SCI_FCR_RSTRG_SHIFT 12); shift it, or FM (bit 0) turns on.
 */

#define RA_SCI_SPI_FCR_VALUE       ((R_SCI_FCR_RSTRG_MASK << R_SCI_FCR_RSTRG_SHIFT) | \
                                    (8U << R_SCI_FCR_RTRG_SHIFT))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ra_sci_spidev_s
{
  struct spi_dev_s spidev;      /* Must be first (see spi_dev_s) */
  mutex_t lock;                 /* Bus mutual exclusion */
  bool       initialized;       /* lock initialized */
  uint32_t   base;              /* SCI register base address */
  uint32_t   mstp;              /* MSTPCRB module-stop bit */
  uint8_t    cks;               /* SMR.CKS divider select */
  uint8_t    brr;               /* BRR divider */
  uint8_t    mode;              /* Requested SPI mode (enum spi_mode_e) */
  int        nbits;             /* Requested word size */
  uint32_t   freq;              /* Requested SCLK frequency */
  bool       configured;        /* Registers programmed */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int ra_sci_spi_lock(struct spi_dev_s *dev, bool lock);
static void ra_sci_spi_select(struct spi_dev_s *dev, uint32_t devid,
                              bool selected);
static uint32_t ra_sci_spi_setfrequency(struct spi_dev_s *dev,
                                        uint32_t frequency);
static void ra_sci_spi_setmode(struct spi_dev_s *dev, enum spi_mode_e mode);
static void ra_sci_spi_setbits(struct spi_dev_s *dev, int nbits);
static uint8_t ra_sci_spi_status(struct spi_dev_s *dev, uint32_t devid);
static uint32_t ra_sci_spi_send(struct spi_dev_s *dev, uint32_t wd);
static int ra_sci_spi_exchange(struct spi_dev_s *dev,
                               FAR const void *txbuffer,
                               FAR void *rxbuffer, size_t nwords);
#ifdef CONFIG_SPI_EXCHANGE
static int ra_sci_spi_exchangeseqs(struct spi_dev_s *dev,
                                   FAR struct spi_sequence_s *seqs,
                                   size_t nseqs, FAR void **cookie);
static int ra_sci_spi_cancelseqs(struct spi_dev_s *dev, FAR void *cookie);
#else
static int ra_sci_spi_sndblock(struct spi_dev_s *dev,
                               FAR const void *buffer, size_t nwords);
static int ra_sci_spi_recvblock(struct spi_dev_s *dev, FAR void *buffer,
                                size_t nwords);
#endif
static int ra_sci_spi_registercallback(struct spi_dev_s *dev,
                                       spi_mediachange_t callback,
                                       void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct spi_ops_s g_ra_sci_spi_ops =
{
  .lock               = ra_sci_spi_lock,
  .select             = ra_sci_spi_select,
  .setfrequency       = ra_sci_spi_setfrequency,
#ifdef CONFIG_SPI_DELAY_CONTROL
  .setdelay           = NULL,
#endif
  .setmode            = ra_sci_spi_setmode,
  .setbits            = ra_sci_spi_setbits,
#ifdef CONFIG_SPI_HWFEATURES
  .hwfeatures         = NULL,
#endif
  .status             = ra_sci_spi_status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata            = NULL,
#endif
  .send               = ra_sci_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange           = ra_sci_spi_exchange,
  .exchangeseqs       = ra_sci_spi_exchangeseqs,
  .cancelseqs         = ra_sci_spi_cancelseqs,
#else
  .sndblock           = ra_sci_spi_sndblock,
  .recvblock          = ra_sci_spi_recvblock,
#endif
  .registercallback   = ra_sci_spi_registercallback,
};

/* One SCI3 SPI master (R3 scope; more channels would need a device list) */

static struct ra_sci_spidev_s g_ra_sci_spi3dev;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_sci_spi_in / ra_sci_spi_out
 ****************************************************************************/

static inline uint8_t ra_sci_spi_in(struct ra_sci_spidev_s *priv,
                                    unsigned int offset)
{
  return getreg8(priv->base + offset);
}

static inline void ra_sci_spi_out(struct ra_sci_spidev_s *priv,
                                  unsigned int offset, uint8_t value)
{
  putreg8(value, priv->base + offset);
}

/****************************************************************************
 * Name: ra_sci_spi_waitflag
 *
 * Description:
 *   Poll SSR until the given flag reads as set.  Returns OK or -ETIMEDOUT.
 *
 ****************************************************************************/

static int ra_sci_spi_waitflag(struct ra_sci_spidev_s *priv, uint8_t flag)
{
  uint32_t tries = RA_SCI_SPI_POLL_LIMIT;

  while ((ra_sci_spi_in(priv, R_SCI_SSR_OFFSET) & flag) == 0)
    {
      if (--tries == 0)
        {
          return -ETIMEDOUT;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: ra_sci_spi_bitrate
 *
 * Description:
 *   Pick SMR.CKS / BRR so SCLK = PCLKA / (4^(cks+1) * (brr+1)) is the
 *   largest value <= freq (FSP R_SCI_SPI_CalculateBitrate :421-484,
 *   use_mddr=false branch: brr is rounded up so the actual rate never
 *   exceeds the request; MDDR modulation is not used).
 *
 ****************************************************************************/

static void ra_sci_spi_bitrate(uint32_t freq, uint8_t *cks, uint8_t *brr)
{
  uint32_t pclk = RA_PCKA_FREQUENCY;
  uint8_t c;
  uint8_t b = 255;

  for (c = 0; c < 4; c++)
    {
      uint32_t divisor = (1UL << (2 * (c + 1))) * freq;

      b = (uint8_t)((pclk + divisor - 1) / divisor) - 1;
      if (b <= 255)
        {
          break;
        }
    }

  if (c == 4)
    {
      /* Below the lowest achievable rate: use the slowest divider */

      c = 3;
      b = 255;
    }

  *cks = c;
  *brr = b;
}

/****************************************************************************
 * Name: ra_sci_spi_config
 *
 * Description:
 *   Program the SCI registers for SPI master mode.  Call with TE/RE clear.
 *   Sequence mirrors FSP r_sci_spi_hw_config :569-602 (cite per step).
 *
 ****************************************************************************/

static int ra_sci_spi_config(struct ra_sci_spidev_s *priv)
{
  uint8_t smr;
  uint8_t spmr;

  /* Pins: peripheral function, MSB/edge shaping done in registers */

  ra_configgpio(GPIO_SCI3_SCK);
  ra_configgpio(GPIO_SCI3_MISO);
  ra_configgpio(GPIO_SCI3_MOSI);

  /* Release the module clock (PRCR discipline, ra_lowputc.c:202) */

  putreg16((R_SYSTEM_PRCR_PRKEY_VALUE | R_SYSTEM_PRCR_PRC1), R_SYSTEM_PRCR);
  modifyreg32(R_MSTP_MSTPCRB, priv->mstp, 0);
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE, R_SYSTEM_PRCR);

  /* TE and RE must be 0 to write the other registers (FSP :571-573;
   * TE/RE can only be written while both are 0, FSP :699-701)
   */

  ra_sci_spi_out(priv, R_SCI_SCR_OFFSET, 0);

  /* Dummy SSR read clears a latched RX overflow (FSP :575-577), then
   * write TDRE|TEND set per the FSP init flow (:579-580) - SSR status
   * flags clear on a 0-write, so writing 1s leaves them set
   */

  ra_sci_spi_in(priv, R_SCI_SSR_OFFSET);
  ra_sci_spi_out(priv, R_SCI_SSR_OFFSET, R_SCI_SSR_TDRE | R_SCI_SSR_TEND);

  /* FIFO off with the FSP trigger settings (FSP :582-584) */

  putreg16(RA_SCI_SPI_FCR_VALUE, priv->base + R_SCI_FCR_OFFSET);

  /* SMR: CM=1 (clock synchronous) + CKS divider (FSP :508,:516); CKE=00
   * (on-chip baud generator, master) is the SCR reset value
   */

  smr = R_SCI_SMR_CM | (uint8_t)priv->cks;
  ra_sci_spi_out(priv, R_SCI_SMR_OFFSET, smr);

  /* SCMR: MSB first via SDIR, fixed value per FSP (:510,:565) */

  ra_sci_spi_out(priv, R_SCI_SCMR_OFFSET, RA_SCI_SPI_SCMR_VALUE);

  /* BRR + settle pause (FSP note at :418: wait >=1 bit time
   * after loading BRR before transferring)
   */

  ra_sci_spi_out(priv, R_SCI_BRR_OFFSET, priv->brr);
  up_mdelay(1);

  /* MDDR modulation unused; SEMR = 0 (no BRME) (FSP :512-519,:591) */

  ra_sci_spi_out(priv, R_SCI_MDDR_OFFSET, 0xff);
  ra_sci_spi_out(priv, R_SCI_SEMR_OFFSET, 0);

  /* SPMR edge mapping (FSP :541-558).  SCI CKPOL semantics are inverted
   * vs the SPI name: CKPH=0 needs CKPOL=1 for CPOL=0, etc.  Mode 0:
   * CKPH=1, CKPOL=0.
   */

  switch (priv->mode)
    {
      case SPIDEV_MODE0:
        spmr = R_SCI_SPMR_CKPH;
        break;
      case SPIDEV_MODE1:
        spmr = R_SCI_SPMR_CKPOL;
        break;
      case SPIDEV_MODE2:
        spmr = R_SCI_SPMR_CKPH | R_SCI_SPMR_CKPOL;
        break;
      default:
        spmr = 0;
        break;
    }

  ra_sci_spi_out(priv, R_SCI_SPMR_OFFSET, spmr);

  /* Unused registers to reset values (FSP :596-602) */

  ra_sci_spi_out(priv, R_SCI_SNFR_OFFSET, 0);
  ra_sci_spi_out(priv, R_SCI_SIMR1_OFFSET, 0);
  ra_sci_spi_out(priv, R_SCI_SIMR2_OFFSET, 0);
  ra_sci_spi_out(priv, R_SCI_SIMR3_OFFSET, 0);
  ra_sci_spi_out(priv, R_SCI_CDR_OFFSET, 0);
  ra_sci_spi_out(priv, R_SCI_DCCR_OFFSET, R_SCI_DCCR_IDSEL);
  ra_sci_spi_out(priv, R_SCI_SPTR_OFFSET, R_SCI_SPTR_SPB2DT);

  /* SCR stays 0 here: each exchange opens/closes its TE|RE session so the
   * TEND frame guard is meaningful (RP :129-143,:156-172)
   */

  priv->configured = true;
  return OK;
}

/****************************************************************************
 * Name: ra_sci_spi_lock
 ****************************************************************************/

static int ra_sci_spi_lock(struct spi_dev_s *dev, bool lock)
{
  struct ra_sci_spidev_s *priv = (struct ra_sci_spidev_s *)dev;
  int ret = OK;

  if (lock)
    {
      ret = nxmutex_lock(&priv->lock);
    }
  else
    {
      nxmutex_unlock(&priv->lock);
    }

  return ret;
}

/****************************************************************************
 * Name: ra_sci_spi_select
 *
 * Description:
 *   GPIO chip select (P308, active low).  1ms settle on each edge, matching
 *   the andelf/zephyr CS delay (zephyr rw007 driver :71,:786-789).
 *
 ****************************************************************************/

static void ra_sci_spi_select(struct spi_dev_s *dev, uint32_t devid,
                              bool selected)
{
  struct ra_sci_spidev_s *priv = (struct ra_sci_spidev_s *)dev;

  DEBUGASSERT(priv != NULL);

  if (selected)
    {
      ra_gpiowrite(GPIO_RW007_CS, false);
      up_mdelay(1);
    }
  else
    {
      up_mdelay(1);
      ra_gpiowrite(GPIO_RW007_CS, true);
    }
}

/****************************************************************************
 * Name: ra_sci_spi_setfrequency
 ****************************************************************************/

static uint32_t ra_sci_spi_setfrequency(struct spi_dev_s *dev,
                                        uint32_t frequency)
{
  struct ra_sci_spidev_s *priv = (struct ra_sci_spidev_s *)dev;

  DEBUGASSERT(priv != NULL);

  if (frequency > RA_SCI_SPI_MAX_FREQ)
    {
      frequency = RA_SCI_SPI_MAX_FREQ;
    }

  if (frequency == 0)
    {
      frequency = RA_SCI_SPI_DEFAULT_FREQ;
    }

  if (frequency != priv->freq)
    {
      ra_sci_spi_bitrate(frequency, &priv->cks, &priv->brr);
      priv->freq = frequency;
      priv->configured = false;
    }

  return priv->freq;
}

/****************************************************************************
 * Name: ra_sci_spi_setmode
 *
 * Description:
 *   Record the requested mode.  Only SPIDEV_MODE0 is accepted; other modes
 *   are rejected at the next exchange (the ops signature returns void).
 *
 ****************************************************************************/

static void ra_sci_spi_setmode(struct spi_dev_s *dev, enum spi_mode_e mode)
{
  struct ra_sci_spidev_s *priv = (struct ra_sci_spidev_s *)dev;

  DEBUGASSERT(priv != NULL);

  if ((uint8_t)mode != priv->mode)
    {
      priv->mode = (uint8_t)mode;
      priv->configured = false;
    }
}

/****************************************************************************
 * Name: ra_sci_spi_setbits
 *
 * Description:
 *   Record the requested word size.  Only 8-bit frames exist in SCI
 *   clock-synchronous SPI use (zephyr spi_renesas_ra_sci.c:180-183);
 *   other sizes are rejected at the next exchange.
 *
 ****************************************************************************/

static void ra_sci_spi_setbits(struct spi_dev_s *dev, int nbits)
{
  struct ra_sci_spidev_s *priv = (struct ra_sci_spidev_s *)dev;

  DEBUGASSERT(priv != NULL);

  if (nbits != priv->nbits)
    {
      priv->nbits = nbits;
      priv->configured = false;
    }
}

/****************************************************************************
 * Name: ra_sci_spi_status
 ****************************************************************************/

static uint8_t ra_sci_spi_status(struct spi_dev_s *dev, uint32_t devid)
{
  return 0;
}

/****************************************************************************
 * Name: ra_sci_spi_session
 *
 * Description:
 *   Open (enable=true) or close (enable=false) a TE|RE transfer session.
 *   On close, wait for the last frame to leave the shift register
 *   (SSR.TEND) first (RP EndTransferPolling :160-172).
 *
 ****************************************************************************/

static void ra_sci_spi_session(struct ra_sci_spidev_s *priv, bool enable)
{
  uint8_t scr;

  if (enable)
    {
      /* TE must always be on while receiving; RE without TE stalls the SCI
       * (FSP :762-765).  Set both together.
       */

      scr = ra_sci_spi_in(priv, R_SCI_SCR_OFFSET);
      ra_sci_spi_out(priv, R_SCI_SCR_OFFSET, scr | R_SCI_SCR_TE |
                                            R_SCI_SCR_RE);
    }
  else
    {
      if (ra_sci_spi_waitflag(priv, R_SCI_SSR_TEND) != OK)
        {
          spiinfo("TEND wait timed out; forcing session close\n");
        }

      scr = ra_sci_spi_in(priv, R_SCI_SCR_OFFSET);
      ra_sci_spi_out(priv, R_SCI_SCR_OFFSET, scr & (uint8_t)~(R_SCI_SCR_TE |
                                                            R_SCI_SCR_RE));
    }
}

/****************************************************************************
 * Name: ra_sci_spi_transfer
 *
 * Description:
 *   Byte-polled full-duplex transfer: wait TDRE, write TDR (dummy 0x00
 *   when no tx buffer), wait RDRF, read RDR (RP :186-213,:239-273).
 *   Ends with the TEND frame guard and an SSR error check.
 *
 ****************************************************************************/

static int ra_sci_spi_transfer(struct ra_sci_spidev_s *priv,
                               FAR const uint8_t *txbuffer,
                               FAR uint8_t *rxbuffer, size_t nwords)
{
  size_t i;
  int ret;

  ra_sci_spi_session(priv, true);

  for (i = 0; i < nwords; i++)
    {
      ret = ra_sci_spi_waitflag(priv, R_SCI_SSR_TDRE);
      if (ret != OK)
        {
          goto errout;
        }

      ra_sci_spi_out(priv, R_SCI_TDR_OFFSET,
                     (txbuffer != NULL) ? txbuffer[i] : 0);

      ret = ra_sci_spi_waitflag(priv, R_SCI_SSR_RDRF);
      if (ret != OK)
        {
          goto errout;
        }

      if (rxbuffer != NULL)
        {
          rxbuffer[i] = ra_sci_spi_in(priv, R_SCI_RDR_OFFSET);
        }
      else
        {
          /* RDR must still be read to advance the receiver */

          ra_sci_spi_in(priv, R_SCI_RDR_OFFSET);
        }
    }

  /* Frame guard: last byte left the shift register */

  ra_sci_spi_session(priv, false);

  if ((ra_sci_spi_in(priv, R_SCI_SSR_OFFSET) &
       (R_SCI_SSR_ORER | R_SCI_SSR_FER | R_SCI_SSR_PER)) != 0)
    {
      /* Error flags clear on 0-write; report this transfer as failed */

      ra_sci_spi_out(priv, R_SCI_SSR_OFFSET,
                     ra_sci_spi_in(priv, R_SCI_SSR_OFFSET) &
                     (uint8_t)~(R_SCI_SSR_ORER | R_SCI_SSR_FER |
                                R_SCI_SSR_PER));
      return -EIO;
    }

  return OK;

errout:
  ra_sci_spi_session(priv, false);

  /* Clear latched error flags so the next transfer starts clean
   * (flags clear on a 0-write)
   */

  ra_sci_spi_out(priv, R_SCI_SSR_OFFSET,
                 ra_sci_spi_in(priv, R_SCI_SSR_OFFSET) &
                 (uint8_t)~(R_SCI_SSR_ORER | R_SCI_SSR_FER |
                            R_SCI_SSR_PER));
  return ret;
}

/****************************************************************************
 * Name: ra_sci_spi_exchange
 ****************************************************************************/

static int ra_sci_spi_exchange(struct spi_dev_s *dev,
                               FAR const void *txbuffer, FAR void *rxbuffer,
                               size_t nwords)
{
  struct ra_sci_spidev_s *priv = (struct ra_sci_spidev_s *)dev;
  int ret;

  DEBUGASSERT(priv != NULL);

  if (nwords == 0)
    {
      return OK;
    }

  /* Only the settings the R3 design accepts survive here */

  if (priv->mode != (uint8_t)SPIDEV_MODE0 || priv->nbits != 8)
    {
      return -EINVAL;
    }

  if (!priv->configured)
    {
      ra_sci_spi_bitrate(priv->freq, &priv->cks, &priv->brr);
      ret = ra_sci_spi_config(priv);
      if (ret != OK)
        {
          return ret;
        }
    }

  return ra_sci_spi_transfer(priv, (FAR const uint8_t *)txbuffer,
                             (FAR uint8_t *)rxbuffer, nwords);
}

/****************************************************************************
 * Name: ra_sci_spi_send
 ****************************************************************************/

static uint32_t ra_sci_spi_send(struct spi_dev_s *dev, uint32_t wd)
{
  uint8_t tx = (uint8_t)wd;
  uint8_t rx = 0;

  ra_sci_spi_exchange(dev, &tx, &rx, 1);
  return (uint32_t)rx;
}

/****************************************************************************
 * Name: ra_sci_spi_sndblock / ra_sci_spi_recvblock
 *
 * Description:
 *   Block wrappers used when CONFIG_SPI_EXCHANGE is disabled.
 *
 ****************************************************************************/

#ifndef CONFIG_SPI_EXCHANGE
static int ra_sci_spi_sndblock(struct spi_dev_s *dev,
                               FAR const void *buffer, size_t nwords)
{
  return ra_sci_spi_exchange(dev, buffer, NULL, nwords);
}

static int ra_sci_spi_recvblock(struct spi_dev_s *dev, FAR void *buffer,
                                size_t nwords)
{
  return ra_sci_spi_exchange(dev, NULL, buffer, nwords);
}
#else
static int ra_sci_spi_exchangeseqs(struct spi_dev_s *dev,
                                   FAR struct spi_sequence_s *seqs,
                                   size_t nseqs, FAR void **cookie)
{
  return -ENOTTY;
}

static int ra_sci_spi_cancelseqs(struct spi_dev_s *dev, FAR void *cookie)
{
  return -ENOTTY;
}
#endif

/****************************************************************************
 * Name: ra_sci_spi_registercallback
 ****************************************************************************/

static int ra_sci_spi_registercallback(struct spi_dev_s *dev,
                                       spi_mediachange_t callback, void *arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_sci_spi_register
 ****************************************************************************/

FAR struct spi_dev_s *ra_sci_spi_register(int bus)
{
  struct ra_sci_spidev_s *priv = &g_ra_sci_spi3dev;

  if (bus != 3)
    {
      return NULL;
    }

  if (!priv->initialized)
    {
      nxmutex_init(&priv->lock);
      priv->initialized = true;
    }

  if (priv->spidev.ops == NULL)
    {
      priv->spidev.ops = &g_ra_sci_spi_ops;
      priv->base       = R_SCI3_BASE;
      priv->mstp       = R_MSTP_MSTPCRB_SCI3;
      priv->mode       = (uint8_t)SPIDEV_MODE0;
      priv->nbits      = 8;
      priv->configured = false;

      ra_sci_spi_bitrate(RA_SCI_SPI_DEFAULT_FREQ, &priv->cks, &priv->brr);
      priv->freq = RA_SCI_SPI_DEFAULT_FREQ;

      /* CS output, pre-driven inactive (high) via the PFS default */

      ra_configgpio(GPIO_RW007_CS);
    }

  spiinfo("sci3 spi master: %u Hz, cks %u, brr %u\n",
          (unsigned int)priv->freq, priv->cks, priv->brr);

  return &priv->spidev;
}
