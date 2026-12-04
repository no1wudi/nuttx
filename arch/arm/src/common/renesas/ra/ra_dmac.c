/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_dmac.c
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
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ****************************************************************************/

/* DMA controller driver, shared by the RA families.  Everything that
 * differs per family (channel count, register bases, the shared DMAC/DTC
 * module-stop bit, the DELSR activation register and the DMACn_INT
 * transfer-end events) is data in one g_ra_dmac_family table, assembled
 * below from the family hardware headers.  Register semantics mirror the
 * proven Renesas FSP r_dmac.c; the register-write order follows the
 * hardware "Register setting procedure" (see ra_dmac_setup).
 *
 * Activation model: the DMA request rides ICU.DELSRn, a private
 * per-channel event selector that consumes no IELSR/NVIC slot; only the
 * DMACn_INT transfer-end event needs one caller-supplied IELSR slot.
 * DELSRn.IR (request-status flag) must never be written as 1, so every
 * DELSR write carries bit 16 clear - which is also how a stale flag is
 * cleared.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "chip.h"
#include "ra_dmac.h"
#include "ra_icu.h"
#include "hardware/ra_dmac.h"
#include "hardware/ra_icu.h"
#include "hardware/ra_mstp.h"
#include "hardware/ra_system.h"

#ifdef CONFIG_RA6M3_FAMILY
#  include "hardware/ra6m3_dmac.h"
#  include "hardware/ra6m3_icu.h"
#endif

#ifdef CONFIG_RA_DMAC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_RA6M3_FAMILY
#  define RA_DMAC_CHANNELS   RA6M3_DMAC_CHANNELS
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_RA6M3_FAMILY

/* RA6M3 family table: 8 channels at 0x40005000 + 0x40*n; activation via
 * ICU.DELSRn (BSP_FEATURE_DMAC_HAS_DELSR=0, bsp_feature.h:234); DMAC and
 * DTC share the MSTPCRA bit 22 module stop (bsp_module_stop.h
 * BSP_MSTP_BIT_FSP_IP_DMAC/DTC).  Repeat-block mode does not exist on
 * this IP (BSP_FEATURE_DMAC_HAS_REPEAT_BLOCK_MODE=0).
 */

static const uint32_t g_ra6m3_dmac_bases[RA6M3_DMAC_CHANNELS] =
{
  R_DMAC0_BASE, R_DMAC1_BASE, R_DMAC2_BASE, R_DMAC3_BASE,
  R_DMAC4_BASE, R_DMAC5_BASE, R_DMAC6_BASE, R_DMAC7_BASE
};

static const uint32_t g_ra6m3_dmac_int_events[RA6M3_DMAC_CHANNELS] =
{
  EVENT_DMAC0_INT, EVENT_DMAC1_INT, EVENT_DMAC2_INT, EVENT_DMAC3_INT,
  EVENT_DMAC4_INT, EVENT_DMAC5_INT, EVENT_DMAC6_INT, EVENT_DMAC7_INT
};

static const struct ra_dmac_family_s g_ra_dmac_family =
{
  .nchannels    = RA6M3_DMAC_CHANNELS,
  .mstp_reg     = R_SYSTEM_MSTPCRA,
  .mstp_mask    = R_MSTP_MSTPCRA_DMAC_DTC,
  .dmast_reg    = RA6M3_DMAC_DMA_BASE,
  .delsr_base   = RA6M3_DMAC_DELSR_BASE,
  .bases        = g_ra6m3_dmac_bases,
  .int_events   = g_ra6m3_dmac_int_events
};

#endif /* CONFIG_RA6M3_FAMILY */

/* One state struct per DMAC channel; ra_dmac_channel_request() fills it
 * from the family table and the caller arguments.
 */

static struct ra_dmach_s g_dmach[RA_DMAC_CHANNELS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dmac_module_start
 *
 * Description:
 *   Release the DMAC (and DTC) from module stop, guarded by the PRCR
 *   write key.  All channels share one bit, so the release is done once
 *   per boot and simply re-done (no-op) on every later request.
 *
 ****************************************************************************/

static void dmac_module_start(void)
{
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE | R_SYSTEM_PRCR_PRC1, R_SYSTEM_PRCR);
  modifyreg32(g_ra_dmac_family.mstp_reg, g_ra_dmac_family.mstp_mask, 0);
  getreg32(g_ra_dmac_family.mstp_reg);
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE, R_SYSTEM_PRCR);
}

/****************************************************************************
 * Name: dmac_disable
 *
 * Description:
 *   Detach the activation source and stop the channel (FSP
 *   r_dmac_prv_disable, hardware "Register setting procedure" step 1).
 *   Every DELSR write leaves the IR flag clear: writing 1 to it is
 *   prohibited.
 *
 ****************************************************************************/

static void dmac_disable(struct ra_dmach_s *priv)
{
  putreg32(0, g_ra_dmac_family.delsr_base + priv->channel * 4);
  putreg8(0, priv->base + R_DMAC_DMCNT_OFFSET);
  putreg32(priv->activation_event,
           g_ra_dmac_family.delsr_base + priv->channel * 4);
  putreg8(0, priv->base + R_DMAC_DMREQ_OFFSET);
}

/****************************************************************************
 * Name: ra_dmac_isr
 *
 * Description:
 *   DMACn_INT transfer-end ISR (FSP dmac_int_isr shape): clear the IELSR
 *   slot IR flag (write-0 discipline), run the callback, then re-enable
 *   transfers while DMCRB > 0 (block mode continues after each per-block
 *   escape; DMCRB is 0 in normal mode).
 *
 ****************************************************************************/

static int ra_dmac_isr(int irq, void *context, void *arg)
{
  struct ra_dmach_s *priv = (struct ra_dmach_s *)arg;

  ra_clear_ir(irq);

  if (priv->callback != NULL)
    {
      priv->callback(priv->arg);
    }

  if (getreg32(priv->base + R_DMAC_DMCRB_OFFSET) > 0)
    {
      putreg8(R_DMAC_DMCNT_DTE, priv->base + R_DMAC_DMCNT_OFFSET);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_dmac_channel_request
 ****************************************************************************/

int ra_dmac_channel_request(int ch, uint32_t activation_event,
                            uint8_t ielsr_slot, int ipl)
{
  struct ra_dmach_s *priv;
  int irq;

  if (ch < 0 || (unsigned)ch >= g_ra_dmac_family.nchannels)
    {
      dmaerr("ERROR: No such DMAC channel: %d\n", ch);
      return -ENODEV;
    }

  priv = &g_dmach[ch];
  if (priv->open)
    {
      return -EBUSY;
    }

  if (ielsr_slot >= RA_IRQ_NEXTINT)
    {
      return -EINVAL;
    }

  /* Release the shared module stop, then set the DMAST master enable
   * (FSP writes both at open, r_dmac.c:175-177; DMAST stays set).
   */

  dmac_module_start();
  putreg8(1, g_ra_dmac_family.dmast_reg + R_DMA_DMAST_OFFSET);

  /* Pre-set the activation source (DELSR write keeps the IR flag clear;
   * ra_dmac_setup() rewrites it per the register-setting procedure).
   */

  putreg32(activation_event,
           g_ra_dmac_family.delsr_base + (unsigned)ch * 4);

  /* Route the DMACn_INT transfer-end event into the caller-supplied IELSR
   * slot and attach the ISR: attach first, clear any stale slot IR flag,
   * then enable the NVIC line (ra_glcdc.c board-fixed-slot idiom).
   */

  irq = RA_IRQ_FIRST + ielsr_slot;
  irq_attach(irq, ra_dmac_isr, priv);
  putreg32(g_ra_dmac_family.int_events[ch], R_ICU_IELSR(ielsr_slot));
  ra_clear_ir(irq);
  up_enable_irq(irq);

#ifdef CONFIG_ARCH_IRQPRIO
  up_prioritize_irq(irq, ipl);
#endif

  priv->channel          = (uint8_t)ch;
  priv->base             = g_ra_dmac_family.bases[ch];
  priv->activation_event = activation_event;
  priv->irqslot          = ielsr_slot;
  priv->ipl              = (uint8_t)ipl;
  priv->mode             = 0;
  priv->callback         = NULL;
  priv->arg              = NULL;
  priv->open             = true;

  dmainfo("DMAC channel %d: event %08" PRIx32 ", IELSR slot %u\n",
          ch, activation_event, ielsr_slot);
  return OK;
}

/****************************************************************************
 * Name: ra_dmac_setup
 ****************************************************************************/

int ra_dmac_setup(int ch, uint32_t src, uint32_t dst, uint8_t size_log2,
                  uint8_t mode, uint16_t count, uint16_t blocks,
                  uint8_t fixed_side, ra_dmac_callback_t callback,
                  void *arg)
{
  struct ra_dmach_s *priv;
  uint32_t dmcra;
  uint32_t dmcrb;
  uint16_t dmtmd;
  uint16_t dmamd;
  uint8_t  dmint;

  if (ch < 0 || (unsigned)ch >= g_ra_dmac_family.nchannels)
    {
      return -ENODEV;
    }

  priv = &g_dmach[ch];
  if (!priv->open)
    {
      return -ENODEV;
    }

  if (size_log2 > 2 ||
      (mode != RA_DMAC_MODE_NORMAL && mode != RA_DMAC_MODE_BLOCK) ||
      (fixed_side != RA_DMAC_FIXED_SOURCE &&
       fixed_side != RA_DMAC_FIXED_DEST))
    {
      return -EINVAL;
    }

  if (mode == RA_DMAC_MODE_NORMAL)
    {
      if (count == 0 || count > RA_DMAC_MAX_NORMAL_COUNT)
        {
          return -EINVAL;
        }

      /* Normal mode: transfer count in DMCRA, DMCRB = 0 (the ISR reads
       * DMCRB > 0 as "block mode continuation", FSP dmac_int_isr).
       */

      dmcra = count;
      dmcrb = 0;
    }
  else
    {
      if (count == 0 || count > RA_DMAC_MAX_BLOCK_LENGTH ||
          blocks == 0 || blocks >= RA_DMAC_MAX_BLOCK_COUNT)
        {
          return -EINVAL;
        }

      /* Block mode: block length in DMCRA low bits with the same value in
       * the DMCRAH reload mirror (FSP config_transfer_info 506-509), the
       * block count in DMCRB.  The repeat area (DMTMD.DTS) is the fixed
       * side: the address that does not advance across blocks.
       */

      dmcra = ((uint32_t)count | (uint32_t)count << 16) &
              R_DMAC_DMCRA_BLOCK_MASK;
      dmcrb = blocks;
    }

  /* Address modes: the fixed side stays at its start address, the other
   * side increments (SDHI-style FIFO transfers need exactly this pair).
   * HM 17.2.7: SM[1:0] (source) is b15-14, DM[1:0] (destination) b7-6.
   */

  dmamd = (fixed_side == RA_DMAC_FIXED_SOURCE
           ? R_DMAC_DMAMD_MODE_FIXED
           : R_DMAC_DMAMD_MODE_INCREMENT) << R_DMAC_DMAMD_SM_SHIFT;
  dmamd |= (fixed_side == RA_DMAC_FIXED_SOURCE
            ? R_DMAC_DMAMD_MODE_INCREMENT
            : R_DMAC_DMAMD_MODE_FIXED) << R_DMAC_DMAMD_DM_SHIFT;

  dmtmd = (uint16_t)size_log2 << R_DMAC_DMTMD_SZ_SHIFT;
  dmtmd |= (uint16_t)mode << R_DMAC_DMTMD_MD_SHIFT;
  if (mode == RA_DMAC_MODE_BLOCK)
    {
      dmtmd |= (fixed_side == RA_DMAC_FIXED_SOURCE
                ? R_DMAC_DMTMD_DTS_SRC : R_DMAC_DMTMD_DTS_DEST);
    }
  else
    {
      dmtmd |= R_DMAC_DMTMD_DTS_NONE;
    }

  if (priv->activation_event != 0)
    {
      /* Event-linked channel: DCTG=1 selects ICU.DELSRn (FSP never writes
       * the reserved DCTG 2/3 encodings).
       */

      dmtmd |= R_DMAC_DMTMD_DCTG_EVENT;
    }

  /* Transfer-end interrupt only when a callback is armed */

  dmint = (callback != NULL) ? R_DMAC_DMINT_DTIE : 0;
  priv->callback = callback;
  priv->arg      = arg;
  priv->mode     = mode;

  /* Disable first (DELSR = none, DMCNT = 0, DELSR = event, DMREQ = 0),
   * then the register set, then DMCNT = 1 (r_dmac_prv_disable/
   * config_transfer_info/prv_enable; hardware "Register setting
   * procedure", RA6M3 HW manual Figure 17.12).  DMOFR is unused here and
   * left at its reset value 0.
   */

  dmac_disable(priv);

  putreg16(dmamd, priv->base + R_DMAC_DMAMD_OFFSET);
  putreg16(dmtmd, priv->base + R_DMAC_DMTMD_OFFSET);
  putreg32(src, priv->base + R_DMAC_DMSAR_OFFSET);
  putreg32(dst, priv->base + R_DMAC_DMDAR_OFFSET);
  putreg32(dmcra, priv->base + R_DMAC_DMCRA_OFFSET);
  putreg32(dmcrb, priv->base + R_DMAC_DMCRB_OFFSET);
  putreg32(0, priv->base + R_DMAC_DMOFR_OFFSET);
  putreg8(dmint, priv->base + R_DMAC_DMINT_OFFSET);

  putreg8(R_DMAC_DMCNT_DTE, priv->base + R_DMAC_DMCNT_OFFSET);
  return OK;
}

/****************************************************************************
 * Name: ra_dmac_start
 ****************************************************************************/

int ra_dmac_start(int ch)
{
  struct ra_dmach_s *priv;

  if (ch < 0 || (unsigned)ch >= g_ra_dmac_family.nchannels)
    {
      return -ENODEV;
    }

  priv = &g_dmach[ch];
  if (!priv->open)
    {
      return -ENODEV;
    }

  if (priv->activation_event == 0)
    {
      /* Software-triggered channel: issue the request with auto-clear
       * (FSP r_dmac_softwareStart, CLRS mode 0 = one shot per SWREQ).
       */

      putreg8(R_DMAC_DMREQ_SWREQ | R_DMAC_DMREQ_CLRS,
              priv->base + R_DMAC_DMREQ_OFFSET);
    }
  else
    {
      putreg8(R_DMAC_DMCNT_DTE, priv->base + R_DMAC_DMCNT_OFFSET);
    }

  return OK;
}

/****************************************************************************
 * Name: ra_dmac_stop
 ****************************************************************************/

int ra_dmac_stop(int ch)
{
  struct ra_dmach_s *priv;

  if (ch < 0 || (unsigned)ch >= g_ra_dmac_family.nchannels)
    {
      return -ENODEV;
    }

  priv = &g_dmach[ch];
  if (!priv->open)
    {
      return -ENODEV;
    }

  /* Cancel/teardown: stop the channel and detach the activation source.
   * The NVIC route and the DMACn_INT event stay (the slot remains
   * owned by this channel until the consumer releases it).
   */

  dmac_disable(priv);
  priv->callback = NULL;
  priv->arg      = NULL;
  return OK;
}

#endif /* CONFIG_RA_DMAC */
