/****************************************************************************
 * arch/arm/src/common/renesas/ra/hardware/ra_dmac.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_DMAC_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_DMAC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* DMA Controller (DMAC) register offsets, identical across the RA families
 * supported so far: every channel has its own register window at <base>,
 * and the layout matches the CMSIS R_DMAC0_Type (size 0x34; RA6M3
 * R7FA6M3AH.h:5592-5781).  Offsets 0x20-0x30 (DMSRR/DMDRR/DMSBS/DMDBS/
 * DMBWR) serve repeat/repeat-block modes only and are unused by this
 * driver.  DMINT/DMCNT/DMREQ/DMSTS are byte registers.
 */

#define R_DMAC_DMSAR_OFFSET      0x0000  /* Source Address Register */
#define R_DMAC_DMDAR_OFFSET      0x0004  /* Destination Address Register */
#define R_DMAC_DMCRA_OFFSET      0x0008  /* Transfer Count Register */
#define R_DMAC_DMCRB_OFFSET      0x000C  /* Block Transfer Count Register */
#define R_DMAC_DMTMD_OFFSET      0x0010  /* Transfer Mode Register */
#define R_DMAC_DMINT_OFFSET      0x0013  /* Interrupt Setting Register */
#define R_DMAC_DMAMD_OFFSET      0x0014  /* Address Mode Register */
#define R_DMAC_DMOFR_OFFSET      0x0018  /* Offset Register */
#define R_DMAC_DMCNT_OFFSET      0x001C  /* Transfer Enable Register */
#define R_DMAC_DMREQ_OFFSET      0x001D  /* Software Start Register */
#define R_DMAC_DMSTS_OFFSET      0x001E  /* Status Register */

/* Common DMAC block (CMSIS R_DMA_Type): one DMAST master enable and the
 * error channel.  The per-channel DELSR alias inside this block exists
 * only on families with BSP_FEATURE_DMAC_HAS_DELSR=1; families without it
 * use ICU.DELSRn (RA6M3: bsp_feature.h:234).
 */

#define R_DMA_DMAST_OFFSET       0x0000  /* Module Activation Register */

/* Transfer Mode Register (DMTMD) */

#define R_DMAC_DMTMD_DCTG_SHIFT      (0)                             /* [1:0] Transfer Request Source Select */
#define R_DMAC_DMTMD_DCTG_SOFTWARE   (0 << R_DMAC_DMTMD_DCTG_SHIFT)  /* Software start via DMREQ.SWREQ */
#define R_DMAC_DMTMD_DCTG_EVENT      (1 << R_DMAC_DMTMD_DCTG_SHIFT)  /* Event link (ICU.DELSRn) */
#define R_DMAC_DMTMD_SZ_SHIFT        (8)                             /* [9:8] Transfer Data Size Select */
#define R_DMAC_DMTMD_SZ_8            (0 << R_DMAC_DMTMD_SZ_SHIFT)    /* 8-bit */
#define R_DMAC_DMTMD_SZ_16           (1 << R_DMAC_DMTMD_SZ_SHIFT)    /* 16-bit */
#define R_DMAC_DMTMD_SZ_32           (2 << R_DMAC_DMTMD_SZ_SHIFT)    /* 32-bit */
#define R_DMAC_DMTMD_TKP             (1 << 10)                       /* Transfer Keeping */
#define R_DMAC_DMTMD_DTS_SHIFT       (12)                            /* [13:12] Repeat Area Select */
#define R_DMAC_DMTMD_DTS_DEST        (0 << R_DMAC_DMTMD_DTS_SHIFT)   /* Destination is the repeat area */
#define R_DMAC_DMTMD_DTS_SRC         (1 << R_DMAC_DMTMD_DTS_SHIFT)   /* Source is the repeat area */
#define R_DMAC_DMTMD_DTS_NONE        (2 << R_DMAC_DMTMD_DTS_SHIFT)   /* No repeat area (FSP normal mode) */
#define R_DMAC_DMTMD_MD_SHIFT        (14)                            /* [15:14] Transfer Mode Select */
#define R_DMAC_DMTMD_MD_NORMAL       (0 << R_DMAC_DMTMD_MD_SHIFT)    /* Normal */
#define R_DMAC_DMTMD_MD_REPEAT       (1 << R_DMAC_DMTMD_MD_SHIFT)    /* Repeat */
#define R_DMAC_DMTMD_MD_BLOCK        (2 << R_DMAC_DMTMD_MD_SHIFT)    /* Block */

/* Interrupt Setting Register (DMINT); DARIE/SARIE/RPTIE/ESIE (escape
 * interrupts) are not used by this driver.
 */

#define R_DMAC_DMINT_DTIE            (1 << 4)  /* Transfer End Interrupt Enable */

/* Address Mode Register (DMAMD): source mode SM[15:14], destination mode
 * DM[7:6]; encodings map 1:1 to the FSP transfer_addr_mode_t values
 * (r_dmac.c config_transfer_info 541-580).
 */

#define R_DMAC_DMAMD_DM_SHIFT        (6)
#define R_DMAC_DMAMD_SM_SHIFT        (14)
#define R_DMAC_DMAMD_MODE_FIXED      (0)   /* Address fixed */
#define R_DMAC_DMAMD_MODE_OFFSET     (1)   /* Offset (DMOFR; not used here) */
#define R_DMAC_DMAMD_MODE_INCREMENT  (2)   /* Address incremented */
#define R_DMAC_DMAMD_MODE_DECREMENT  (3)   /* Address decremented */

/* Transfer Enable Register (DMCNT) */

#define R_DMAC_DMCNT_DTE             (1 << 0)  /* DMA Transfer Enable */

/* Software Start Register (DMREQ) */

#define R_DMAC_DMREQ_SWREQ           (1 << 0)  /* DMA Software Start */
#define R_DMAC_DMREQ_CLRS            (1 << 4)  /* SWREQ Auto Clear Select */

/* Status Register (DMSTS); DTIF/ESIF are cleared by writing 0 */

#define R_DMAC_DMSTS_DTIF            (1 << 4)  /* Transfer End Interrupt Flag */
#define R_DMAC_DMSTS_ACT             (1 << 7)  /* DMA Active Flag */

/* ICU.DELSRn (activation source register accessed through the family
 * .delsr_base): DELS[8:0] = event number, IR[16] = DMAC request status
 * flag.  Writing 1 to IR is prohibited (R7FA6M3AH.h R_DMA_Type comment);
 * the only legal update writes the whole register with IR=0, which is
 * also how a stale IR flag is cleared.
 */

#define R_DMAC_DELSR_DELS_MASK       (0x1ff)
#define R_DMAC_DELSR_IR              (1 << 16)

/* Count limits (FSP inc/instances/r_dmac.h:43-55) */

#define RA_DMAC_MAX_NORMAL_COUNT     (0xffff)   /* Normal-mode transfer count */
#define RA_DMAC_MAX_BLOCK_LENGTH     (0x400)    /* Repeat/block-mode length (10 bits) */
#define RA_DMAC_MAX_BLOCK_COUNT      (0x10000)  /* Block/repeat count */

/* DMCRA layout: DMCRAL[15:0] count + DMCRAH[25:16] reload mirror (10
 * valid bits each in repeat/block modes; FSP DMAC_PRV_DMCRA_* masks).
 */

#define R_DMAC_DMCRA_COUNT_MASK      (0xffff)
#define R_DMAC_DMCRA_BLOCK_MASK      (0x3ff | (0x3ff << 16))

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Family description of the DMAC block: everything that differs between RA
 * families lives in one table of this type, assembled in ra_dmac.c from
 * the family hardware headers.  DMAC and DTC share one module-stop bit
 * (RA6M3: MSTPCRA bit 22), so mstp_reg/mstp_mask are a single
 * register/bit pair released once for all channels.
 */

struct ra_dmac_family_s
{
  uint8_t             nchannels;    /* Number of DMAC channels */
  uint32_t            mstp_reg;     /* Module-stop register address */
  uint32_t            mstp_mask;    /* Module-stop bit (DMAC + DTC share) */
  uint32_t            dmast_reg;    /* R_DMA common block base (DMAST @ +0) */
  uint32_t            delsr_base;   /* ICU.DELSR[0]; channel n at +4*n */
  FAR const uint32_t *bases;        /* [nchannels] register window per channel */
  FAR const uint32_t *int_events;   /* [nchannels] DMACn_INT event numbers */
};

#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_DMAC_H */
