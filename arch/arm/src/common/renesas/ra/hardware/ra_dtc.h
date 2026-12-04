/****************************************************************************
 * arch/arm/src/common/renesas/ra/hardware/ra_dtc.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_DTC_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_DTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Pre-Processor Definitions
 ****************************************************************************/

/* Data Transfer Controller (DTC) register offsets, identical across the RA
 * families supported so far (RA8M1 User's Manual section 17; layout per the
 * CMSIS R_DTC_Type).  TrustZone families additionally alias the control and
 * vector-base registers at 0x10/0x14 with secure (_S/SEC) variants; this
 * header carries the secure DTCVBR alias only, since that is the one the
 * driver programs.  DTCADMOD exists only on families whose register header
 * lists it (RA6M3); the driver leaves it at reset (full-address mode).
 */

#define R_DTC_DTCCR_OFFSET         0x0000  /* DTC Control Register (8-bits) */
#define R_DTC_DTCVBR_OFFSET        0x0004  /* DTC Vector Base Register (32-bits) */
#define R_DTC_DTCADMOD_OFFSET      0x0008  /* DTC Address Mode Register (8-bits) */
#define R_DTC_DTCST_OFFSET         0x000c  /* DTC Module Start Register (8-bits) */
#define R_DTC_DTCSTS_OFFSET        0x000e  /* DTC Status Register (16-bits) */
#define R_DTC_DTCVBR_SEC_OFFSET    0x0014  /* DTC Vector Base Register for secure Region (32-bits) */
#define R_DTC_DTEVR_OFFSET         0x0020  /* DTC Error Vector Register (32-bits) */

/* DTC Control Register (DTCCR) */

#define R_DTC_DTCCR_RRS            (1 << 4)  /* Transfer Information Read Skip Enable */

/* DTC Module Start Register (DTCST) */

#define R_DTC_DTCST_DTCST          (1 << 0)  /* DTC Module Start */

/* DTC Status Register (DTCSTS) */

#define R_DTC_DTCSTS_VECN_SHIFT    (0)
#define R_DTC_DTCSTS_VECN_MASK     (0xff)
#define R_DTC_DTCSTS_ACT           (1 << 15)  /* DTC Active Flag */

/* DTC Vector Table Entry (32-bits) *****************************************
 *
 * One entry per IELSR vector number, at DTCVBR(_SEC) + 0x4 * vector.  Not a
 * peripheral register: it is a plain 32-bit word the DTC reads out of SRAM
 * (RA8M1 User's Manual figure 17.3).  Bits 31:2 are the transfer
 * information's start address (so it must be word-aligned); bit 1 is
 * reserved; bit 0 selects privileged/unprivileged access for that vector's
 * transfer.
 */

#define R_DTC_VECTBL_ADDR_MASK        (0xfffffffc)
#define R_DTC_VECTBL_UNPRIVILEGED     (1 << 0)  /* 0: privileged, 1: unprivileged */

/* The vector table must start on a 1024-byte boundary (RA8M1 User's Manual
 * 17.3.1); this is also the alignment DTCVBR(_SEC) itself is shifted for.
 */

#define R_DTC_VECTBL_ALIGN            (1024)

/* DTC Transfer Information (16 bytes) **************************************
 *
 * Not peripheral registers either: MRA, MRB, SAR, DAR, CRA and CRB are the
 * byte/halfword/word layout of one 16-byte block in SRAM that a vector
 * table entry above points to (RA8M1 User's Manual figure 17.4).  The CPU
 * accesses these directly as normal SRAM; the DTC copies them to/from its
 * internal registers.
 */

#define R_DTC_TRANSFER_INFO_MRB_OFFSET  0x02  /* DTC Mode Register B (8-bits) */
#define R_DTC_TRANSFER_INFO_MRA_OFFSET  0x03  /* DTC Mode Register A (8-bits) */
#define R_DTC_TRANSFER_INFO_SAR_OFFSET  0x04  /* Transfer Source Register (32-bits) */
#define R_DTC_TRANSFER_INFO_DAR_OFFSET  0x08  /* Transfer Destination Register (32-bits) */
#define R_DTC_TRANSFER_INFO_CRB_OFFSET  0x0c  /* Transfer Count Register B (16-bits) */
#define R_DTC_TRANSFER_INFO_CRA_OFFSET  0x0e  /* Transfer Count Register A (16-bits) */

#define R_DTC_TRANSFER_INFO_SIZE        0x10  /* One block per activation source */

/* MRA (DTC Mode Register A) ************************************************/

#define R_DTC_MRA_SM_SHIFT (2)
#define R_DTC_MRA_SM_MASK (0x3)
#  define R_DTC_MRA_SM_FIXED        (0 << R_DTC_MRA_SM_SHIFT)  /* SAR fixed (write-back skipped) */
#  define R_DTC_MRA_SM_INCREMENT    (2 << R_DTC_MRA_SM_SHIFT)  /* SAR incremented after transfer */
#  define R_DTC_MRA_SM_DECREMENT    (3 << R_DTC_MRA_SM_SHIFT)  /* SAR decremented after transfer */
#define R_DTC_MRA_SZ_SHIFT (4)
#define R_DTC_MRA_SZ_MASK (0x3)
#  define R_DTC_MRA_SZ_BYTE         (0 << R_DTC_MRA_SZ_SHIFT)  /* 8-bit transfer */
#  define R_DTC_MRA_SZ_HALFWORD     (1 << R_DTC_MRA_SZ_SHIFT)  /* 16-bit transfer */
#  define R_DTC_MRA_SZ_WORD         (2 << R_DTC_MRA_SZ_SHIFT)  /* 32-bit transfer */
#define R_DTC_MRA_MD_SHIFT (6)
#define R_DTC_MRA_MD_MASK (0x3)
#  define R_DTC_MRA_MD_NORMAL       (0 << R_DTC_MRA_MD_SHIFT)  /* Normal transfer mode */
#  define R_DTC_MRA_MD_REPEAT       (1 << R_DTC_MRA_MD_SHIFT)  /* Repeat transfer mode */
#  define R_DTC_MRA_MD_BLOCK        (2 << R_DTC_MRA_MD_SHIFT)  /* Block transfer mode */

/* MRB (DTC Mode Register B) ************************************************/

#define R_DTC_MRB_DM_SHIFT (2)
#define R_DTC_MRB_DM_MASK (0x3)
#  define R_DTC_MRB_DM_FIXED        (0 << R_DTC_MRB_DM_SHIFT)  /* DAR fixed (write-back skipped) */
#  define R_DTC_MRB_DM_INCREMENT    (2 << R_DTC_MRB_DM_SHIFT)  /* DAR incremented after transfer */
#  define R_DTC_MRB_DM_DECREMENT    (3 << R_DTC_MRB_DM_SHIFT)  /* DAR decremented after transfer */
#define R_DTC_MRB_DTS   (1 << 4)                               /* 10: 0=destination is repeat/block area, 1=source is */
#define R_DTC_MRB_DISEL (1 << 5)                               /* 20: 0=interrupt after count completes, 1=every transfer */
#define R_DTC_MRB_CHNS  (1 << 6)                               /* 40: Chain transfer select */
#define R_DTC_MRB_CHNE  (1 << 7)                               /* 80: Chain transfer enable */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Family description of the DTC block: everything that differs between RA
 * families lives in one table of this type, assembled in ra_dtc.c from the
 * family hardware headers.  DMAC and DTC share one module-stop bit
 * (RA8M1: MSTPCRA.MSTPA22; RA6M3: bit 22 of R_SYSTEM MSTPCRA), so
 * mstp_reg/mstp_mask are a single register/bit pair released once at
 * initialization.
 */

struct ra_dtc_family_s
{
  uint8_t  nslots;     /* DTC vector table entries (= IELSR slot count) */
  uint32_t dtc_base;   /* DTC register block (DTCVBR @ +4, DTCST @ +0xc) */
  uint32_t dtcvbr_sec; /* DTCVBR_SEC address; 0 = no TrustZone alias */
  uint32_t mstp_reg;   /* Shared DMAC/DTC module-stop register address */
  uint32_t mstp_mask;  /* Shared DMAC/DTC module-stop bit */
};

#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_DTC_H */
