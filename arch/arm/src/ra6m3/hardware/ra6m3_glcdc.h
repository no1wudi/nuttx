/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_glcdc.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_GLCDC_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_GLCDC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register map extracted from the CMSIS device header R7FA6M3AH.h
 * (zephyr hal_renesas tree, same file K0 pinned).  Line citations are
 * R7FA6M3AH.h line numbers:
 *
 *   Region                 Block offset   Size    CMSIS lines
 *   R_GLCDC_Type           @0x400E0000    0x1454  9577-9643
 *   GR1_CLUT0[256]         +0x0000        0x400   9579-9588
 *   GR1_CLUT1[256]         +0x0400        0x400   9599-9608
 *   GR2_CLUT0[256]         +0x0800        0x400   9611-9620
 *   GR2_CLUT1[256]         +0x0C00        0x400   9622-9633
 *   BG                     +0x1000        0x1c    9634 (type 1196-1316)
 *   GR[2]                  +0x1100        0x100   9636 (type 1319-1589)
 *   GAM[3]                 +0x1300        0x40    9637 (type 1592-1647)
 *   OUT                    +0x13C0        0x28    9638 (type 1650-1780)
 *   TCON                   +0x1400        0x2c    9640 (type 1783-1936)
 *   SYSCNT                 +0x1440        0x14    9642 (type 1939-2019)
 *
 * Base address: R7FA6M3AH.h:20333 (FSP base_addresses.h:390 agrees).
 * The RA8D1 header R7FA8D1BH.h carries the identical 278-define bitfield
 * set (K0 measurement) with its own base, so the future common driver
 * consumes this header through a generic-name forwarder.
 */

/* Register Offsets *********************************************************/

/* Block offsets within R_GLCDC */

#define R_GLCDC_GR1_CLUT0_OFFSET            0x0000  /* Graphics 1 color palette plane 0 */
#define R_GLCDC_GR1_CLUT1_OFFSET            0x0400  /* Graphics 1 color palette plane 1 */
#define R_GLCDC_GR2_CLUT0_OFFSET            0x0800  /* Graphics 2 color palette plane 0 */
#define R_GLCDC_GR2_CLUT1_OFFSET            0x0C00  /* Graphics 2 color palette plane 1 */
#define R_GLCDC_BG_OFFSET                   0x1000  /* Background Registers */
#define R_GLCDC_GR_OFFSET                   0x1100  /* Layer Registers (GR[2]) */
#define R_GLCDC_GAM_OFFSET                  0x1300  /* Gamma Settings (GAM[3]) */
#define R_GLCDC_OUT_OFFSET                  0x13C0  /* Output Control Registers */
#define R_GLCDC_TCON_OFFSET                 0x1400  /* Timing Control Registers */
#define R_GLCDC_SYSCNT_OFFSET               0x1440  /* GLCDC System Control Registers */

/* Background Registers (BG) */

#define R_GLCDC_BG_EN_OFFSET                0x0000  /* Background Plane Setting Operation Control Register (32-bits) */
#define R_GLCDC_BG_PERI_OFFSET              0x0004  /* Background Plane Setting Free-Running Period Register (32-bits) */
#define R_GLCDC_BG_SYNC_OFFSET              0x0008  /* Background Plane Setting Synchronization Position Register (32-bits) */
#define R_GLCDC_BG_VSIZE_OFFSET             0x000C  /* Background Plane Setting Full Image Vertical Size Register (32-bits) */
#define R_GLCDC_BG_HSIZE_OFFSET             0x0010  /* Background Plane Setting Full Image Horizontal Size Register (32-bits) */
#define R_GLCDC_BG_BGC_OFFSET               0x0014  /* Background Plane Setting Background Color Register (32-bits) */
#define R_GLCDC_BG_MON_OFFSET               0x0018  /* Background Plane Setting Status Monitor Register (32-bits, read-only) */

/* Layer Registers (GR[2], 0x100 stride) */

#define R_GLCDC_GR_VEN_OFFSET               0x0000  /* Graphics Register Update Control Register (32-bits) */
#define R_GLCDC_GR_FLMRD_OFFSET             0x0004  /* Graphics Frame Buffer Read Control Register (32-bits) */
#define R_GLCDC_GR_FLM1_OFFSET              0x0008  /* Graphics Frame Buffer Control Register 1 (32-bits, read-only) */
#define R_GLCDC_GR_FLM2_OFFSET              0x000C  /* Graphics Frame Buffer Control Register 2 (32-bits) */
#define R_GLCDC_GR_FLM3_OFFSET              0x0010  /* Graphics Frame Buffer Control Register 3 (32-bits) */
#define R_GLCDC_GR_FLM5_OFFSET              0x0018  /* Graphics Frame Buffer Control Register 5 (32-bits) */
#define R_GLCDC_GR_FLM6_OFFSET              0x001C  /* Graphics Frame Buffer Control Register 6 (32-bits) */
#define R_GLCDC_GR_AB1_OFFSET               0x0020  /* Graphics Alpha Blending Control Register 1 (32-bits) */
#define R_GLCDC_GR_AB2_OFFSET               0x0024  /* Graphics Alpha Blending Control Register 2 (32-bits) */
#define R_GLCDC_GR_AB3_OFFSET               0x0028  /* Graphics Alpha Blending Control Register 3 (32-bits) */
#define R_GLCDC_GR_AB4_OFFSET               0x002C  /* Graphics Alpha Blending Control Register 4 (32-bits) */
#define R_GLCDC_GR_AB5_OFFSET               0x0030  /* Graphics Alpha Blending Control Register 5 (32-bits) */
#define R_GLCDC_GR_AB6_OFFSET               0x0034  /* Graphics Alpha Blending Control Register 6 (32-bits) */
#define R_GLCDC_GR_AB7_OFFSET               0x0038  /* Graphics Alpha Blending Control Register 7 (32-bits) */
#define R_GLCDC_GR_AB8_OFFSET               0x003C  /* Graphics Alpha Blending Control Register 8 (32-bits) */
#define R_GLCDC_GR_AB9_OFFSET               0x0040  /* Graphics Alpha Blending Control Register 9 (32-bits) */
#define R_GLCDC_GR_BASE_OFFSET              0x004C  /* Graphics Background Color Control Register (32-bits) */
#define R_GLCDC_GR_CLUTINT_OFFSET           0x0050  /* Graphics CLUT Table Interrupt Control Register (32-bits) */
#define R_GLCDC_GR_MON_OFFSET               0x0054  /* Graphics Status Monitor Register (32-bits, read-only) */

/* Gamma Settings (GAM[3], 0x40 stride) */

#define R_GLCDC_GAM_LATCH_OFFSET            0x0000  /* Gamma Register Update Control Register (32-bits) */
#define R_GLCDC_GAM_GAM_SW_OFFSET           0x0004  /* Gamma Correction Block Function Switch Register (32-bits) */
#define R_GLCDC_GAM_LUT_OFFSET              0x0008  /* Gamma Correction Block Table Setting Register (32-bits x8) */
#define R_GLCDC_GAM_AREA_OFFSET             0x0028  /* Gamma Correction Block Area Setting Register (32-bits x5) */

/* Output Control Registers (OUT) */

#define R_GLCDC_OUT_VLATCH_OFFSET           0x0000  /* Output Control Block Register Update Control Register (32-bits) */
#define R_GLCDC_OUT_SET_OFFSET              0x0004  /* Output Control Block Output Interface Register (32-bits) */
#define R_GLCDC_OUT_BRIGHT1_OFFSET          0x0008  /* Output Control Block Brightness Correction Register 1 (32-bits) */
#define R_GLCDC_OUT_BRIGHT2_OFFSET          0x000C  /* Output Control Block Brightness Correction Register 2 (32-bits) */
#define R_GLCDC_OUT_CONTRAST_OFFSET         0x0010  /* Output Control Block Contrast Correction Register (32-bits) */
#define R_GLCDC_OUT_PDTHA_OFFSET            0x0014  /* Output Control Block Panel Dither Correction Register (32-bits) */
#define R_GLCDC_OUT_CLKPHASE_OFFSET         0x0024  /* Output Control Block Output Phase Control Register (32-bits) */

/* Timing Control Registers (TCON) */

#define R_GLCDC_TCON_TIM_OFFSET             0x0004  /* TCON Reference Timing Setting Register (32-bits) */
#define R_GLCDC_TCON_STVA1_OFFSET           0x0008  /* TCON Vertical Timing Setting Register A1 (32-bits) */
#define R_GLCDC_TCON_STVA2_OFFSET           0x000C  /* TCON Vertical Timing Setting Register A2 (32-bits) */
#define R_GLCDC_TCON_STVB1_OFFSET           0x0010  /* TCON Vertical Timing Setting Register B1 (32-bits) */
#define R_GLCDC_TCON_STVB2_OFFSET           0x0014  /* TCON Vertical Timing Setting Register B2 (32-bits) */
#define R_GLCDC_TCON_STHA1_OFFSET           0x0018  /* TCON Horizontal Timing Setting Register STHA1 (32-bits) */
#define R_GLCDC_TCON_STHA2_OFFSET           0x001C  /* TCON Horizontal Timing Setting Register STHA2 (32-bits) */
#define R_GLCDC_TCON_STHB1_OFFSET           0x0020  /* TCON Horizontal Timing Setting Register STHB1 (32-bits) */
#define R_GLCDC_TCON_STHB2_OFFSET           0x0024  /* TCON Horizontal Timing Setting Register STHB2 (32-bits) */
#define R_GLCDC_TCON_DE_OFFSET              0x0028  /* TCON Data Enable Polarity Setting Register (32-bits) */

/* GLCDC System Control Registers (SYSCNT) */

#define R_GLCDC_SYSCNT_DTCTEN_OFFSET        0x0000  /* System Control Block State Detection Control Register (32-bits) */
#define R_GLCDC_SYSCNT_INTEN_OFFSET         0x0004  /* System Control Block Interrupt Request Enable Control Register (32-bits) */
#define R_GLCDC_SYSCNT_STCLR_OFFSET         0x0008  /* System Control Block Status Clear Register (32-bits) */
#define R_GLCDC_SYSCNT_STMON_OFFSET         0x000C  /* System Control Block Status Monitor Register (32-bits, read-only) */
#define R_GLCDC_SYSCNT_PANEL_CLK_OFFSET     0x0010  /* System Control Block Version and Panel Clock Control Register (32-bits) */

/* Register Addresses *******************************************************/

/* Color palette planes (256 entries of 32 bits each) */

#define R_GLCDC_GR1_CLUT0                   (R_GLCDC_BASE + R_GLCDC_GR1_CLUT0_OFFSET)
#define R_GLCDC_GR1_CLUT1                   (R_GLCDC_BASE + R_GLCDC_GR1_CLUT1_OFFSET)
#define R_GLCDC_GR2_CLUT0                   (R_GLCDC_BASE + R_GLCDC_GR2_CLUT0_OFFSET)
#define R_GLCDC_GR2_CLUT1                   (R_GLCDC_BASE + R_GLCDC_GR2_CLUT1_OFFSET)

/* Background Registers */

#define R_GLCDC_BG_EN                       (R_GLCDC_BASE + R_GLCDC_BG_OFFSET + R_GLCDC_BG_EN_OFFSET)
#define R_GLCDC_BG_PERI                     (R_GLCDC_BASE + R_GLCDC_BG_OFFSET + R_GLCDC_BG_PERI_OFFSET)
#define R_GLCDC_BG_SYNC                     (R_GLCDC_BASE + R_GLCDC_BG_OFFSET + R_GLCDC_BG_SYNC_OFFSET)
#define R_GLCDC_BG_VSIZE                    (R_GLCDC_BASE + R_GLCDC_BG_OFFSET + R_GLCDC_BG_VSIZE_OFFSET)
#define R_GLCDC_BG_HSIZE                    (R_GLCDC_BASE + R_GLCDC_BG_OFFSET + R_GLCDC_BG_HSIZE_OFFSET)
#define R_GLCDC_BG_BGC                      (R_GLCDC_BASE + R_GLCDC_BG_OFFSET + R_GLCDC_BG_BGC_OFFSET)
#define R_GLCDC_BG_MON                      (R_GLCDC_BASE + R_GLCDC_BG_OFFSET + R_GLCDC_BG_MON_OFFSET)

/* Layer Registers: n = graphics layer, 0 = GR1, 1 = GR2 */

#define R_GLCDC_GR(n)                       (R_GLCDC_BASE + R_GLCDC_GR_OFFSET + (n)*R_GLCDC_GR_STRIDE)
#define R_GLCDC_GR_VEN(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_VEN_OFFSET)
#define R_GLCDC_GR_FLMRD(n)                 (R_GLCDC_GR(n) + R_GLCDC_GR_FLMRD_OFFSET)
#define R_GLCDC_GR_FLM1(n)                  (R_GLCDC_GR(n) + R_GLCDC_GR_FLM1_OFFSET)
#define R_GLCDC_GR_FLM2(n)                  (R_GLCDC_GR(n) + R_GLCDC_GR_FLM2_OFFSET)
#define R_GLCDC_GR_FLM3(n)                  (R_GLCDC_GR(n) + R_GLCDC_GR_FLM3_OFFSET)
#define R_GLCDC_GR_FLM5(n)                  (R_GLCDC_GR(n) + R_GLCDC_GR_FLM5_OFFSET)
#define R_GLCDC_GR_FLM6(n)                  (R_GLCDC_GR(n) + R_GLCDC_GR_FLM6_OFFSET)
#define R_GLCDC_GR_AB1(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB1_OFFSET)
#define R_GLCDC_GR_AB2(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB2_OFFSET)
#define R_GLCDC_GR_AB3(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB3_OFFSET)
#define R_GLCDC_GR_AB4(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB4_OFFSET)
#define R_GLCDC_GR_AB5(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB5_OFFSET)
#define R_GLCDC_GR_AB6(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB6_OFFSET)
#define R_GLCDC_GR_AB7(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB7_OFFSET)
#define R_GLCDC_GR_AB8(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB8_OFFSET)
#define R_GLCDC_GR_AB9(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_AB9_OFFSET)
#define R_GLCDC_GR_BASE(n)                  (R_GLCDC_GR(n) + R_GLCDC_GR_BASE_OFFSET)
#define R_GLCDC_GR_CLUTINT(n)               (R_GLCDC_GR(n) + R_GLCDC_GR_CLUTINT_OFFSET)
#define R_GLCDC_GR_MON(n)                   (R_GLCDC_GR(n) + R_GLCDC_GR_MON_OFFSET)

/* Gamma Settings: n = gamma correction block 0..2 */

#define R_GLCDC_GAM(n)                      (R_GLCDC_BASE + R_GLCDC_GAM_OFFSET + (n)*R_GLCDC_GAM_STRIDE)
#define R_GLCDC_GAM_LATCH(n)                (R_GLCDC_GAM(n) + R_GLCDC_GAM_LATCH_OFFSET)
#define R_GLCDC_GAM_GAM_SW(n)               (R_GLCDC_GAM(n) + R_GLCDC_GAM_GAM_SW_OFFSET)
#define R_GLCDC_GAM_LUT(n,i)                (R_GLCDC_GAM(n) + R_GLCDC_GAM_LUT_OFFSET + (i)*0x0004)
#define R_GLCDC_GAM_AREA(n,i)               (R_GLCDC_GAM(n) + R_GLCDC_GAM_AREA_OFFSET + (i)*0x0004)

/* Output Control Registers */

#define R_GLCDC_OUT_VLATCH                  (R_GLCDC_BASE + R_GLCDC_OUT_OFFSET + R_GLCDC_OUT_VLATCH_OFFSET)
#define R_GLCDC_OUT_SET                     (R_GLCDC_BASE + R_GLCDC_OUT_OFFSET + R_GLCDC_OUT_SET_OFFSET)
#define R_GLCDC_OUT_BRIGHT1                 (R_GLCDC_BASE + R_GLCDC_OUT_OFFSET + R_GLCDC_OUT_BRIGHT1_OFFSET)
#define R_GLCDC_OUT_BRIGHT2                 (R_GLCDC_BASE + R_GLCDC_OUT_OFFSET + R_GLCDC_OUT_BRIGHT2_OFFSET)
#define R_GLCDC_OUT_CONTRAST                (R_GLCDC_BASE + R_GLCDC_OUT_OFFSET + R_GLCDC_OUT_CONTRAST_OFFSET)
#define R_GLCDC_OUT_PDTHA                   (R_GLCDC_BASE + R_GLCDC_OUT_OFFSET + R_GLCDC_OUT_PDTHA_OFFSET)
#define R_GLCDC_OUT_CLKPHASE                (R_GLCDC_BASE + R_GLCDC_OUT_OFFSET + R_GLCDC_OUT_CLKPHASE_OFFSET)

/* Timing Control Registers */

#define R_GLCDC_TCON_TIM                    (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_TIM_OFFSET)
#define R_GLCDC_TCON_STVA1                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STVA1_OFFSET)
#define R_GLCDC_TCON_STVA2                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STVA2_OFFSET)
#define R_GLCDC_TCON_STVB1                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STVB1_OFFSET)
#define R_GLCDC_TCON_STVB2                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STVB2_OFFSET)
#define R_GLCDC_TCON_STHA1                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STHA1_OFFSET)
#define R_GLCDC_TCON_STHA2                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STHA2_OFFSET)
#define R_GLCDC_TCON_STHB1                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STHB1_OFFSET)
#define R_GLCDC_TCON_STHB2                  (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_STHB2_OFFSET)
#define R_GLCDC_TCON_DE                     (R_GLCDC_BASE + R_GLCDC_TCON_OFFSET + R_GLCDC_TCON_DE_OFFSET)

/* GLCDC System Control Registers */

#define R_GLCDC_SYSCNT_DTCTEN               (R_GLCDC_BASE + R_GLCDC_SYSCNT_OFFSET + R_GLCDC_SYSCNT_DTCTEN_OFFSET)
#define R_GLCDC_SYSCNT_INTEN                (R_GLCDC_BASE + R_GLCDC_SYSCNT_OFFSET + R_GLCDC_SYSCNT_INTEN_OFFSET)
#define R_GLCDC_SYSCNT_STCLR                (R_GLCDC_BASE + R_GLCDC_SYSCNT_OFFSET + R_GLCDC_SYSCNT_STCLR_OFFSET)
#define R_GLCDC_SYSCNT_STMON                (R_GLCDC_BASE + R_GLCDC_SYSCNT_OFFSET + R_GLCDC_SYSCNT_STMON_OFFSET)
#define R_GLCDC_SYSCNT_PANEL_CLK            (R_GLCDC_BASE + R_GLCDC_SYSCNT_OFFSET + R_GLCDC_SYSCNT_PANEL_CLK_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* GR layer count/stride (used by the indexed address macros above) */

#define R_GLCDC_GR_SIZE 2
#define R_GLCDC_GR_STRIDE 0x0100
#define R_GLCDC_GAM_SIZE 3
#define R_GLCDC_GAM_STRIDE 0x0040

/* Background Plane Setting Operation Control Register (32-bits) ************/

#define R_GLCDC_BG_EN_EN (1 <<  0)     /* 0001: Background plane generation module operation enable */
#define R_GLCDC_BG_EN_VEN (1 <<  8)    /* 0100: Register value reflection to internal operations */
#define R_GLCDC_BG_EN_SWRST (1 << 16)  /* 00010000: Entire module SW reset control */

/* Background Plane Setting Free-Running Period Register (32-bits) **********/

#define R_GLCDC_BG_PERI_FH_SHIFT (0)
#define R_GLCDC_BG_PERI_FH_MASK (0x7ff)   /* [10..0] Horizontal sync period, pixel clock basis */
#define R_GLCDC_BG_PERI_FV_SHIFT (16)
#define R_GLCDC_BG_PERI_FV_MASK (0x7ff)   /* [26..16] Vertical sync period, line basis */

/* Background Plane Setting Synchronization Position Register (32-bits) *****/

#define R_GLCDC_BG_SYNC_HP_SHIFT (0)
#define R_GLCDC_BG_SYNC_HP_MASK (0xf)     /* [3..0] Horizontal sync assertion position */
#define R_GLCDC_BG_SYNC_VP_SHIFT (16)
#define R_GLCDC_BG_SYNC_VP_MASK (0xf)     /* [19..16] Vertical sync assertion position */

/* Background Plane Setting Full Image Vertical Size Register (32-bits) *****/

#define R_GLCDC_BG_VSIZE_VW_SHIFT (0)
#define R_GLCDC_BG_VSIZE_VW_MASK (0x7ff)  /* [10..0] Vertical valid pixel width, lines */
#define R_GLCDC_BG_VSIZE_VP_SHIFT (16)
#define R_GLCDC_BG_VSIZE_VP_MASK (0x7ff)  /* [26..16] Vertical valid pixel start position */

/* Background Plane Setting Full Image Horizontal Size Register (32-bits) ***/

#define R_GLCDC_BG_HSIZE_HW_SHIFT (0)
#define R_GLCDC_BG_HSIZE_HW_MASK (0x7ff)  /* [10..0] Horizontal valid pixel width, pixels */
#define R_GLCDC_BG_HSIZE_HP_SHIFT (16)
#define R_GLCDC_BG_HSIZE_HP_MASK (0x7ff)  /* [26..16] Horizontal valid pixel start position */

/* Background Plane Setting Background Color Register (32-bits) *************/

#define R_GLCDC_BG_BGC_B_SHIFT (0)
#define R_GLCDC_BG_BGC_B_MASK (0xff)      /* [7..0] Background color B value */
#define R_GLCDC_BG_BGC_G_SHIFT (8)
#define R_GLCDC_BG_BGC_G_MASK (0xff)      /* [15..8] Background color G value */
#define R_GLCDC_BG_BGC_R_SHIFT (16)
#define R_GLCDC_BG_BGC_R_MASK (0xff)      /* [23..16] Background color R value */

/* Background Plane Setting Status Monitor Register (32-bits, read-only) ****/

#define R_GLCDC_BG_MON_EN (1 <<  0)       /* 0001: Operation state monitor */
#define R_GLCDC_BG_MON_VEN (1 <<  8)      /* 0100: Reflection control signal monitor */
#define R_GLCDC_BG_MON_SWRST (1 << 16)    /* 00010000: SW reset state monitor */

/* Graphics Register Update Control Register (32-bits) **********************/

#define R_GLCDC_GR_VEN_PVEN (1 <<  0)     /* 0001: Layer register value reflection control */

/* Graphics Frame Buffer Read Control Register (32-bits) ********************/

#define R_GLCDC_GR_FLMRD_RENB (1 <<  0)   /* 0001: Frame buffer read enable */

/* Graphics Frame Buffer Control Register 1 (32-bits, read-only) ************/

#define R_GLCDC_GR_FLM1_BSTMD_SHIFT (0)
#define R_GLCDC_GR_FLM1_BSTMD_MASK (0x3)  /* [1..0] Burst transfer control */

/* Graphics Frame Buffer Control Register 2 (32-bits) ***********************/

/* GRn_FLM2.BASE holds the layer framebuffer address; this is the register
 * R_GLCDC_BufferChange() rewrites (FSP r_glcdc.c:664) for a base-address
 * swap ("panning" in NuttX fb terms).  The field is the whole register:
 * write the byte address directly, no shift.
 */

/* Graphics Frame Buffer Control Register 3 (32-bits) ***********************/

#define R_GLCDC_GR_FLM3_LNOFF_SHIFT (16)
#define R_GLCDC_GR_FLM3_LNOFF_MASK (0xffff) /* [31..16] Macro line offset address (stride) */

/* Graphics Frame Buffer Control Register 5 (32-bits) ***********************/

#define R_GLCDC_GR_FLM5_DATANUM_SHIFT (0)
#define R_GLCDC_GR_FLM5_DATANUM_MASK (0xffff) /* [15..0] 64-byte transfers per line - 1 */
#define R_GLCDC_GR_FLM5_LNNUM_SHIFT (16)
#define R_GLCDC_GR_FLM5_LNNUM_MASK (0x7ff)  /* [26..16] Lines per frame - 1 */

/* Graphics Frame Buffer Control Register 6 (32-bits) ***********************/

#define R_GLCDC_GR_FLM6_FORMAT_SHIFT (28)
#define R_GLCDC_GR_FLM6_FORMAT_MASK (0x7)   /* [30..28] Frame buffer data format */
#  define R_GLCDC_GR_FLM6_FORMAT_RGB565 (0 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)
#  define R_GLCDC_GR_FLM6_FORMAT_RGB888 (1 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)
#  define R_GLCDC_GR_FLM6_FORMAT_ARGB1555 (2 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)
#  define R_GLCDC_GR_FLM6_FORMAT_ARGB4444 (3 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)
#  define R_GLCDC_GR_FLM6_FORMAT_ARGB8888 (4 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)
#  define R_GLCDC_GR_FLM6_FORMAT_CLUT8 (5 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)
#  define R_GLCDC_GR_FLM6_FORMAT_CLUT4 (6 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)
#  define R_GLCDC_GR_FLM6_FORMAT_CLUT1 (7 << R_GLCDC_GR_FLM6_FORMAT_SHIFT)

/* Graphics Alpha Blending Control Register 1 (32-bits) *********************/

#define R_GLCDC_GR_AB1_DISPSEL_SHIFT (0)
#define R_GLCDC_GR_AB1_DISPSEL_MASK (0x3)   /* [1..0] Display plane control; values
                                         * per RA6M3 manual GRn_AB1.DISPSEL (SVD
                                         * enum DISPSEL_A) and the FSP usage:
                                         * 0 = background color (GRn_BASE),
                                         * 1 = lower-layer graphics only
                                         * (FSP GLCDC_PLANE_BLEND_TRANSPARENT),
                                         * 2 = current graphics (NON_TRANSPARENT),
                                         * 3 = blended with lower layer
                                         * (ON_LOWER_LAYER; the value FSP writes
                                         * for every layer it displays,
                                         * r_glcdc.c:1369,660) */
#  define R_GLCDC_GR_AB1_DISPSEL_BGCOLOR (0 << R_GLCDC_GR_AB1_DISPSEL_SHIFT)
#  define R_GLCDC_GR_AB1_DISPSEL_LOWER (1 << R_GLCDC_GR_AB1_DISPSEL_SHIFT)
#  define R_GLCDC_GR_AB1_DISPSEL_NORMAL (2 << R_GLCDC_GR_AB1_DISPSEL_SHIFT)
#  define R_GLCDC_GR_AB1_DISPSEL_BLEND_LOWER (3 << R_GLCDC_GR_AB1_DISPSEL_SHIFT)
#define R_GLCDC_GR_AB1_GRCDISPON (1 <<  4)  /* 0010: Graphics image area border display */
#define R_GLCDC_GR_AB1_ARCDISPON (1 <<  8)  /* 0100: Rectangular area border display */
#define R_GLCDC_GR_AB1_ARCON (1 << 12)      /* 1000: Rectangular area alpha blending control */

/* Graphics Alpha Blending Control Register 2 (32-bits) *********************/

#define R_GLCDC_GR_AB2_GRCVW_SHIFT (0)
#define R_GLCDC_GR_AB2_GRCVW_MASK (0x7ff)   /* [10..0] Graphics image area vertical width */
#define R_GLCDC_GR_AB2_GRCVS_SHIFT (16)
#define R_GLCDC_GR_AB2_GRCVS_MASK (0x7ff)   /* [26..16] Graphics image area vertical start */

/* Graphics Alpha Blending Control Register 3 (32-bits) *********************/

#define R_GLCDC_GR_AB3_GRCHW_SHIFT (0)
#define R_GLCDC_GR_AB3_GRCHW_MASK (0x7ff)   /* [10..0] Graphics image area horizontal width */
#define R_GLCDC_GR_AB3_GRCHS_SHIFT (16)
#define R_GLCDC_GR_AB3_GRCHS_MASK (0x7ff)   /* [26..16] Graphics image area horizontal start */

/* Graphics Alpha Blending Control Register 4 (32-bits) *********************/

#define R_GLCDC_GR_AB4_ARCVW_SHIFT (0)
#define R_GLCDC_GR_AB4_ARCVW_MASK (0x7ff)   /* [10..0] Rect area vertical width */
#define R_GLCDC_GR_AB4_ARCVS_SHIFT (16)
#define R_GLCDC_GR_AB4_ARCVS_MASK (0x7ff)   /* [26..16] Rect area vertical start */

/* Graphics Alpha Blending Control Register 5 (32-bits) *********************/

#define R_GLCDC_GR_AB5_ARCHW_SHIFT (0)
#define R_GLCDC_GR_AB5_ARCHW_MASK (0x7ff)   /* [10..0] Rect area horizontal width */
#define R_GLCDC_GR_AB5_ARCHS_SHIFT (16)
#define R_GLCDC_GR_AB5_ARCHS_MASK (0x7ff)   /* [26..16] Rect area horizontal start */

/* Graphics Alpha Blending Control Register 6 (32-bits) *********************/

#define R_GLCDC_GR_AB6_ARCRATE_SHIFT (0)
#define R_GLCDC_GR_AB6_ARCRATE_MASK (0xff)  /* [7..0] Rect area blending frame rate */
#define R_GLCDC_GR_AB6_ARCCOEF_SHIFT (16)
#define R_GLCDC_GR_AB6_ARCCOEF_MASK (0x1ff) /* [24..16] Rect area blending coefficient */

/* Graphics Alpha Blending Control Register 7 (32-bits) *********************/

#define R_GLCDC_GR_AB7_CKON (1 <<  0)       /* 0001: RGB-index chroma-key control */
#define R_GLCDC_GR_AB7_ARCDEF_SHIFT (16)
#define R_GLCDC_GR_AB7_ARCDEF_MASK (0xff)   /* [23..16] Initial alpha value */

/* Graphics Alpha Blending Control Register 8 (32-bits) *********************/

#define R_GLCDC_GR_AB8_CKKR_SHIFT (0)
#define R_GLCDC_GR_AB8_CKKR_MASK (0xff)     /* [7..0] Chroma-key R signal */
#define R_GLCDC_GR_AB8_CKKB_SHIFT (8)
#define R_GLCDC_GR_AB8_CKKB_MASK (0xff)     /* [15..8] Chroma-key B signal */
#define R_GLCDC_GR_AB8_CKKG_SHIFT (16)
#define R_GLCDC_GR_AB8_CKKG_MASK (0xff)     /* [23..16] Chroma-key G signal */

/* Graphics Alpha Blending Control Register 9 (32-bits) *********************/

#define R_GLCDC_GR_AB9_CKR_SHIFT (0)
#define R_GLCDC_GR_AB9_CKR_MASK (0xff)      /* [7..0] Replacement R value */
#define R_GLCDC_GR_AB9_CKB_SHIFT (8)
#define R_GLCDC_GR_AB9_CKB_MASK (0xff)      /* [15..8] Replacement B value */
#define R_GLCDC_GR_AB9_CKG_SHIFT (16)
#define R_GLCDC_GR_AB9_CKG_MASK (0xff)      /* [23..16] Replacement G value */
#define R_GLCDC_GR_AB9_CKA_SHIFT (24)
#define R_GLCDC_GR_AB9_CKA_MASK (0xff)      /* [31..24] Replacement A value */

/* Graphics Background Color Control Register (32-bits) *********************/

#define R_GLCDC_GR_BASE_R_SHIFT (0)
#define R_GLCDC_GR_BASE_R_MASK (0xff)       /* [7..0] Background color R value */
#define R_GLCDC_GR_BASE_B_SHIFT (8)
#define R_GLCDC_GR_BASE_B_MASK (0xff)       /* [15..8] Background color B value */
#define R_GLCDC_GR_BASE_G_SHIFT (16)
#define R_GLCDC_GR_BASE_G_MASK (0xff)       /* [23..16] Background color G value */

/* Graphics CLUT Table Interrupt Control Register (32-bits) *****************/

#define R_GLCDC_GR_CLUTINT_LINE_SHIFT (0)
#define R_GLCDC_GR_CLUTINT_LINE_MASK (0x7ff) /* [10..0] Detection line number */
#define R_GLCDC_GR_CLUTINT_SEL (1 << 16)     /* 00010000: CLUT table control */

/* Graphics Status Monitor Register (32-bits, read-only) ********************/

#define R_GLCDC_GR_MON_ARCST (1 <<  0)      /* 0001: Rect area blending status */
#define R_GLCDC_GR_MON_UNDFLST (1 << 16)    /* 00010000: Underflow status */

/* Gamma Register Update Control Register (32-bits) *************************/

#define R_GLCDC_GAM_LATCH_VEN (1 <<  0)   /* 0001: Gamma register reflection control */

/* Gamma Correction Block Function Switch Register (32-bits) ****************/

#define R_GLCDC_GAM_GAM_SW_GAMON (1 <<  0) /* 0001: Gamma correction on/off */

/* Gamma Correction Block Table Setting Register (32-bits x8) ***************/

#define R_GLCDC_GAM_LUT_HIGH_SHIFT (0)
#define R_GLCDC_GAM_LUT_HIGH_MASK (0x7ff)   /* [10..0] Area gain, high part */
#define R_GLCDC_GAM_LUT_LOW_SHIFT (16)
#define R_GLCDC_GAM_LUT_LOW_MASK (0x7ff)    /* [26..16] Area gain, low part */

/* Gamma Correction Block Area Setting Register (32-bits x5) ****************/

#define R_GLCDC_GAM_AREA_HIGH_SHIFT (0)
#define R_GLCDC_GAM_AREA_HIGH_MASK (0x3ff)  /* [9..0] Area start threshold, high part */
#define R_GLCDC_GAM_AREA_MID_SHIFT (10)
#define R_GLCDC_GAM_AREA_MID_MASK (0x3ff)   /* [19..10] Area start threshold, mid part */
#define R_GLCDC_GAM_AREA_LOW_SHIFT (20)
#define R_GLCDC_GAM_AREA_LOW_MASK (0x3ff)   /* [29..20] Area start threshold, low part */

/* Output Control Block Register Update Control Register (32-bits) **********/

#define R_GLCDC_OUT_VLATCH_VEN (1 <<  0)    /* 0001: Output control register reflection */

/* Output Control Block Output Interface Register (32-bits) *****************/

#define R_GLCDC_OUT_SET_PHASE_SHIFT (0)
#define R_GLCDC_OUT_SET_PHASE_MASK (0x3)    /* [1..0] Serial RGB data delay, OUTCLK basis */
#define R_GLCDC_OUT_SET_DIRSEL (1 <<  4)    /* 0010: Serial RGB invalid data position */
#define R_GLCDC_OUT_SET_FRQSEL_SHIFT (8)
#define R_GLCDC_OUT_SET_FRQSEL_MASK (0x3)   /* [9..8] Serial RGB clock division */
#define R_GLCDC_OUT_SET_FORMAT_SHIFT (12)
#define R_GLCDC_OUT_SET_FORMAT_MASK (0x3)   /* [13..12] Output format select */
#  define R_GLCDC_OUT_SET_FORMAT_RGB888 (0 << R_GLCDC_OUT_SET_FORMAT_SHIFT)
#  define R_GLCDC_OUT_SET_FORMAT_RGB666 (1 << R_GLCDC_OUT_SET_FORMAT_SHIFT)
#  define R_GLCDC_OUT_SET_FORMAT_RGB565 (2 << R_GLCDC_OUT_SET_FORMAT_SHIFT)
#  define R_GLCDC_OUT_SET_FORMAT_SERIALRGB (3 << R_GLCDC_OUT_SET_FORMAT_SHIFT)
#define R_GLCDC_OUT_SET_SWAPON (1 << 24)    /* 01000000: Pixel order control */
#define R_GLCDC_OUT_SET_ENDIANON (1 << 28)  /* 10000000: Bit endian change control */

/* Output Control Block Brightness Correction Register 1 (32-bits) **********/

#define R_GLCDC_OUT_BRIGHT1_BRTG_SHIFT (0)
#define R_GLCDC_OUT_BRIGHT1_BRTG_MASK (0x3ff) /* [9..0] G signal DC adjustment, +512 offset */

/* Output Control Block Brightness Correction Register 2 (32-bits) **********/

#define R_GLCDC_OUT_BRIGHT2_BRTR_SHIFT (0)
#define R_GLCDC_OUT_BRIGHT2_BRTR_MASK (0x3ff) /* [9..0] R signal DC adjustment, +512 offset */
#define R_GLCDC_OUT_BRIGHT2_BRTB_SHIFT (16)
#define R_GLCDC_OUT_BRIGHT2_BRTB_MASK (0x3ff) /* [25..16] B signal DC adjustment, +512 offset */

/* Output Control Block Contrast Correction Register (32-bits) **************/

#define R_GLCDC_OUT_CONTRAST_CONTR_SHIFT (0)
#define R_GLCDC_OUT_CONTRAST_CONTR_MASK (0xff) /* [7..0] R signal gain */
#define R_GLCDC_OUT_CONTRAST_CONTB_SHIFT (8)
#define R_GLCDC_OUT_CONTRAST_CONTB_MASK (0xff) /* [15..8] B signal gain */
#define R_GLCDC_OUT_CONTRAST_CONTG_SHIFT (16)
#define R_GLCDC_OUT_CONTRAST_CONTG_MASK (0xff) /* [23..16] G signal gain */

/* Output Control Block Panel Dither Correction Register (32-bits) **********/

#define R_GLCDC_OUT_PDTHA_PD_SHIFT (0)
#define R_GLCDC_OUT_PDTHA_PD_MASK (0x3)     /* [1..0] Pattern D value */
#define R_GLCDC_OUT_PDTHA_PC_SHIFT (4)
#define R_GLCDC_OUT_PDTHA_PC_MASK (0x3)     /* [5..4] Pattern C value */
#define R_GLCDC_OUT_PDTHA_PB_SHIFT (8)
#define R_GLCDC_OUT_PDTHA_PB_MASK (0x3)     /* [9..8] Pattern B value */
#define R_GLCDC_OUT_PDTHA_PA_SHIFT (12)
#define R_GLCDC_OUT_PDTHA_PA_MASK (0x3)     /* [13..12] Pattern A value */
#define R_GLCDC_OUT_PDTHA_FORM_SHIFT (16)
#define R_GLCDC_OUT_PDTHA_FORM_MASK (0x3)   /* [17..16] Dither output format; encodes like OUT_SET.FORMAT */
#  define R_GLCDC_OUT_PDTHA_FORM_RGB565 (2 << R_GLCDC_OUT_PDTHA_FORM_SHIFT)
#define R_GLCDC_OUT_PDTHA_SEL_SHIFT (20)
#define R_GLCDC_OUT_PDTHA_SEL_MASK (0x3)    /* [21..20] Operation mode */
#  define R_GLCDC_OUT_PDTHA_SEL_ALWAYS (1 << R_GLCDC_OUT_PDTHA_SEL_SHIFT)
#  define R_GLCDC_OUT_PDTHA_SEL_TRUNCATE (3 << R_GLCDC_OUT_PDTHA_SEL_SHIFT)

/* Output Control Block Output Phase Control Register (32-bits) *************/

#define R_GLCDC_OUT_CLKPHASE_TCON3EDGE (1 <<  3)  /* 0008: LCD_TCON3 output phase */
#define R_GLCDC_OUT_CLKPHASE_TCON2EDGE (1 <<  4)  /* 0010: LCD_TCON2 output phase */
#define R_GLCDC_OUT_CLKPHASE_TCON1EDGE (1 <<  5)  /* 0020: LCD_TCON1 output phase */
#define R_GLCDC_OUT_CLKPHASE_TCON0EDGE (1 <<  6)  /* 0040: LCD_TCON0 output phase */
#define R_GLCDC_OUT_CLKPHASE_LCDEDGE (1 <<  8)    /* 0100: LCD_DATA output phase */
#define R_GLCDC_OUT_CLKPHASE_FRONTGAM (1 << 12)   /* 1000: Correction control position */

/* TCON Reference Timing Setting Register (32-bits) *************************/

#define R_GLCDC_TCON_TIM_OFFSET_SHIFT (0)
#define R_GLCDC_TCON_TIM_OFFSET_MASK (0x7ff)  /* [10..0] HSYNC generation reference, pixels */
#define R_GLCDC_TCON_TIM_HALF_SHIFT (16)
#define R_GLCDC_TCON_TIM_HALF_MASK (0x7ff)    /* [26..16] VSYNC generation change timing */

/* TCON Vertical Timing Setting Register A1/B1 (32-bits) ********************/

#define R_GLCDC_TCON_STVA1_VW_SHIFT (0)
#define R_GLCDC_TCON_STVA1_VW_MASK (0x7ff)  /* [10..0] STVA1 signal assertion width */
#define R_GLCDC_TCON_STVA1_VS_SHIFT (16)
#define R_GLCDC_TCON_STVA1_VS_MASK (0x7ff)  /* [26..16] STVA1 signal first change timing */
#define R_GLCDC_TCON_STVB1_VW_SHIFT (0)
#define R_GLCDC_TCON_STVB1_VW_MASK (0x7ff)  /* [10..0] STVB1 signal assertion width */
#define R_GLCDC_TCON_STVB1_VS_SHIFT (16)
#define R_GLCDC_TCON_STVB1_VS_MASK (0x7ff)  /* [26..16] STVB1 signal first change timing */

/* TCON Vertical Timing Setting Register A2/B2 (32-bits) ********************/

/* STVA2/STVB2.SEL output signal select (same encoding for both; FSP
 * glcdc_tcon_signal_select_t, r_glcdc.c:1249 writes the raw value into
 * the TCON pin's x2 register)
 */

#define R_GLCDC_TCON_SEL_SHIFT (0)
#define R_GLCDC_TCON_SEL_MASK (0x7)         /* [2..0] Output signal select */
#  define R_GLCDC_TCON_SEL_STVA_VS (0 << R_GLCDC_TCON_SEL_SHIFT)
#  define R_GLCDC_TCON_SEL_STVB_VE (1 << R_GLCDC_TCON_SEL_SHIFT)
#  define R_GLCDC_TCON_SEL_STHA_HS (2 << R_GLCDC_TCON_SEL_SHIFT)
#  define R_GLCDC_TCON_SEL_STHB_HE (3 << R_GLCDC_TCON_SEL_SHIFT)
#  define R_GLCDC_TCON_SEL_DE (7 << R_GLCDC_TCON_SEL_SHIFT)
#define R_GLCDC_TCON_STVA2_INV (1 <<  4)    /* 0010: STVA2 polarity inversion */
#define R_GLCDC_TCON_STVB2_INV (1 <<  4)    /* 0010: STVB2 polarity inversion */

/* TCON Horizontal Timing Setting Register STHA1/STHB1 (32-bits) ************/

#define R_GLCDC_TCON_STHA1_HW_SHIFT (0)
#define R_GLCDC_TCON_STHA1_HW_MASK (0x7ff)  /* [10..0] STHA1 signal assertion width */
#define R_GLCDC_TCON_STHA1_HS_SHIFT (16)
#define R_GLCDC_TCON_STHA1_HS_MASK (0x7ff)  /* [26..16] STHA1 signal first change timing */
#define R_GLCDC_TCON_STHB1_HW_SHIFT (0)
#define R_GLCDC_TCON_STHB1_HW_MASK (0x7ff)  /* [10..0] STHB1 signal assertion width */
#define R_GLCDC_TCON_STHB1_HS_SHIFT (16)
#define R_GLCDC_TCON_STHB1_HS_MASK (0x7ff)  /* [26..16] STHB1 signal first change timing */

/* TCON Horizontal Timing Setting Register STHA2/STHB2 (32-bits) ************/

#define R_GLCDC_TCON_STHA2_INV (1 <<  4)    /* 0010: STHA2 polarity inversion */
#define R_GLCDC_TCON_STHA2_HSSEL (1 <<  8)  /* 0100: STHA2 generation reference timing */
#define R_GLCDC_TCON_STHB2_INV (1 <<  4)    /* 0010: STHB2 polarity inversion */
#define R_GLCDC_TCON_STHB2_HSSEL (1 <<  8)  /* 0100: STHB2 generation reference timing */

/* TCON Data Enable Polarity Setting Register (32-bits) *********************/

#define R_GLCDC_TCON_DE_INV (1 <<  0)       /* 0001: DE signal polarity inversion */

/* System Control Block State Detection Control Register (32-bits) **********/

#define R_GLCDC_SYSCNT_DTCTEN_VPOSDTC (1 <<  0)   /* 0001: Specified line detection control */
#define R_GLCDC_SYSCNT_DTCTEN_L1UNDFDTC (1 <<  1) /* 0002: Graphics 1 underflow detection control */
#define R_GLCDC_SYSCNT_DTCTEN_L2UNDFDTC (1 <<  2) /* 0004: Graphics 2 underflow detection control */

/* System Control Block Interrupt Request Enable Control Register (32-bits) */

#define R_GLCDC_SYSCNT_INTEN_VPOSINTEN (1 <<  0)   /* 0001: GLCDC_VPOS interrupt enable */
#define R_GLCDC_SYSCNT_INTEN_L1UNDFINTEN (1 <<  1) /* 0002: GLCDC_L1UNDF interrupt enable */
#define R_GLCDC_SYSCNT_INTEN_L2UNDFINTEN (1 <<  2) /* 0004: GLCDC_L2UNDF interrupt enable */

/* System Control Block Status Clear Register (32-bits) *********************/

#define R_GLCDC_SYSCNT_STCLR_VPOSCLR (1 <<  0)   /* 0001: Specified line detection flag clear */
#define R_GLCDC_SYSCNT_STCLR_L1UNDFCLR (1 <<  1) /* 0002: Graphics 1 underflow flag clear */
#define R_GLCDC_SYSCNT_STCLR_L2UNDFCLR (1 <<  2) /* 0004: Graphics 2 underflow flag clear */

/* System Control Block Status Monitor Register (32-bits, read-only) ********/

#define R_GLCDC_SYSCNT_STMON_VPOS (1 <<  0)   /* 0001: Specified line detection flag */
#define R_GLCDC_SYSCNT_STMON_L1UNDF (1 <<  1) /* 0002: Graphics 1 underflow flag */
#define R_GLCDC_SYSCNT_STMON_L2UNDF (1 <<  2) /* 0004: Graphics 2 underflow flag */

/* System Control Block Version and Panel Clock Control Register (32-bits) */

#define R_GLCDC_SYSCNT_PANEL_CLK_DCDR_SHIFT (0)
#define R_GLCDC_SYSCNT_PANEL_CLK_DCDR_MASK (0x3f)  /* [5..0] Clock division ratio; value = ratio, 1..64
                                                    * (proven panel config: 24 -> 10 MHz pixel clock
                                                    * from the 240 MHz PLL, K0.3) */
#define R_GLCDC_SYSCNT_PANEL_CLK_CLKEN (1 <<  6)   /* 0040: Panel clock output enable; must be 0
                                                    * while PIXSEL/CLKSEL/DCDR change */
#define R_GLCDC_SYSCNT_PANEL_CLK_CLKSEL (1 <<  8)  /* 0100: Panel clock source; 1 = PLL (FSP
                                                    * GLCDC_CLK_SRC_INTERNAL), 0 = external */
#define R_GLCDC_SYSCNT_PANEL_CLK_PIXSEL (1 << 12)  /* 1000: Pixel clock select; 1 = serial RGB,
                                                    * must match OUT_SET.FRQSEL[1] */
#define R_GLCDC_SYSCNT_PANEL_CLK_VER_SHIFT (16)
#define R_GLCDC_SYSCNT_PANEL_CLK_VER_MASK (0xffff) /* [31..16] GLCDC version information */

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_GLCDC_H */
