/****************************************************************************
 * arch/arm/src/common/renesas/ra/hardware/ra_gpt.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_GPT_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_GPT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "ra_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* General PWM Timer (GPT) register offsets.  Identical across the RA
 * families supported so far (RA4M1, RA6M3): every channel has its own
 * register window at <base>, and the layout matches the CMSIS R_GPT0_Type
 * (size 0xf0; RA6M3 R7FA6M3AH.h:9653-11046, RA4M1 equivalent).  GTCCRA..F
 * are the words of the GTCCR[6] window at 0x4c (index order A,B,C,E,D,F).
 */

/* Register Offsets *********************************************************/

#define R_GPT_GTWP_OFFSET        0x0000  /* Write Protection Register */
#define R_GPT_GTSTR_OFFSET       0x0004  /* Software Start Register */
#define R_GPT_GTSTP_OFFSET       0x0008  /* Software Stop Register */
#define R_GPT_GTCLR_OFFSET       0x000C  /* Software Clear Register */
#define R_GPT_GTSSR_OFFSET       0x0010  /* Start Source Select Register */
#define R_GPT_GTPSR_OFFSET       0x0014  /* Stop Source Select Register */
#define R_GPT_GTCSR_OFFSET       0x0018  /* Clear Source Select Register */
#define R_GPT_GTUPSR_OFFSET      0x001C  /* Up Count Source Select Register */
#define R_GPT_GTDNSR_OFFSET      0x0020  /* Down Count Source Select Register */
#define R_GPT_GTICASR_OFFSET     0x0024  /* Input Capture Source Select Register A */
#define R_GPT_GTICBSR_OFFSET     0x0028  /* Input Capture Source Select Register B */
#define R_GPT_GTCR_OFFSET        0x002C  /* Control Register */
#define R_GPT_GTUDDTYC_OFFSET    0x0030  /* Count Direction and Duty Setting Register */
#define R_GPT_GTIOR_OFFSET       0x0034  /* I/O Control Register */
#define R_GPT_GTINTAD_OFFSET     0x0038  /* Interrupt Output Setting Register */
#define R_GPT_GTST_OFFSET        0x003C  /* Status Register (alias: GTSR) */
#define R_GPT_GTBER_OFFSET       0x0040  /* Buffer Enable Register */
#define R_GPT_GTCNT_OFFSET       0x0048  /* Counter Register */
#define R_GPT_GTCCRA_OFFSET      0x004C  /* Compare Capture Register A */
#define R_GPT_GTCCRB_OFFSET      0x0050  /* Compare Capture Register B */
#define R_GPT_GTCCRC_OFFSET      0x0054  /* Compare Capture Register C */
#define R_GPT_GTCCRE_OFFSET      0x0058  /* Compare Capture Register E */
#define R_GPT_GTCCRD_OFFSET      0x005C  /* Compare Capture Register D */
#define R_GPT_GTCCRF_OFFSET      0x0060  /* Compare Capture Register F */
#define R_GPT_GTPR_OFFSET        0x0064  /* Cycle Setting Register */
#define R_GPT_GTPBR_OFFSET       0x0068  /* Cycle Setting Buffer Register */
#define R_GPT_GTDTCR_OFFSET      0x0088  /* Dead Time Control Register */
#define R_GPT_GTDVU_OFFSET       0x008C  /* Dead Time Value Register U */

/* Register Bitfield Definitions ********************************************/

/* General PWM Timer Write-Protection Register (GTWP) */

#define R_GPT_GTWP_WP                 (1 << 0)                          /* Register Write Disable (b0) */
#define R_GPT_GTWP_PRKEY_SHIFT        (8)
#define R_GPT_GTWP_PRKEY_MASK         (0xFF << R_GPT_GTWP_PRKEY_SHIFT)  /* GTWP Key Code (b15:b8) */
#  define R_GPT_GTWP_PRKEY            (0xA5 << R_GPT_GTWP_PRKEY_SHIFT)  /* Key code to enable write access */

/* General PWM Timer I/O Control Register (GTIOR) */

#define R_GPT_GTIOR_GTIOA_SHIFT       (0)
#define R_GPT_GTIOR_GTIOA_MASK        (0x1F << R_GPT_GTIOR_GTIOA_SHIFT)           /* GTIOCA Pin Function Select (b4:b0) */
#  define R_GPT_GTIOR_GTIOA_SET25     (0x19 << R_GPT_GTIOR_GTIOA_SHIFT)           /* Initial out: H; cycle end: H; compare match: L */
#define R_GPT_GTIOR_OAE               (1 << 8)                                    /* GTIOCA Output Enable */
#define R_GPT_GTIOR_GTIOB_SHIFT       (16)
#define R_GPT_GTIOR_GTIOB_MASK        (0x1F << R_GPT_GTIOR_GTIOB_SHIFT)
#  define R_GPT_GTIOR_GTIOB_SET25     (0x19 << R_GPT_GTIOR_GTIOB_SHIFT)           /* Initial out: H; cycle end: H; compare match: L */
#define R_GPT_GTIOR_OBE               (1 << 24)                                   /* GTIOCB Output Enable */

/* General PWM Timer Control Register (GTCR) */

#define R_GPT_GTCR_CST                (1u << 0)                         /* Count Start (b0) */
#define R_GPT_GTCR_MD_SHIFT           (16)
#define R_GPT_GTCR_MD_MASK            (0xFu << R_GPT_GTCR_MD_SHIFT)     /* MD[19:16], CMSIS R_GPT0_Type */
#  define R_GPT_GTCR_MD_MOD0          (0 << R_GPT_GTCR_MD_SHIFT)        /* Saw-wave PWM mode */
#define R_GPT_GTCR_TPCS_SHIFT         (24)
#define R_GPT_GTCR_TPCS_MASK          (0x7u << R_GPT_GTCR_TPCS_SHIFT)
#  define R_GPT_GTCR_TPCS_DIV1        (0 << R_GPT_GTCR_TPCS_SHIFT)      /*  PCLKD/1 */
#  define R_GPT_GTCR_TPCS_DIV4        (1 << R_GPT_GTCR_TPCS_SHIFT)      /*  PCLKD/4 */
#  define R_GPT_GTCR_TPCS_DIV16       (2 << R_GPT_GTCR_TPCS_SHIFT)      /*  PCLKD/16 */
#  define R_GPT_GTCR_TPCS_DIV64       (3 << R_GPT_GTCR_TPCS_SHIFT)      /*  PCLKD/64 */
#  define R_GPT_GTCR_TPCS_DIV256      (4 << R_GPT_GTCR_TPCS_SHIFT)      /*  PCLKD/256 */
#  define R_GPT_GTCR_TPCS_DIV1024     (5 << R_GPT_GTCR_TPCS_SHIFT)      /*  PCLKD/1024 */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* One entry of the family prescaler ladder: the GTCR.TPCS encoding for the
 * divider "div".  A ladder ends with a zero divider.
 */

struct ra_gpt_div_s
{
  uint16_t div;                       /* Counter clock divider */
  uint32_t tpcs;                      /* GTCR.TPCS field value */
};

/* GTIOC pin rows for one GPT channel.  Outputs without a family pin row
 * carry the ra_gpt_pin_none sentinel; the driver never muxes such a pad.
 */

struct ra_gpt_pins_s
{
  gpio_pinset_t a;                    /* GTIOCA pinset */
  gpio_pinset_t b;                    /* GTIOCB pinset */
};

/* Sentinel: "no pin routed to this output on this family" */

#define RA_GPT_PIN_NONE ((gpio_pinset_t){PORT_INVALID, PIN_INVALID, 0})

/* Family description of the GPT block: everything that differs between RA
 * families lives in one table of this type, assembled in ra_pwm.c from the
 * family hardware headers.
 */

struct ra_gpt_family_s
{
  uint8_t                        nchannels;  /* Number of GPT channels */
  uint32_t                       counter32;  /* Bitmask of 32-bit counter channels */
  uint32_t                       pclk;       /* Counter clock (PCLKD) frequency, Hz */
  uint32_t                       mstp_reg;   /* Module-stop register address */
  FAR const uint32_t            *mstp_masks; /* [nchannels] module-stop bit per channel */
  FAR const uint32_t            *bases;      /* [nchannels] register window per channel */
  FAR const struct ra_gpt_pins_s *pins;      /* [nchannels] GTIOC pin rows */
  FAR const struct ra_gpt_div_s  *divs;      /* Prescaler ladder, div==0 terminated */
};

#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_GPT_H */
