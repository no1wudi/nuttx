/****************************************************************************
 * arch/arm/src/common/renesas/ra/hardware/ra_sdhi.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_SDHI_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_SDHI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "ra_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SD/MMC Host Interface (SDHI) register offsets.  Identical across the RA
 * families supported so far (RA6M3): both channels share the one
 * R_SDHI0_Type layout (CMSIS R7FA6M3AH.h:14968-15432, R_SDHI0 @
 * 0x40062000, R_SDHI1 @ 0x40062400).  Interrupt flags clear on writing 0
 * to the bit,
 * so the ISR writes back the inverted, processed mask (FSP r_sdhi.c
 * access_irq_process).
 */

/* Register Offsets *********************************************************/

#define R_SDHI_SD_CMD_OFFSET       0x0000  /* Command Type Register */
#define R_SDHI_SD_ARG_OFFSET       0x0008  /* SD Command Argument Register (arg[15:0]) */
#define R_SDHI_SD_ARG1_OFFSET      0x000C  /* SD Command Argument Register 1 (arg[31:16]) */
#define R_SDHI_SD_STOP_OFFSET      0x0010  /* Data Stop Register */
#define R_SDHI_SD_SECCNT_OFFSET    0x0014  /* Block Count Register */
#define R_SDHI_SD_RSP10_OFFSET     0x0018  /* Response Register 10 (R1/R3/R6/R7 payload) */
#define R_SDHI_SD_RSP32_OFFSET     0x0020  /* Response Register 32 */
#define R_SDHI_SD_RSP54_OFFSET     0x0028  /* Response Register 54 */
#define R_SDHI_SD_RSP76_OFFSET     0x0030  /* Response Register 76 (R2 MS word) */
#define R_SDHI_SD_INFO1_OFFSET     0x0038  /* SD Card Interrupt Flag Register 1 */
#define R_SDHI_SD_INFO2_OFFSET     0x003C  /* SD Card Interrupt Flag Register 2 */
#define R_SDHI_SD_INFO1_MASK_OFFSET 0x0040 /* SD_INFO1 Interrupt Mask Register */
#define R_SDHI_SD_INFO2_MASK_OFFSET 0x0044 /* SD_INFO2 Interrupt Mask Register */
#define R_SDHI_SD_CLK_CTRL_OFFSET  0x0048  /* SD Clock Control Register */
#define R_SDHI_SD_SIZE_OFFSET      0x004C  /* Transfer Data Length Register */
#define R_SDHI_SD_OPTION_OFFSET    0x0050  /* SD Card Access Control Option Register */
#define R_SDHI_SD_ERR_STS1_OFFSET  0x0058  /* SD Error Status Register 1 (RO, HM 43.2.17) */
#define R_SDHI_SD_ERR_STS2_OFFSET  0x005C  /* SD Error Status Register 2 (RO, HM 43.2.18) */
#define R_SDHI_SD_BUF0_OFFSET      0x0060  /* SD Buffer Register (32-bit FIFO port) */
#define R_SDHI_SD_DMAEN_OFFSET     0x01B0  /* DMA Mode Enable Register */
#define R_SDHI_SOFT_RST_OFFSET     0x01C0  /* Software Reset Register */
#define R_SDHI_SDIF_MODE_OFFSET    0x01CC  /* SD Interface Mode Setting Register */
#define R_SDHI_EXT_SWAP_OFFSET     0x01E0  /* Swap Control Register */

/* Register Bitfield Definitions ********************************************/

/* Command Type Register (SD_CMD).  In RSPTP=0 "normal mode" the response
 * type and transfer method auto-decode from ACMD+CMDIDX (extended modes are
 * not used by this driver); the ACMD bit must follow a CMD55 (FSP
 * SDHI_PRV_CMD_C_ACMD, r_sdhi_private.h:50).  CMDTP/CMDRW/TRSTP are only
 * valid with RSPTP=011b..111b (RA6M3 HM 43.2.1 SD_CMD note 2): in normal
 * mode the data phase of CMD17/18/24/25 decodes from the index alone; the
 * HM single-block-write example issues CMD24 as plain 0x0018 (43.3.7.1c).
 */

#define R_SDHI_SD_CMD_CMDIDX_MASK  (0x3f << 0)   /* [5:0] Command Index */
#define R_SDHI_SD_CMD_ACMD         (1u << 6)     /* [6] Application Command */
#define R_SDHI_SD_CMD_RSPTP_NORMAL (0u << 8)     /* [10:8] Normal mode (auto-decode) */

/* Data Stop Register (SD_STOP) */

#define R_SDHI_SD_STOP_STP         (1u << 0)     /* [0] Abort sequence */
#define R_SDHI_SD_STOP_SEC         (1u << 8)     /* [8] Enable SD_SECCNT + auto CMD12 */

/* SD_INFO1 Interrupt Flag Register 1 */

#define R_SDHI_SD_INFO1_RSPEND     (1u << 0)     /* [0] Response End */
#define R_SDHI_SD_INFO1_ACEND      (1u << 2)     /* [2] Access End */
#define R_SDHI_SD_INFO1_SDCDRM     (1u << 3)     /* [3] SDnCD Card Removal */
#define R_SDHI_SD_INFO1_SDCDIN     (1u << 4)     /* [4] SDnCD Card Insertion */
#define R_SDHI_SD_INFO1_SDCDMON    (1u << 5)     /* [5] SDnCD Monitor (RO) */
#define R_SDHI_SD_INFO1_SDWPMON    (1u << 7)     /* [7] SDnWP Monitor (RO) */
#define R_SDHI_SD_INFO1_SDD3RM     (1u << 8)     /* [8] DAT3 Card Removal */
#define R_SDHI_SD_INFO1_SDD3IN     (1u << 9)     /* [9] DAT3 Card Insertion */
#define R_SDHI_SD_INFO1_SDD3MON    (1u << 10)    /* [10] DAT3 Monitor (RO) */

/* SD_INFO2 Interrupt Flag Register 2 (bits 0-6, 15 are error flags) */

#define R_SDHI_SD_INFO2_CMDE       (1u << 0)     /* [0] Command Error */
#define R_SDHI_SD_INFO2_CRCE       (1u << 1)     /* [1] CRC Error */
#define R_SDHI_SD_INFO2_ENDE       (1u << 2)     /* [2] END Bit Error */
#define R_SDHI_SD_INFO2_DTO        (1u << 3)     /* [3] Data Timeout */
#define R_SDHI_SD_INFO2_ILW        (1u << 4)     /* [4] SD_BUF Illegal Write */
#define R_SDHI_SD_INFO2_ILR        (1u << 5)     /* [5] SD_BUF Illegal Read */
#define R_SDHI_SD_INFO2_RSPTO      (1u << 6)     /* [6] Response Timeout */
#define R_SDHI_SD_INFO2_SDD0MON    (1u << 7)     /* [7] DAT0 Monitor (RO) */
#define R_SDHI_SD_INFO2_BRE        (1u << 8)     /* [8] Buffer Read Enable */
#define R_SDHI_SD_INFO2_BWE        (1u << 9)     /* [9] Buffer Write Enable */
#define R_SDHI_SD_INFO2_CLKCTRLEN  (1u << 13)    /* [13] Clock divisor write window (RO) */
#define R_SDHI_SD_INFO2_CBSY       (1u << 14)    /* [14] Command sequence busy (RO) */
#define R_SDHI_SD_INFO2_ILA        (1u << 15)    /* [15] Illegal Access Error */

/* Error flags of SD_INFO2 the access ISR must process (FSP
 * SDHI_PRV_ACCESS_ERROR_MASK, r_sdhi.c:24-31).
 */

#define R_SDHI_SD_INFO2_ERROR_MASK \
  (R_SDHI_SD_INFO2_CMDE | R_SDHI_SD_INFO2_CRCE | R_SDHI_SD_INFO2_ENDE | \
   R_SDHI_SD_INFO2_DTO | R_SDHI_SD_INFO2_ILW | R_SDHI_SD_INFO2_ILR | \
   R_SDHI_SD_INFO2_RSPTO | R_SDHI_SD_INFO2_ILA)

/* SD_INFO1_MASK / SD_INFO2_MASK: bit set = interrupt disabled.
 * FSP's command-phase constant arms the error flags AND BRE/BWE (bits
 * 8/9 are CLEAR in 0x7c80; only the monitor bits are masked) -- legal
 * in FSP's DMA flow, hostile to a PIO pump; this driver's sendcmd
 * masks INFO2_MASK_ALL instead.
 */

#define R_SDHI_SD_INFO1_MASK_RSPENDM (1u << 0)   /* [0] RSPEND interrupt mask */
#define R_SDHI_SD_INFO1_MASK_ACENDM  (1u << 2)   /* [2] ACEND interrupt mask */
#define R_SDHI_SD_INFO1_MASK_ALL     (0x31dU)    /* FSP r_sdhi.c:139 */
#define R_SDHI_SD_INFO2_MASK_CMD_SEND (0x7c80U)  /* FSP r_sdhi.c:76 */
#define R_SDHI_SD_INFO2_MASK_BUFREQ  (0x300U)    /* BREM|BWEM pair (r_sdhi.c:140) */

/* CMD_SEND with BREM set (BWE armed, BRE masked): the write data-phase mask
 * of the HM single-block-write flow, 0x7d80 (43.3.7.1e).
 */

#define R_SDHI_SD_INFO2_MASK_WRITE  (R_SDHI_SD_INFO2_MASK_CMD_SEND | \
                                     (R_SDHI_SD_INFO2_MASK_BUFREQ & ~0x200U))

/* CMD_SEND with BWEM set (BRE armed, BWE masked): the read data-phase mask,
 * 0x7e80 (HM single-block-read flow, 43.3.6.1d).
 */

#define R_SDHI_SD_INFO2_MASK_READ   (R_SDHI_SD_INFO2_MASK_CMD_SEND | \
                                     (R_SDHI_SD_INFO2_MASK_BUFREQ & ~0x100U))

/* Every writable mask bit set (BREM/BWEM included): fully silent poll
 * phase.  Bits 7,10,12-14 read as 0 and bit 11 as 1 (HM 43.2.13), so the
 * readback of this value is 0x8bff.
 */

#define R_SDHI_SD_INFO2_MASK_ALL     (0xffffU)

/* SD Clock Control Register (SD_CLK_CTRL).  CLKSEL divides PCLKA:
 * 0x00=PCLK/2, 0x01=/4 ... one-hot (1<<(shift-1)), 0x80=/512, 0xFF=PCLK/1
 * (FSP r_sdhi_max_clock_rate_set, r_sdhi.c:1185-1233).  CLKEN gates the
 * SD clock output; CLKCTRLEN lets the hardware gate it per command.
 */

#define R_SDHI_SD_CLK_CTRL_CLKSEL_MASK (0xff << 0) /* [7:0] Frequency select */
#define R_SDHI_SD_CLK_CTRL_CLKEN        (1u << 8)  /* [8] SD clock output enable */
#define R_SDHI_SD_CLK_CTRL_CLKCTRLEN    (1u << 9)  /* [9] Automatic clock control */
#define R_SDHI_SD_CLK_CTRL_AUTO         (0x300U)   /* CLKEN + CLKCTRLEN */
#define R_SDHI_SD_CLK_CTRL_DEFAULT      (0x20U)    /* FSP hw_cfg reset value */

/* SD Card Access Control Option Register (SD_OPTION).  WIDTH8=1b: 4-bit bus
 * (encoding 0), WIDTH8=4: 1-bit bus (FSP r_sdhi_bus_width_set 1976-1987);
 * on this IP WIDTH8[13] selects between 1 bit and 4 bits only.
 */

#define R_SDHI_SD_OPTION_DEFAULT    (0x40e0U)     /* FSP r_sdhi.c:125 */
#define R_SDHI_SD_OPTION_WIDTH_MASK (7u << 13)    /* [15:13] width encoding */
#define R_SDHI_SD_OPTION_WIDTH8     (1u << 13)    /* [13] Bus width (see above) */
#define R_SDHI_SD_OPTION_WIDTH_1BIT (4u << 13)    /* 1-bit bus */
#define R_SDHI_SD_OPTION_WIDTH_4BIT (0u << 13)    /* 4-bit bus */

/* Software Reset Register (SOFT_RST); 0 resets the SD interface unit,
 * 1 releases it (FSP R_SDHI_Open r_sdhi.c:345-346, hw_cfg 1247-1248).
 */

#define R_SDHI_SOFT_RST_SDRST       (1u << 0)

/* DMA Mode Enable Register (SD_DMAEN); kept 0 in PIO mode.  Setting
 * DMAEN[1] turns BRE/BWE into an external DMA transfer request instead of
 * interrupt flags (FSP r_sdhi.c:2064-2066).
 */

#define R_SDHI_SD_DMAEN_DMAEN       (1u << 1)

/* FSP init timeouts, r_sdhi.c:99-108 */

#define R_SDHI_RESPONSE_TIMEOUT_US  (10000U)      /* Response phase */
#define R_SDHI_DATA_TIMEOUT_US      (500000U)     /* Data phase */
#define R_SDHI_BUSY_TIMEOUT_US      (5000000U)    /* DAT0 busy release */
#define R_SDHI_CLKCTRLEN_TRIES      (8U * 512U)   /* r_sdhi.c:138 */

/* Identification clock cap and the 74-clock power-up delay */

#define R_SDHI_INIT_MAX_CLOCK_HZ    (400000U)
#define R_SDHI_MAX_CLOCK_DIV_SHIFT  (9U)          /* /512 max (r_sdhi.c:92) */

/* SDHI pad rows for one channel.  Pads without a family pin row carry the
 * RA_SDHI_PIN_NONE sentinel; the driver never muxes such a pad.
 */

struct ra_sdhi_pins_s
{
  gpio_pinset_t clk;                  /* SDCLK pinset */
  gpio_pinset_t cmd;                  /* SD_CMD pinset */
  gpio_pinset_t dat0;                 /* SD_DAT0 pinset */
  gpio_pinset_t dat1;                 /* SD_DAT1 pinset */
  gpio_pinset_t dat2;                 /* SD_DAT2 pinset */
  gpio_pinset_t dat3;                 /* SD_DAT3 pinset */
};

/* Sentinel: "no pad routed to this channel on this family/board" */

#define RA_SDHI_PIN_NONE ((gpio_pinset_t){PORT_INVALID, PIN_INVALID, 0})

/* Family description of the SDHI block: everything that differs between RA
 * families lives in one table of this type, assembled in ra_sdio.c from the
 * family hardware headers.
 */

struct ra_sdhi_family_s
{
  uint8_t                             nchannels;   /* Number of SDHI channels */
  uint32_t                            valid_mask;  /* Bitmask of present channels */
  uint32_t                            pclk;        /* Functional clock (PCLKA), Hz */

  /* Smallest SD_CLK_CTRL divisor shift (BSP_FEATURE_SDHI_MIN_CLOCK_
   * DIVISION_SHIFT).
   */

  uint8_t                             min_div_shift;
  FAR const uint32_t                 *bases;       /* [nchannels] register base */
  FAR const uint32_t                 *mstp_masks;  /* [nchannels] module-stop bit */
  FAR const struct ra_sdhi_pins_s    *pins;        /* [nchannels] pad rows */
};

#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_HARDWARE_RA_SDHI_H */
