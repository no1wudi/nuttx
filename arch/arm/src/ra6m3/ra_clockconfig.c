/****************************************************************************
 * arch/arm/src/ra6m3/ra_clockconfig.c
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
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "ra_clockconfig.h"
#include "hardware/ra6m3_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* R_FCACHE register addresses.  R_FCACHE_Type is at 0x4001C000. */

#define R_FCACHE_BASE                 0x4001C000UL
#define R_FCACHE_FCACHEE_OFFSET       0x0100 /* Flash Cache Enable Register (16-bits) */
#define R_FCACHE_FLWT_OFFSET          0x011c /* Flash Wait Cycle Register (8-bits) */

#  define R_FCACHE_FCACHEE            (R_FCACHE_BASE + R_FCACHE_FCACHEE_OFFSET)
#  define R_FCACHE_FLWT               (R_FCACHE_BASE + R_FCACHE_FLWT_OFFSET)

#define R_FCACHE_FCACHEE_FCACHEEN     (1 << 0) /* 01: FCACHE Enable */

/* R_SYSTEM register addresses (offsets from R_SYSTEM_BASE). */

#define R_SYSTEM_SCKDIVCR_OFFSET      0x0020 /* System Clock Division Control Register (32-bits) */
#define R_SYSTEM_SCKDIVCR2_OFFSET     0x0024 /* System Clock Division Control Register 2 (16-bits) */
#define R_SYSTEM_SCKSCR_OFFSET        0x0026 /* System Clock Source Control Register (8-bits) */
#define R_SYSTEM_PLLCCR_OFFSET        0x0028 /* PLL Clock Control Register (16-bits) */
#define R_SYSTEM_PLLCR_OFFSET         0x002a /* PLL Control Register (8-bits) */
#define R_SYSTEM_MOSCCR_OFFSET        0x0032 /* Main Clock Oscillator Control Register (8-bits) */
#define R_SYSTEM_OSCSF_OFFSET         0x003c /* Oscillation Stabilization Flag Status Register (8-bits) */
#define R_SYSTEM_MOSCWTCR_OFFSET      0x00a2 /* Main Clock Oscillator Wait Control Register (8-bits) */
#define R_SYSTEM_PRCR_OFFSET          0x03fe /* Protect Register (16-bits) */
#define R_SYSTEM_MOMCR_OFFSET         0x0413 /* Main Clock Oscillator Mode Oscillation Control Register (8-bits) */

#  define R_SYSTEM_SCKDIVCR           (R_SYSTEM_BASE + R_SYSTEM_SCKDIVCR_OFFSET)
#  define R_SYSTEM_SCKDIVCR2          (R_SYSTEM_BASE + R_SYSTEM_SCKDIVCR2_OFFSET)
#  define R_SYSTEM_SCKSCR             (R_SYSTEM_BASE + R_SYSTEM_SCKSCR_OFFSET)
#  define R_SYSTEM_PLLCCR             (R_SYSTEM_BASE + R_SYSTEM_PLLCCR_OFFSET)
#  define R_SYSTEM_PLLCR              (R_SYSTEM_BASE + R_SYSTEM_PLLCR_OFFSET)
#  define R_SYSTEM_MOSCCR             (R_SYSTEM_BASE + R_SYSTEM_MOSCCR_OFFSET)
#  define R_SYSTEM_OSCSF              (R_SYSTEM_BASE + R_SYSTEM_OSCSF_OFFSET)
#  define R_SYSTEM_MOSCWTCR           (R_SYSTEM_BASE + R_SYSTEM_MOSCWTCR_OFFSET)
#  define R_SYSTEM_PRCR               (R_SYSTEM_BASE + R_SYSTEM_PRCR_OFFSET)
#  define R_SYSTEM_MOMCR              (R_SYSTEM_BASE + R_SYSTEM_MOMCR_OFFSET)

/* R_SRAM register addresses (offsets from R_SRAM_BASE). */

#define R_SRAM_SRAMPRCR_OFFSET        0x0004 /* SRAM Protection Register (8-bits) */
#define R_SRAM_SRAMWTSC_OFFSET        0x0008 /* RAM Wait State Control Register (8-bits) */

#  define R_SRAM_SRAMPRCR             (R_SRAM_BASE + R_SRAM_SRAMPRCR_OFFSET)
#  define R_SRAM_SRAMWTSC             (R_SRAM_BASE + R_SRAM_SRAMWTSC_OFFSET)

/* Register Bitfield Definitions */

/* Protect Register */

#define R_SYSTEM_PRCR_PRC0            (1 << 0) /* Bit 0: PRC0, clock generation */
#define R_SYSTEM_PRCR_PRC1            (1 << 1) /* Bit 1: PRC1, low power / module stop */

/* System Clock Source Control Register */

#define R_SYSTEM_SCKSCR_CKSEL_MASK    (0x07 << 0) /* Bits 2-0: Clock Source Select */

/* System Clock Division Control Register */

#define R_SYSTEM_SCKDIVCR_FCK_MASK    (0x07 << 28) /* Bits 30-28: FCLK Select */
#define R_SYSTEM_SCKDIVCR_ICK_MASK    (0x07 << 24) /* Bits 26-24: ICLK Select */
#define R_SYSTEM_SCKDIVCR_PCKA_MASK   (0x07 << 12) /* Bits 14-12: PCLKA Select */
#define R_SYSTEM_SCKDIVCR_PCKB_MASK   (0x07 << 8)  /* Bits 10-8: PCLKB Select */
#define R_SYSTEM_SCKDIVCR_PCKC_MASK   (0x07 << 4)  /* Bits 6-4: PCLKC Select */
#define R_SYSTEM_SCKDIVCR_PCKD_MASK   (0x07 << 0)  /* Bits 2-0: PCLKD Select */

/* System Clock Division Control Register 2 */

#define R_SYSTEM_SCKDIVCR2_UCK_MASK   (0x07 << 4)  /* Bits 6-4: UCLK Select */

/* Main Clock Oscillator Mode Oscillation Control Register */

#define R_SYSTEM_MOMCR_AUTODRVEN_SHIFT (7)          /* Bit 7: Automatic Drive Control Enable */
#define R_SYSTEM_MOMCR_MOSEL_SHIFT     (6)          /* Bit 6: Main Clock Oscillator Source Select */
#define R_SYSTEM_MOMCR_MODRV0_SHIFT    (4)          /* Bits 5-4: Main Clock Oscillator Drive */

/* Main Clock Oscillator Control / Wait Control Registers */

#define R_SYSTEM_MOSCCR_MOSTP         (1 << 0)     /* Bit 0: Main Clock Oscillator Stop */

/* Oscillation Stabilization Flag Status Register */

#define R_SYSTEM_OSCSF_MOSCSF         (1 << 3)     /* Bit 3: Main Clock Oscillator Stabilization */
#define R_SYSTEM_OSCSF_PLLSF          (1 << 5)     /* Bit 5: PLL Stabilization */

/* PLL Control / PLL Clock Control Registers */

#define R_SYSTEM_PLLCR_PLLSTP         (1 << 0)     /* Bit 0: PLL Stop */
#define R_SYSTEM_PLLCCR_PLIDIV_SHIFT  (0)          /* Bits 1-0: PLL Input Divider */
#define R_SYSTEM_PLLCCR_PLSRCSEL_SHIFT (4)         /* Bit 4: PLL Source Select */
#define R_SYSTEM_PLLCCR_PLLMUL_SHIFT  (8)          /* Bits 13-8: PLL Multiplier */
#define R_SYSTEM_PLLCCR_PLLMUL_MASK   (0x3f)

/* Option-setting defaults, using the FSP ra6m3/bsp_mcu_ofs_cfg.h values.
 * WDTSTRT takes the no-auto-start branch.
 *
 * These words are linked into the .rom_registers section, which the board
 * linker script places in code flash at offset 0x400.  The RA6M3 reads the
 * option setting from code flash at reset (OFS0 0x400, OFS1 0x404, Security
 * MPU bytes 0x408-0x43c), so these words are the boot-time option setting.
 */

#define RA_OFS0_IWDT                  (0xA001A001 | 1 << 1 | 3 << 2 | 15 << 4 | \
                                       3 << 8 | 3 << 10 | 1 << 12 | 1 << 14)
#define RA_OFS0_WDT                   (1 << 17 | 3 << 18 | 15 << 20 | 3 << 24 | \
                                       3 << 26 | 1 << 28 | 1 << 30)
#define RA_OFS0_VALUE                 (RA_OFS0_IWDT | RA_OFS0_WDT)

#define RA_OFS1_HOCOFRQ_OFFSET        (9)          /* OFS1.HOCOFRQx bit offset */
#  define RA_OFS1_HOCOFRQ_16MHZ       (0 << RA_OFS1_HOCOFRQ_OFFSET)
#  define RA_OFS1_HOCOFRQ_18MHZ       (1 << RA_OFS1_HOCOFRQ_OFFSET)
#  define RA_OFS1_HOCOFRQ_20MHZ       (2 << RA_OFS1_HOCOFRQ_OFFSET)

#define RA_OFS1_VALUE                 (0xFFFFF8F8 | (1 << 2) | (3) | (1 << 8) | \
                                       RA_OFS1_HOCOFRQ_20MHZ)

/* Wait-state configuration for the final ICLK (RA_ICLK_FREQUENCY from
 * board.h), following the FSP reference start-up thresholds and values.
 */

#define RA_ROM_ONE_WAIT_MAX_FREQ      (40000000UL) /* ICLK above this needs 1 ROM wait */
#define RA_ROM_TWO_WAIT_MAX_FREQ      (80000000UL) /* ICLK above this needs 2 ROM waits */
#  define RA_ROM_ONE_WAIT_CYCLES      (1)
#  define RA_ROM_TWO_WAIT_CYCLES      (2)

#define RA_SRAM_NO_WAIT_MAX_FREQ      (60000000UL) /* ICLK above this needs SRAM waits */
#  define RA_SRAM_WAIT_CYCLES         (0x0e)       /* wait-enable mask, all SRAM regions */
#  define RA_SRAM_PRCR_KEY            (0x78)       /* SRAMPRCR key code */
#  define RA_SRAM_UNLOCK              ((RA_SRAM_PRCR_KEY << 1) | 0x1)
#  define RA_SRAM_LOCK                ((RA_SRAM_PRCR_KEY << 1) | 0x0)

/* Main oscillator: 24 MHz crystal mode (mosel=0). */

#define RA_MOSC_MODRV0                (0)          /* drive value for XTAL >= 20 MHz */
#define RA_MOSC_MOSEL                 (0)          /* 0: resonator, 1: external clock */
#define RA_MOSC_AUTODRVEN             (0)          /* automatic drive control disabled */
#define RA_MOSC_STAB_WAIT             (9)          /* MOSCWTCR stabilization wait count */

#define RA_MOMCR_VALUE                ((RA_MOSC_AUTODRVEN << R_SYSTEM_MOMCR_AUTODRVEN_SHIFT) | \
                                       (RA_MOSC_MOSEL << R_SYSTEM_MOMCR_MOSEL_SHIFT) | \
                                       (RA_MOSC_MODRV0 << R_SYSTEM_MOMCR_MODRV0_SHIFT))

/* PLL: XTAL 24 MHz / 2 x 20 = 240 MHz PLL.  PLSRCSEL = 0 selects the main
 * oscillator.  FSP type-1 PLLCCR: PLLMUL field = 2 x mul - 1, PLIDIV field
 * holds the input divider code (1 = divide by 2).
 */

#define RA_PLL_MUL                    (20)         /* PLL multiplier */
#define RA_PLL_IDIV                   (1)          /* input divider code, divide by 2 */

#define RA_PLL_MUL_FIELD              ((RA_PLL_MUL << 1) - 1)
#define RA_PLLCCR_VALUE               (((RA_PLL_MUL_FIELD & R_SYSTEM_PLLCCR_PLLMUL_MASK) << \
                                       R_SYSTEM_PLLCCR_PLLMUL_SHIFT) | \
                                      (0 << R_SYSTEM_PLLCCR_PLSRCSEL_SHIFT) | \
                                      (RA_PLL_IDIV << R_SYSTEM_PLLCCR_PLIDIV_SHIFT))

/* Key code for writing PRCR register. */

#define BSP_PRV_PRCR_KEY            (0xA500U)
#define BSP_PRV_PRCR_PRC1_UNLOCK    ((BSP_PRV_PRCR_KEY) | 0x2U)
#define BSP_PRV_PRCR_UNLOCK         ((BSP_PRV_PRCR_KEY) | 0x3U)
#define BSP_PRV_PRCR_LOCK           ((BSP_PRV_PRCR_KEY) | 0x0U)

/****************************************************************************
 * Public Data
 ****************************************************************************/

const uint32_t option_settings[] __attribute__((section(".rom_registers")))
__attribute__((__used__)) =
{
  /* Option Function Select Register 0 */

  RA_OFS0_VALUE,

  /* Option Function Select Register 1 */

  RA_OFS1_VALUE,

  /* Security MPU option bytes, the 13-word SECMPU region (0x34 bytes at
   * offset 0x408), BSP_CFG_OPTION_SETTING_SECMPU defaults
   */

  (uint32_t)0xfffffffc,
  (uint32_t)0xffffffff,
  (uint32_t)0xfffffffc,
  (uint32_t)0xffffffff,
  (uint32_t)0x001ffffc,
  (uint32_t)0x001fffff,
  (uint32_t)0x2007fffc,
  (uint32_t)0x2007ffff,
  (uint32_t)0x400dfffc,
  (uint32_t)0x400dffff,
  (uint32_t)0x400dfffc,
  (uint32_t)0x400dffff,
  (uint32_t)0xfffffcf0,
};

static const uint32_t g_bsp_id_codes[] __attribute__((section(".id_code")))
__attribute__((__used__)) =
{
  IDCODE1, IDCODE2, IDCODE3, IDCODE4
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_clockconfig
 *
 * Description:
 *   Called to initialize the RA.  This does whatever setup is needed to
 *   put the SoC in a usable state.  This includes the initialization of
 *   clocking using the settings in board.h.  The MCU starts from the MOCO;
 *   the sequence starts the main oscillator and the PLL, applies the wait
 *   states for the final ICLK, sets the dividers, and only then switches
 *   the system clock source to RA_CKSEL.
 *
 ****************************************************************************/

void ra_clockconfig(void)
{
  /* Unlock PRC0 (clock generation) and PRC1 (low power / module stop). */

  putreg16((BSP_PRV_PRCR_KEY | R_SYSTEM_PRCR_PRC0 | R_SYSTEM_PRCR_PRC1),
           R_SYSTEM_PRCR);

  /* Set the ROM wait states for the final ICLK before the clock speeds up. */

#if (RA_ICLK_FREQUENCY > RA_ROM_ONE_WAIT_MAX_FREQ)
#  if (RA_ICLK_FREQUENCY > RA_ROM_TWO_WAIT_MAX_FREQ)
  putreg8(RA_ROM_TWO_WAIT_CYCLES, R_FCACHE_FLWT);
#  else
  putreg8(RA_ROM_ONE_WAIT_CYCLES, R_FCACHE_FLWT);
#  endif
#endif

  /* Disable the flash cache. */

  modifyreg16(R_FCACHE_FCACHEE, R_FCACHE_FCACHEE_FCACHEEN, 0);

  /* Start the main oscillator.  MOMCR and MOSCWTCR are only written while
   * the oscillator is stopped.
   */

  if ((getreg8(R_SYSTEM_MOSCCR) & R_SYSTEM_MOSCCR_MOSTP) != 0)
    {
      putreg8(RA_MOMCR_VALUE, R_SYSTEM_MOMCR);
      putreg8(RA_MOSC_STAB_WAIT, R_SYSTEM_MOSCWTCR);
    }

  putreg8(0, R_SYSTEM_MOSCCR);
  while ((getreg8(R_SYSTEM_OSCSF) & R_SYSTEM_OSCSF_MOSCSF) == 0)
    {
    }

  /* The PLL is stopped after reset, so its settings can be written. */

  putreg16(RA_PLLCCR_VALUE, R_SYSTEM_PLLCCR);
  putreg8(0, R_SYSTEM_PLLCR);

  while ((getreg8(R_SYSTEM_OSCSF) & R_SYSTEM_OSCSF_PLLSF) == 0)
    {
    }

  /* Write the dividers before switching the source. */

  modifyreg32(R_SYSTEM_SCKDIVCR,
              (R_SYSTEM_SCKDIVCR_FCK_MASK | R_SYSTEM_SCKDIVCR_ICK_MASK |
               R_SYSTEM_SCKDIVCR_PCKA_MASK | R_SYSTEM_SCKDIVCR_PCKB_MASK |
               R_SYSTEM_SCKDIVCR_PCKC_MASK | R_SYSTEM_SCKDIVCR_PCKD_MASK),
              (RA_FCK_DIV | RA_ICK_DIV | RA_PCKA_DIV | RA_PCKB_DIV |
               RA_PCKC_DIV | RA_PCKD_DIV));
  getreg32(R_SYSTEM_SCKDIVCR);

#ifdef CONFIG_RA_USBDEV
  /* UCLK for the USBFS module: SCKDIVCR2.UCK is the raw division code
   * 1..16 (unlike the /2^n SCKDIVCR fields; FSP bsp_clocks.h:187-196,
   * /5 = 4).  RA6M3 has no USBCKDIVCR/USBCKCR stage (BSP_FEATURE_USB_
   * HAS_USBCKDIVCR = 0), SCKDIVCR2 is the only programming point.
   * The SYSCFG.SCKE gate that lets UCLK into the module lives in the
   * USB driver itself.
   */

  modifyreg16(R_SYSTEM_SCKDIVCR2, R_SYSTEM_SCKDIVCR2_UCK_MASK,
              RA_UCK_DIV);
  getreg16(R_SYSTEM_SCKDIVCR2);
#endif

  modifyreg8(R_SYSTEM_SCKSCR, R_SYSTEM_SCKSCR_CKSEL_MASK, RA_CKSEL);
  getreg8(R_SYSTEM_SCKSCR);

  /* SRAM wait states for the final ICLK, after the source switch. */

#if (RA_ICLK_FREQUENCY > RA_SRAM_NO_WAIT_MAX_FREQ)
  putreg8(RA_SRAM_UNLOCK, R_SRAM_SRAMPRCR);
  putreg8(RA_SRAM_WAIT_CYCLES, R_SRAM_SRAMWTSC);
  putreg8(RA_SRAM_LOCK, R_SRAM_SRAMPRCR);
#endif

  /* Lock the protected registers again. */

  putreg16(BSP_PRV_PRCR_LOCK, R_SYSTEM_PRCR);
}
