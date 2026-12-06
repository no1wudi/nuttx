/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/include/board.h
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

#ifndef __BOARDS_ARM_RA6M3_RTT_HMI_INCLUDE_BOARD_H
#define __BOARDS_ARM_RA6M3_RTT_HMI_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking *****************************************************************/

/* This is the canonical configuration:
 *   System Clock source      : PLL, 24 MHz XTAL / 2 x 20
 *   PLL(Hz)                  : 240000000
 *   ICLK(Hz)                 : 120000000
 *   PCLKA(Hz)                : 120000000 (SCI baud clock)
 *   PCLKB(Hz)                : 60000000
 *   PCLKC(Hz)                : 60000000
 *   PCLKD(Hz)                : 120000000
 *   FCLK(Hz)                 : 60000000
 */

/* Clock selection HOCO, MOCO, LOCO, MAIN OSC, PLL.
 * SCKSCR.CKSEL codes: 1 = MOCO, 3 = MAIN OSC, 5 = PLL.
 */

#define RA_CKSEL  5

#define RA_ICK_DIV       (1 << 24) /* SCKDIVCR.ICK: /2 -> ICLK 120 MHz */
#define RA_ICLK_FREQUENCY  120000000
#define RA_FCK_DIV       (2 << 28) /* SCKDIVCR.FCK: /4 -> FCLK 60 MHz */
#define RA_FCK_FREQUENCY  60000000
#define RA_PCKA_DIV      (1 << 12) /* SCKDIVCR.PCKA: /2 -> PCLKA 120 MHz */
#define RA_PCKA_FREQUENCY  120000000
#define RA_PCKB_DIV      (2 <<  8) /* SCKDIVCR.PCKB: /4 -> PCLKB 60 MHz */
#define RA_PCKB_FREQUENCY  60000000
#define RA_PCKC_DIV      (2 <<  4) /* SCKDIVCR.PCKC: /4 -> PCLKC 60 MHz */
#define RA_PCKC_FREQUENCY  60000000
#define RA_PCKD_DIV      (1 <<  0) /* SCKDIVCR.PCKD: /2 -> PCLKD 120 MHz */
#define RA_PCKD_FREQUENCY  120000000

/* USBFS UCLK: 48 MHz from the 240 MHz PLL, SCKDIVCR2.UCK.  The field is
 * the raw division code (/5 = 4, FSP bsp_clocks.h:187-196 BSP_CLOCKS_USB_
 * CLOCK_DIV_5), not the /2^n code of the SCKDIVCR fields above; it is
 * programmed by the clock config only when CONFIG_RA_USBDEV is set and
 * the SYSCFG.SCKE gate that lets it into the module lives in the USB
 * driver (reference BSP sets the same /5, hmi-board-lvgl
 * bsp_clock_cfg.h:20).
 */

#define RA_UCK_DIV       (4 <<  4) /* SCKDIVCR2.UCK: /5 -> UCLK 48 MHz */
#define RA_UCLK_FREQUENCY  48000000

/* Alternate function pin selections */

#define GPIO_SCI9_RX   (gpio_pinset_t){ 1, 10, (PFS_PSEL_SCI9 | R_PFS_PMR) } /* P110 */
#define GPIO_SCI9_TX   (gpio_pinset_t){ 1,  9, (PFS_PSEL_SCI9 | R_PFS_PMR) } /* P109 */

/* IIC0 compile-gate pin selection (no board device is wired to this bus;
 * the driver is exercised at build time only).  With ETHER active the
 * SCL0_A pad P400 is the PHY reset GPIO and the other SCL0 alternates
 * collide with the RMII pads (P401 = MDC, P408 = CRS_DV), so SCL0 moves
 * to P204 (SCL0_B); SDA0 stays on P407 (SDA0_B), which no RMII pad
 * shares.  Without ETHER the original P400/P407 selection applies.
 */

#ifdef CONFIG_RA_ETHER
#  define GPIO_IIC0_SCL  GPIO_SCL0_3  /* P204 */
#else
#  define GPIO_IIC0_SCL  GPIO_SCL0_1  /* P400 */
#endif
#define GPIO_IIC0_SDA  GPIO_SDA0_2  /* P407 */

/* RTL8201F PHY (schematic 9.ETH.kicad_sch): the RMII pads P401/P402/
 * P408-P415 (family pinmap GPIO_ETHER_*), the 25 MHz crystal Y3 feeding
 * the PHY PLL whose TXC output drives REF50CK0 = P412, and the reset net
 * ENET_RESET = P400 -> RTL8201F RESET_N (pin 20), plain GPIO output.
 * P400 is NOT a peripheral pin (datasheet: P400 = SCL0_A / IRQ0 /
 * ET0_WOL).  The reset line is only driven when CONFIG_RA_ETHER_PHY_RESET
 * is set (GT911 lesson: default bare).

 */

#define GPIO_ETH_PHY_RESET  (gpio_pinset_t){ 4, 0, (R_PFS_PDR) }  /* P400, ENET_RESET */

/* Board MAC address (the proven hmi-board-lvgl reference value,
 * hal_data.c g_ether0_mac_address).  Locally duplicated on purpose:
 * bench boards ship the vendor demo address.
 */

#define BOARD_ETHER_MAC_ADDR  { 0x00, 0x11, 0x22, 0x33, 0x44, 0x55 }

/* GLCDC display pin selection (RGB565, 480x272 panel; family pinmap
 * hardware/ra6m3_pinmap.h).  Control signals are board-selected here;
 * all 16 data lines of the FPC are wired exactly as the family
 * GPIO_LCD_DATA0..15 entries (P106/P107/P600-P602/P608-P610/P111-P115/
 * P301-P303, the FSP configurator mapping of the proven hmi-board-lvgl
 * project), so the fb driver consumes those directly.  Panel timing
 * roles: TCON0 = HSYNC, TCON1 = VSYNC, TCON2 = DE (hal_data.c of the
 * reference project).
 */

#define GPIO_LCD0_CLK    GPIO_LCD_CLK    /* P101 */
#define GPIO_LCD0_HSYNC  GPIO_LCD_HSYNC  /* P102, TCON0 */
#define GPIO_LCD0_VSYNC  GPIO_LCD_VSYNC  /* P103, TCON1 */
#define GPIO_LCD0_DE     GPIO_LCD_DE     /* P104, TCON2 */

/* LCD_PWR_EN = P105 (GPIO_CTP_PWR below): the panel DISP net is driven
 * from this power-enable GPIO chain, not by a GLCDC TCON pin.  The GLCDC
 * bring-up must drive it high before the panel shows output; keep the
 * power-on order (panel logic first, then backlight) as in the reference
 * drv_lcd.c.
 */

/* GLCDC panel timing and clock (proven hmi-board-lvgl configuration,
 * ra6m3-notes.md Batch K0: 240 MHz PLL / 24 = 10 MHz pixel clock,
 * 60.28 Hz refresh at the 525x316 total geometry; HSYNC/VSYNC
 * LOACTIVE, DE HIACTIVE, sync edges rising, RGB565 in and out, BGR
 * color order, dithering off -- all fixed in the driver).
 */

#define BOARD_GLCDC_HTOTAL          525
#define BOARD_GLCDC_VTOTAL          316
#define BOARD_GLCDC_XRES            480
#define BOARD_GLCDC_YRES            272
#define BOARD_GLCDC_HBACK_PORCH     40
#define BOARD_GLCDC_VBACK_PORCH     8
#define BOARD_GLCDC_HSYNC_WIDTH     1
#define BOARD_GLCDC_VSYNC_WIDTH     1
#define BOARD_GLCDC_CLK_DIVISOR     24

/* Line-detect interrupt IELSR slot (one NVIC vector per IELSR slot on
 * RA).  Board slot map: SCI9 RXI/TEI/ERI/TXI 0-3, SCI3 SPI 4-7, IIC0
 * 8-11 (allocated, runtime-unrouted), GT911 CTP INT 12, GLCDC line
 * detect 13 (this block), SDHI1_ACCS 14, RW007 INT 15 (hardcoded in
 * ra_rw007_bus.c), DMAC0_INT 16, EDMAC0_EINT 17 (when RA_ETHER is on),
 * USBFS_INT 18 + USBFS_RESUME 19 (when RA_USBDEV is on); free: 20+.
 */

#define BOARD_GLCDC_LINE_DETECT_IELSR 13

/* Backlight: P100 = LCD_BL_PWM, wired to the boost-converter EN pin
 * through a transistor stage (full-on = 100% high).  P100 also carries
 * the GPT function GTIOC5B (family pinmap GPIO_GPT5_GTIOCB, PSEL 0x03
 * per the proven hmi-board-lvgl project); the PWM driver muxes the pad
 * itself at pwm_setup, so this pinset is the GTIOC5B row.  Drive after
 * the GLCDC start and only with the panel power chain (P105) already up.
 * Backlight defaults live in BOARD_LCD_BL_* below.
 */

#define GPIO_LCD_BL   GPIO_GPT5_GTIOCB /* P100, GTIOC5B */

/* Backlight PWM defaults applied at bring-up: 100 kHz / 70%, the proven
 * hmi-board-lvgl runtime values (drv_lcd.c reprograms RTT "pwm5" to the
 * same numbers).  At PCLKD = 120 MHz: period = 1200 counts (GTPR),
 * duty = round(1200 * 45875 / 65535) = 840 counts -> GTCCRB = 839
 * (the GTCCRx register is duty-1, FSP saw-wave convention).
 */

#define BOARD_LCD_BL_FREQUENCY  100000
#define BOARD_LCD_BL_DUTY       45875   /* 0.7 * 65535, rounded */

/* GT911 capacitive touch panel, schematic LCD_CTP_* nets: the CTP pins
 * carry no hardware IIC function, so the panel rides a bit-bang bus
 * (ra6m3_touch.c).  SCL = P202, SDA = P203 (external 4.7K pull-ups on
 * both -> NMOS open-drain outputs).  INT = P004 routed to ICU IRQ9
 * (PFS ISEL; falling edge = touch data ready): the PFS pull-up is
 * required because the schematic has no external pull on CTP_INT and
 * the net floats low otherwise, so the GT911's low-going buffer-ready
 * level would produce no falling edge.  CTP_RST = P801 is deliberately
 * left unconfigured -- no reset pulse is issued (R14 4.7K holds the
 * net high; see the ra6m3_touch.c file header).  cfg is the raw PmnPFS
 * value written by ra_configgpio().
 */

#define GPIO_CTP_SCL  (gpio_pinset_t){ 2, 2, (R_PFS_PDR | R_PFS_NCODR) } /* P202 */
#define GPIO_CTP_SDA  (gpio_pinset_t){ 2, 3, (R_PFS_PDR | R_PFS_NCODR) } /* P203 */
#define GPIO_CTP_INT  (gpio_pinset_t){ 0, 4, (R_PFS_ISEL | R_PFS_PCR) }  /* P004 */

/* LCD/CTP power-domain enable, schematic net LCD_PWR_EN = LCD_BL_EN (one
 * net, joined on the MCU sheet) = P105.  Drives Q4, which turns on the Q3
 * load switch feeding VCC_LCD (the LCD-module logic VDD on Con1 pins
 * 4/31); the same net enables the backlight-rail switch Q1.  Off by
 * default (22K gate pull-up).  The connector VDD of the CTP itself (Con2
 * pin 2) is on the always-on +3.3V buck rail.
 */

#define GPIO_CTP_PWR  (gpio_pinset_t){ 1, 5, (R_PFS_PDR) }               /* P105 */

/* ID_CODE */

#define IDCODE1   0xFFFFFFFF
#define IDCODE2   0xFFFFFFFF
#define IDCODE3   0xFFFFFFFF
#define IDCODE4   0xFFFFFFFF

#endif /* __BOARDS_ARM_RA6M3_RTT_HMI_INCLUDE_BOARD_H */
