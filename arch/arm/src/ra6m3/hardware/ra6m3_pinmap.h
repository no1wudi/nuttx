/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_pinmap.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_PINMAP_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_PINMAP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

#define R_PFS_PSEL_PORT_OFFSET          0x40
#define R_PFS_PSEL_PIN_OFFSET           0x04
#define R_PMISC_PWPR_OFFSET             0x0003

/* Register Addresses *******************************************************/

#define R_PFS(port,pin)                 (R_PFS_BASE + (port)*R_PFS_PSEL_PORT_OFFSET + (pin)*R_PFS_PSEL_PIN_OFFSET)
#define R_PMISC_PWPR                    (R_PMISC_BASE + R_PMISC_PWPR_OFFSET)

/* SCI9 console pins: TXD9 = P109, RXD9 = P110 */

#define R_P109_PFS                      (R_PFS(1, 9))   /* 0x40040864 */
#define R_P110_PFS                      (R_PFS(1, 10))  /* 0x40040868 */

/* SCI3 SPI pins: SCK3 = P311, MISO3 (RXD3) = P309, MOSI3 (TXD3) = P310.
 * PFS base 0x40040800, port stride 0x40, pin stride 4 (ra6m3_memorymap.h);
 * PFS base cross-check: zephyr R7FA6M3AH.h:13276 "(@ 0x40040800) R_PFS".
 */

#define R_P309_PFS                      (R_PFS(3, 9))   /* 0x400408e4 */
#define R_P310_PFS                      (R_PFS(3, 10))  /* 0x400408e8 */
#define R_P311_PFS                      (R_PFS(3, 11))  /* 0x400408ec */

/* Register Bitfield Definitions ********************************************/

/* PFS - Pmn Pin Function Control Register */

#define R_PFS_PSEL_SHIFT          (24) /* Bits 28-24: Port Function Select */
#define R_PFS_PSEL_MASK           (0x1f)
#define R_PFS_PMR                 (1 << 16) /* Bit 16: Port Mode Control */
#define R_PFS_ASEL                (1 << 15) /* Bit 15: Analog Input enable */
#define R_PFS_ISEL                (1 << 14) /* Bit 14: IRQ input enable */
#define R_PFS_EOR                 (1 << 13) /* Bit 13: Event on Rising */
#define R_PFS_EOF                 (1 << 12) /* Bit 12: Event on Falling */
#define R_PFS_DSCR1               (1 << 11) /* Bit 11: Port Drive Capability 1 */
#define R_PFS_DSCR                (1 << 10) /* Bit 10: Port Drive Capability */
#define R_PFS_NCODR               (1 <<  6) /* Bit 6: N-Channel Open Drain Control */
#define R_PFS_PCR                 (1 <<  4) /* Bit 4: Pull-up Control */
#define R_PFS_PDR                 (1 <<  2) /* Bit 2: Port Direction */
#define R_PFS_PIDR                (1 <<  1) /* Bit 1: Port Input Data */
#define R_PFS_PODR                (1 <<  0) /* Bit 0: Port Output Data */

/* PMISC - Miscellaneous Port Control Register */

#define R_PMISC_PWPR_B0WI                 (1 <<  7) /* 80: PFSWE Bit Write Disable */
#define R_PMISC_PWPR_PFSWE                (1 <<  6) /* 40: PFS Register Write Enable */

/* Peripheral Function Select values */

#define PFS_PSEL_SCI9               (0x05 << R_PFS_PSEL_SHIFT)
#define PFS_PSEL_SCI3               (0x05 << R_PFS_PSEL_SHIFT) /* zephyr pinctrl-ra.h:88 RA_PSEL_SCI_3 */
#define PFS_PSEL_IIC                (0x07 << R_PFS_PSEL_SHIFT) /* zephyr pinctrl-ra.h:93 RA_PSEL_I2C */
#define PFS_PSEL_GLCDC              (0x19 << R_PFS_PSEL_SHIFT) /* zephyr pinctrl-ra.h:110 RA_PSEL_GLCDC;
                                                        * FSP IOPORT_PERIPHERAL_LCD_GRAPHICS (r_ioport_api.h:159)
 */
#define PFS_PSEL_GPT1               (0x03 << R_PFS_PSEL_SHIFT) /* zephyr pinctrl-ra.h:81 RA_PSEL_GPT1;
                                                        * FSP IOPORT_PERIPHERAL_GPT1 = 0x03 (r_ioport.h)
 */
#define PFS_PSEL_SDHI               (0x15 << R_PFS_PSEL_SHIFT) /* FSP IOPORT_PERIPHERAL_SDHI_MMC = 0x15
                                                        * (r_ioport.h:407; zephyr pinctrl-ra.h RA_PSEL_
                                                        * SDHI_MMC)
 */
#define PFS_PSEL_ETHER              (0x17 << R_PFS_PSEL_SHIFT) /* FSP IOPORT_PERIPHERAL_ETHER_RMII = 0x17
                                                        * (r_ioport_api.h:153)
 */

/* ETHER_RMII pads (rtt_hmi wiring, proven reference project mapping:
 * hmi-board-lvgl configuration.xml + generated pin_data.c entries with
 * pin_cfg = IOPORT_CFG_DRIVE_HIGH | IOPORT_CFG_PERIPHERAL_PIN |
 * IOPORT_PERIPHERAL_ETHER_RMII, i.e. PFS PSEL 0x17 + DSCR + DSCR1).
 * RTL8201F PHY pin numbers in the comments (schematic 9.ETH.kicad_sch).
 * ET0_LINKSTA (P403) is NOT wired on this board; link status comes from
 * MDIO only.
 */

#define GPIO_ETHER_MDC              (gpio_pinset_t){ PORT4,PIN1,  (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P401, ET0_MDC */
#define GPIO_ETHER_MDIO             (gpio_pinset_t){ PORT4,PIN2,  (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P402, ET0_MDIO */
#define GPIO_ETHER_CRS_DV           (gpio_pinset_t){ PORT4,PIN8,  (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P408, RMII0_CRS_DV */
#define GPIO_ETHER_RX_ER            (gpio_pinset_t){ PORT4,PIN9,  (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P409, RMII0_RX_ER */
#define GPIO_ETHER_RXD1             (gpio_pinset_t){ PORT4,PIN10, (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P410, RMII0_RXD1 */
#define GPIO_ETHER_RXD0             (gpio_pinset_t){ PORT4,PIN11, (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P411, RMII0_RXD0 */
#define GPIO_ETHER_REF50CK          (gpio_pinset_t){ PORT4,PIN12, (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P412, REF50CK0 (50 MHz in from PHY TXC) */
#define GPIO_ETHER_TXD0             (gpio_pinset_t){ PORT4,PIN13, (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P413, RMII0_TXD0 */
#define GPIO_ETHER_TXD1             (gpio_pinset_t){ PORT4,PIN14, (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P414, RMII0_TXD1 */
#define GPIO_ETHER_TXD_EN           (gpio_pinset_t){ PORT4,PIN15, (PFS_PSEL_ETHER | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P415, RMII0_TXD_EN */

/* IIC0 pins (RA6M3 Group Datasheet 1.7 Pin Lists, 144-pin LQFP):
 * SCL0_A = P400, SDA0_A = P401, SCL0_B = P408, SDA0_B = P407 (P204 also
 * lists SCL0_B with no SDA0 partner on port 2).  Each pin routes to the
 * channel independently by its own PFS PSEL, so the SCL/SDA pair need
 * not share a datasheet group.
 */

#define GPIO_SCL0_1                 (gpio_pinset_t){ PORT4,PIN0,  (PFS_PSEL_IIC | R_PFS_PMR)}
#define GPIO_SDA0_1                 (gpio_pinset_t){ PORT4,PIN1,  (PFS_PSEL_IIC | R_PFS_PMR)}
#define GPIO_SCL0_2                 (gpio_pinset_t){ PORT4,PIN8,  (PFS_PSEL_IIC | R_PFS_PMR)}
#define GPIO_SDA0_2                 (gpio_pinset_t){ PORT4,PIN7,  (PFS_PSEL_IIC | R_PFS_PMR)}
#define GPIO_SCL0_3                 (gpio_pinset_t){ PORT2,PIN4,  (PFS_PSEL_IIC | R_PFS_PMR)}  /* P204 */

/* GLCDC RGB565 panel pins (rtt_hmi wiring, lifted from the FSP pin
 * configurator of the proven hmi-board-lvgl project -- configuration.xml
 * lines 1251-1271; every pin is generated with DRIVE_HIGH, pin_data.c,
 * i.e. PFS DSCR+DSCR1).  TCON pin roles per the working hal_data.c
 * (TCON_PIN_0 = HSYNC, PIN_1 = VSYNC, PIN_2 = DE); the panel DISP net is
 * NOT a GLCDC pin on this board -- it is driven through the P105
 * LCD_PWR_EN GPIO chain (see the board.h note).
 */

#define GPIO_LCD_CLK                (gpio_pinset_t){ PORT1,PIN1,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P101 */
#define GPIO_LCD_HSYNC              (gpio_pinset_t){ PORT1,PIN2,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P102, TCON0 */
#define GPIO_LCD_VSYNC              (gpio_pinset_t){ PORT1,PIN3,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P103, TCON1 */
#define GPIO_LCD_DE                 (gpio_pinset_t){ PORT1,PIN4,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P104, TCON2 */

#define GPIO_LCD_DATA0              (gpio_pinset_t){ PORT1,PIN6,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P106 */
#define GPIO_LCD_DATA1              (gpio_pinset_t){ PORT1,PIN7,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P107 */
#define GPIO_LCD_DATA2              (gpio_pinset_t){ PORT6,PIN0,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P600 */
#define GPIO_LCD_DATA3              (gpio_pinset_t){ PORT6,PIN1,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P601 */
#define GPIO_LCD_DATA4              (gpio_pinset_t){ PORT6,PIN2,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P602 */
#define GPIO_LCD_DATA5              (gpio_pinset_t){ PORT6,PIN10, (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P610 */
#define GPIO_LCD_DATA6              (gpio_pinset_t){ PORT6,PIN9,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P609 */
#define GPIO_LCD_DATA7              (gpio_pinset_t){ PORT6,PIN8,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P608 */
#define GPIO_LCD_DATA8              (gpio_pinset_t){ PORT1,PIN15, (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P115 */
#define GPIO_LCD_DATA9              (gpio_pinset_t){ PORT1,PIN14, (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P114 */
#define GPIO_LCD_DATA10             (gpio_pinset_t){ PORT1,PIN13, (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P113 */
#define GPIO_LCD_DATA11             (gpio_pinset_t){ PORT1,PIN12, (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P112 */
#define GPIO_LCD_DATA12             (gpio_pinset_t){ PORT1,PIN11, (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P111 */
#define GPIO_LCD_DATA13             (gpio_pinset_t){ PORT3,PIN1,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P301 */
#define GPIO_LCD_DATA14             (gpio_pinset_t){ PORT3,PIN2,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P302 */
#define GPIO_LCD_DATA15             (gpio_pinset_t){ PORT3,PIN3,  (PFS_PSEL_GLCDC | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P303 */

/* RW007 WiFi module GPIOs (rtt_hmi board wiring; levels per hmi_board dts).
 * cfg is the raw PmnPFS value written by ra_configgpio().
 * CS   P308: output, pre-driven high (inactive, chip select is low-active).
 * RST  P312: output, pre-driven low; the module's nRST is LOW while
 * held in reset and HIGH when released (the hmi_board dts marks the
 * GPIO ACTIVE_HIGH - zephyr logical-assert semantics, physical level
 * is as stated here).
 * INT/BUSY P015: input, pull-up (module pulls the line low while busy;
 * falling edge announces a slave event).
 */

#define GPIO_RW007_CS               (gpio_pinset_t){ PORT3,PIN8,  (R_PFS_PDR | R_PFS_PODR) }
#define GPIO_RW007_RST              (gpio_pinset_t){ PORT3,PIN12, (R_PFS_PDR) }
#define GPIO_RW007_INT              (gpio_pinset_t){ PORT0,PIN15, (R_PFS_PCR) }

/* GPT PWM output pin, proven project mapping (hmi-board-lvgl
 * configuration.xml:1272 gpt5.gtiocb.p100, generated pin_data.c pin_cfg =
 * IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT1): GTIOC5B = P100,
 * PSEL 0x03.  Naming follows the ra4m1_pinmap.h GPIO_GPTx_GTIOCA/B rows;
 * the GTIOC5A partner row needs the RA6M3 HM pin table (only the P100
 * row is proven by the reference project).
 */

#define GPIO_GPT5_GTIOCB            (gpio_pinset_t){ PORT1,PIN0,  (PFS_PSEL_GPT1 | R_PFS_PMR)} /* P100 */

/* SDHI1 TF-card pads (rtt_hmi wiring, proven reference project mapping:
 * hmi-board-lvgl configuration.xml:1402-1419 pin entries, generated
 * pin_data.c pin_cfg = IOPORT_CFG_DRIVE_HIGH | IOPORT_CFG_PERIPHERAL_PIN
 * | IOPORT_PERIPHERAL_SDHI_MMC): P500 = SDHI1 CLK, P501 = CMD,
 * P502-505 = DAT0-3.  DRIVE_HIGH = PFS DSCR+DSCR1, as for the LCD pins.
 */

#define GPIO_SDHI1_CLK              (gpio_pinset_t){ PORT5,PIN0,  (PFS_PSEL_SDHI | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P500 */
#define GPIO_SDHI1_CMD              (gpio_pinset_t){ PORT5,PIN1,  (PFS_PSEL_SDHI | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P501 */
#define GPIO_SDHI1_DAT0             (gpio_pinset_t){ PORT5,PIN2,  (PFS_PSEL_SDHI | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P502 */
#define GPIO_SDHI1_DAT1             (gpio_pinset_t){ PORT5,PIN3,  (PFS_PSEL_SDHI | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P503 */
#define GPIO_SDHI1_DAT2             (gpio_pinset_t){ PORT5,PIN4,  (PFS_PSEL_SDHI | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P504 */
#define GPIO_SDHI1_DAT3             (gpio_pinset_t){ PORT5,PIN5,  (PFS_PSEL_SDHI | R_PFS_DSCR | R_PFS_DSCR1 | R_PFS_PMR)} /* P505 */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions Prototypes
 ****************************************************************************/

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_PINMAP_H */
