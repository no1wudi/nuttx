/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_mstp.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MSTP_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MSTP_H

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

/* R_MSTP covers MSTPCRB/C/D; MSTPCRA is in R_SYSTEM at 0x4001E01C */

#define R_MSTP_MSTPCRB_OFFSET             0x0000
#define R_MSTP_MSTPCRC_OFFSET             0x0004
#define R_MSTP_MSTPCRD_OFFSET             0x0008

/* Register Addresses *******************************************************/

#define R_MSTP_MSTPCRB                    (R_MSTP_BASE + R_MSTP_MSTPCRB_OFFSET)
#define R_MSTP_MSTPCRC                    (R_MSTP_BASE + R_MSTP_MSTPCRC_OFFSET)
#define R_MSTP_MSTPCRD                    (R_MSTP_BASE + R_MSTP_MSTPCRD_OFFSET)

/* MSTPCRA lives in R_SYSTEM on this family (no TrustZone, so
 * bsp_module_stop.h maps R_BSP_MSTPCRA to R_SYSTEM->MSTPCRA @ 0x4001E01C).
 */

#define R_SYSTEM_MSTPCRA                  (R_SYSTEM_BASE + 0x001C)

/* Register Bitfield Definitions ********************************************/

/* SCI module stop bits: MSTPCRB bit = 31 - channel */

#define R_MSTP_MSTPCRB_SCI0            (1 << 31) /* 80000000: Serial Communication Interface 0 Module Stop */
#define R_MSTP_MSTPCRB_SCI1            (1 << 30) /* 40000000: Serial Communication Interface 1 Module Stop */
#define R_MSTP_MSTPCRB_SCI2            (1 << 29) /* 20000000: Serial Communication Interface 2 Module Stop */
#define R_MSTP_MSTPCRB_SCI3            (1 << 28) /* 10000000: Serial Communication Interface 3 Module Stop */
#define R_MSTP_MSTPCRB_SCI4            (1 << 27) /* 08000000: Serial Communication Interface 4 Module Stop */
#define R_MSTP_MSTPCRB_SCI5            (1 << 26) /* 04000000: Serial Communication Interface 5 Module Stop */
#define R_MSTP_MSTPCRB_SCI6            (1 << 25) /* 02000000: Serial Communication Interface 6 Module Stop */
#define R_MSTP_MSTPCRB_SCI7            (1 << 24) /* 01000000: Serial Communication Interface 7 Module Stop */
#define R_MSTP_MSTPCRB_SCI8            (1 << 23) /* 00800000: Serial Communication Interface 8 Module Stop */
#define R_MSTP_MSTPCRB_SCI9            (1 << 22) /* 00400000: Serial Communication Interface 9 Module Stop */

/* IIC module stop bits: MSTPCRB bit = 9 - channel (IIC0 = bit 9) */

#define R_MSTP_MSTPCRB_MSTPB9           (1 <<  9) /* 200: I2C Bus Interface 0 Module Stop */

/* ETHERC + EDMAC module stop: MSTPCRB bit = 15 - channel; one bit releases
 * both blocks of the channel (FSP bsp_module_stop.h:119-120,
 * BSP_MSTP_BIT_FSP_IP_ETHER = 1<<(15-channel)).  The ra8m1 sibling name is
 * R_MSTP_MSTPCRB_MSTPB15 (ra8m1_mstp.h:73).
 */

#define R_MSTP_MSTPCRB_MSTPB15          (1 << 15) /* 8000: ETHERC0 and EDMAC0 Module Stop */

/* USBFS module stop: MSTPCRB bit = 11 - channel (FSP
 * bsp_module_stop.h:245-247, BSP_MSTP_BIT_FSP_IP_USBFS = 1<<(11-channel);
 * RA6M3 has one channel).  USBHS would be bit 12 (:248-250) but is a
 * different IP, not wired on this board.
 */

#define R_MSTP_MSTPCRB_USBFS            (1 << 11) /* 0800: USBFS Module Stop */

#define R_MSTP_MSTPCRC_ELC             (1 << 14) /* 4000: Event Link Controller Module Stop */

/* GLCDC module stop bit: MSTPCRC bit = 4 - channel (GLCDC channel 0 = bit
 * 4; FSP bsp_module_stop.h:287-289, R_BSP_MODULE_START(FSP_IP_GLCDC, 0))
 */

#define R_MSTP_MSTPCRC_GLCDC           (1 <<  4) /* 10: Graphics LCD Controller Module Stop */

/* SDHI module stop bits: MSTPCRC, channel-grouped (BSP_MSTP_REG_
 * FSP_IP_SDHIMMC(channel) = MSTPCRC, bit = 1<<(12-channel), FSP
 * bsp_module_stop.h:305-307; R_BSP_MODULE_START(FSP_IP_SDHIMMC, channel)).
 * Channel-group naming follows the GPT convention: one row per channel.
 */

#define R_MSTP_MSTPCRC_SDHI0           (1 << 12) /* 1000: SD Host Interface 0 Module Stop */
#define R_MSTP_MSTPCRC_SDHI1           (1 << 11) /*  800: SD Host Interface 1 Module Stop */

/* GPT module stop bits: MSTPCRD, channel-grouped.  BSP_FEATURE_GPT_MSTP_
 * HAS_MSTPCRE = 0 on RA6M3, so the register is MSTPCRD and the bit is
 * (1<<5) for channels 0-7 and (1<<6) for 8-13 (FSP bsp_module_stop.h:75-82,
 * BSP_FEATURE_GPT_MSTP_REG/BIT; Zephyr dtsi clocks cells agree: pwm0-7
 * <&pclkd MSTPD 5>, pwm8-13 <&pclkd MSTPD 6>).  Channel-group names:
 * ra4m1's GPT_32/GPT_16 split is a different partition of the same bits.
 */

#define R_MSTP_MSTPCRD_GPT0_7          (1 <<  5) /* 20: General PWM Timer ch0-7 Module Stop */
#define R_MSTP_MSTPCRD_GPT8_13         (1 <<  6) /* 40: General PWM Timer ch8-13 Module Stop */

/* DMAC + DTC shared module stop: MSTPCRA bit 22, one bit for both IPs
 * (FSP bsp_module_stop.h BSP_MSTP_REG/BIT_FSP_IP_DMAC and _DTC).  Released
 * once for all channels; the ra8m1 sibling name is R_MSTP_MSTPCRA_MSTPA22.
 */

#define R_MSTP_MSTPCRA_DMAC_DTC        (1 << 22) /* 400000: DMAC/DTC unit Module Stop */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions Prototypes
 ****************************************************************************/

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MSTP_H */
